import copy
from opendbc.can import CANDefine, CANParser
from opendbc.can.dbc import tesla_setup_signal  # KOVA kova_teslasteer_1210
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.tesla.values import (DBC, CANBUS, CAR, DI_SPEED_SNA_KPH, DOOR_LATCH_CLOSED, GEAR_MAP, GEN2_DOOR_LATCHES,
                                      STEER_THRESHOLD, TeslaFlags)
from opendbc.car.tesla.values import GEN2_BUCKLE_PAGE0_TIMEOUT_NS, GEN2_STEER_DISENGAGE_TORQUE  # KOVA kova_teslasteer_1210
from opendbc.car.tesla.values import TeslaKovaFlags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.car.kova_flags import kova_flags  # KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸에
from opendbc.car.tesla.values import GEN2_SWC_PAGE1_TIMEOUT_NS  # KOVA kova_tesladm_1210
from opendbc.car import DT_CTRL  # KOVA kova_teslasoftovimpl_1211
from opendbc.car.tesla.values import (GEN2_PAUSE_FAULT_GRACE, GEN2_PAUSE_RESUME_TIME, GEN2_PAUSE_RESUME_TORQUE,  # KOVA kova_teslasoftovimpl_1211
                                      TeslaSafetyFlags)
from opendbc.car.tesla.stock_auto_cruise import AUTOSTEER_MENU_FRESH_NS, WHEEL_CANCEL_NS  # KOVA kova_teslaautocruiseimpl_1211
from opendbc.car.tesla.stock_auto_cruise import WHEEL_RELEASE_CANCEL_NS  # KOVA kova_teslaliftfix_1214

ButtonType = structs.CarState.ButtonEvent.Type  # KOVA kova_tesladm_1210
GearShifter = structs.CarState.GearShifter  # KOVA kova_tesladm_1210
# KOVA kova_teslasettingsimpl_1212 2부 (janpoo 12/12 14:17:39, 글 1581178197377159190): the Gen2 blind-spot frame 0x399 DAS_statusGen2 comes
# every 0.5 s (12/10 and 12/11 logs: 2,275 gaps, median 0.500 s, largest 0.512 s), so it is fresh (carState.blindspotFresh) within this:
# one lost frame (about 1.0 s) still reads fresh, two (1.5 s) do not
# KOVA kova_teslasettingsimpl_1212 2부: 0x399 는 0.5초마다(잰 틈 최대 0.512 s) → 1.2 s 안에 오면 살아 있음(한 장 빠져도 살아 있음, 두 장이면 끊김)
GEN2_BLINDSPOT_FRESH_NS = 1_200_000_000
# KOVA kova_teslasyncfix_1226 (janpoo 12/26 09:16:53 message 1586175937265795073 '최대가 97인데 차량은 100으로 달리네?', 10:30:24 message
# 1586194440807252052 '추천대로 적용해줘' = decision 2 B): carState.vEgoCluster is the number the cluster shows, DI_speed DI_uiSpeed (an
# integer, 255 SNA) in the unit of the cluster and of the TACC number, DI_state DI_speedUnits (as cruiseState.speed below; DI_speed
# DI_uiSpeedUnits reads 0 'DI_SPEED_MPH' on this km/h car all the time - rlogs 00000049 of 12/26 - so it is not used). The wheel speed
# (vEgo) as before while that is missing, stale, SNA, in no known unit or outside the plausible window, and until it matched the wheel
# speed while moving for CLUSTER_SPEED_CONFIRM_FRAMES updates:
# the trust, window and switch over of the Hyundai CAN-FD cluster speed (hyundai/carstate.py canfd_cluster_speed, the same numbers).
# Model Y HW4.5 rlogs 00000049 (12/26 08:56-09:43): the cluster 2.8 to 3.1 % over the wheel speed (96.2-97.0 -> 99-100, 131.6 -> 136).
# KOVA kova_teslasyncfix_1226: vEgoCluster = 계기판 숫자(DI_uiSpeed, 단위 = TACC 숫자와 같은 DI_state DI_speedUnits — DI_uiSpeedUnits 는
# 이 km/h 차에서 늘 0 'MPH' 라 안 씀). 없음·묵음·SNA·단위 모름·창 밖이면 지금처럼 vEgo,
# 움직이며 100 걸음(1초) 맞아야 씀 — 현대 CAN-FD 계기판 속도와 같은 꼴·같은 숫자. 형수님 차 12/26 기록: 계기판 = 바퀴 +2.8~3.1 %.
CLUSTER_SPEED_FRESH_NS = 500_000_000
CLUSTER_SPEED_CONFIRM_FRAMES = 100
CLUSTER_SPEED_CONFIRM_KPH = 10.
CLUSTER_SPEED_MIN_DIFF_KPH = -3.
CLUSTER_SPEED_MAX_DIFF_KPH = 7.
CLUSTER_SPEED_MAX_DIFF_RATIO = 0.1
DI_UI_SPEED_SNA = 255  # DBC VAL_ 599 DI_uiSpeed 255 "DI_UI_SPEED_SNA"
DI_SPEED_UNITS_TO_MS = {"KPH": CV.KPH_TO_MS, "MPH": CV.MPH_TO_MS}  # DI_state DI_speedUnits (DBC VAL_ 646: 0 "MPH" 1 "KPH")


class VehicleBusParser(CANParser):
  """Gen2 vehicle CAN (bus 1) carries body signals only: door latches and turn signals.

  Its validity is kept out of carState.canValid and canTimeout, so a gap on this bus does not invalidate the steering,
  speed, brake and cruise inputs on buses 0 and 2. CarState reads body_valid (the normal CANParser validity) and
  reports the bus 1 signals in their safe state while it is False: doors open and no turn signal.
  """

  # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): opendbc.can.dbc checks counters and
  # checksums only on the party DBC; 0x3A1 (driver buckle) gets the same Tesla counter and checksum checks, so a bad frame is
  # not used and repeated counter errors make bus 1 not valid. The other bus 1 messages stay unchecked as before.
  # KOVA kova_teslasteer_1210: opendbc.can.dbc 는 파티 DBC 에만 카운터·체크섬 검사 → 0x3A1(운전석 버클)에도 같은 테슬라 검사를 붙임
  # KOVA kova_teslasteer_1210: (틀린 장은 안 쓰고, 카운터 틀림이 이어지면 버스 1 무효). 다른 버스 1 장은 그대로 검사 없음
  CHECKED_ADDRS = (0x3A1,)
  # KOVA kova_tesladm_1210 (janpoo 12/10 20:25 'A'): 0x3C2 VCLEFT_switchStatus (the right scroll wheel press on
  # page 1) is read without a timeout check (ignore_alive): it never makes bus 1 not valid, a gap reads as not pressed in CarState
  # KOVA kova_tesladm_1210: 0x3C2(page 1 = 오른쪽 휠 누름)는 시간 검사 없이 읽음 — 버스 1 유효(문·깜빡이·벨트)에 안 듦, 끊기면 CarState 가 '안 누름'
  UNTIMED_MESSAGES = ("VCLEFT_switchStatus",)

  def __init__(self, dbc_name, messages, bus):
    super().__init__(dbc_name, messages, bus)
    for addr in self.CHECKED_ADDRS:
      msg = self.dbc.addr_to_msg.get(addr)
      if msg is not None:
        for sig in msg.sigs.values():
          tesla_setup_signal(sig, dbc_name, 0)
    for name in self.UNTIMED_MESSAGES:  # KOVA kova_tesladm_1210: 그 DBC 에 있을 때만(버스 1 vehicle DBC), 주기 NaN = ignore_alive
      msg = self.dbc.name_to_msg.get(name)
      if msg is not None and msg.address not in self.addresses:
        self._add_message(name, float("nan"))

  @property
  def can_valid(self) -> bool:
    return True

  @property
  def bus_timeout(self) -> bool:
    return False

  @property
  def body_valid(self) -> bool:
    return super().can_valid

  # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the time of the last update (frames
  # or not), for the age of the 0x3A1 page 0 driver buckle
  # KOVA kova_teslasteer_1210: 마지막 갱신 시각(장이 없어도) — 0x3A1 페이지 0 버클이 얼마나 묵었는지 셈
  @property
  def last_update_nanos(self) -> int:
    return self._last_update_nanos


class FollowDistanceParser(VehicleBusParser):
  """KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A'): Gen2 vehicle CAN (bus 1) 0x3F8 alone, the follow distance setting
  of the steering wheel button. Read without a timeout check like 0x3C2 (UNTIMED_MESSAGES) in its own parser like the 0x261 door
  summary, so missing or late it changes neither canValid, canTimeout nor the bus 1 body signals, and the Bus.adas parser keeps
  its messages. follow_distance() is the step 1-7 (raw 0-6), 0 before the first frame and for raw 7 (not a step); while frames
  stop it keeps the last value (the setting changes only with a frame: about every 1 s and at once on a change, 12/11 logs).
  KOVA kova_teslagapimpl_1211: 버스 1 0x3F8(핸들 버튼 차간 거리 단)만 — 시간 검사 없음(0x3C2 꼴)·따로 파서(0x261 꼴): 없거나 늦어도
  canValid·canTimeout·버스 1 유효(문·깜빡이·벨트) 그대로. 단 = 값 + 1(1~7), 첫 장 전·값 7 = 0, 장이 끊기면 마지막 값."""

  MSG = "ID3F8UI_driverAssistControl"
  SIG = "UI_followDistanceSetting"
  STEPS = 7
  CHECKED_ADDRS = ()
  UNTIMED_MESSAGES = (MSG,)

  def follow_distance(self) -> int:
    if self.ts_nanos[self.MSG][self.SIG] == 0:
      return 0
    raw = int(self.vl[self.MSG][self.SIG])
    return raw + 1 if 0 <= raw < self.STEPS else 0


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.autopark = False
    self.autopark_prev = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.das_control = None

    # TESLA_MODEL_Y_HW45 sends DI_vehicleSpeed raw 4095 (SNA) for a few frames when it powers down in P (11/29 and 11/30
    # logs). Other platforms keep reading the raw value as before.
    self.filter_speed_sna = CP.carFingerprint == CAR.TESLA_MODEL_Y_HW45
    # KOVA kova_modelyl_1218 (장푸님 12/18 05:50:10 'B'): the Model Y L too, its control path reads this speed (whether it sends SNA is not
    # known). KOVA kova_modelyl_1218: Y L 도 같은 SNA 거름(제어 길이 이 속도를 씀, Y L 이 SNA 를 보내는지는 미확인)
    self.filter_speed_sna = self.filter_speed_sna or CP.carFingerprint == CAR.TESLA_MODEL_Y_L
    self.di_speed_valid = 0.0  # km/h, last DI_vehicleSpeed that was not SNA
    # KOVA kova_teslasyncfix_1226: the updates DI_uiSpeed matched the wheel speed while moving (cluster_speed). KOVA: 계기판 숫자가 맞은 걸음 수
    self.cluster_speed_frames = 0

    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 driver buckle from the last
    # 0x3A1 page 0 frame and its time, and the stock DAS_steeringControlType of every frame of this update (carcontroller)
    # KOVA kova_teslasteer_1210: Gen2 운전석 버클(마지막 0x3A1 페이지 0 장 값·시각)·이번 갱신의 순정 0x488 조향 종류들(carcontroller 가 씀)
    self.gen2_driver_buckled = False
    self.gen2_buckle_page0_nanos = 0
    self.stock_steering_types: list[int] = []
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): Gen2 'the car's Autosteer setting was on during this stock cruise' (set in update)
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): Gen2 '메뉴 켰던 TACC'(update 에서 셈), 처음 거짓
    self.gen2_autosteer_cruise = False
    # KOVA kova_tesladm_1210 (janpoo 12/10 20:25 'A'): Gen2 right scroll wheel press as the cancel button in Park
    # (gen2_park_cancel_events): the last fresh page 1 value and its time, armed = released in Park since, held = a press reported
    # KOVA kova_tesladm_1210: Gen2 오른쪽 휠 누름 = P 에서 취소 단추 — 마지막 page 1 값·시각, armed = P 에서 뗀 뒤, held = 누름을 넘김
    self.gen2_swc_right_pressed = False
    self.gen2_swc_page1_nanos = 0
    self.gen2_park_cancel_armed = False
    self.gen2_park_cancel_held = False
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): Gen2 steering pause on a
    # driver override (TeslaSafetyFlags.GEN2_STEER_PAUSE in the panda param): paused, the frames the resume condition has held,
    # the frames since the last override frame (for the EAC_INHIBITED fault grace), set True on the update the pause ends
    # KOVA kova_teslasoftovimpl_1211: Gen2 핸들 쉼 — 쉼 중·풀림 조건이 이어진 갱신 수·마지막 세게 잡은 뒤 갱신 수·쉼이 끝난 갱신에 참
    self.gen2_steer_pause_enabled = bool(kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT) and \
      any(cfg.safetyParam & TeslaSafetyFlags.GEN2_STEER_PAUSE for cfg in CP.safetyConfigs)
    self.steer_pause = False
    self.steer_pause_clear_frames = 0
    self.steer_override_age_frames = 0
    self.steer_pause_ended = False
    # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): the hold the car controller applied last step (CarControl.kovaSteerHold)
    # KOVA kova_teslasoftovimpl_1211 4차: carcontroller 가 지난 걸음에 건 붙듦
    self.steer_hold = False
    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): Gen2 with vehicle CAN - the automatic cruise inputs
    # (stock_auto_cruise.py) and the wheel cancel: the real TACC (panda's DI_cruiseState group), its raw DI_cruiseState, the car's
    # Autosteer setting (None while 0x293 is not fresh), updates since the last real right wheel press frame on bus 1, the last
    # rising press while TACC was engaged, and the wheel cancel of this update
    # KOVA kova_teslaautocruiseimpl_1211: Gen2·버스 1 — 자동 크루즈 입력·휠로 끔: 실제 TACC·DI_cruiseState 값·차 메뉴 오토스티어(0x293 이 묵으면 None)·
    # KOVA kova_teslaautocruiseimpl_1211: 진짜 오른쪽 휠 누름 장 뒤 갱신 수·TACC 켜진 중 누름 시각·이번 갱신 휠로 끔
    self.gen2_wheel_inputs = bool(kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT) and bool(kova_flags(CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS)
    self.gen2_tacc_engaged = False
    self.gen2_cruise_state: int | None = None
    self.gen2_autosteer_menu: bool | None = None
    self.gen2_swc_driver_age = 1_000_000
    self.gen2_swc_right_prev = False
    self.gen2_wheel_press_nanos = 0
    self.gen2_wheel_cancel = False
    # KOVA kova_teslalongwheelimpl_1212 (janpoo 12/12 06:18:35 'A', 1581057636936187966): with openpilot longitudinal panda blocks the
    # stock DAS_control, so the car misses the stock DAS cancel of a wheel press; carcontroller sends ACC_CANCEL while this is True:
    # from a real rising press while TACC is engaged but not at standstill, until TACC is off or WHEEL_CANCEL_NS after the press
    # KOVA kova_teslalongwheelimpl_1212: 콤마 종방향이면 판다가 순정 0x2B9 를 막아 차가 휠 누름의 순정 DAS 끄기(13)를 못 받음 → 이 칸이 참인 동안
    # KOVA kova_teslalongwheelimpl_1212: carcontroller 가 13 — TACC 켜진 중(정지 중 뺌) 진짜 누름 오름부터 TACC 꺼질 때까지·누름 뒤 0.6 s 까지
    self.gen2_wheel_cancel_request = False
    # KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '1. A', 1582014010700726313): the stock order - nothing while the wheel is held,
    # that press (armed at it, not at standstill) cancels from its release while TACC is still engaged, for WHEEL_RELEASE_CANCEL_NS
    # KOVA kova_teslaliftfix_1214: 순정 순서 — 누르는 동안 13 0, 그 누름(정지 중 뺌)을 뗀 때 TACC 가 켜져 있으면 그때부터 0.35 s 13
    self.gen2_wheel_release_armed = False
    self.gen2_wheel_release_nanos = 0

  def update_gen2_wheel(self, ret: structs.CarState, cp_party, cp_vehicle, cruise_state: int, tacc: bool) -> None:
    """KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 22:02:10): every page 1 frame of 0x3C2 on bus 1 in this update in order (at this
    update's time): a real right wheel press frame (VCLEFT_swcRightPressed 2) restarts gen2_swc_driver_age, its rising edge while TACC
    is engaged marks the press; TACC off within WHEEL_CANCEL_NS of it is the wheel cancel (carState.kovaWheelCancel). Our own press
    frames come back as sent frames (src 129), not on bus 1, so they are no driver press.
    KOVA kova_teslaautocruiseimpl_1211: 이번 갱신 버스 1 page 1 장마다 — 진짜 누름 장이면 나이 0, TACC 켜진 중 누름 시각,
    그 뒤 0.6 s 안 TACC 꺼짐 = 휠로 끔.
    KOVA kova_teslaliftfix_1214: with openpilot longitudinal the 13 request and the wheel cancel count from the release of that press
    (13 for WHEEL_RELEASE_CANCEL_NS, kovaWheelCancel = TACC off within WHEEL_CANCEL_NS of the release) / 콤마 종방향이면 13·휠로 끔 기준 = 뗌."""
    now = cp_vehicle.last_update_nanos
    self.gen2_swc_driver_age += 1
    frames = cp_vehicle.vl_all["VCLEFT_switchStatus"]
    op_long = self.CP.openpilotLongitudinalControl  # KOVA kova_teslaliftfix_1214
    for page, right in zip(frames["VCLEFT_switchStatusIndex"], frames["VCLEFT_swcRightPressed"], strict=True):
      if page != 1:
        continue
      pressed = right == 2
      if pressed:
        self.gen2_swc_driver_age = 0
        if not self.gen2_swc_right_prev and (tacc or self.gen2_tacc_engaged):
          # KOVA kova_teslaliftfix_1214: with openpilot longitudinal the wheel cancel counts from the release (the 13 start) below
          # KOVA kova_teslaliftfix_1214: 콤마 종방향이면 휠로 끔(kovaWheelCancel) 기준 = 아래 뗌(13 시작), 콤마 종방향 끔이면 누름 그대로
          if not op_long:
            self.gen2_wheel_press_nanos = now
          # KOVA kova_teslalongwheelimpl_1212: not at standstill (its stock meaning is not in the logs) / 정지 중 누름은 뺌(순정 뜻 미확인)
          # KOVA kova_teslaliftfix_1214: armed for its release / 뗄 때를 기다림
          self.gen2_wheel_release_armed = self.can_define.dv["DI_state"]["DI_cruiseState"].get(cruise_state) != "STANDSTILL"
      elif self.gen2_swc_right_prev and self.gen2_wheel_release_armed:
        # KOVA kova_teslaliftfix_1214: the release of that press - 13 from here while TACC is still engaged (already off: none)
        # KOVA kova_teslaliftfix_1214: 그 누름을 뗀 장 — TACC 가 아직 켜져 있으면 여기서 13 시작(이미 꺼졌으면 0)
        self.gen2_wheel_release_armed = False
        if tacc:
          self.gen2_wheel_release_nanos = now
          if op_long:
            self.gen2_wheel_press_nanos = now
      self.gen2_swc_right_prev = pressed
    # KOVA kova_teslaliftfix_1214: one window per release, WHEEL_RELEASE_CANCEL_NS from it, also when TACC is off first
    # KOVA kova_teslaliftfix_1214: 뗌 하나에 한 창 — 뗀 뒤 0.35 s(TACC 가 먼저 꺼져도 다 채움)
    self.gen2_wheel_cancel_request = self.gen2_wheel_release_nanos > 0 and now - self.gen2_wheel_release_nanos <= WHEEL_RELEASE_CANCEL_NS
    self.gen2_wheel_cancel = self.gen2_tacc_engaged and not tacc and self.gen2_wheel_press_nanos > 0 and \
      now - self.gen2_wheel_press_nanos <= WHEEL_CANCEL_NS
    self.gen2_tacc_engaged = tacc
    self.gen2_cruise_state = cruise_state
    menu_on = cp_party.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0
    menu_nanos = cp_party.ts_nanos["DAS_settings"]["DAS_autosteerEnabled"]
    menu_fresh = menu_nanos > 0 and now - menu_nanos <= AUTOSTEER_MENU_FRESH_NS
    self.gen2_autosteer_menu = menu_on if menu_fresh else None
    ret.kovaWheelCancel = self.gen2_wheel_cancel

  def update_gen2_steer_pause(self, ret: structs.CarState, eac_status: str | None, fast_override: bool) -> None:
    """KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): on the Gen2 layout with
    GEN2_STEER_PAUSE a driver override (hands-on level 3, above 5 Nm) is not steeringDisengage (no disengage, no cancel, always-on
    lateral stays): steering pauses until hands-on < 3, EAC_AVAILABLE and |torque| < 0.5 Nm held 1.0 s. The fast override
    (EAC_INHIBITED with the high angle rate error) still disengages. EAC_INHIBITED is no steering fault during the pause up to
    1.0 s after the last override frame.
    KOVA kova_teslasoftovimpl_1211: 세게 잡음(손 감지 3·5 Nm) = steeringDisengage 아님(해제·TACC 끔·항시 조향 끔 0) → 조향만 쉼, 손 감지 < 3 ∧
    EAC_AVAILABLE ∧ 비틀림 < 0.5 Nm 1.0 s 면 다시 · 빠른 급조향(EAC 오류 9)은 지금처럼 해제 · 쉼 중 EAC_INHIBITED 는 세게 잡은 뒤 1.0 s 까지 고장 아님."""
    override = self.hands_on_level >= 3 or abs(ret.steeringTorque) > GEN2_STEER_DISENGAGE_TORQUE + 0.005
    self.steer_pause_ended = False
    if override:
      self.steer_pause = True
      self.steer_pause_clear_frames = 0
      self.steer_override_age_frames = 0
    else:
      self.steer_override_age_frames += 1
      if self.steer_pause:
        # half a 0.01 Nm step below 0.5 Nm: the same raw values as panda tesla.h (|raw| < 50)
        clear = eac_status == "EAC_AVAILABLE" and abs(ret.steeringTorque) < GEN2_PAUSE_RESUME_TORQUE - 0.005
        self.steer_pause_clear_frames = self.steer_pause_clear_frames + 1 if clear else 0
        if self.steer_pause_clear_frames >= round(GEN2_PAUSE_RESUME_TIME / DT_CTRL):
          self.steer_pause = False
          self.steer_pause_clear_frames = 0
          self.steer_pause_ended = True
    ret.steeringDisengage = fast_override
    if self.steer_pause and self.steer_override_age_frames < round(GEN2_PAUSE_FAULT_GRACE / DT_CTRL):
      ret.steerFaultTemporary = False
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): the pause for selfdrived (the alert) and modeld (the lane change)
    # KOVA kova_teslasoftovimpl_1211: 쉼을 carState 칸으로(화면 글·차선 변경이 읽음)
    # KOVA kova_teslasoftovimpl_1211 4차: the hold shows as the pause (the alert's 3 s, no lane change start). KOVA 4차: 붙듦도 쉼으로 보임
    ret.kovaSteerPause = self.steer_pause or self.steer_hold

  def update_autopark_state(self, autopark_state: str, cruise_enabled: bool):
    autopark_now = autopark_state in ("ACTIVE", "COMPLETE", "SELFPARK_STARTED")
    if autopark_now and not self.autopark_prev and not self.cruise_enabled_prev:
      self.autopark = True
    if not autopark_now:
      self.autopark = False
    self.autopark_prev = autopark_now
    self.cruise_enabled_prev = cruise_enabled

  def gen2_park_cancel_events(self, cp_vehicle, ret: structs.CarState) -> list[structs.CarState.ButtonEvent]:
    """KOVA kova_tesladm_1210 (janpoo 12/10 20:25 'A'): the right scroll wheel press (0x3C2 page 1
    VCLEFT_swcRightPressed, 2 = pressed; 1 not pressed, SNA 0 and FAULT 3 read not pressed) as cancel button events, only in
    Park at standstill: the existing parked three-cancel driver monitoring gesture (dmonitoringd) reads them as on Hyundai.
    Every page 1 frame of this update in order (pages 0 and 2 change nothing, no page 1 frame keeps the last value, none for
    GEN2_SWC_PAGE1_TIMEOUT_NS reads not pressed). Outside Park neither press nor release (a press held into Drive is not
    released there); a press held when Park starts counts only after a release in Park.
    KOVA kova_tesladm_1210: P·정지에서만 오른쪽 휠 누름 → cancel 누름·뗌(이 갱신의 page 1 장마다 차례로, page 0·2 는 바뀜 0, 없으면 앞 값,
    0.5 s 넘게 없으면 '안 누름'). P 밖은 누름·뗌 0, P 로 들어올 때 누른 채면 뗀 뒤 새 누름부터."""
    frames = cp_vehicle.vl_all["VCLEFT_switchStatus"]
    samples = [(right == 2, True) for page, right in zip(frames["VCLEFT_switchStatusIndex"], frames["VCLEFT_swcRightPressed"], strict=True)
               if page == 1]
    if samples:
      self.gen2_swc_right_pressed = samples[-1][0]
      self.gen2_swc_page1_nanos = cp_vehicle.ts_nanos["VCLEFT_switchStatus"]["VCLEFT_switchStatusIndex"]
    page1_age = cp_vehicle.last_update_nanos - self.gen2_swc_page1_nanos
    if self.gen2_swc_page1_nanos == 0 or page1_age > GEN2_SWC_PAGE1_TIMEOUT_NS:
      self.gen2_swc_right_pressed = False
      samples = [(False, False)]  # not pressed, and no release seen (does not arm)
    elif not samples:
      samples = [(self.gen2_swc_right_pressed, True)]
    in_park = ret.gearShifter == GearShifter.park and ret.standstill
    events: list[structs.CarState.ButtonEvent] = []
    for pressed, seen in samples:
      if not in_park:
        self.gen2_park_cancel_armed = self.gen2_park_cancel_held = False
      elif not pressed:
        if self.gen2_park_cancel_held:
          events.append(structs.CarState.ButtonEvent(pressed=False, type=ButtonType.cancel))
        self.gen2_park_cancel_held = False
        self.gen2_park_cancel_armed = seen
      elif self.gen2_park_cancel_armed and not self.gen2_park_cancel_held:
        events.append(structs.CarState.ButtonEvent(pressed=True, type=ButtonType.cancel))
        self.gen2_park_cancel_held = True
    return events

  def cluster_speed(self, cp_party, ret: structs.CarState) -> float:
    """KOVA kova_teslasyncfix_1226: carState.vEgoCluster - the cluster number (DI_speed DI_uiSpeed in DI_state DI_speedUnits, km/h or
    mph) once it matched the
    wheel speed while moving, else the wheel speed (vEgo, as before); the form of hyundai/carstate.py canfd_cluster_speed.
    KOVA kova_teslasyncfix_1226: 계기판 숫자(움직이며 맞은 뒤), 아니면 vEgo(지금처럼) — 현대 CAN-FD 꼴."""
    ui_speed = cp_party.vl["DI_speed"]["DI_uiSpeed"]
    units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
    to_ms = DI_SPEED_UNITS_TO_MS.get(units)
    seen = cp_party.ts_nanos["DI_speed"]["DI_uiSpeed"]
    fresh = seen > 0 and 0 <= cp_party._last_update_nanos - seen <= CLUSTER_SPEED_FRESH_NS
    cluster_kph = ui_speed * to_ms * CV.MS_TO_KPH if to_ms is not None else 0.0
    wheel_kph = ret.vEgoRaw * CV.MS_TO_KPH
    diff_kph = cluster_kph - wheel_kph
    plausible = CLUSTER_SPEED_MIN_DIFF_KPH <= diff_kph <= max(CLUSTER_SPEED_MAX_DIFF_KPH, CLUSTER_SPEED_MAX_DIFF_RATIO * wheel_kph)
    if not (fresh and to_ms is not None and ui_speed != DI_UI_SPEED_SNA and plausible):
      self.cluster_speed_frames = 0
    elif wheel_kph >= CLUSTER_SPEED_CONFIRM_KPH:
      self.cluster_speed_frames = min(self.cluster_speed_frames + 1, CLUSTER_SPEED_CONFIRM_FRAMES)
    if self.cluster_speed_frames >= CLUSTER_SPEED_CONFIRM_FRAMES:
      return ui_speed * to_ms
    return ret.vEgo

  def update(self, can_parsers) -> structs.CarState:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()

    # Vehicle speed
    di_speed = cp_party.vl["DI_speed"]["DI_vehicleSpeed"]
    if self.filter_speed_sna:
      # SNA would read as 287.6 km/h: keep the last valid value instead. Panda reads the raw value itself and its
      # DI/ESP speed mismatch check is unchanged.
      if abs(di_speed - DI_SPEED_SNA_KPH) < 0.04:
        di_speed = self.di_speed_valid
      else:
        self.di_speed_valid = di_speed
    ret.vEgoRaw = di_speed * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.vEgoCluster = self.cluster_speed(cp_party, ret)  # KOVA kova_teslasyncfix_1226: the cluster number. KOVA: 계기판 숫자

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_systemStatus"]["DI_accelPedalPos"] > 0

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # FSD disengages using union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    ret.steeringDisengage = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 layout also disengages
    # above 5 Nm torsion bar torque like panda tesla.h (half a 0.01 Nm step above, so the same raw values)
    # KOVA kova_teslasteer_1210: Gen2 는 핸들 비틀림 5 Nm 넘음도 놓음(판다 tesla.h 와 같은 값 — 0.01 Nm 반 칸 위로 셈)
    if kova_flags(self.CP) & TeslaKovaFlags.GEN2_LAYOUT:
      ret.steeringDisengage = ret.steeringDisengage or abs(ret.steeringTorque) > GEN2_STEER_DISENGAGE_TORQUE + 0.005
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): Gen2 steering pause, see update_gen2_steer_pause
    # KOVA kova_teslasoftovimpl_1211: Gen2 핸들 쉼(update_gen2_steer_pause)
    if self.gen2_steer_pause_enabled:
      self.update_gen2_steer_pause(ret, eac_status, eac_status == "EAC_INHIBITED" and eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)

    autopark_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.update_autopark_state(autopark_state, cruise_enabled)

    # Match panda safety cruise engaged logic
    ret.cruiseState.enabled = cruise_enabled and not self.autopark
    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)
    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]

    if kova_flags(self.CP) & TeslaKovaFlags.GEN2_LAYOUT:
      # Gen2 layout has no UI_warning (0x311) and sends DAS_status as 0x399
      ret.leftBlindspot = cp_ap_party.vl["DAS_statusGen2"]["DAS_blindSpotRearLeft"] != 0
      ret.rightBlindspot = cp_ap_party.vl["DAS_statusGen2"]["DAS_blindSpotRearRight"] != 0
      # KOVA kova_teslasettingsimpl_1212 2부: the blind-spot signal is alive (the automatic lane change and KovaLink read it): a 0x399
      # frame came within GEN2_BLINDSPOT_FRESH_NS and neither side reads SNA (3; 1 and 2 are the warning levels, a car there)
      # KOVA kova_teslasettingsimpl_1212 2부: 사각지대 신호 살아 있음 = 0x399 가 1.2 s 안에 옴 ∧ 왼·오 모두 SNA(3) 아님(1·2 = 경고 단계, 차 있음)
      blindspot_seen = cp_ap_party.ts_nanos["DAS_statusGen2"]["DAS_blindSpotRearLeft"]
      blindspot_sna = any(self.can_define.dv["DAS_statusGen2"][sig].get(int(cp_ap_party.vl["DAS_statusGen2"][sig])) == "SNA"
                          for sig in ("DAS_blindSpotRearLeft", "DAS_blindSpotRearRight"))
      ret.blindspotFresh = blindspot_seen > 0 and 0 <= cp_ap_party._last_update_nanos - blindspot_seen <= GEN2_BLINDSPOT_FRESH_NS and \
        not blindspot_sna

      # Doors and turn signals come from vehicle CAN (bus 1). Without that bus, or while it is not valid, the doors
      # read as open and no turn signal is reported, so a missing source never reads as closed.
      ret.doorOpen = True
      if kova_flags(self.CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS:
        cp_vehicle = can_parsers[Bus.adas]
        latches = [cp_vehicle.vl[msg][sig] for msg, sig in GEN2_DOOR_LATCHES]
        lighting = cp_vehicle.vl["ID3F5VCFRONT_lighting"]
        cp_vehicle.vl["ID3A1VCFRONT_vehicleStatus"]  # KOVA kova_teslasteer_1210: registers the driver buckle message (운전석 버클 장 등록)
        # read after the messages above are registered with the parser
        if cp_vehicle.body_valid:
          ret.doorOpen = any(latch != DOOR_LATCH_CLOSED for latch in latches)
          ret.leftBlinker = lighting["VCFRONT_indicatorLeftRequest"] != 0
          ret.rightBlinker = lighting["VCFRONT_indicatorRightRequest"] != 0

      # No buckle source has been validated per seat (driver and front passenger, LHD and RHD) for this
      # layout. Report the driver belt as unlatched so a missing or unverified source never reads as latched.
      ret.seatbeltUnlatched = True
      # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the driver buckle is 0x3A1
      # VCFRONT_driverBuckleStatus on page 0 (it follows the driver's side, LHD and RHD). Only page 0 frames update it (every
      # frame of this update, the page 1 frames in between keep it); it reads unlatched first, while bus 1 is not valid
      # (checksum, counter, timeout) and when no page 0 frame came for GEN2_BUCKLE_PAGE0_TIMEOUT_NS.
      # KOVA kova_teslasteer_1210: 운전석 벨트 = 0x3A1 페이지 0 버클 — 페이지 0 장에서만 새로 읽고(이번 갱신의 모든 장) 페이지 1 장 사이엔 마지막 값,
      # KOVA kova_teslasteer_1210: 처음·버스 1 무효(체크섬·카운터·시간 넘김)·페이지 0 이 0.5 s 안 오면 풀림
      if kova_flags(self.CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS:
        cp_vehicle = can_parsers[Bus.adas]
        frames = cp_vehicle.vl_all["ID3A1VCFRONT_vehicleStatus"]
        for page, buckle in zip(frames["VCFRONT_vehicleStatusPage"], frames["VCFRONT_driverBuckleStatus"], strict=True):
          if page == 0:
            self.gen2_driver_buckled = buckle == 1
            self.gen2_buckle_page0_nanos = cp_vehicle.ts_nanos["ID3A1VCFRONT_vehicleStatus"]["VCFRONT_vehicleStatusPage"]
        page0_age = cp_vehicle.last_update_nanos - self.gen2_buckle_page0_nanos
        page0_fresh = self.gen2_buckle_page0_nanos > 0 and page0_age <= GEN2_BUCKLE_PAGE0_TIMEOUT_NS
        if cp_vehicle.body_valid and page0_fresh and self.gen2_driver_buckled:
          ret.seatbeltUnlatched = False

      # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): doors also read the party bus
      # 0x261 anyDoorOpen (any door, the trunk and the frunk). While it is not valid the doors read open.
      # KOVA kova_teslasteer_1210: 문 = 버스 1 래치 ∨ 버스 0 0x261(문·트렁크·프렁크), 0x261 무효·끊김이면 열림
      cp_doors = can_parsers[Bus.body]
      door_summary = cp_doors.vl["ID261_doorStatus"]
      if not cp_doors.body_valid or door_summary["anyDoorOpen"] != 0:
        ret.doorOpen = True
    else:
      # Doors
      ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

      # Blinkers
      ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
      ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

      # Seatbelt
      ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

      # Blindspot
      ret.leftBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearLeft"] != 0
      ret.rightBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearRight"] != 0

    # AEB
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 2  # LANE_KEEP_ASSIST
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): on the Gen2 layout any stock
    # steering control (not NONE) blocks engagement with the existing stockLkas event; carcontroller follows the panda
    # stock steering latch with the type of every frame of this update.
    # KOVA kova_teslasteer_1210: Gen2 는 순정 조향 종류가 NONE 아니면 있는 'Stock LKAS'(켜기 0), carcontroller 는 이번 갱신 장마다의 종류로 판다 래치를 따라 셈
    if kova_flags(self.CP) & TeslaKovaFlags.GEN2_LAYOUT:
      ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] != 0
      self.stock_steering_types = [int(t) for t in cp_ap_party.vl_all["DAS_steeringControl"]["DAS_steeringControlType"]]

    # Stock Autosteer should be off (includes FSD)
    # TODO: find for TESLA_MODEL_X and HW2.5 vehicles
    if not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      # Gen2 layout sends DAS_settings on the party bus
      cp_das_settings = cp_party if kova_flags(self.CP) & TeslaKovaFlags.GEN2_LAYOUT else cp_ap_party
      ret.invalidLkasSetting = cp_das_settings.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0

    # KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A,
    # 11:00·11:22 B '메뉴 켰던 TACC 동안 콤마 기다림'):
    # on the Gen2 layout the stock cruise reads as not engaged while the car's Autosteer setting is on (the DAS_settings value above):
    # openpilot does not engage, does not cancel the stock TACC and Autosteer, and lets go (pcmDisable) if engaged.
    # available, speed and accFaulted above keep the real TACC state.
    # KOVA kova_teslasplit_1210: Gen2 는 차 메뉴 오토스티어 켬(위 0x293 값)이면 cruiseState.enabled 거짓 — 콤마 안 켜짐·TACC 안 끔·
    # KOVA kova_teslasplit_1210: 켜져 있으면 pcmDisable(띵 한 번)로 놓음. available·speed·accFaulted 는 실제 TACC 그대로
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): Gen2 latch from the stock cruise above (cruise_enabled and not autopark): true once
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): the setting is on in any update of that cruise, false when it ends
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): Gen2 '메뉴 켰던 TACC' — 위 TACC(cruise_enabled ∧ 자동주차 아님) 동안 메뉴 켬이
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): 한 장이라도 있으면 참, 그 TACC 가 끝나면(위 값 거짓) 거짓
    # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09 ④): with openpilot longitudinal this wait is not used: a TACC driven with the
    # car's Autosteer setting on keeps its real state here and carcontroller cancels it (ACC_CANCEL)
    # KOVA kova_teslalongimpl_1210: 콤마 종방향 켬이면 이 기다림 안 씀 — 순정 오토스티어로 달리는 TACC 도 상태 그대로, carcontroller 가 그 TACC 를 끔
    gen2_wait = bool(kova_flags(self.CP) & TeslaKovaFlags.GEN2_LAYOUT) and not self.CP.openpilotLongitudinalControl
    if gen2_wait:
      self.gen2_autosteer_cruise = ret.cruiseState.enabled and (self.gen2_autosteer_cruise or ret.invalidLkasSetting)
    if gen2_wait and ret.invalidLkasSetting:
      ret.cruiseState.enabled = False
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): with the setting turned off again the stock cruise still reads as not engaged
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): until it ends (openpilot does not engage, does not cancel, no chime); TACC off and on again engages
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): 메뉴를 다시 꺼도 그 TACC 가 끝날 때까지 cruiseState.enabled 거짓(콤마 안 켜짐·
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): TACC 안 끔·띵 0), 버튼으로 TACC 끄고 다시 켜면 콤마
    if self.gen2_autosteer_cruise:
      ret.cruiseState.enabled = False

    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): the automatic cruise inputs and the wheel cancel
    # (update_gen2_wheel) from the real TACC, before the Autosteer setting wait above changed cruiseState.enabled
    # KOVA kova_teslaautocruiseimpl_1211: 자동 크루즈 입력·휠로 끔(update_gen2_wheel) — 위 메뉴 기다림이 바꾸기 전 실제 TACC 로
    if self.gen2_wheel_inputs:
      self.update_gen2_wheel(ret, cp_party, can_parsers[Bus.adas], int(cp_party.vl["DI_state"]["DI_cruiseState"]),
                             cruise_enabled and not self.autopark)

    # Buttons # ToDo: add Gap adjust button
    # KOVA kova_tesladm_1210 (janpoo 12/10 20:25 'A'): on the Gen2 layout with vehicle CAN (bus 1) the right
    # scroll wheel press is the cancel button in Park (gen2_park_cancel_events); other Teslas send no button events as before
    # KOVA kova_tesladm_1210: Gen2·버스 1 차만 P 에서 오른쪽 휠 누름 = 취소 단추(다른 테슬라는 그대로 단추 이벤트 0)
    if kova_flags(self.CP) & TeslaKovaFlags.GEN2_LAYOUT and kova_flags(self.CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS:
      ret.buttonEvents = self.gen2_park_cancel_events(can_parsers[Bus.adas], ret)

    # KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A'): on the Gen2 layout with vehicle CAN (bus 1) the follow distance
    # setting of the steering wheel button (0x3F8, FollowDistanceParser) is pcmCruiseGap 1-7, 0 unknown; other Teslas keep 0
    # KOVA kova_teslagapimpl_1211: Gen2·버스 1 차만 핸들 버튼 차간 거리 단 → pcmCruiseGap 1~7(모름 0), 다른 테슬라는 그대로 0
    if kova_flags(self.CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS:
      ret.pcmCruiseGap = can_parsers[Bus.alt].follow_distance()

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    parsers = {
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
      Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party)
    }
    if kova_flags(CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS:
      parsers[Bus.adas] = VehicleBusParser(DBC[CP.carFingerprint][Bus.adas], [], CANBUS.vehicle)
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 door summary 0x261 on
    # the party bus, kept out of canValid like bus 1: it only makes the doors read open
    # KOVA kova_teslasteer_1210: Gen2 문 요약 0x261(버스 0)은 버스 1 처럼 canValid 밖 — 무효면 문 열림만
    if kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT:
      parsers[Bus.body] = VehicleBusParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party)
    # KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A'): the 0x3F8 parser on bus 1 (FollowDistanceParser), kept out of
    # canValid and canTimeout like the parsers above; only cars with vehicle CAN have it
    # KOVA kova_teslagapimpl_1211: 0x3F8 파서(버스 1, 시간 검사 없음) — 위 파서들처럼 canValid·canTimeout 밖, 버스 1 차만
    if kova_flags(CP) & TeslaKovaFlags.GEN2_VEHICLE_BUS:
      parsers[Bus.alt] = FollowDistanceParser(DBC[CP.carFingerprint][Bus.adas], [], CANBUS.vehicle)
    return parsers
