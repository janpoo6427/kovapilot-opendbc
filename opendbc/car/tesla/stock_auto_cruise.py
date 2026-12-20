"""KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A' 글 1580931750375194726, 22:02:10 글 1580932709935747226,
계획 글 1580933630547460150): automatic cruise step 1 test version on the Tesla Model Y HW4.5 (the Gen2 layout with vehicle CAN,
TeslaKovaFlags GEN2_LAYOUT and GEN2_VEHICLE_BUS) with the host setting engagement.auto_cruise (ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE,
the panda flag of the Hyundai stock automatic cruise), with stock TACC and with openpilot longitudinal alike (3 A).

The car turns TACC on at a driver press of the right scroll wheel (0x3C2 VCLEFT_switchStatus page 1 on bus 1, VCLEFT_swcRightPressed 1 to
2) from STANDBY: 13 of 13 presses 0.07-0.19 s in the 12/10 logs (stock TACC), 4 of 4 presses 0.12-0.19 s in 12/11 route 21 (openpilot
longitudinal). The idle frame was 2955000000003100 and the press frame 2965000000003100 there (no counter, no checksum). At the driver
accelerator press (within GAS_PRESS_S of its start, 1 A: one press per accelerator press) this sends one press frame on bus 1 in the
update a real idle frame came in (so the car reads one press until its next real frame, about 0.1 s, like the one frame presses of the
logs), only when all hold: the car's Autosteer setting off (0x293 DAS_autosteerEnabled 0 read within AUTOSTEER_MENU_FRESH_NS; unread is
no press, 2 A), Drive, DI_cruiseState STANDBY, no brake, above MIN_SPEED (25 km/h), steering angle below MAX_STEERING_ANGLE_DEG, no
turn signal, CAN valid, no openpilot entry block (card sets entry_blocked: else controlsd cancels the TACC this turned on at once), the
last real page 1 frame of this update exactly IDLE_FRAME (another frame is not this car's form), no real driver press frame for
DRIVER_HOLDOFF_S (two presses turn TACC on and off), VERIFY_S since our last press and not locked. A press TACC did not follow ends that
accelerator press; releasing and pressing the accelerator again presses once more, also after the brake ended TACC (no lock).
The driver ending TACC with the wheel (carstate gen2_wheel_cancel: a real press while TACC is engaged, TACC off within
WHEEL_CANCEL_NS) locks the press until Park; TACC turning on again (then the driver's own press) unlocks it.
panda (tesla.h, ALT_EXP_STOCK_AUTO_CRUISE with the Gen2 layout) lets only IDLE_FRAME's press form through on bus 1 in STANDBY with the
brake released and the accelerator pressed or released within 0.5 s, 1 s after its last one and after a real driver press, and allows
controls only when TACC turns on, as before. Step 2 (the accelerator release, the 20 s wait in Drive, the other conditions) is not in it.
KOVA kova_teslaautocruiseimpl_1211: 테슬라 HW4.5 자동 크루즈 1단계 시험 판 — 설정(engagement.auto_cruise, 판다 비트 512) 켬일 때만, 순정 TACC·콤마
종방향 둘 다. 악셀을 밟는 순간(0.4 s 안 한 번) 차 메뉴 오토스티어 끔(0x293 을 못 읽으면 안 누름)·D·TACC 대기(1)·브레이크 뗌·시속 25 넘음·
핸들 70° 밑·깜빡이 끔·CAN 유효·콤마 진입 막힘 없음·이번 갱신 진짜 쉼 장이 바이트까지 같음·진짜 누름 뒤 1 s·앞 누름 뒤 1.5 s·잠금 없음이면
버스 1 에 누름 장 한 장. 휠로 끈 뒤엔 P 까지 안 누름(TACC 다시 켜지면 풀림), 브레이크로 꺼진 뒤엔 다음 악셀에 다시.
KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '1. A / 2. A', 1582014010700726313 = 1582009695814811860 2 A): the moment is now the
accelerator release (within GAS_PRESS_S after it, once per release, no press while the accelerator is held), so the car's set speed is
the speed at the release; MIN_SPEED and the other conditions are read then. KOVA kova_teslaliftfix_1214: 악셀 '밟는 순간' → '뗄 때'(뗀 뒤
0.4 s 안 한 번, 밟는 동안 누름 0) — 설정 속도 = 뗀 때 속도, 시속 25 ·그 밖 조건은 뗄 때 봄.
KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 글 1583328973851463804 '2.B'): the Model Y L sends its page 1 idle and press frames
with byte 7 0x15 (2955000000003115 / 2965000000003115 in the 12/18 Model Y L log, the HW4.5 logs 0x00): a press form table
(press_forms) - the real idle frame of this update must be one of this car's idle forms and the press sent is its pair. The HW4.5 form
on every Gen2 car as before, the Model Y L form only on the TESLA_MODEL_Y_L (another Tesla sending it is no press, as before). panda lets
either press form through on bus 1 (tesla.h tesla_auto_cruise_press_ok). Whether the Model Y L turns TACC on at that press is not
verified. KOVA kova_modelyl_1218_ilufix: Y L 쉼·누름 장은 바이트 7 이 0x15 — 쉼→누름 꼴 표(HW4.5 꼴은 모든 Gen2 차 그대로, Y L 꼴은
TESLA_MODEL_Y_L 에서만), 판다는 두 누름 꼴 다 통과. Y L 이 그 누름에 TACC 를 켜는지는 미검증.
KOVA kova_lowspeedlead_1220 (janpoo 12/20 16:48:27 글 1584115250754617357 'B', 17:00:02 글 1584118165875458091 '사용자 설정으로 빼자
테슬라도 원래는 0 이상은 다 켤수 있는거잖아?', 17:26:50 글 1584124912447127553 '승인'): the speed condition is the one rule of
opendbc/car/kova_auto_cruise_speed.py with the host setting '앞차 없이 켜는 속도' (carcontroller passes it and CarControl
hudControl.leadVisible): at or above the setting (default 25 km/h) as before, below it from 0 km/h only with a comma lead; setting 0:
any speed. Before: above MIN_SPEED (25 km/h) only. Every other condition, the press form and panda are unchanged; a press the car
did not follow still ends that release (no new press until the next release). Whether the car turns TACC on at a slow press with a
lead (the manual: below 30 km/h with a vehicle ahead) is not verified in the car.
KOVA kova_lowspeedlead_1220: 속도 조건 = 한 규칙(설정 '앞차 없이 켜는 속도', 기본 25) — 이상이면 지금처럼, 밑은 콤마 앞차 볼 때만(시속 0
포함), 0 이면 속도 무관. 그 밖 조건·누름 꼴·판다 그대로. 저속 누름을 차가 받는지는 미검증.
KOVA kova_teslabrakeresume_1220 (janpoo 12/20 21:57:38 글 1584193061741924464 'A', 22:02:37 글 1584194316480552971 '진행해' = plan
1584194139782651925): the brake release while moving opens the same window as the accelerator release (one press within
GAS_PRESS_S, the same checks and press form): the update the brake is released after an update with it pressed, with CAN valid and the
car moving (not carstate standstill = ESP_B ESP_vehicleStandstillSts 0, panda vehicle_moving). A release at standstill opens none; the
accelerator pressed in that window ends it (its release presses, as before); one press per window. The lock (wheel cancel until Park),
entry_blocked, DRIVER_HOLDOFF_S and VERIFY_S as before. panda (tesla.h) also lets the press through within 0.5 s of a brake release
while moving. Whether the car turns TACC on at that press is not verified in the car.
KOVA kova_teslabrakeresume_1220: 달리다 브레이크를 떼면 악셀 뗌과 같은 창(0.4 s 안 누름 한 번, 같은 조건·누름 꼴) — 앞 걸음 밟음·이 걸음 뗌·CAN
유효·차 움직임(standstill 아님 = ESP_vehicleStandstillSts 0, 판다 vehicle_moving 과 같은 신호). 서서 뗌은 창 0, 창 안에서 악셀을 밟으면 그
창 끝(악셀 뗄 때 지금처럼), 한 창 한 번. 잠금·진입 막힘·운전자 누름 뒤 1.05 s·1.5 s 그대로. 판다도 달리며 뗀 지 0.5 s 안이면 통과.
차가 그 누름에 TACC 를 켜는지는 미검증.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.kova_flags import kova_flags
from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH, no_lead_start_allowed  # KOVA kova_lowspeedlead_1220
from opendbc.car.tesla.values import CANBUS, CAR, TeslaKovaFlags, TeslaSafetyFlags  # KOVA kova_modelyl_1218_ilufix: + CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter

SWC_ADDR = 0x3C2  # VCLEFT_switchStatus, the vehicle bus (CANBUS.vehicle)
IDLE_FRAME = bytes.fromhex("2955000000003100")   # page 1, VCLEFT_swcRightPressed 1 (12/10 and 12/11 logs)
PRESS_FRAME = bytes.fromhex("2965000000003100")  # the same frame with VCLEFT_swcRightPressed 2 (the logs' press frame)
# KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 '2.B'): the Model Y L form, byte 7 0x15 (no DBC page 1 field there; 22,208 of
# 22,208 idle frames and the 27 presses of the 12/18 Model Y L log) / Y L 꼴 — 바이트 7 0x15(12/18 일루님 로그 쉼 장 전부·누름 27)
YL_IDLE_FRAME = bytes.fromhex("2955000000003115")
YL_PRESS_FRAME = bytes.fromhex("2965000000003115")
# the idle form -> press form table: the HW4.5 form on every Gen2 car, the Model Y L form too only on the TESLA_MODEL_Y_L
# KOVA kova_modelyl_1218_ilufix: 쉼 꼴 → 누름 꼴 표 — HW4.5 꼴은 모든 Gen2 차, Y L 꼴은 TESLA_MODEL_Y_L 에서만 더함
PRESS_FORMS = {IDLE_FRAME: PRESS_FRAME}
YL_PRESS_FORMS = {IDLE_FRAME: PRESS_FRAME, YL_IDLE_FRAME: YL_PRESS_FRAME}
STANDBY = 1                 # DI_cruiseState STANDBY (TACC available, not engaged: grey)
GAS_PRESS_S = 0.4           # the press only this soon after the accelerator press starts (panda: pressed or released within 0.5 s)
VERIFY_S = 1.5              # the car followed a press in 0.07-0.19 s; no new press this long after ours (panda: 1 s)
DRIVER_HOLDOFF_S = 1.05     # after the last real driver press frame on bus 1 (panda: 1 s)
# KOVA kova_lowspeedlead_1220: no longer the check (the setting is, default kova_auto_cruise_speed.DEFAULT_KPH = this 25 km/h)
MIN_SPEED = 25.0 / 3.6      # m/s, the slowest TACC start of the logs was 24 km/h
MAX_STEERING_ANGLE_DEG = 70.0
AUTOSTEER_MENU_FRESH_NS = 1_000_000_000  # 0x293 comes every 0.5 s (longest gap 0.512 s in the 12/10 and 12/11 logs)
WHEEL_CANCEL_NS = 600_000_000            # a press while engaged ended TACC 0.29 s later in the logs
# KOVA kova_teslaliftfix_1214: with openpilot longitudinal the 13 window from the release of a press while engaged (the stock DAS sent
# 13 for 0.35 s, 12/11 route 21) / 콤마 종방향 — 켜진 중 누름을 뗀 뒤 13 을 보내는 길이(순정 DAS 0.35 s)
WHEEL_RELEASE_CANCEL_NS = 350_000_000


def tesla_auto_cruise_supported(CP) -> bool:
  flags = kova_flags(CP)
  return bool(CP.brand == "tesla" and flags & TeslaKovaFlags.GEN2_LAYOUT and flags & TeslaKovaFlags.GEN2_VEHICLE_BUS and
              not CP.dashcamOnly and CP.pcmCruise and len(CP.safetyConfigs) > 0 and
              CP.safetyConfigs[-1].safetyParam & TeslaSafetyFlags.GEN2_LAYOUT)


def tesla_auto_cruise_enabled(CP) -> bool:
  return tesla_auto_cruise_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)


def press_forms(platform: str | None) -> dict[bytes, bytes]:
  """KOVA kova_modelyl_1218_ilufix: the idle form -> press form table of a platform (CarParams.carFingerprint)"""
  return YL_PRESS_FORMS if platform == CAR.TESLA_MODEL_Y_L else PRESS_FORMS


def _frames(seconds: float) -> int:
  return int(round(seconds / DT_CTRL))


class TeslaAutoCruise:
  def __init__(self, platform: str | None = None):
    # KOVA kova_modelyl_1218_ilufix: this car's idle -> press forms (no platform: the HW4.5 form only, as before) / 이 차의 쉼→누름 꼴
    self.press_forms = press_forms(platform)
    self.page1_frame: bytes | None = None  # the last real page 1 frame of bus 1 in this update (observe)
    self.gas_prev: bool | None = None      # None until the first update: the accelerator held then is no press moment
    self.gas_frame: int | None = None      # start of the accelerator press that may press once (kova_teslaliftfix_1214: its release)
    self.press_frame: int | None = None    # our last press
    # KOVA kova_teslabrakeresume_1220: the brake as the accelerator above (None until the first update) and the start of the window of
    # a brake release while moving. KOVA: 브레이크 앞 걸음 값·달리며 뗀 창 시작
    self.brake_prev: bool | None = None
    self.brake_frame: int | None = None
    self.tacc_prev = False
    self.locked = False
    self.presses: list[int] = []           # frames of our presses, for tests and replay

  def observe(self, can_packets) -> None:
    """the raw frames of this update, before carstate: the last real page 1 frame of the vehicle bus (None without one)"""
    last = None
    for _nanos, frames in can_packets:
      for address, dat, src in frames:
        if address == SWC_ADDR and src == CANBUS.vehicle and len(dat) == 8 and dat[0] & 0x03 == 1:
          last = bytes(dat)
    self.page1_frame = last

  def update(self, frame: int, CS, allowed: bool, entry_blocked: bool, lead_visible: bool = False,
             no_lead_min_kph: float = DEFAULT_KPH) -> bytes | None:
    """Returns PRESS_FRAME to send on the vehicle bus in this frame, or None. KOVA kova_lowspeedlead_1220: lead_visible = comma's
    lead (CarControl hudControl.leadVisible), no_lead_min_kph = the setting '앞차 없이 켜는 속도' (km/h)."""
    out = CS.out
    tacc = bool(CS.gen2_tacc_engaged)
    if tacc and not self.tacc_prev:
      self.locked = False  # TACC on again (the driver's press: ours never while locked)
    self.tacc_prev = tacc
    if CS.gen2_wheel_cancel:
      self.locked = True   # the driver ended TACC with the wheel: until Park
    if out.gearShifter == GearShifter.park:
      self.locked = False
    gas = bool(out.gasPressed)
    if self.gas_prev is None or not out.canValid:
      self.gas_prev = gas  # card start or restart, CAN not valid: only a press seen from released with valid CAN counts
    # KOVA kova_teslabrakeresume_1220 (janpoo 12/20 22:02:37 '진행해'): the brake released while moving opens the same window, the same
    # start and CAN rule as the accelerator. KOVA kova_teslabrakeresume_1220: 달리다 브레이크를 뗀 걸음에 같은 창(서서 뗌 = 창 0)
    brake = bool(out.brakePressed)
    if self.brake_prev is None or not out.canValid:
      self.brake_prev = brake
    if brake:
      self.brake_frame = None
    elif self.brake_prev and not out.standstill:
      self.brake_frame = frame
    self.brake_prev = brake
    # KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '2. A'): the window starts at the accelerator release, none while it is held
    # KOVA kova_teslaliftfix_1214: 악셀을 뗄 때 창 시작, 밟는 동안엔 창 없음
    if gas:
      self.gas_frame = None
      self.brake_frame = None  # KOVA kova_teslabrakeresume_1220: the accelerator ends the brake window (its release opens one)
    elif self.gas_prev:
      self.gas_frame = frame
    self.gas_prev = gas
    page1, self.page1_frame = self.page1_frame, None

    # KOVA kova_teslabrakeresume_1220: the accelerator release window or the brake release window (was the accelerator only)
    # KOVA kova_teslabrakeresume_1220: 악셀 뗌 창 또는 달리며 브레이크 뗌 창
    if not self._in_window(self.gas_frame, frame) and not self._in_window(self.brake_frame, frame):
      return None
    if self.press_frame is not None and frame - self.press_frame < _frames(VERIFY_S):
      return None
    if not allowed or self.locked or entry_blocked or not out.canValid or out.gearShifter != GearShifter.drive:
      return None
    if CS.gen2_cruise_state != STANDBY or CS.autopark or out.brakePressed or CS.gen2_autosteer_menu is not False:
      return None
    # KOVA kova_lowspeedlead_1220 (janpoo 12/20 17:26:50 '승인'): was 'vEgo <= MIN_SPEED: none'; below the setting only with a comma lead
    # (also standing still), setting 0 any speed. KOVA: 설정 밑은 콤마 앞차 볼 때만(시속 0 포함), 0 이면 속도 무관
    if not no_lead_start_allowed(out.vEgo * 3.6, lead_visible, no_lead_min_kph):
      return None
    if abs(out.steeringAngleDeg) >= MAX_STEERING_ANGLE_DEG or out.leftBlinker or out.rightBlinker:
      return None
    # KOVA kova_modelyl_1218_ilufix: the press paired with this car's idle form, none for any other frame (was page1 != IDLE_FRAME)
    # KOVA kova_modelyl_1218_ilufix: 진짜 쉼 장이 이 차의 쉼 꼴이면 그 짝 누름 꼴, 그 밖 꼴이면 None(그대로)
    press = self.press_forms.get(page1) if page1 is not None else None
    if press is None or CS.gen2_swc_driver_age < _frames(DRIVER_HOLDOFF_S):
      return None
    self.press_frame = frame
    self.gas_frame = None  # one press per accelerator press
    self.brake_frame = None  # KOVA kova_teslabrakeresume_1220: one press per window / 한 창 한 번
    self.presses.append(frame)
    return press

  @staticmethod
  def _in_window(start: int | None, frame: int) -> bool:
    """KOVA kova_teslabrakeresume_1220: within GAS_PRESS_S of a window start (the accelerator release or the brake release while
    moving) / 창 시작 뒤 0.4 s 안"""
    return start is not None and frame - start <= _frames(GAS_PRESS_S)
