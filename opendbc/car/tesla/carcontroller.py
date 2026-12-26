import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car import DT_CTRL  # KOVA kova_teslasoftovimpl_1211
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.tesla.values import GEN2_STEER_DISENGAGE_TORQUE, HW45_GEN2_STEER_RATIO  # KOVA kova_teslasteer_1210
from opendbc.car.tesla.values import TeslaKovaFlags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.car.kova_flags import kova_flags  # KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸에
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.tesla.values import GEN2_PAUSE_RESUME_ANGLE_ACCEL  # KOVA kova_teslasoftovimpl_1211
from opendbc.car.tesla.values import TeslaSafetyFlags  # KOVA kova_teslasoftovimpl_1211 4차
from opendbc.car.can_definitions import CanData  # KOVA kova_teslaautocruiseimpl_1211
from opendbc.car.tesla.stock_auto_cruise import SWC_ADDR, TeslaAutoCruise, tesla_auto_cruise_enabled  # KOVA kova_teslaautocruiseimpl_1211
from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH as AUTO_CRUISE_NO_LEAD_KPH  # KOVA kova_lowspeedlead_1220
from opendbc.car.tesla.values import CANBUS  # KOVA kova_teslaautocruiseimpl_1211
from opendbc.car.tesla.teslacan import lane_departure_haptic_supported  # KOVA kova_teslasettingsimpl_1212
from opendbc.safety import ALTERNATIVE_EXPERIENCE  # KOVA kova_teslasettingsimpl_1212
from opendbc.car.tesla.stock_set_speed_tick import PRESS_HOLDOFF_S, TeslaSetSpeedTick, tesla_set_speed_tick_enabled  # KOVA kova_teslatick_1219
from opendbc.car.tesla.values import (GEN2_YIELD_GAIN, GEN2_YIELD_RETURN_MIN_RATE, GEN2_YIELD_RETURN_TIME,  # KOVA kova_teslayield_1224
                                      GEN2_YIELD_SPEED_BP, GEN2_YIELD_START_TORQUE, GEN2_YIELD_TORQUE_TC)  # KOVA kova_teslayield_1224
from opendbc.car.tesla.values import GEN2_YIELD_LAT_ACCEL_MAX, GEN2_YIELD_LAT_JERK  # KOVA kova_teslaswayfix_1226
from opendbc.car.tesla.values import GEN2_YIELD_LOCK_QUIET_TIME  # KOVA kova_teslaswayfix_1226 가


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


# KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 layout limits use the steer
# ratio of the HW45 car, the same as panda tesla.h TESLA_GEN2_STEERING_PARAMS (lateral accel and jerk limits unchanged)
# KOVA kova_teslasteer_1210: Gen2 한계용 차 모델 = 조향비 14(판다 tesla.h TESLA_GEN2_STEERING_PARAMS 와 같음, 옆 가속·저크 한계 그대로)
def get_gen2_safety_CP():
  CP = get_safety_CP()
  CP.steerRatio = HW45_GEN2_STEER_RATIO
  return CP


# KOVA kova_teslayield_1224 (장푸님 12/24 20:30:40 글 1585620724679184606 '툭 넘어가', 20:36:44 글 1585622252810928149 'A 해서
# 시험해보고 알려줘', 21:56:08 글 1585642234206887969 '1. A1 2.A'): the driver share (deg) added to the model angle on the Gen2 layout
# with the pause bit (values.py GEN2_YIELD_*), continuous in the torque without an on/off state. The torque filtered over
# GEN2_YIELD_TORQUE_TC moves it toward the driver by GEN2_YIELD_GAIN deg/s per Nm above GEN2_YIELD_START_TORQUE, faded in over
# GEN2_YIELD_SPEED_BP. It goes back to 0 in proportion to what is left (GEN2_YIELD_RETURN_RATE: 95 % within GEN2_YIELD_RETURN_TIME with
# the hands off) plus GEN2_YIELD_RETURN_MIN_RATE so it ends at 0, slower while a hand is still on where the follow is on. During a pause
# or hold it is the measured angle minus the model angle, so steering comes back from where the wheel is, going back the same way with
# its rate growing by no more than GEN2_PAUSE_RESUME_ANGLE_ACCEL (the take back before, kept as a cap). Without a share the request is
# the model angle itself (the same bytes as before). bound(): after the limits it is not above what was sent, so it does not pile up.
# KOVA kova_teslayield_1224: 운전자 몫(°) — 손 힘에 이어서(켬↔끔 0): 0.1 s 거른 힘이 1.3 Nm 를 넘은 1 Nm 당 초당 25° 로 운전자 쪽(시속 50→60 km
# KOVA kova_teslayield_1224: 이어서 켜짐) · 그 밑이면 남은 몫에 비례해 0 으로(손 떼면 1.5 s 에 95 %, 초당 0.5° 를 더해 0 에 닿음, 따라감이 켜진
# KOVA kova_teslayield_1224: 시속에선 손을 얹은 만큼 느리게) · 쉼·붙듦 동안 = 잰 각 − 모델 각 → 지금 핸들 자리에서 같은 꼴로 다시 잡음(각속도는
# KOVA kova_teslayield_1224: 옛 300 °/s² 되잡기보다 안 빠르게) · 몫 0 이면 요청 = 모델 각 그대로(바이트 같음) · 한계에 걸리면 보낸 만큼으로 묶음.
GEN2_YIELD_RETURN_RATE = 3.5 / GEN2_YIELD_RETURN_TIME  # 1/s: e^-3.5 = 3 %, the torque filter and the hand coming off take the rest of 5 %
# KOVA kova_teslaswayfix_1226 (장푸님 12/26 11:43:48 글 1586212911603392703 'A로 해보자'): the follow by the lateral motion it makes
# (values.py GEN2_YIELD_LAT_JERK, GEN2_YIELD_LAT_ACCEL_MAX) with the vehicle model of the angle limits; the rest stays.
# KOVA kova_teslaswayfix_1226: 따라감 빠르기·상한을 옆 저크·옆 가속으로(각 한계와 같은 차 모형), 그 밖(되돌림·거름·쉼·붙듦·bound)은 그대로.


class Gen2SteerYield:
  def __init__(self, VM: VehicleModel | None = None):
    self.share = 0.0  # deg
    self.torque_f = 0.0  # Nm
    self.take_back_rate: float | None = None  # deg/s, the cap while the share goes back after a pause or hold (None = no cap)
    # KOVA kova_teslaswayfix_1226: the vehicle model of the angle limits (CarController.VM; without it the Gen2 limits one, the same)
    # KOVA kova_teslaswayfix_1226: 옆 저크·옆 가속 → 각 환산 차 모형 = 각 한계와 같은 것
    self.VM = VM if VM is not None else VehicleModel(get_gen2_safety_CP())
    # KOVA kova_teslaswayfix_1226 가: the side last followed (+1/-1, remembered after the share is 0 until the quiet time, 0 none), the lock
    # (taken back against it: no new follow) and the steps in a row with the filtered torque at or below the start torque
    # KOVA kova_teslaswayfix_1226 가: 따라간 쪽 · 잠금(반대로 되잡음 = 새로 안 따라감) · 거른 손 힘 1.3 Nm 밑 이어진 걸음 수
    self.side = 0.0
    self.locked = False
    self.quiet_frames = 0

  def lat_angle(self, lat: float, v_ego_raw: float) -> float:
    """KOVA kova_teslaswayfix_1226: the wheel angle (deg) of a lateral accel lat (m/s^2) at this speed, or the angle rate (deg/s) of a
    lateral jerk lat (m/s^3): get_max_angle_vm / get_max_angle_delta_vm with the same vehicle model, v = max(v_ego_raw, 1).
    KOVA: 옆 가속(저크) → 핸들 각(각속도), 각 한계와 같은 셈."""
    v = max(v_ego_raw, 1.0)
    return float(np.degrees(self.VM.get_steer_from_curvature(lat / v ** 2, v, 0)))

  def update(self, torque: float, v_ego_raw: float, steering_angle: float, desired_angle: float, allowed: bool,
             paused: bool) -> float | None:
    """one control step (DT_CTRL): the angle request with the share, None without a share (the model angle as before)"""
    if paused:  # the pause or the hold (no steering): the wheel where it is, steering comes back from there
      self.torque_f += (torque - self.torque_f) * DT_CTRL / GEN2_YIELD_TORQUE_TC
      self.share = steering_angle - desired_angle
      self.take_back_rate = 0.0
      self.side, self.locked, self.quiet_frames = 0.0, False, 0  # KOVA kova_teslaswayfix_1226 가: 쉼·붙듦이면 지움
      return None
    if not allowed:  # not steering or the stock latch: no share, the next engage as before
      self.share = 0.0
      self.torque_f = torque
      self.take_back_rate = None
      self.side, self.locked, self.quiet_frames = 0.0, False, 0  # KOVA kova_teslaswayfix_1226 가: 조향 꺼짐이면 지움
      return None
    self.torque_f += (torque - self.torque_f) * DT_CTRL / GEN2_YIELD_TORQUE_TC
    a = abs(self.torque_f)
    fade = min(max((v_ego_raw - GEN2_YIELD_SPEED_BP[0]) / (GEN2_YIELD_SPEED_BP[1] - GEN2_YIELD_SPEED_BP[0]), 0.0), 1.0)
    # KOVA kova_teslaswayfix_1226 가: the quiet time ends the lock and the remembered side; the torque above the start torque against the
    # side locks; while it is against the share the share goes back at the hands-off rate (to 0 only, the take back cap below stays)
    # KOVA kova_teslaswayfix_1226 가: 1.3 Nm 밑 1.0 s 넘게 = 잠금·기억한 쪽 풀림 · 따라간 쪽 반대 1.3 Nm 넘음 = 잠금 ·
    # KOVA kova_teslaswayfix_1226 가: 몫 반대로 넘는 동안 손 뗀 때 빠르기로 0 까지
    self.quiet_frames = 0 if a > GEN2_YIELD_START_TORQUE else self.quiet_frames + 1
    quiet = self.quiet_frames > round(GEN2_YIELD_LOCK_QUIET_TIME / DT_CTRL)
    if quiet:
      self.locked = False
    if self.share != 0.0:
      self.side = 1.0 if self.share > 0.0 else -1.0
    elif quiet:
      self.side = 0.0
    if a > GEN2_YIELD_START_TORQUE and fade > 0.0 and self.side != 0.0 and self.torque_f * self.side < 0.0:
      self.locked = True
    against = self.locked and a > GEN2_YIELD_START_TORQUE and self.share * self.torque_f < 0.0
    if self.share != 0.0:
      back = (GEN2_YIELD_RETURN_RATE * abs(self.share) + GEN2_YIELD_RETURN_MIN_RATE) * (1.0 - fade * min(a / GEN2_YIELD_START_TORQUE, 1.0))
      if against:  # KOVA kova_teslaswayfix_1226 가: 손으로 안 늦춤
        back = GEN2_YIELD_RETURN_RATE * abs(self.share) + GEN2_YIELD_RETURN_MIN_RATE
      if self.take_back_rate is not None:
        self.take_back_rate += GEN2_PAUSE_RESUME_ANGLE_ACCEL * DT_CTRL
        back = min(back, self.take_back_rate)
      step = min(back * DT_CTRL, abs(self.share))
      self.share = self.share - step if self.share > 0.0 else self.share + step
    if a > GEN2_YIELD_START_TORQUE and fade > 0.0 and not self.locked:  # KOVA kova_teslaswayfix_1226 가: 잠금 동안 키움 0
      # KOVA kova_teslaswayfix_1226: the rate by the lateral jerk (not above GEN2_YIELD_GAIN); while the torque grows the share it is not
      # above the lateral accel cap (faded in), a larger share from before stays (only the return takes it back, no jump)
      # KOVA kova_teslaswayfix_1226: 빠르기 = min(25, 옆 저크 1 m/s³ 각속도) · 키울 때만 상한 옆 0.6 m/s² × fade, 전부터 더 큰 몫은 안 자름
      rate = min(GEN2_YIELD_GAIN, self.lat_angle(GEN2_YIELD_LAT_JERK, v_ego_raw))
      before = self.share
      self.share += rate * (a - GEN2_YIELD_START_TORQUE) * fade * DT_CTRL * (1.0 if self.torque_f > 0.0 else -1.0)
      cap = self.lat_angle(GEN2_YIELD_LAT_ACCEL_MAX, v_ego_raw) * fade
      if abs(self.share) > cap and abs(self.share) > abs(before):
        keep = abs(before) if before * self.share > 0.0 else 0.0
        self.share = max(cap, keep) * (1.0 if self.share > 0.0 else -1.0)
    if self.take_back_rate is not None and (self.share == 0.0 or self.take_back_rate * DT_CTRL * CarControllerParams.STEER_STEP >
                                            CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE):
      self.take_back_rate = None
    return desired_angle + self.share if self.share != 0.0 else None

  def bound(self, sent_share: float) -> None:
    """after the limits (the sent angle minus the model angle): the share is not above what was sent, so it does not pile up"""
    if self.share > 0.0:
      self.share = min(self.share, max(sent_share, 0.0))
    elif self.share < 0.0:
      self.share = max(self.share, min(sent_share, 0.0))


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_angle_last = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 layout limits, and the
    # panda stock steering latch followed here (latched, prev type not NONE, our last DAS_steeringControl was ANGLE_CONTROL)
    # KOVA kova_teslasteer_1210: Gen2 한계용 차 모델·판다 순정 조향 래치를 여기서도 셈(래치·앞 장 종류·마지막으로 보낸 0x488 이 ANGLE 인지)
    self.gen2_layout = bool(kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT)
    if self.gen2_layout:
      self.VM = VehicleModel(get_gen2_safety_CP())
    self.stock_steering_latched = False
    self.stock_steering_prev = False
    self.angle_cmd_sent = False
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): after a steering pause
    # (carstate steer_pause) the angle rate openpilot may use grows from 0 (deg/s), None = not limited
    # KOVA kova_teslasoftovimpl_1211: 쉼이 끝난 뒤 쓸 수 있는 각속도(°/s, 0 부터 키움), None = 제한 없음
    self.resume_rate_dps: float | None = None
    # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): CarControl.kovaSteerHold is read with the pause bit only
    # (other Teslas and the bit off never hold)
    # KOVA kova_teslasoftovimpl_1211 4차: 붙듦(CarControl.kovaSteerHold)은 쉼 비트가 있을 때만 봄
    self.gen2_steer_hold_enabled = self.gen2_layout and \
      any(cfg.safetyParam & TeslaSafetyFlags.GEN2_STEER_PAUSE for cfg in CP.safetyConfigs)
    # KOVA kova_teslayield_1224 (장푸님 12/24 20:36:44 'A'·21:56:08 '1. A1 2.A'): the driver share (Gen2SteerYield above), only with
    # the pause bit (other Teslas and the bit off: None, as before). KOVA kova_teslayield_1224: 운전자 몫 — 쉼 비트일 때만(그 밖 None = 그대로)
    # KOVA kova_teslaswayfix_1226: + the vehicle model of the angle limits (self.VM above) / 각 한계와 같은 차 모형을 넘김
    self.gen2_yield = Gen2SteerYield(self.VM) if self.gen2_steer_hold_enabled else None
    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50):
    # the automatic cruise wheel press (stock_auto_cruise.py), only with ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE. card clears
    # stock_auto_cruise_allowed when the setting is turned off and sets auto_cruise_entry_blocked while openpilot could not engage.
    # KOVA: 자동 크루즈 휠 누름 — 설정 비트일 때만, card 가 끔·진입 막힘을 줌
    self.auto_cruise = TeslaAutoCruise(CP.carFingerprint) if tesla_auto_cruise_enabled(CP) else None  # KOVA kova_modelyl_1218_ilufix: car's forms
    self.stock_auto_cruise_allowed = True
    self.auto_cruise_entry_blocked = False
    # KOVA kova_lowspeedlead_1220 (janpoo 12/20 17:26:50 '승인'): the setting '앞차 없이 켜는 속도' (km/h), card sets it like
    # stock_auto_cruise_allowed. KOVA: 앞차 없이 켜는 속도(card 가 넣음, 기본 25)
    self.auto_cruise_no_lead_min_kph = AUTO_CRUISE_NO_LEAD_KPH
    # KOVA kova_teslaacfix_1212 (janpoo 12/12 16:00:41 'A' 1581204129076875398 = 1581202545001365606 A, 1581206561693372478): card sets
    # alternativeExperience after the controller exists (card.py get_car, then the flags), so without the flag here it is read once at
    # the first use (auto_cruise_controller, also from the interface update before observe), like lane_departure_haptic_enabled below
    # KOVA kova_teslaacfix_1212: card 는 컨트롤러를 만든 뒤 비트를 넣음 → 여기서 비트가 없으면 처음 쓸 때 한 번 읽음(interface update 의 observe 앞에서도)
    self.auto_cruise_read = self.auto_cruise is not None
    # KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190): ALTERNATIVE_EXPERIENCE.
    # LANE_DEPARTURE_HAPTIC on the Gen2 layout (teslacan.lane_departure_haptic_supported), read at the first use (the host sets
    # alternativeExperience after the controller exists), like the Hyundai carcontroller
    # KOVA kova_teslasettingsimpl_1212: 차선 이탈 진동 비트(Gen2 만) — 처음 쓸 때 읽음(host 가 컨트롤러를 만든 뒤 비트를 넣음, 현대와 같은 꼴)
    self.lane_departure_haptic = None
    # KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A', 17:27:18 '추천대로 진행해봐'): the cruise accelerator sync wheel tick
    # (stock_set_speed_tick.py), only with its flag (read at the first use like the automatic cruise); card clears
    # stock_set_speed_tick_allowed when the setting is turned off. KOVA: 악셀 동기화 휠 한 칸 올림 — 비트일 때만, card 가 끔을 줌
    self.set_speed_tick = None
    self.set_speed_tick_read = False
    self.stock_set_speed_tick_allowed = True

  def set_speed_tick_controller(self):
    """KOVA kova_teslatick_1219: the wheel tick controller (TeslaSetSpeedTick) or None, made at the first use with the flag read once then
    (the host sets alternativeExperience after the controller exists); it stays for this start. KOVA: 처음 쓸 때 비트를 읽어 만듦."""
    if not self.set_speed_tick_read:
      self.set_speed_tick_read = True
      if tesla_set_speed_tick_enabled(self.CP):
        self.set_speed_tick = TeslaSetSpeedTick()
    return self.set_speed_tick

  def lane_departure_haptic_enabled(self):
    """KOVA kova_teslasettingsimpl_1212: ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC on the Gen2 layout, read once at the first use (from the
    next start, like the panda flag). KOVA: 차선 이탈 진동 비트(Gen2), 처음 한 번 읽음."""
    if self.lane_departure_haptic is None:
      self.lane_departure_haptic = bool(lane_departure_haptic_supported(self.CP) and
                                        self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
    return self.lane_departure_haptic

  def auto_cruise_controller(self):
    """KOVA kova_teslaacfix_1212: the automatic cruise controller (TeslaAutoCruise) or None. Made in __init__ when the flag was
    already set (the order before, unchanged), else at the first use with the flag read once then; it stays for this start (a changed
    setting from the next start, like the panda flag). KOVA: 자동 크루즈 컨트롤러 — 비트가 먼저면 __init__ 에서(그대로), 아니면 처음 쓸 때
    한 번 읽어 만듦, 그 시동 동안 그대로."""
    if not self.auto_cruise_read:
      self.auto_cruise_read = True
      if tesla_auto_cruise_enabled(self.CP):
        self.auto_cruise = TeslaAutoCruise(self.CP.carFingerprint)  # KOVA kova_modelyl_1218_ilufix: the car's press forms / 이 차 꼴
    return self.auto_cruise

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    # Tesla EPS enforces disabling steering on heavy lateral override force.
    # When enabling in a tight curve, we wait until user reduces steering force to start steering.
    # Canceling is done on rising edge and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and CS.hands_on_level < 3
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): on the Gen2 layout, like panda
    # tesla.h: release above 5 Nm torsion bar torque, and follow the stock steering latch. It latches on a rising edge of any
    # stock DAS_steeringControlType but NONE unless our last DAS_steeringControl was ANGLE_CONTROL, and clears on NONE; while
    # it is set panda forwards the stock message and blocks ours, so we neither steer nor send it.
    # KOVA kova_teslasteer_1210: Gen2 는 판다 tesla.h 처럼 비틀림 5 Nm 넘으면 놓고, 순정 조향 래치(NONE 아닌 종류의 오름 —
    # KOVA kova_teslasteer_1210: 마지막으로 보낸 것이 ANGLE 이면 안 잡음, NONE 에 풀림)를 따라 셈 — 래치 중엔 판다가 순정 것을 넘기고
    # KOVA kova_teslasteer_1210: 우리 것은 막으니 조향도 보냄도 안 함
    steer_hold = False  # KOVA kova_teslasoftovimpl_1211 4차: 붙듦(아래 Gen2 덩이)
    yield_request = None  # KOVA kova_teslayield_1224: 운전자 몫을 더한 요청(None = 몫 없음, 모델 각 그대로)
    if self.gen2_layout:
      for stock_type in CS.stock_steering_types:
        stock_now = stock_type != 0
        if stock_now and not self.stock_steering_prev and not self.angle_cmd_sent:
          self.stock_steering_latched = True
        # KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A):
        # a stock ANGLE_CONTROL frame always latches, also while we steer and without a rising edge, like panda tesla.h
        # KOVA kova_teslasplit_1210: 순정 종류 1(ANGLE) 장이면 콤마 조향 중이어도·오름이 아니어도 늘 래치(판다 tesla.h 와 같음)
        if stock_type == 1:  # ANGLE_CONTROL
          self.stock_steering_latched = True
        if not stock_now:
          self.stock_steering_latched = False
        self.stock_steering_prev = stock_now
      torsion_ok = abs(CS.out.steeringTorque) <= GEN2_STEER_DISENGAGE_TORQUE + 0.005
      lat_active = lat_active and torsion_ok and not self.stock_steering_latched
      # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): no steering during the
      # pause (DAS_steeringControl NONE at the measured angle, like the hands-on level 3 line above)
      # KOVA kova_teslasoftovimpl_1211: 쉼 동안 조향 0(종류 NONE·지금 각, 위 손 감지 3 줄과 같은 꼴)
      # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A', 글 1580904340313481348): the hold after a lane change the
      # driver ended against it (CarControl.kovaSteerHold with latActive) steers as the pause: NONE, then the slow take back;
      # carstate shows it in carState.kovaSteerPause from its next update
      # KOVA kova_teslasoftovimpl_1211 4차: 붙듦 = 쉼과 같은 조향(NONE·뒤에 천천히 되잡기), 다음 갱신부터 carState.kovaSteerPause 도 참
      steer_hold = self.gen2_steer_hold_enabled and CC.latActive and bool(getattr(CC, "kovaSteerHold", False))
      CS.steer_hold = steer_hold
      if CS.steer_pause or steer_hold:
        lat_active = False
        self.resume_rate_dps = 0.0
      # KOVA kova_teslayield_1224 (장푸님 12/24 20:36:44 'A'·21:56:08 '1. A1 2.A'): the driver share, it also takes the wheel back after
      # a pause or hold (instead of the growing rate above, which it keeps as a cap). KOVA kova_teslayield_1224: 운전자 몫 — 쉼·붙듦 뒤
      # KOVA kova_teslayield_1224: 되잡기도 몫이 맡음(위 각속도 키움은 그 몫의 상한으로만)
      if self.gen2_yield is not None:
        self.resume_rate_dps = None
        yield_request = self.gen2_yield.update(CS.out.steeringTorque, CS.out.vEgoRaw, CS.out.steeringAngleDeg, actuators.steeringAngleDeg,
                                               CC.latActive and not self.stock_steering_latched, CC.latActive and (CS.steer_pause or steer_hold))

    if self.frame % 2 == 0:
      apply_angle_prev = self.apply_angle_last  # KOVA kova_teslasoftovimpl_1211: 아래 되잡기 덩이가 씀(the resume block below uses it)
      # Angular rate limit based on speed
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)
      # KOVA kova_teslayield_1224: with a driver share the request is the model angle plus it, the same limits from the same last angle
      # (no share: the line above as it is); then the share is not above what was sent (bound), so it does not pile up while they cut it
      # KOVA kova_teslayield_1224: 몫이 있으면 요청 = 모델 각 + 몫, 같은 한계·같은 앞 각으로 다시 셈(몫 0 이면 위 줄 그대로) → 몫은 보낸 만큼으로 묶음
      if yield_request is not None and self.gen2_yield is not None:
        self.apply_angle_last = apply_steer_angle_limits_vm(yield_request, apply_angle_prev, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                            lat_active, CarControllerParams, self.VM)
        if lat_active:
          self.gen2_yield.bound(self.apply_angle_last - actuators.steeringAngleDeg)
      # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): taking the wheel back after a
      # pause, the request moves from the last sent angle by at most the growing rate, then the same limits as the line above,
      # until that rate is above the largest per frame rate (MAX_ANGLE_RATE) or steering stops again
      # KOVA kova_teslasoftovimpl_1211: 쉼 뒤 되잡을 땐 요청을 마지막 보낸 각에서 키워 가는 각속도 안으로 → 위 줄과 같은 한계로 다시 셈,
      # KOVA kova_teslasoftovimpl_1211: 그 각속도가 한 장 최대(MAX_ANGLE_RATE)를 넘거나 조향이 다시 멈추면 끝
      if self.resume_rate_dps is not None:
        if lat_active:
          self.resume_rate_dps += GEN2_PAUSE_RESUME_ANGLE_ACCEL * DT_CTRL * CarControllerParams.STEER_STEP
          step = self.resume_rate_dps * DT_CTRL * CarControllerParams.STEER_STEP
          angle_request = float(np.clip(actuators.steeringAngleDeg, apply_angle_prev - step, apply_angle_prev + step))
          self.apply_angle_last = apply_steer_angle_limits_vm(angle_request, apply_angle_prev, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                              lat_active, CarControllerParams, self.VM)
          if step > CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE:
            self.resume_rate_dps = None
        elif not CS.steer_pause and not steer_hold:  # KOVA kova_teslasoftovimpl_1211 4차: 붙듦 동안도 되잡기 기다림
          self.resume_rate_dps = None

      # KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190): with the flag the wheel
      # vibration (DAS_steeringHapticRequest) while kovapilot warns a lane departure (hudControl.left/rightLaneDepart from controlsd)
      # on a side whose turn signal is off, like the Hyundai carcontroller; without it always 0 (the stock lane departure values never go
      # out). The angle, control type, counter and timing stay, also in the frames sent while not steering (NONE).
      # KOVA kova_teslasettingsimpl_1212: 비트 켬이면 그쪽 깜빡이가 꺼진 쪽 이탈 경고(controlsd hud) 때 진동 1, 끔이면 늘 0(순정 ldw 값 안 옮김) —
      # KOVA kova_teslasettingsimpl_1212: 각·종류·카운터·보내는 때 그대로, 조향 안 할 때(NONE) 장도 같은 규칙
      hud = CC.hudControl
      haptic = self.lane_departure_haptic_enabled() and \
        bool((hud.leftLaneDepart and not CS.out.leftBlinker) or (hud.rightLaneDepart and not CS.out.rightBlinker))
      can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, lat_active, haptic))  # KOVA kova_teslasettingsimpl_1212: + haptic
      # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 stock steering
      # latch: not sent (panda forwards the stock one), else remember what we sent
      # KOVA kova_teslasteer_1210: Gen2 순정 조향 래치 중엔 안 보냄(판다가 순정 것을 넘김), 아니면 보낸 종류를 기억
      if self.gen2_layout:
        if self.stock_steering_latched:
          can_sends.pop()
        else:
          self.angle_cmd_sent = lat_active

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09 ④): on the Gen2 layout a TACC driven with the car's Autosteer setting on
        # (invalidLkasSetting, its real cruise state with openpilot longitudinal: carstate) is cancelled, also while engaged
        # KOVA kova_teslalongimpl_1210: Gen2 콤마 종방향 켬 + 순정 오토스티어로 달리는 TACC = 끔(13), 콤마가 켜져 있어도
        if self.gen2_layout and CS.out.invalidLkasSetting and CS.out.cruiseState.enabled:
          state = 13
        # KOVA kova_teslalongwheelimpl_1212 (janpoo 12/12 06:18:35 'A', 1581057636936187966): a real right wheel press while TACC is engaged
        # cancels TACC like the stock DAS does (its cancel is blocked with openpilot longitudinal): carstate gen2_wheel_cancel_request,
        # from the next DAS_control until TACC is off or 0.6 s after the press; only the state changes, the rest of the frame stays
        # KOVA kova_teslalongwheelimpl_1212: TACC 켜진 중 진짜 오른쪽 휠 누름 = 끔(13), 순정 DAS 처럼 — 다음 0x2B9 부터 TACC 꺼질 때까지·누름 뒤 0.6 s 까지,
        # KOVA kova_teslalongwheelimpl_1212: 상태 값만(보내는 때·카운터·가속 칸 그대로)
        # KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '1. A', 1582014010700726313): the window is now the stock order - none while the
        # wheel is held, from the release of that press for 0.35 s, also after TACC is off (carstate)
        # KOVA kova_teslaliftfix_1214: 이제 순정 순서 — 누르는 동안 0, 그 누름을 뗀 때부터 0.35 s(TACC 가 먼저 꺼져도, carstate)
        if CS.gen2_wheel_cancel_request:
          state = 13
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))

    # KOVA kova_teslaautocruiseimpl_1211: one press frame on the vehicle bus at the accelerator press moment (stock_auto_cruise.py)
    # KOVA kova_teslaautocruiseimpl_1211: 악셀 밟는 순간 버스 1 에 누름 장 한 장(stock_auto_cruise.py)
    self.auto_cruise_controller()  # KOVA kova_teslaacfix_1212: the flag read at the first use / 처음 쓸 때 비트 읽음
    # KOVA kova_teslatick_1219: no press within PRESS_HOLDOFF_S after a wheel tick (the press waits, its window stays) / 틱 뒤 1 s 누름 0
    tick = self.set_speed_tick_controller()
    tick_recent = tick is not None and tick.tick_frame is not None and self.frame - tick.tick_frame < round(PRESS_HOLDOFF_S / DT_CTRL)
    if self.auto_cruise is not None:
      # KOVA kova_lowspeedlead_1220: + comma's lead and the setting '앞차 없이 켜는 속도' / 콤마 앞차와 설정을 넘김
      press = self.auto_cruise.update(self.frame, CS, self.stock_auto_cruise_allowed, self.auto_cruise_entry_blocked or tick_recent,
                                      bool(CC.hudControl.leadVisible), self.auto_cruise_no_lead_min_kph)
      if press is not None:
        can_sends.append(CanData(SWC_ADDR, press, CANBUS.vehicle))
    # KOVA kova_teslatick_1219: one wheel tick up toward the accelerator sync target (stock_set_speed_tick.py), never with a press
    # KOVA kova_teslatick_1219: 악셀 동기화 목표 쪽으로 휠 한 칸 올림(누름과 같은 걸음 0)
    if tick is not None:
      press_frame = self.auto_cruise.press_frame if self.auto_cruise is not None else None
      up = tick.update(self.frame, CC, CS, self.stock_set_speed_tick_allowed, press_frame)
      if up is not None:
        can_sends.append(CanData(SWC_ADDR, up, CANBUS.vehicle))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
