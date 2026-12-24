"""KOVA kova_canmain_1209 (janpoo 12/09 20:20, 20:40, 21:01 '구현 진행하고 push해줘', decisions 1 B and 2 A): Hyundai/Kia CAN
with stock longitudinal, the cruise MAIN is the steering switch.

janpoo 20:40:32: 'can 은 main 을 켜는 것 자체가 조향. 자동크루즈나 항시 조향이 켜져있을 때만 시동 후 자동 main, 두 설정 off 면 운전자가
cruise 버튼으로 main 켜면 조향.' The host sets ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER on every supported car (Hyundai/Kia CAN,
not CAN FD, stock longitudinal: the radar or the camera SCC drives, pcmCruise; no setting): panda allows comma steering while the
MAIN is on after a driver MAIN press, the LFA button or SET (safety/modes/hyundai.h), openpilot steers with it (kovapilot
bridges/always_lateral_runtime.py). With always-on steering or the automatic cruise on (ALWAYS_ON_LATERAL or STOCK_AUTO_CRUISE,
set only with those settings) panda also takes our MAIN press, and the steering after it.

CanStockAutoCruise is the CAN form of the CAN FD stock automatic cruise (stock_auto_cruise.py StockAutoCruise, the same rules
and constants) without its SET: after ignition and at every stop in Park it presses MAIN while the MAIN is off, standing still
with the brake released, once per Park stop and never against a driver press there. With the automatic cruise on
(STOCK_AUTO_CRUISE) it also presses MAIN in Drive while the MAIN is off: not in the first 20 s in Drive, at the accelerator press
or release, at or above the setting '앞차 없이 켜는 속도' (kova_lowspeedlead_1220, default 25 km/h; before: above 10 km/h) or with a
lead, the wheel below 70 degrees, no blinker, not after the driver turned cruise off. It never presses SET: where the CAN FD start
presses SET (the MAIN on) that start ends without a press (kova_seltosready_1224 below). The camera MAIN of CAN FD
is the radar MAIN here (SCC11 MainMode_ACC = carState.cruiseState.available), there is no LFA standby. A press is the CAN FD
length (ButtonPress: 3 copies 20 ms apart), CLU11 copies of the last cluster frame with the MAIN bit, the counter and
bus of the RES and CANCEL copies (hyundaican.create_clu11). A MAIN the radar did not follow within VERIFY_S counts; after
MAIN_UNFOLLOWED_LIMIT of them no more MAIN in this ignition (never pressing on and on). That the radar follows our CLU11 MAIN
copy is not verified in a car (no log of it).
KOVA: CAN 차(순정 종방향) MAIN = 조향 스위치(비트 HYUNDAI_CAN_MAIN_STEER, 지원 차면 늘 켬). 항시 조향·자동 크루즈 켬이면 시동 뒤·P 마다
MAIN 한 번(CAN FD 대기 누름 꼴), 자동 크루즈면 D 에서 MAIN 이 꺼져 있을 때만 MAIN(CAN FD 규칙 그대로), SET 은 안 누름. 누름 = CAN FD
길이(3장·20 ms), 레이더가 안 따른 MAIN 2번이면 그 시동 동안 MAIN 0. 레이더가 우리 MAIN 사본을 받는지는 차에서 미확인.

KOVA kova_seltosready_1224 (janpoo 12/24 21:07:15 '추천대로 진행' — 정할 것 2 B, 글 1585629933978525719): before, the Drive start
pressed SET once the MAIN was on (MAIN first while it was off), as the CAN FD start (kova_canmain_1209). With the stock longitudinal
the cruise our SET turned on was cancelled by openpilot again within 0.13 to 0.42 s (blockPcmEnable, controlsd cancel): 350 of the 355
stock cruise starts in the 7 Seltos drives of 12/24 (kova_seltos_cheol_1224 [record]). Now no SET on CAN (every car of this class,
in every ignition that runs the stock longitudinal); the MAIN presses (Park standby, Drive while the MAIN is off,
MAIN_UNFOLLOWED_LIMIT) and the steering after the MAIN are unchanged, the cruise comes on by the driver's SET or RES. The CAN FD
StockAutoCruise keeps its SET (its body is unchanged).
KOVA kova_seltosready_1224: CAN 순정 가감속 — 자동 크루즈 SET 안 누름(그 시작은 누름 없이 끝냄), MAIN 누름(P 대기·D 에서 꺼져 있으면·안 따름 상한)
그대로, 크루즈 켜기는 운전자 SET·RES. 옛 규칙(kova_canmain_1209: MAIN 켜진 뒤 SET)은 이 줄로만 남김. CAN FD 는 SET 그대로.
"""
from opendbc.car import structs
from opendbc.car.hyundai import hyundaican
from opendbc.car.hyundai.stock_auto_cruise import VERIFY_S, StockAutoCruise
from opendbc.car.hyundai.stock_hda_sync import DT_CTRL, MAIN, SET
from opendbc.car.hyundai.values import Buttons, HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter

CAN_SAFETY_MODELS = ("hyundai", "hyundaiLegacy")
# MAIN presses the radar did not follow (MAIN still off VERIFY_S after the press) before no more MAIN in this ignition
MAIN_UNFOLLOWED_LIMIT = 2
VERIFY_FRAMES = int(round(VERIFY_S / DT_CTRL))
SETTING_FLAGS = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE


def can_main_steer_supported(CP) -> bool:
  """Hyundai/Kia CAN (not CAN FD) with stock longitudinal (the radar or camera SCC drives)."""
  if CP.brand != "hyundai" or CP.flags & HyundaiFlags.CANFD or len(CP.safetyConfigs) == 0:
    return False
  return bool(CP.safetyConfigs[-1].safetyModel in CAN_SAFETY_MODELS and CP.pcmCruise and not CP.openpilotLongitudinalControl)


def can_main_steer_enabled(CP) -> bool:
  return can_main_steer_supported(CP) and bool(int(CP.alternativeExperience) & ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER)


def can_auto_main_enabled(CP) -> bool:
  """Our MAIN press: with always-on steering or the automatic cruise on (their flags are set only with the settings on)."""
  return can_main_steer_enabled(CP) and bool(int(CP.alternativeExperience) & SETTING_FLAGS)


def can_auto_set_enabled(CP) -> bool:
  """Our Drive press (MAIN while it is off): with the automatic cruise on. No SET since kova_seltosready_1224; the name stays
  (kovapilot vehicle/can_main_steer.py reads it)."""
  return can_main_steer_enabled(CP) and bool(int(CP.alternativeExperience) & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)


def create_clu11_press(packer, frame, clu11, button, CP):
  """One CLU11 copy of the last cluster frame with the MAIN bit (MAIN) or SET (no MAIN bit), the counter and bus of the RES and
  CANCEL copies."""
  values = dict(clu11)
  values["CF_Clu_CruiseSwMain"] = 1 if button == MAIN else 0
  return hyundaican.create_clu11(packer, frame, values, Buttons.SET_DECEL if button == SET else Buttons.NONE, CP)


class CanStockAutoCruise(StockAutoCruise):
  """StockAutoCruise on CAN: the MAIN is SCC11 MainMode_ACC (carState.cruiseState.available), no LFA standby (the object exists
  only with can_auto_main_enabled). The standby MAIN in Park with always-on steering (applied from the start) or with the
  automatic cruise; the Drive MAIN press only with the automatic cruise (set_enabled), never a SET (kova_seltosready_1224). Both
  automatic cruise parts only while the host allows them (drive_allowed: the setting turned off stops them at once, like the CAN
  FD allowed)."""

  def __init__(self, CP):
    super().__init__()
    self.set_enabled = can_auto_set_enabled(CP)
    self.standby_always = can_auto_main_enabled(CP) and bool(int(CP.alternativeExperience) & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    self.drive_allowed = True
    self.main_unfollowed = 0
    self.main_check_frame = None  # our last MAIN press while the radar MAIN has not turned on yet

  @staticmethod
  def _camera_main(CS):
    return bool(CS.out.cruiseState.available)

  @staticmethod
  def _camera_lfa(CS):
    return None

  def _start_press(self, frame, button):
    if button == SET:
      # KOVA kova_seltosready_1224 (janpoo 12/24 21:07:15 정할 것 2 B): no SET on CAN - the start ends here without a press (no lock,
      # the next accelerator press or release starts again: MAIN while it is off, never SET).
      # KOVA: CAN 은 SET 안 누름 — 그 시작을 누름 없이 끝냄(잠김 0, 다음 악셀에도 SET 0, MAIN 은 꺼져 있으면 그대로).
      self._end()
      return None
    if button == MAIN:
      if self.main_unfollowed >= MAIN_UNFOLLOWED_LIMIT:
        return None
      self.main_check_frame = frame
    return super()._start_press(frame, button)

  def update(self, frame, CC, CS):
    if self.main_check_frame is not None:
      if self._camera_main(CS):
        self.main_check_frame = None
      elif frame - self.main_check_frame > VERIFY_FRAMES:
        self.main_unfollowed += 1
        self.main_check_frame = None
    drive = self.set_enabled and self.drive_allowed
    self.allowed = (self.standby_always or drive) if CS.out.gearShifter == GearShifter.park else drive
    return super().update(frame, CC, CS)
