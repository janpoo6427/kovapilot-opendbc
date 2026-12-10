"""KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A): Hyundai/Kia
CAN (not CAN FD) with openpilot longitudinal, the cruise MAIN is the steering switch too and its start comes from the settings only.

janpoo 09:29: '그건 자동크루즈나 항시조향에 따라 설정되야하지 않아? 종방향이랑은 상관 없잖아?' The host sets
ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER on these cars like on the stock longitudinal CAN cars (kovapilot vehicle/can_main_steer.py,
always on, no setting). comma keeps the openpilot MAIN here (CanOplongMain): on after ignition with always-on steering or the automatic
cruise on (ALWAYS_ON_LATERAL or PEDAL_RESUME, set only with those settings), off with both off; every driver MAIN press (CLU11) turns it
on or off; with a setting on it is turned on again at every stop in Park while it is off (standing still, once per Park stop, never
against a driver press in that stop, and only MAIN_REON_HOLDOFF_S after the last one). No button is sent: the state is comma's own,
so it does not matter whether the radar takes our buttons. The cluster cruise display (SCC11 MainMode_ACC, carcontroller) and
carState.cruiseState.available follow it: with the MAIN off openpilot cruise does not engage (SET and RES do nothing, decision 1 A) and
selfdrived ends it (wrongCarMode). panda keeps the same state (safety/modes/hyundai.h). TCS13 ACCEnable stays carState.accFaulted.
Without the flag: as before (MainMode_ACC 1, available = TCS13 ACCEnable 0).
KOVA kova_canmain2_1210: openpilot 종방향 CAN 차도 MAIN = 조향 스위치, 시작은 설정으로만(항시 조향 ∨ 자동 크루즈 켬 = 시동 때 켜짐, 둘 다
끔 = 꺼짐). 운전자 MAIN 누름마다 켜짐↔꺼짐, 설정 켬이면 P 에 설 때마다 꺼져 있으면 다시 켬(서 있을 때·그 P 에서 운전자가 끈 것은 안
되돌림·운전자 누름 1.05 s 뒤). 버튼 안 보냄(콤마 안의 상태). 계기판 크루즈 표시·cruiseState.available 이 이 상태를 따름, 판다도 같은 상태.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

# the settings that start the MAIN on and turn it on again in Park: always-on steering or the automatic cruise (their flags are set
# only with the settings on: ALWAYS_ON_LATERAL on CAN cars, PEDAL_RESUME with openpilot longitudinal)
SETTING_FLAGS = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME
# no turning on again in Park this soon after the last driver MAIN press: longer than the 1 s in which kovapilot takes a MAIN turning
# on for the driver's (bridges/always_lateral_runtime.py MAIN_PRESS_WINDOW_NS), so ours is never taken for the driver's
MAIN_REON_HOLDOFF_S = 1.05
MAIN_REON_HOLDOFF_FRAMES = int(round(MAIN_REON_HOLDOFF_S / DT_CTRL))


def can_oplong_main_supported(CP) -> bool:
  """Hyundai/Kia CAN (not CAN FD) with openpilot longitudinal: panda mode hyundai with the longitudinal flag."""
  if CP.brand != "hyundai" or CP.flags & HyundaiFlags.CANFD or len(CP.safetyConfigs) == 0:
    return False
  return bool(CP.safetyConfigs[-1].safetyModel == "hyundai" and CP.openpilotLongitudinalControl and not CP.pcmCruise)


def can_oplong_main_enabled(CP) -> bool:
  return can_oplong_main_supported(CP) and bool(int(CP.alternativeExperience) & ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER)


def can_oplong_main_setting(CP) -> bool:
  """A setting is on that starts the MAIN on and turns it on again in Park (always-on steering or the automatic cruise)."""
  return can_oplong_main_enabled(CP) and bool(int(CP.alternativeExperience) & SETTING_FLAGS)


class CanOplongMain:
  """The openpilot MAIN of an openpilot longitudinal CAN car (made by carstate at the first frame, read by carcontroller)."""

  def __init__(self, CP):
    self.setting = can_oplong_main_setting(CP)
    self.on = self.setting
    self.frame = 0
    self.driver_frame: int | None = None  # the last driver MAIN press
    self.park_done = False  # this Park stop: turned on again already, or the driver pressed MAIN

  def update(self, out) -> bool:
    """out: this frame's carState (buttonEvents, gearShifter and standstill set). Returns the MAIN."""
    self.frame += 1
    parked = out.gearShifter == GearShifter.park
    if not parked:
      self.park_done = False
    if any(be.type == ButtonType.mainCruise and be.pressed for be in out.buttonEvents):
      self.on = not self.on
      self.driver_frame = self.frame
      # the driver's choice in this Park stop is never turned back
      self.park_done = self.park_done or parked
    elif (parked and self.setting and not self.on and not self.park_done and out.standstill and
          (self.driver_frame is None or self.frame - self.driver_frame >= MAIN_REON_HOLDOFF_FRAMES)):
      self.on = True
      self.park_done = True
    return self.on
