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
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.kova_flags import kova_flags
from opendbc.car.tesla.values import CANBUS, TeslaKovaFlags, TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter

SWC_ADDR = 0x3C2  # VCLEFT_switchStatus, the vehicle bus (CANBUS.vehicle)
IDLE_FRAME = bytes.fromhex("2955000000003100")   # page 1, VCLEFT_swcRightPressed 1 (12/10 and 12/11 logs)
PRESS_FRAME = bytes.fromhex("2965000000003100")  # the same frame with VCLEFT_swcRightPressed 2 (the logs' press frame)
STANDBY = 1                 # DI_cruiseState STANDBY (TACC available, not engaged: grey)
GAS_PRESS_S = 0.4           # the press only this soon after the accelerator press starts (panda: pressed or released within 0.5 s)
VERIFY_S = 1.5              # the car followed a press in 0.07-0.19 s; no new press this long after ours (panda: 1 s)
DRIVER_HOLDOFF_S = 1.05     # after the last real driver press frame on bus 1 (panda: 1 s)
MIN_SPEED = 25.0 / 3.6      # m/s, the slowest TACC start of the logs was 24 km/h
MAX_STEERING_ANGLE_DEG = 70.0
AUTOSTEER_MENU_FRESH_NS = 1_000_000_000  # 0x293 comes every 0.5 s (longest gap 0.512 s in the 12/10 and 12/11 logs)
WHEEL_CANCEL_NS = 600_000_000            # a press while engaged ended TACC 0.29 s later in the logs


def tesla_auto_cruise_supported(CP) -> bool:
  flags = kova_flags(CP)
  return bool(CP.brand == "tesla" and flags & TeslaKovaFlags.GEN2_LAYOUT and flags & TeslaKovaFlags.GEN2_VEHICLE_BUS and
              not CP.dashcamOnly and CP.pcmCruise and len(CP.safetyConfigs) > 0 and
              CP.safetyConfigs[-1].safetyParam & TeslaSafetyFlags.GEN2_LAYOUT)


def tesla_auto_cruise_enabled(CP) -> bool:
  return tesla_auto_cruise_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)


def _frames(seconds: float) -> int:
  return int(round(seconds / DT_CTRL))


class TeslaAutoCruise:
  def __init__(self):
    self.page1_frame: bytes | None = None  # the last real page 1 frame of bus 1 in this update (observe)
    self.gas_prev: bool | None = None      # None until the first update: the accelerator held then is no press moment
    self.gas_frame: int | None = None      # start of the accelerator press that may press once
    self.press_frame: int | None = None    # our last press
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

  def update(self, frame: int, CS, allowed: bool, entry_blocked: bool) -> bytes | None:
    """Returns PRESS_FRAME to send on the vehicle bus in this frame, or None."""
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
    if gas and not self.gas_prev:
      self.gas_frame = frame
    self.gas_prev = gas
    page1, self.page1_frame = self.page1_frame, None

    if self.gas_frame is None or frame - self.gas_frame > _frames(GAS_PRESS_S):
      return None
    if self.press_frame is not None and frame - self.press_frame < _frames(VERIFY_S):
      return None
    if not allowed or self.locked or entry_blocked or not out.canValid or out.gearShifter != GearShifter.drive:
      return None
    if CS.gen2_cruise_state != STANDBY or CS.autopark or out.brakePressed or CS.gen2_autosteer_menu is not False:
      return None
    if out.vEgo <= MIN_SPEED or abs(out.steeringAngleDeg) >= MAX_STEERING_ANGLE_DEG or out.leftBlinker or out.rightBlinker:
      return None
    if page1 != IDLE_FRAME or CS.gen2_swc_driver_age < _frames(DRIVER_HOLDOFF_S):
      return None
    self.press_frame = frame
    self.gas_frame = None  # one press per accelerator press
    self.presses.append(frame)
    return PRESS_FRAME
