"""KOVA: keep the stock camera's own cruise MAIN and LFA in step with openpilot.

Hyundai/Kia CAN-FD angle steering with camera SCC and openpilot longitudinal (CANFD, CANFD_CAMERA_SCC,
CANFD_ANGLE_STEERING, CANFD_LONGITUDINAL_CANDIDATE, without CANFD_LKA_STEER_MSG and CANFD_ALT_BUTTONS) when
the host sets ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC. panda forwards the driver's CRUISE_BUTTONS (0x1CF) to the
camera, but openpilot engages without them (automatic engage, pedal resume), so the camera's own MAIN
(SCC_CONTROL MainMode_ACC on the camera bus) and LFA (CCNC_0x161 LFA_ICON on the camera bus) stay off and the
camera never shows stock HDA. When the camera state differs from openpilot for a while, press the matching
button once towards the camera, as if the driver had pressed it.

Measured in Ioniq 9 rlogs 798, 79b, 79c (2026-11-27/28): each MAIN press toggles the camera MAIN about 0.1 s
later and each LFA (LDA_BTN) press toggles the camera LFA 0.2 to 0.4 s later. Both are off after ignition.
The camera LFA turns on without the camera MAIN (1,815 frames camera MAIN off with LFA on) and turning the
camera MAIN off leaves the camera LFA on, so MAIN follows openpilot longitudinal and LFA follows openpilot lateral.

Press: CRUISE_BUTTONS with one button bit, counter one past the last driver frame, burst of copies in one
frame (the existing CAN-FD cancel/resume button method). A single burst holds one value, so it can make at most
one press edge; the next forwarded driver frame (no button) is the release. Only presses are sent.

Never presses while the driver uses any cruise button and for DRIVER_HOLDOFF_S after (the real press reaches
the camera first and toggles both sides), one press at a time with VERIFY_S to see the camera react,
MAX_TRIES presses per round, one BACKOFF_S pause and one more round, then nothing until the target or the
driver changes something. No turn-on presses in P or R. The presses go to the camera bus only, so neither
this CarState (car bus buttons) nor panda (car bus rx) reads them as driver buttons.
"""
from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

DT_CTRL = 0.01
TARGET_STABLE_S = 0.5      # openpilot target and camera mismatch must last this long
DRIVER_HOLDOFF_S = 1.0     # after the last driver cruise button frame
VERIFY_S = 1.5             # camera reacts in 0.1 s (MAIN) and 0.2-0.4 s (LFA) in rlogs
MAX_TRIES = 3              # presses per round for one unchanged target
BACKOFF_S = 30.0           # pause before the second (last) round
MAX_ROUNDS = 2
CAMERA_MAX_AGE_NS = 300_000_000
PRESS_COPIES = 20          # same burst as the CAN-FD cancel/resume buttons

# Always-on lateral keeps openpilot steering after a brake cancel. False: only the camera MAIN is pressed off
# then (camera LFA stays with openpilot steering). True: the camera LFA is also turned off whenever openpilot
# longitudinal is off.
LFA_OFF_WITH_LONG = False

MAIN = "main"
LFA = "lfa"

GearShifter = structs.CarState.GearShifter


def stock_hda_sync_supported(CP) -> bool:
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and flags & HyundaiFlags.CANFD_CAMERA_SCC and
              flags & HyundaiFlags.CANFD_ANGLE_STEERING and flags & HyundaiFlags.CANFD_LONGITUDINAL_CANDIDATE and
              not flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not flags & HyundaiFlags.CANFD_ALT_BUTTONS and
              CP.openpilotLongitudinalControl)


def stock_hda_sync_enabled(CP) -> bool:
  return stock_hda_sync_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)


def create_stock_hda_button(packer, CAN, counter, button):
  values = {
    "COUNTER": counter % 0x10,
    "SET_ME_1": 1,
    "ADAPTIVE_CRUISE_MAIN_BTN": 1 if button == MAIN else 0,
    "LDA_BTN": 1 if button == LFA else 0,
  }
  return packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)


class _Button:
  def __init__(self):
    self.target = None
    self.target_frame = 0
    self.mismatch_frame = None
    self.tries = 0
    self.rounds = 0
    self.next_frame = 0

  def reset(self):
    self.tries = 0
    self.rounds = 0
    self.next_frame = 0


class StockHdaSync:
  def __init__(self, CP, always_on_lateral: bool):
    self.always_on_lateral = always_on_lateral
    self.buttons = {MAIN: _Button(), LFA: _Button()}
    self.lat_target = False
    self.driver_frame = None
    self.press_frame = None
    self.last_button = None
    self.presses = []  # (frame, button, turn_on) for tests and replay

  @staticmethod
  def _frames(seconds):
    return int(round(seconds / DT_CTRL))

  def _driver_pressed(self, CS):
    return bool(CS.cruise_buttons[-1] or CS.main_buttons[-1] or CS.lda_button)

  def _camera(self, CS, now_nanos):
    ccnc_nanos = getattr(CS, "ccnc_161_nanos", 0)
    if now_nanos is None or not ccnc_nanos or not 0 <= now_nanos - ccnc_nanos <= CAMERA_MAX_AGE_NS:
      return None
    if "MainMode_ACC" not in CS.cruise_info or "LFA_ICON" not in CS.ccnc_161:
      return None
    return {MAIN: int(CS.cruise_info["MainMode_ACC"]) == 1, LFA: int(CS.ccnc_161["LFA_ICON"]) != 0}

  def targets(self, CC, CS):
    long_on = bool(CC.enabled)
    lat_on = bool(CC.enabled or (self.always_on_lateral and CC.latActive))
    # lateral pauses at standstill; keep the target over the stop
    if not lat_on and self.lat_target and CS.out.standstill:
      lat_on = True
    self.lat_target = lat_on
    if LFA_OFF_WITH_LONG:
      lat_on = lat_on and long_on
    return {MAIN: long_on, LFA: lat_on}

  def update(self, frame, CC, CS, now_nanos):
    """Returns MAIN, LFA or None: the button to press towards the camera in this frame."""
    targets = self.targets(CC, CS)
    for name, b in self.buttons.items():
      if targets[name] != b.target:
        b.target = targets[name]
        b.target_frame = frame
        b.mismatch_frame = None
        b.reset()

    if self._driver_pressed(CS):
      if self.driver_frame is None or frame - self.driver_frame > 1:
        for b in self.buttons.values():
          b.reset()
          b.mismatch_frame = None
      self.driver_frame = frame
      return None
    if self.driver_frame is not None and frame - self.driver_frame < self._frames(DRIVER_HOLDOFF_S):
      return None

    camera = self._camera(CS, now_nanos)
    if camera is None:
      return None

    for b_name, b in self.buttons.items():
      if camera[b_name] == b.target:
        b.mismatch_frame = None
        b.reset()
      elif b.mismatch_frame is None:
        b.mismatch_frame = frame

    if self.press_frame is not None and frame - self.press_frame < self._frames(VERIFY_S):
      return None

    stable = self._frames(TARGET_STABLE_S)
    turn_on_blocked = CS.out.gearShifter in (GearShifter.park, GearShifter.reverse)
    # the other button first after a press, so a camera that ignores one button does not starve the other
    for name in ((LFA, MAIN) if self.last_button == MAIN else (MAIN, LFA)):
      b = self.buttons[name]
      if b.mismatch_frame is None or frame - b.target_frame < stable or frame - b.mismatch_frame < stable:
        continue
      if b.target and turn_on_blocked:
        continue
      if frame < b.next_frame or b.rounds >= MAX_ROUNDS:
        continue
      b.tries += 1
      if b.tries >= MAX_TRIES:
        b.tries = 0
        b.rounds += 1
        b.next_frame = frame + self._frames(BACKOFF_S)
      self.press_frame = frame
      self.last_button = name
      self.presses.append((frame, name, b.target))
      return name
    return None
