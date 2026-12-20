"""KOVA: automatic cruise with stock longitudinal (host setting engagement.auto_cruise).

Hyundai/Kia CAN-FD angle steering with camera SCC and stock longitudinal (CANFD, CANFD_CAMERA_SCC, CANFD_ANGLE_STEERING,
without CANFD_LKA_STEER_MSG and CANFD_ALT_BUTTONS, pcmCruise) when the host sets ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE.
The stock camera SCC drives; openpilot cannot engage it by itself. Like carrot (ajouatom/openpilot carrot-wip befd9965,
carcontroller.py make_spam_button with camera SCC stock long: hyundaicanfd.py forward_button_message), press the cruise
button towards the camera as if the driver had pressed it: SET (Buttons.SET_DECEL, the current speed) while the camera
cruise MAIN (SCC_CONTROL MainMode_ACC) is on, MAIN first while it is off (janpoo 11/29: "SET, MAIN too when needed").
carrot presses RES_ACCEL (resumes the last set speed) and never MAIN; SET starts at the current speed instead.
On the Ioniq 9 the driver MAIN press turns the camera MAIN on and engages at once (all 5 cruise starts in rlog 7a4,
2026-11-29: MainMode_ACC 0 to 1 and ACCMode 0 to 1 in the same frame), and after a brake (ACCMode 4, MAIN still on) the
driver turned MAIN off and on again; SET from that standby was not used in the log (not verified in the car).

A start is made in Drive at the driver accelerator press (janpoo 11/29: "D, press the accelerator") and, as carrot
("Cruise on (gas pressed)", selfdrive/car/cruise.py _update_cruise_state), at the accelerator release. It waits while the
accelerator stays pressed for carrot moment conditions (carcontroller.py make_spam_button: no brake, brake hold or parking
brake, a lead or above 10 km/h; cruise.py: steering angle below 70 degrees, no blinker). After a brake press ended the
stock cruise the next accelerator press starts again. The driver turning cruise off on purpose (CANCEL, or MAIN while the
camera MAIN is on) locks the start until the driver presses SET or RES, the cruise turns on again (also with MAIN), or the
car is in Park (carrot cancel state).

Like carrot (selfdrive/car/cruise.py autoCruiseControl_cancel_timer) no start is made in the first DRIVE_START_WAIT_S
(20 s) in Drive (janpoo 12/07 19:33 3 = A, kova_drive20s_1207: cruise came on too early in parking lots, the same wait as
kovapilot engagement/pedal_resume.py DRIVE_AUTO_START_WAIT_NS): any gear other than Drive fills the wait again, also
right after ignition, so every shift P/R/N to D waits 20 s again. The end of the wait is no start moment: the next
accelerator press or release after it starts as before (a pedal held over the end starts at its release). The driver
buttons and the standby presses in Park are not held back.
KOVA: D 넣고 20초 동안은 자동 SET 안 누름(P·R·N 거치면 다시 20초), 버튼·주차 대기 누름은 그대로 — kovapilot 쪽과 같은 20초.

Standby (janpoo 11/29, option (a), STANDBY_IN_PARK): after ignition and at every stop in Park the camera MAIN and LFA are
turned on in advance (MAIN while the camera MAIN is off, LFA while the camera LFA_ICON is 0), once each per Park stop and
never against a driver press there, so a start in Drive needs only SET. STANDBY_IN_PARK False is option (b): MAIN and SET
at the start.

Each start presses MAIN at most once and SET at most once; the press is the driver-like press of stock_hda_sync.py
(ButtonPress: 3 copies 20 ms apart, panda holds back the driver frames in between), a new press PRESS_GAP_S after the last
(panda: 1 s). Never while the driver uses a cruise button and for DRIVER_HOLDOFF_S after. panda (ALT_EXP_STOCK_AUTO_CRUISE)
allows the copies only with the camera cruise off, the brake released and the accelerator pressed or released within 0.5 s,
and allows controls only when the camera cruise state turns on, like after a driver SET or MAIN.

KOVA kova_lowspeedlead_1220 (janpoo 12/20 16:48:27 글 1584115250754617357 '현대기아에도 동일하게 적용해줘', 17:00:02 '사용자 설정으로
빼자', 17:26:50 글 1584124912447127553 '승인'): the speed condition at the accelerator press and release (was: above MIN_SPEED_KPH
10 km/h or a lead) is the one rule of opendbc/car/kova_auto_cruise_speed.py with the host setting '앞차 없이 켜는 속도'
(no_lead_min_kph, the host sets it like allowed, default 25): a lead (CarControl hudControl.leadVisible), or at or above the setting;
setting 0 any speed. CanStockAutoCruise (can_main_steer.py) takes the same update. The standby presses in Park, the 20 s in Drive,
the lock and panda are unchanged.
KOVA kova_lowspeedlead_1220: 악셀 밟음·뗌의 속도 조건(시속 10 넘음 또는 앞차) → 한 규칙(앞차 또는 설정 이상, 기본 25, 0 이면 무관).
CAN 차도 같은 update. P 대기 누름·D 뒤 20 s·잠금·판다 그대로.
"""
from opendbc.car import structs
from opendbc.car.hyundai.stock_hda_sync import LFA, ButtonPress, DT_CTRL, MAIN, SET
from opendbc.car.hyundai.values import Buttons, HyundaiFlags
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH, no_lead_start_allowed  # KOVA kova_lowspeedlead_1220
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GAS_RELEASE_S = 0.4         # SET or MAIN only this long after the accelerator release (panda allows 0.5 s)
PRESS_GAP_S = 1.05          # panda allows a new press 1 s after the start of the last one
VERIFY_S = 1.5              # the camera follows MAIN in about 0.1 s (rlogs 79b-7a5); a press it ignored ends the start
DRIVER_HOLDOFF_S = 1.0      # after the last driver cruise button frame
# KOVA kova_lowspeedlead_1220: no longer the check (the setting '앞차 없이 켜는 속도' is, default kova_auto_cruise_speed.DEFAULT_KPH)
MIN_SPEED_KPH = 10.0        # carrot make_spam_button: hud_control.leadVisible or v_ego_kph > 10
MAX_STEERING_ANGLE_DEG = 70.0  # carrot AUTO_CRUISE_MAX_STEERING_ANGLE
STANDBY_IN_PARK = True      # janpoo 11/29 (a): MAIN and LFA standby in Park; False: (b) MAIN and SET at the start
# carrot autoCruiseControl_cancel_timer = 20 * 100 frames (selfdrive/car/cruise.py, 2c380c9be): no start in the first 20 s
# in Drive (janpoo 12/07 19:33 3 = A); the same value as kovapilot engagement/pedal_resume.py DRIVE_AUTO_START_WAIT_NS
DRIVE_START_WAIT_S = 20.0

GearShifter = structs.CarState.GearShifter


def stock_auto_cruise_supported(CP) -> bool:
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and flags & HyundaiFlags.CANFD_CAMERA_SCC and
              kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING and not flags & HyundaiFlags.CANFD_LKA_STEER_MSG and
              not flags & HyundaiFlags.CANFD_ALT_BUTTONS and not CP.openpilotLongitudinalControl and CP.pcmCruise)


def stock_auto_cruise_enabled(CP) -> bool:
  return stock_auto_cruise_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)


def _frames(seconds):
  return int(round(seconds / DT_CTRL))


class StockAutoCruise:
  def __init__(self):
    self.allowed = True        # the host clears it at once when the setting is turned off
    self.no_lead_min_kph = DEFAULT_KPH  # KOVA kova_lowspeedlead_1220: the setting '앞차 없이 켜는 속도', the host sets it like allowed
    self.press = ButtonPress()
    self.gas_prev = False
    self.gas_release_frame = None
    self.pending = False       # a start from an accelerator press or release
    self.main_frame = None     # MAIN pressed for this start
    self.set_frame = None      # SET pressed for this start
    self.press_frame = None    # start of the last press
    self.driver_frame = None
    self.locked = False
    self.cruise_prev = False
    self.standby = STANDBY_IN_PARK
    self.standby_done = {MAIN: False, LFA: False}  # pressed (or pressed by the driver) in this Park stop
    self.presses = []          # (frame, button) for tests and replay
    self.drive_frame = None    # first frame of this time in Drive (carrot cancel timer: full out of Drive)

  @staticmethod
  def _driver_pressed(CS):
    return bool(CS.cruise_buttons[-1] or CS.main_buttons[-1] or CS.lda_button)

  @staticmethod
  def _camera_main(CS):
    return int(CS.cruise_info.get("MainMode_ACC", 0)) == 1

  @staticmethod
  def _camera_lfa(CS):
    ccnc = getattr(CS, "ccnc_161", None) or {}
    return None if "LFA_ICON" not in ccnc else int(ccnc["LFA_ICON"]) != 0

  def _standby_press(self, frame, CS):
    if self.press_frame is not None and frame - self.press_frame < _frames(PRESS_GAP_S):
      return None
    if self.driver_frame is not None and frame - self.driver_frame < _frames(DRIVER_HOLDOFF_S):
      return None
    if not self.standby_done[MAIN] and not self._camera_main(CS):
      self.standby_done[MAIN] = True
      return self._start_press(frame, MAIN)
    if not self.standby_done[LFA] and self._camera_lfa(CS) is False:
      self.standby_done[LFA] = True
      return self._start_press(frame, LFA)
    return None

  def _end(self):
    self.pending = False
    self.main_frame = None
    self.set_frame = None

  def _start_press(self, frame, button):
    self.press_frame = frame
    self.press.start(frame, button)
    self.presses.append((frame, button))
    return button

  def update(self, frame, CC, CS):
    """Returns MAIN, LFA, SET or None: the button whose press starts in this frame."""
    out = CS.out
    cruise_on = bool(out.cruiseState.enabled)
    if cruise_on and not self.cruise_prev:
      self.locked = False  # cruise on again (by the driver, also with MAIN, or by a press)
    self.cruise_prev = cruise_on
    # every frame, before anything can return: the gear alone (carrot: CS.gearShifter != drive fills the timer)
    if out.gearShifter != GearShifter.drive:
      self.drive_frame = None
    elif self.drive_frame is None:
      self.drive_frame = frame
    drive_wait = self.drive_frame is None or frame - self.drive_frame < _frames(DRIVE_START_WAIT_S)
    if self._driver_pressed(CS):
      if CS.cruise_buttons[-1] == Buttons.CANCEL or (CS.main_buttons[-1] and self._camera_main(CS)):
        self.locked = True
      elif CS.cruise_buttons[-1] in (Buttons.RES_ACCEL, Buttons.SET_DECEL):
        self.locked = False
      # the driver choice in this Park stop: never pressed back
      self.standby_done[MAIN] |= bool(CS.main_buttons[-1])
      self.standby_done[LFA] |= bool(CS.lda_button)
      self.driver_frame = frame
      self._end()
      return None
    parked = out.gearShifter == GearShifter.park
    if parked:
      self.locked = False
    else:
      self.standby_done = {MAIN: False, LFA: False}

    gas = bool(out.gasPressed)
    gas_press = gas and not self.gas_prev
    gas_release = self.gas_prev and not gas
    self.gas_prev = gas
    if gas:
      self.gas_release_frame = None
    elif gas_release:
      self.gas_release_frame = frame

    # Park: brake hold and the parking brake do not matter, panda needs the brake pedal released
    if self.standby and parked and self.allowed and not cruise_on and out.canValid and abs(out.vEgo) < 0.1 and not out.brakePressed:
      self._end()
      return self._standby_press(frame, CS)
    if (not self.allowed or self.locked or cruise_on or out.gearShifter != GearShifter.drive or drive_wait or
        out.brakePressed or out.brakeHoldActive or out.parkingBrake or not out.canValid):
      self._end()
      return None
    if gas_press or gas_release:
      self._end()
      self.pending = True
    if not self.pending:
      return None
    if not gas and (self.gas_release_frame is None or frame - self.gas_release_frame > _frames(GAS_RELEASE_S)):
      self._end()
      return None

    if self.driver_frame is not None and frame - self.driver_frame < _frames(DRIVER_HOLDOFF_S):
      return None
    if self.press_frame is not None and frame - self.press_frame < _frames(PRESS_GAP_S):
      return None
    # KOVA kova_lowspeedlead_1220 (janpoo 12/20 17:26:50 '승인'): was 'above MIN_SPEED_KPH or a lead'; a lead or at or above the setting
    # KOVA: 시속 10 문턱 → 설정(기본 25), 밑은 앞차 볼 때만(0 이면 무관)
    moving = no_lead_start_allowed(out.vEgo * 3.6, bool(CC.hudControl.leadVisible), self.no_lead_min_kph)
    if not moving or abs(out.steeringAngleDeg) >= MAX_STEERING_ANGLE_DEG or out.leftBlinker or out.rightBlinker:
      return None

    if not self._camera_main(CS):
      if self.main_frame is None:
        self.main_frame = frame
        return self._start_press(frame, MAIN)
      if frame - self.main_frame > _frames(VERIFY_S):
        self._end()
      return None
    if self.set_frame is None:
      self.set_frame = frame
      return self._start_press(frame, SET)
    if frame - self.set_frame > _frames(VERIFY_S):
      self._end()
    return None

  def press_copy(self, frame, CS):
    """Returns MAIN, SET or None: the button of the press copy to send in this frame (after update() in the same frame)."""
    return self.press.copy(frame, self._driver_pressed(CS))
