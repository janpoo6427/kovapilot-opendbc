"""KOVA stock HDA sync: the stock camera MAIN/LFA follow openpilot by pressing the buttons towards the camera."""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter


# KOVA kova_clustate_1129 step 2: these tests pin the sync with the camera MAIN and LFA following the openpilot engagement and
# with SET presses (KEEP_CAMERA_HDA False, PRESS_SET True), the branch the code keeps for that. The kept camera (janpoo 11/29
# 22:17) is tested in test_stock_hda_sync_keep_1129.py.
_LEGACY_PATCHES = []


def setUpModule():
  from unittest import mock as _mock
  from opendbc.car.hyundai import stock_hda_sync as _hs
  for name, value in (("KEEP_CAMERA_HDA", False), ("PRESS_SET", True)):
    p = _mock.patch.object(_hs, name, value)
    p.start()
    _LEGACY_PATCHES.append(p)


def tearDownModule():
  while _LEGACY_PATCHES:
    _LEGACY_PATCHES.pop().stop()
NS_PER_FRAME = 10_000_000


class FakeCamera:
  """Camera that toggles its own MAIN/LFA after a press, like the rlogs (MAIN 0.1 s, LFA 0.3 s)."""
  def __init__(self, main=False, lfa=False, main_delay=10, lfa_delay=30, reacts=True):
    self.state = {hs.MAIN: main, hs.LFA: lfa}
    self.delay = {hs.MAIN: main_delay, hs.LFA: lfa_delay}
    self.reacts = reacts
    self.pending = []
    self.acc_mode: int | None = None  # SCC_CONTROL ACCMode, only StandbyCamera draws it

  def press(self, frame, button):
    if self.reacts and button in self.delay:
      self.pending.append((frame + self.delay[button], button))

  def step(self, frame):
    for item in [p for p in self.pending if p[0] <= frame]:
      self.state[item[1]] = not self.state[item[1]]
      self.pending.remove(item)


class Drive:
  def __init__(self, always_on_lateral=False, camera=None):
    self.sync = hs.StockHdaSync(None, always_on_lateral)
    self.camera = camera or FakeCamera()
    self.frame = 0
    self.enabled = False
    self.lat_active = False
    self.standstill = False
    self.brake = False
    self.steer = False
    self.gear = GearShifter.drive
    self.available = True  # openpilot cruise MAIN (cruiseState.available)
    self.driver_main_off = False  # kova_txfix_1202: CarState.driver_main_off (the driver MAIN off)
    self.lateral_off = False  # kova_txfix_1202: hudControl.lateralOff (the steering off with the LFA button)
    self.v_ego = 20.0
    self.driver = None  # (start, end, button) real press: reaches the camera and toggles openpilot
    self.camera_fresh = True
    self.ours = []

  def cs(self):
    pressed = self.driver is not None and self.driver[0] <= self.frame < self.driver[1]
    button = self.driver[2] if pressed else None
    return SimpleNamespace(
      cruise_buttons=[1 if button == "set" else 0], main_buttons=[1 if button == hs.MAIN else 0],
      lda_button=1 if button == hs.LFA else 0, driver_main_off=self.driver_main_off,
      cruise_info={"MainMode_ACC": int(self.camera.state[hs.MAIN])}, ccnc_161={"LFA_ICON": int(self.camera.state[hs.LFA])},
      ccnc_161_nanos=self.frame * NS_PER_FRAME if self.camera_fresh else 1,
      out=SimpleNamespace(standstill=self.standstill, gearShifter=self.gear, brakePressed=self.brake, steeringPressed=self.steer,
                          vEgo=self.v_ego, cruiseState=SimpleNamespace(available=self.available)))

  def run(self, seconds):
    for _ in range(int(seconds * 100)):
      self.frame += 1
      if self.driver is not None and self.frame == self.driver[0]:
        self.camera.press(self.frame, self.driver[2])
      self.camera.step(self.frame)
      CC = SimpleNamespace(enabled=self.enabled, latActive=self.lat_active, hudControl=SimpleNamespace(lateralOff=self.lateral_off))
      button = self.sync.update(self.frame, CC, self.cs(), self.frame * NS_PER_FRAME)
      if button is not None:
        self.ours.append((self.frame, button))
        self.camera.press(self.frame, button)
    return self

  def driver_press(self, button, toggle):
    self.driver = (self.frame + 1, self.frame + 11, button)
    self.run(0.05)
    toggle()
    self.run(0.1)

  def names(self):
    return [b for _, b in self.ours]


class StandbyCamera(FakeCamera):
  """The camera cruise after a brake: MAIN on, ACCMode 4 (standby). A SET press engages it 0.2 s later (rlog 000007ab)."""
  def __init__(self, acc_mode: int = 4, reacts_to_set=True, **kwargs):
    super().__init__(main=True, lfa=True, **kwargs)
    self.acc_mode = acc_mode
    self.reacts_to_set = reacts_to_set
    self.set_pending = []

  def press(self, frame, button):
    if button == hs.SET:
      if self.reacts_to_set:
        self.set_pending.append(frame + 20)
    else:
      super().press(frame, button)

  def step(self, frame):
    super().step(frame)
    if any(f <= frame for f in self.set_pending):
      self.set_pending = [f for f in self.set_pending if f > frame]
      if self.state[hs.MAIN]:
        self.acc_mode = 1
    if not self.state[hs.MAIN]:
      self.acc_mode = 0


class StandbyDrive(Drive):
  def cs(self):
    cs = super().cs()
    cs.cruise_info["ACCMode"] = self.camera.acc_mode
    return cs


class TestStockHdaSyncStandby(unittest.TestCase):
  def test_set_press_brings_camera_out_of_standby(self):
    d = StandbyDrive(always_on_lateral=True, camera=StandbyCamera())
    d.enabled = d.lat_active = True  # pedal resume engaged again after the brake, camera still in standby
    d.run(10)
    self.assertEqual(d.names(), [hs.SET])
    self.assertEqual(d.camera.acc_mode, 1)
    self.assertGreaterEqual(d.ours[0][0], int(hs.TARGET_STABLE_S * 100))

  def test_no_set_press_while_openpilot_cruise_off(self):
    # always-on lateral alone (after the brake): the camera standby is right, no SET
    d = StandbyDrive(always_on_lateral=True, camera=StandbyCamera())
    d.lat_active = True
    d.run(60)
    self.assertNotIn(hs.SET, d.names())

  def test_no_set_press_with_camera_main_off(self):
    # the camera MAIN off: MAIN first (the IONIQ 9 MAIN press engages the camera cruise), never SET
    d = StandbyDrive(camera=StandbyCamera())
    d.camera.state[hs.MAIN] = False
    d.camera.acc_mode = 0
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN])

  def test_no_set_press_when_camera_engaged(self):
    for acc_mode in (1, 2):  # engaged, overridden by the accelerator
      d = StandbyDrive(camera=StandbyCamera(acc_mode=acc_mode))
      d.enabled = d.lat_active = True
      d.run(60)
      self.assertEqual(d.ours, [], acc_mode)

  def test_set_press_limit_when_camera_never_reacts(self):
    d = StandbyDrive(camera=StandbyCamera(reacts_to_set=False))
    d.enabled = d.lat_active = True
    d.run(120)
    self.assertEqual(d.names(), [hs.SET] * (hs.MAX_TRIES * hs.MAX_ROUNDS))

  def test_no_set_press_while_driver_presses(self):
    d = StandbyDrive(camera=StandbyCamera(reacts_to_set=False))
    d.enabled = d.lat_active = True
    d.driver_press("set", lambda: None)  # a driver button: no press during it and DRIVER_HOLDOFF_S after
    assert d.driver is not None
    release = d.driver[1]
    d.run(10)
    self.assertTrue(d.ours)
    for frame, _ in d.ours:
      self.assertGreaterEqual(frame - release, int(hs.DRIVER_HOLDOFF_S * 100))

  def test_set_press_waits_for_speed(self):
    d = StandbyDrive(always_on_lateral=True, camera=StandbyCamera())
    d.v_ego = 0.0  # 000007b0: presses at standstill brought the "conditions not met" popup
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(d.ours, [])
    d.v_ego = 5.0
    d.run(2)
    self.assertEqual(d.names(), [hs.SET])


class TestStockHdaSync(unittest.TestCase):
  def test_engage_presses_main_then_lfa_once(self):
    d = Drive().run(2)
    self.assertEqual(d.ours, [])
    d.enabled = d.lat_active = True
    start = d.frame
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])
    self.assertEqual(d.ours[0][0] - start - 1, 50)  # after 0.5 s of mismatch (first frame is start + 1)
    self.assertGreaterEqual(d.ours[1][0] - d.ours[0][0], 150)  # one press at a time
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_lateral_only_presses_lfa_only(self):
    d = Drive(always_on_lateral=True)
    d.lat_active = True
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])

  def test_brake_cancel_keeps_camera_main_and_reengage_needs_no_press(self):
    # 000007b0 (11/29): pressing the camera MAIN off at each disengagement needed a MAIN on press at the next engagement,
    # which the camera ignored at low speed. Like carrot the camera MAIN stays on while the openpilot MAIN is on.
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.enabled = False  # brake: longitudinal off, always-on lateral stays
    d.run(10)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])
    d.enabled = True
    d.run(10)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_openpilot_main_off_turns_camera_main_off(self):
    d = Drive()
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.enabled = d.lat_active = False
    d.available = False  # the openpilot cruise MAIN went off without a driver MAIN press reaching the camera
    d.run(10)
    self.assertEqual(sorted(d.names()), sorted([hs.MAIN, hs.LFA]))
    self.assertFalse(d.camera.state[hs.MAIN] or d.camera.state[hs.LFA])

  def test_brake_cancel_without_always_on_lateral_turns_lfa_off(self):
    d = Drive()
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.enabled = d.lat_active = False
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])  # MAIN stays on while the openpilot MAIN is on (000007b0)
    self.assertTrue(d.camera.state[hs.MAIN])
    self.assertFalse(d.camera.state[hs.LFA])

  def test_brake_without_always_on_lateral_turns_lfa_off(self):
    d = Drive()
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.brake = True  # brake cancel without always-on lateral: openpilot longitudinal and lateral both end
    d.enabled = d.lat_active = False
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])  # MAIN stays on while the openpilot MAIN is on (000007b0)
    self.assertTrue(d.camera.state[hs.MAIN])
    self.assertFalse(d.camera.state[hs.LFA])

  def test_brake_with_always_on_lateral_keeps_lfa_on(self):
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.brake = True  # brake cancel: longitudinal ends, always-on lateral pauses while the brake is held
    d.enabled = d.lat_active = False
    d.run(5)
    d.brake = False
    d.lat_active = True
    d.run(10)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_lfa_off_with_long_constant(self):
    with mock.patch.object(hs, "LFA_OFF_WITH_LONG", True):
      d = Drive(always_on_lateral=True)
      d.enabled = d.lat_active = True
      d.run(10)
      d.ours.clear()
      d.enabled = False
      d.run(10)
      self.assertEqual(d.names(), [hs.LFA])  # MAIN stays on while the openpilot MAIN is on (000007b0)

  def test_main_on_and_set_wait_for_speed(self):
    # 000007b0: the camera ignored all 5 MAIN on presses at 0 to 5 km/h (3 "SMART CRUISE CONTROL CONDITIONS NOT MET"
    # popups) and followed every one at 16 km/h or more. carrot presses MAIN on only above 3 m/s.
    d = Drive()
    d.v_ego = 1.0
    d.enabled = True
    d.run(10)
    self.assertNotIn(hs.MAIN, d.names())
    self.assertFalse(d.camera.state[hs.MAIN])
    d.ours.clear()
    d.v_ego = hs.TURN_ON_MIN_SPEED + 0.5
    start = d.frame
    d.run(1)
    self.assertEqual(d.names(), [hs.MAIN])  # at once: the mismatch already lasted
    self.assertLessEqual(d.ours[0][0] - start, 2)
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_low_speed_presses_do_not_use_up_the_tries(self):
    d = Drive(camera=FakeCamera(reacts=False))
    d.v_ego = 0.0
    d.enabled = True
    d.run(120)
    self.assertNotIn(hs.MAIN, d.names())
    d.ours.clear()
    d.v_ego = 10.0
    d.run(10)
    self.assertEqual(d.names().count(hs.MAIN), hs.MAX_TRIES)

  def test_driver_real_presses_need_no_press(self):
    d = Drive().run(1)

    def on():
      d.enabled = d.lat_active = True
    d.driver_press(hs.MAIN, on)
    d.run(0.5)
    d.driver_press(hs.LFA, lambda: None)
    d.run(10)
    self.assertEqual(d.ours, [])

    def off():
      d.enabled = d.lat_active = False
      d.available = False  # CarState.driver_main_off: the driver MAIN press while engaged turns the openpilot MAIN off
    d.driver_press(hs.MAIN, off)
    d.driver_press(hs.LFA, lambda: None)
    d.run(10)
    self.assertEqual(d.ours, [])

  def test_no_press_while_driver_presses_and_holdoff(self):
    d = Drive()
    d.enabled = d.lat_active = True
    d.driver = (1, 100_000, "set")  # driver keeps a cruise button down
    d.run(5)
    self.assertEqual(d.ours, [])
    d.driver = (1, d.frame + 1, "set")
    end = d.frame + 1
    d.run(10)
    self.assertGreaterEqual(d.ours[0][0] - end, 100)

  def test_driver_press_during_mismatch_converges_without_double_press(self):
    d = Drive()
    d.enabled = d.lat_active = True
    d.run(10)  # camera MAIN and LFA on
    d.ours.clear()
    # driver turns openpilot lateral off with LFA: the real press also turns the camera LFA off -> nothing to do
    d.enabled = False
    d.lat_active = False
    d.driver_press(hs.LFA, lambda: None)
    d.run(10)
    self.assertEqual(d.ours, [])  # the camera MAIN stays on while the openpilot MAIN is on (000007b0)
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_slow_camera_gets_one_press(self):
    d = Drive(camera=FakeCamera(main_delay=120, lfa_delay=120))
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])

  def test_press_count_limit_when_camera_never_reacts(self):
    d = Drive(camera=FakeCamera(reacts=False))
    d.enabled = d.lat_active = True
    d.run(600)
    names = d.names()
    self.assertEqual(names.count(hs.MAIN), hs.MAX_TRIES * hs.MAX_ROUNDS)
    self.assertEqual(names.count(hs.LFA), hs.MAX_TRIES * hs.MAX_ROUNDS)
    frames = [f for f, b in d.ours if b == hs.MAIN]
    self.assertGreaterEqual(frames[hs.MAX_TRIES] - frames[hs.MAX_TRIES - 1], int(hs.BACKOFF_S * 100))

  def test_short_target_flaps_are_ignored(self):
    d = Drive()
    for _ in range(20):
      d.enabled = d.lat_active = True
      d.run(0.3)
      d.enabled = d.lat_active = False
      d.run(0.3)
    self.assertEqual(d.ours, [])

  def test_no_turn_on_press_in_park_or_reverse(self):
    for gear in (GearShifter.park, GearShifter.reverse):
      d = Drive()
      d.gear = gear
      d.enabled = d.lat_active = True
      d.run(10)
      self.assertEqual(d.ours, [])
      d.camera.state = {hs.MAIN: True, hs.LFA: True}
      d.enabled = d.lat_active = False
      d.available = False  # openpilot MAIN off
      d.run(10)
      self.assertEqual(d.names(), [hs.MAIN, hs.LFA])  # turning off is still allowed

  def test_standstill_keeps_lateral_target(self):
    d = Drive(always_on_lateral=True)
    d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.standstill = True
    d.lat_active = False  # always-on lateral pauses at standstill
    d.run(30)
    self.assertEqual(d.ours, [])

  def test_always_on_lateral_pauses_are_not_an_off(self):
    for pause in ("brake", "steer"):
      d = Drive(always_on_lateral=True)
      d.lat_active = True
      d.run(10)
      d.ours.clear()
      setattr(d, pause, True)
      d.lat_active = False  # always-on lateral pauses while braking or steering
      d.run(5)
      setattr(d, pause, False)
      d.run(1.5)  # comes back within LAT_OFF_HOLD_S
      d.lat_active = True
      d.run(10)
      self.assertEqual(d.ours, [], pause)

  def test_always_on_driver_lfa_off_needs_no_press(self):
    d = Drive(always_on_lateral=True)
    d.lat_active = True
    d.run(10)
    d.ours.clear()

    def off():
      d.lat_active = False
    d.driver_press(hs.LFA, off)  # the real press turns both openpilot lateral and the camera LFA off
    d.run(10)
    self.assertEqual(d.ours, [])

  def test_driver_main_on_while_openpilot_off_is_kept(self):
    # 000007b0 32.3 s and 106.8 s: the driver pressed MAIN on (openpilot MAIN on, not engaged) and the sync pressed it off
    # again 1.6 s later. The driver MAIN stays; a camera LFA the driver turned on while openpilot does not steer still
    # goes off again.
    d = Drive().run(2)
    d.driver_press(hs.MAIN, lambda: None)  # driver turns the camera MAIN on, openpilot stays off
    d.run(0.5)
    d.driver_press(hs.LFA, lambda: None)  # and the camera LFA
    release = d.driver[1]
    d.run(60)
    self.assertEqual(d.names(), [hs.LFA])
    hold = int((hs.DRIVER_HOLDOFF_S + hs.TARGET_STABLE_S) * 100) - 1
    self.assertGreaterEqual(d.ours[0][0] - release, hold)
    self.assertTrue(d.camera.state[hs.MAIN])
    self.assertFalse(d.camera.state[hs.LFA])
    d.ours.clear()
    d.enabled = d.lat_active = True  # openpilot engages: the camera LFA follows again
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_camera_main_on_with_openpilot_main_off_is_turned_off(self):
    # the driver MAIN press while engaged at low speed (camera MAIN still off): CarState.driver_main_off turns the openpilot
    # MAIN off, the real press turns the camera MAIN on: pressed off again after the driver holdoff
    d = Drive()
    d.v_ego = 1.0
    d.enabled = True
    d.run(5)
    self.assertNotIn(hs.MAIN, d.names())
    d.ours.clear()

    def off():
      d.enabled = False
      d.available = False
    d.driver_press(hs.MAIN, off)
    assert d.driver is not None
    release = d.driver[1]
    d.run(10)
    mains = [f for f, b in d.ours if b == hs.MAIN]
    self.assertEqual(len(mains), 1)
    self.assertGreaterEqual(mains[0] - release, int((hs.DRIVER_HOLDOFF_S + hs.TARGET_STABLE_S) * 100) - 1)
    self.assertFalse(d.camera.state[hs.MAIN])

  def test_driver_keeps_turning_camera_on_while_openpilot_off_is_bounded(self):
    d = Drive().run(2)
    d.available = False  # openpilot MAIN off
    releases = []
    for _ in range(40):
      if not d.camera.state[hs.MAIN]:
        d.driver_press(hs.MAIN, lambda: None)  # the driver turns the camera MAIN on again every time
        releases.append(d.driver[1])
      d.run(3)
    self.assertEqual(d.names(), [hs.MAIN] * (hs.MAX_TRIES * hs.MAX_ROUNDS))
    self.assertTrue(d.camera.state[hs.MAIN])  # after the limit the driver choice stays
    self.assertEqual(len(releases), hs.MAX_TRIES * hs.MAX_ROUNDS + 1)
    for frame, _ in d.ours:
      self.assertFalse(any(0 <= frame - r < hs.DRIVER_HOLDOFF_S * 100 for r in releases))
    frames = [f for f, _ in d.ours]
    self.assertGreaterEqual(frames[hs.MAX_TRIES] - frames[hs.MAX_TRIES - 1], int(hs.BACKOFF_S * 100))

  def test_driver_lfa_off_while_cruise_steers_is_pressed_on_again(self):
    # rlog 000007ab: a driver LFA press with openpilot engaged turned always-on lateral and the camera LFA off while cruise
    # kept steering, and the camera left the cluster HDA, LCA icons and surrounding cars off. The camera LFA follows
    # openpilot lateral: pressed on again once after the driver holdoff.
    d = Drive()
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.driver_press(hs.LFA, lambda: None)  # driver turns the camera LFA off, openpilot keeps steering
    assert d.driver is not None
    release = d.driver[1]
    d.run(60)
    self.assertEqual(d.names(), [hs.LFA])
    self.assertTrue(d.camera.state[hs.LFA])
    self.assertGreaterEqual(d.ours[0][0] - release, int((hs.DRIVER_HOLDOFF_S + hs.TARGET_STABLE_S) * 100) - 1)

  def test_driver_main_choice_while_openpilot_on_is_kept(self):
    # MAIN stays the driver choice (CarState.driver_main_off then makes cruise unavailable, so openpilot disengages)
    d = Drive()
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.driver_press(hs.MAIN, lambda: None)
    d.run(60)
    self.assertEqual(d.ours, [])
    self.assertFalse(d.camera.state[hs.MAIN])

  def test_driver_lfa_off_while_always_on_alone_turns_both_off(self):
    # always-on lateral alone: the LFA press turns openpilot lateral off too, nothing to press
    d = Drive(always_on_lateral=True)
    d.lat_active = True
    d.run(10)
    d.ours.clear()

    def off():
      d.lat_active = False
    d.driver_press(hs.LFA, off)
    d.run(60)
    self.assertEqual(d.ours, [])
    self.assertFalse(d.camera.state[hs.LFA])

  def test_other_cruise_buttons_do_not_stop_the_sync(self):
    d = Drive(camera=FakeCamera(reacts=False))
    d.enabled = d.lat_active = True
    d.run(0.3)
    d.driver_press("set", lambda: None)  # speed button while engaged, camera still off
    d.run(10)
    self.assertEqual(d.names()[:2], [hs.MAIN, hs.LFA])

  def test_lateral_off_without_pause_after_hold(self):
    d = Drive(always_on_lateral=True)
    d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.lat_active = False
    d.run(hs.LAT_OFF_HOLD_S + hs.TARGET_STABLE_S - 0.05)
    self.assertEqual(d.ours, [])
    d.run(1)
    self.assertEqual(d.names(), [hs.LFA])

  def test_stale_camera_no_press(self):
    d = Drive()
    d.camera_fresh = False
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(d.ours, [])


def ioniq9_cp(long=True, alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC):
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), [], long, False, False)
  CP.alternativeExperience = alt_exp
  return CP


class TestStockHdaSyncGate(unittest.TestCase):
  def test_enabled_only_with_flag_and_angle_long(self):
    self.assertTrue(hs.stock_hda_sync_enabled(ioniq9_cp()))
    self.assertFalse(hs.stock_hda_sync_enabled(ioniq9_cp(alt_exp=0)))
    self.assertFalse(hs.stock_hda_sync_enabled(ioniq9_cp(alt_exp=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)))
    self.assertFalse(hs.stock_hda_sync_enabled(ioniq9_cp(long=False)))

  def test_other_hyundai_canfd_configs_unchanged(self):
    for platform in CAR:
      if not platform.config.flags & HyundaiFlags.CANFD:
        continue
      CP = CarInterface.get_params(platform, gen_empty_fingerprint(), [], True, False, False)
      CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
      if not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
        self.assertFalse(hs.stock_hda_sync_enabled(CP), platform)

  def test_press_message(self):
    CP = ioniq9_cp()
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    for button, main in ((hs.MAIN, 1), (hs.LFA, 0)):
      addr, dat, bus = hs.create_stock_hda_button(packer, CAN, 15 + 1, button)
      self.assertEqual((addr, bus), (0x1CF, CAN.CAM))
      self.assertEqual(dat[2], 0x08 if main else 0x80)
      self.assertEqual(dat[3], 0x20)
      self.assertEqual(bytes(dat[4:8]), bytes(4))
      self.assertEqual(dat[1] >> 4, 0)  # counter wraps


class TestStockHdaSyncCarController(unittest.TestCase):
  def _drive(self, alt_exp, frames=300):
    from opendbc.car.hyundai.carcontroller import CarController
    from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                                 True, False, False)
    controller = CarController(DBC[CP.carFingerprint], CP)
    CP.alternativeExperience = alt_exp  # card sets the flags after the controller exists
    CS = SimpleNamespace(
      out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, standstill=False, gearShifter=GearShifter.drive),
      lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
      cruise_info={"COUNTER": 0x20, "MainMode_ACC": 0}, ccnc_161={"LFA_ICON": 0}, ccnc_161_nanos=5_000_000_000,
      cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6)
    hud_control = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0, leadVisible=False, navigationActive=False,
                                  leftLaneLineSeen=False, rightLaneLineSeen=False, leftLaneChangeAvailable=False,
                                  rightLaneChangeAvailable=False)
    CC = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
    sent = []
    for frame in range(frames):
      controller.frame = frame
      for address, dat, bus in controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC, CS.ccnc_161_nanos):
        if address == 0x1CF:
          sent.append((frame, bus, bytes(dat)))
    return controller, sent

  def test_carcontroller_presses_only_with_flag(self):
    controller, sent = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
    # kova_hdasync_1201: the button every frame for the press time (MAIN 3 x 20 ms, LFA 10 x 20 ms), then RELEASE_FRAMES idle
    # frames; panda puts the button into the driver frames. MAIN, then LFA KEEP_PRESS_GAP_S later (the camera never reacts)
    main_n, lfa_n = hs.PRESS_COPIES * hs.PRESS_INTERVAL_FRAMES, hs.LFA_PRESS_COPIES * hs.PRESS_INTERVAL_FRAMES
    self.assertEqual({bus for _, bus, _ in sent}, {controller.CAN.CAM})
    self.assertEqual(sorted({(dat[2], dat[1] >> 4) for _, _, dat in sent}), [(0x00, 7), (0x08, 7), (0x80, 7)])
    self.assertEqual(sorted({frame for frame, _, _ in sent})[0], 50)
    lfa = 50 + int((hs.KEEP_PRESS_GAP_S if hs.KEEP_CAMERA_HDA else hs.VERIFY_S) * 100)
    main_frames = [(50 + k, 0x08) for k in range(main_n)] + [(50 + main_n + k, 0) for k in range(hs.RELEASE_FRAMES)]
    lfa_frames = [(lfa + k, 0x80) for k in range(lfa_n)] + [(lfa + lfa_n + k, 0) for k in range(hs.RELEASE_FRAMES)]
    self.assertEqual([(frame, dat[2]) for frame, _, dat in sent if frame < lfa + lfa_n + hs.RELEASE_FRAMES], main_frames + lfa_frames)
    controller, _ = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, frames=2)
    self.assertTrue(controller.stock_hda_sync.always_on_lateral)  # read at the first frame, after card set the flags
    _, sent = self._drive(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(sent, [])
    _, sent = self._drive(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME)
    self.assertEqual(sent, [])


class TestStockHdaPressCopies(unittest.TestCase):
  """A press is PRESS_COPIES copies PRESS_INTERVAL_FRAMES apart, like a driver press (mainpress 11/29)."""

  @staticmethod
  def _cs(button=None):
    return SimpleNamespace(cruise_buttons=[1 if button == "set" else 0], main_buttons=[1 if button == hs.MAIN else 0],
                           lda_button=1 if button == hs.LFA else 0)

  def _copies(self, frames=20, driver_at=None):
    sync = hs.StockHdaSync(None, False)
    sync.press.start(100, hs.MAIN)
    out = []
    for frame in range(100, 100 + frames):
      button = sync.press_copy(frame, self._cs("set" if frame == driver_at else None))
      if button is not None:
        out.append((frame, button))
    return out

  def test_copies_like_driver_press(self):
    self.assertEqual(hs.PRESS_COPIES, 3)
    self.assertEqual(hs.PRESS_INTERVAL_FRAMES, 2)
    # kova_hdasync_1201: the button every frame for the press time (3 x 20 ms), then RELEASE_FRAMES idle frames
    self.assertEqual(self._copies(), [(100 + k, hs.MAIN) for k in range(6)] + [(106 + k, hs.IDLE) for k in range(hs.RELEASE_FRAMES)])

  def test_driver_button_cancels_copies(self):
    self.assertEqual(self._copies(driver_at=101), [(100, hs.MAIN)])
    self.assertEqual(self._copies(driver_at=103), [(100, hs.MAIN), (101, hs.MAIN), (102, hs.MAIN)])
    self.assertEqual(self._copies(driver_at=100), [])

  def test_no_copy_without_press(self):
    sync = hs.StockHdaSync(None, False)
    self.assertIsNone(sync.press_copy(0, self._cs()))

  def test_press_starts_copies(self):
    d = Drive()
    d.enabled = True
    d.run(1.0)
    self.assertEqual(len(d.ours), 1)
    frame = d.ours[0][0]
    self.assertEqual((d.sync.press.frame, d.sync.press.button, d.sync.press.canceled), (frame, hs.MAIN, False))

  def test_button_copy_any_signal(self):
    CP = ioniq9_cp()
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self.assertEqual(hs.create_stock_hda_button(packer, CAN, 3, hs.LFA), hs.create_button_copy(packer, CAN, 3, "LDA_BTN"))
    addr, dat, bus = hs.create_button_copy(packer, CAN, 3, "CRUISE_BUTTONS", 2)
    self.assertEqual((addr, bus, dat[2], dat[3], dat[1] >> 4), (0x1CF, CAN.CAM, 0x02, 0x20, 3))
    press = hs.ButtonPress()
    press.start(10, "set")
    self.assertEqual([f for f in range(10, 20) if press.copy(f, False) == "set"], [10, 12, 14])

  def test_button_copy_checksum_like_driver_frames(self):
    # KOVA kova_surround_1130: driver frames from rlog 000007b5 (2026-11-30): idle counter 0, LFA counters 1 and 14, MAIN
    # counter 12; our copy with the same counter and button is the same frame
    CP = ioniq9_cp()
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    for counter, button, frame in ((1, hs.LFA, "4f10802000000000"), (14, hs.LFA, "e6e0802000000000"),
                                   (12, hs.MAIN, "23c0082000000000"), (13, hs.MAIN, "9ad0082000000000")):
      addr, dat, bus = hs.create_stock_hda_button(packer, CAN, counter, button)
      self.assertEqual(dat, bytes.fromhex(frame), (counter, button))
    for frame in ("5600002000000000", "f600802000000000", "9920802000000000", "2030802000000000", "4ce0082000000000"):
      dat = bytes.fromhex(frame)
      self.assertEqual(hs.cruise_buttons_checksum(dat), dat[0], frame)
    addr, dat, bus = hs.create_button_copy(packer, CAN, 3, "CRUISE_BUTTONS", 2)
    self.assertEqual(dat[0], hs.cruise_buttons_checksum(dat))

  def test_counter_follows_driver(self):
    # the driver counter runs 0 to 14 (rlogs 7a4/7a5): the copy after 14 has counter 0
    self.assertEqual([hs.next_button_counter(c) for c in range(15)], list(range(1, 15)) + [0])


if __name__ == "__main__":
  unittest.main()
