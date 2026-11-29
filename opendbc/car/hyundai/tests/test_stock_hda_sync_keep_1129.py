"""KOVA keep the camera in HDA (kova_clustate_1129 step 2, janpoo 11/29 22:17 and 22:43):

- while the openpilot cruise MAIN is on or openpilot steers, the camera MAIN and LFA are kept on (whatever the engagement,
  a brake or the driver LFA off), a driver MAIN or LFA press that reached the camera is pressed back with a new budget;
- with the openpilot MAIN off and no steering nothing is kept (camera MAIN and LFA off);
- no SET press towards the camera any more;
- the cluster copy draws the openpilot state, also the HDA icon while panda allows controls.

KOVA: 콤마가 MAIN 켜짐이거나 조향 중이면 카메라 MAIN·LFA를 계속 켜 둠(주변 차·뒤 칸), 계기판은 콤마 상태대로(HDA 아이콘도),
카메라 SET은 안 누름."""
import unittest
from unittest import mock

from opendbc.car.hyundai import hyundaicanfd, stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car
from opendbc.car.hyundai.tests.test_hyundai_cluster_states_1129 import cc
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive, StandbyCamera, StandbyDrive
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
STOCK_STANDBY = {**STOCK_MAIN_OFF, "SETSPEED": 1, "SETSPEED_HUD": 1, "DISTANCE_CAR": 1, "DISTANCE_LEAD": 1, "HDA_ICON": 1, "LFA_ICON": 1}


class TestKeepCamera(unittest.TestCase):
  """KEEP_CAMERA_HDA on (off by default until panda allows a longer LFA press, see the constant)."""
  def setUp(self):
    patcher = mock.patch.object(hs, "KEEP_CAMERA_HDA", True)
    patcher.start()
    self.addCleanup(patcher.stop)

  def test_constants(self):
    self.assertTrue(hs.KEEP_CAMERA_HDA)  # patched on in this class
    self.assertFalse(hs.PRESS_SET)

  def test_main_on_keeps_camera_on_without_engagement(self):
    d = Drive(always_on_lateral=True)
    d.run(10)  # openpilot MAIN on (available), not engaged, no steering
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])
    self.assertTrue(d.sync.keep_camera)

  def test_brake_and_engagements_keep_it_on(self):
    d = Drive(always_on_lateral=False)
    d.run(10)
    d.ours.clear()
    for enabled in (True, False, True, False):  # engage, brake, engage, brake
      d.enabled = d.lat_active = enabled
      d.run(5)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_driver_lfa_off_is_pressed_back_on(self):
    # the cluster hides LFA (hudControl.lateralOff), the camera keeps LFA for its cells
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()

    def off():
      d.lat_active = False
    d.driver_press(hs.LFA, off)  # the real press turns the camera LFA off 0.3 s later
    d.run(5)
    self.assertEqual(d.names(), [hs.LFA])
    self.assertTrue(d.camera.state[hs.LFA])
    driver = d.driver
    assert driver is not None
    self.assertGreaterEqual(d.ours[0][0] - driver[1], int(hs.DRIVER_HOLDOFF_S * 100) - 1)

  def test_every_driver_press_gets_a_new_budget(self):
    d = Drive(always_on_lateral=True)
    d.run(10)
    d.ours.clear()
    for _ in range(8):  # more driver presses than MAX_TRIES * MAX_ROUNDS
      d.driver_press(hs.LFA, lambda: None)
      d.run(5)
    self.assertEqual(d.names(), [hs.LFA] * 8)
    self.assertTrue(d.camera.state[hs.LFA])

  def test_camera_that_never_reacts_is_bounded_per_driver_press(self):
    d = Drive(always_on_lateral=True)
    d.run(10)
    d.ours.clear()
    d.camera.reacts = False
    d.camera.state[hs.LFA] = False  # e.g. the camera dropped LFA by itself
    d.run(120)
    self.assertLessEqual(len(d.ours), hs.MAX_TRIES * hs.MAX_ROUNDS)

  def test_driver_main_off_without_steering_turns_camera_off(self):
    d = Drive(always_on_lateral=True)
    d.run(10)
    d.ours.clear()

    def off():
      d.available = False
    d.driver_press(hs.MAIN, off)  # the real press turns the camera MAIN off
    d.run(10)
    self.assertFalse(d.sync.keep_camera)
    self.assertEqual(d.names(), [hs.LFA])  # LFA off too: nothing is kept
    self.assertFalse(d.camera.state[hs.MAIN] or d.camera.state[hs.LFA])

  def test_driver_main_off_while_steering_keeps_camera_on(self):
    d = Drive(always_on_lateral=True)
    d.lat_active = True
    d.run(10)
    d.ours.clear()

    def off():
      d.available = False
    d.driver_press(hs.MAIN, off)
    d.run(10)
    self.assertTrue(d.sync.keep_camera)
    self.assertEqual(d.names(), [hs.MAIN])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_no_main_on_press_at_low_speed(self):
    d = Drive(always_on_lateral=True)
    d.v_ego = 2.0
    d.run(10)
    self.assertNotIn(hs.MAIN, d.names())

  def test_no_set_press(self):
    d = StandbyDrive(camera=StandbyCamera())
    d.enabled = d.lat_active = True
    d.run(60)
    self.assertNotIn(hs.SET, d.names())


class TestDefaults(unittest.TestCase):
  def test_defaults(self):
    # our 3-copy LFA press is ignored by the camera (000007b0 19 of 19), the driver press is 8 to 11 frames (000007ab 8 of 8)
    self.assertFalse(hs.KEEP_CAMERA_HDA)
    self.assertFalse(hs.PRESS_SET)

  def test_default_follows_the_engagement(self):
    d = Drive(always_on_lateral=True)
    d.run(10)  # openpilot MAIN on, not engaged, no steering: nothing pressed, nothing kept
    self.assertEqual(d.ours, [])
    self.assertFalse(d.sync.keep_camera)


class TestKeepCluster(unittest.TestCase):
  def _copy(self, CC, available=True, stock=STOCK_STANDBY):
    car = Car(alt_exp=SYNC)
    car.camera_main = 1
    car.step()
    if not available:
      car.press_main()  # the driver MAIN off
      assert car.CS is not None
      self.assertFalse(car.CS.cruiseState.available)
    car.copy(CC, stock)  # the sync exists from the first frame, keep_camera from its first update
    return car.copy(CC, stock)

  def test_engaged_green_hda(self):
    copy = self._copy(cc(True, True))
    self.assertEqual(copy["HDA_ICON"], hyundaicanfd.CCNC_HDA_ICON_ACTIVE)

  def test_ready_with_steering_gray_hda(self):
    copy = self._copy(cc(False, True))
    self.assertEqual(copy["HDA_ICON"], hyundaicanfd.CCNC_HDA_ICON_READY)
    self.assertEqual((copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"]), (1, 1, 1))

  def test_ready_without_authority_keeps_stock_hda(self):
    # panda passes only the cruise display bits without control authority: the camera's own HDA (gray in standby) stays
    copy = self._copy(cc(False, False))
    self.assertEqual(copy["HDA_ICON"], STOCK_STANDBY["HDA_ICON"])
    for name in ("SETSPEED", "SETSPEED_HUD", "DISTANCE_CAR", "NAV_ICON", "LFA_ICON"):
      self.assertLessEqual(copy[name], 1, name)

  def test_main_off_with_steering_hides_cruise_hda_and_lead(self):
    with mock.patch.object(hs, "KEEP_CAMERA_HDA", True):
      copy = self._copy(cc(False, True), available=False)
    self.assertEqual((copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"], copy["NAV_ICON"]), (0, 0, 0, 0))
    self.assertEqual((copy["HDA_ICON"], copy["DISTANCE_LEAD"], copy["DISTANCE"]), (0, 0, STOCK_STANDBY["DISTANCE"]))
    self.assertEqual(copy["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_ACTIVE)

  def test_main_off_without_steering_draws_nothing(self):
    for keep in (False, True):
      with mock.patch.object(hs, "KEEP_CAMERA_HDA", keep):
        self.assertIsNone(self._copy(cc(False, False), available=False), keep)

  def test_lfa_off_by_driver_hidden_with_camera_lfa_kept(self):
    copy = self._copy(cc(True, False, lateral_off=True))
    self.assertEqual(copy["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_HIDDEN)
    self.assertEqual(copy["HDA_ICON"], hyundaicanfd.CCNC_HDA_ICON_ACTIVE)


if __name__ == "__main__":
  unittest.main()
