"""KOVA keep the camera in HDA (kova_clustate_1129 step 2, janpoo 11/29 22:17 and 22:43):

- while the sync runs (openpilot onroad, openpilot longitudinal; since kova_camhda_1129, janpoo 11/29 23:33 also with the
  openpilot MAIN off), the camera MAIN and LFA are kept on (whatever the engagement, a brake or the driver LFA off), a driver
  MAIN or LFA press that reached the camera is pressed back with a new budget, a new engagement re-arms the budget;
- an LFA press has LFA_PRESS_COPIES (10) copies like a driver LFA press (panda allows them with openpilot longitudinal);
- no SET press towards the camera any more;
- the cluster copy draws the openpilot state, also the HDA icon while panda allows controls; without control authority it
  hides the camera HDA icon and lead (kova_camhda_1129).

KOVA: 콤마가 MAIN 켜짐이거나 조향 중이면 카메라 MAIN·LFA를 계속 켜 둠(주변 차·뒤 칸), 계기판은 콤마 상태대로(HDA 아이콘도),
카메라 SET은 안 누름."""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car.hyundai import hyundaicanfd, stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car
from opendbc.car.hyundai.tests.test_hyundai_cluster_states_1129 import cc
from opendbc.car.hyundai.stock_auto_cruise import StockAutoCruise
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive, StandbyCamera, StandbyDrive
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
STOCK_STANDBY = {**STOCK_MAIN_OFF, "SETSPEED": 1, "SETSPEED_HUD": 1, "DISTANCE_CAR": 1, "DISTANCE_LEAD": 1, "HDA_ICON": 1, "LFA_ICON": 1}


class TestKeepCamera(unittest.TestCase):
  """KEEP_CAMERA_HDA on (the default since kova_camhda_1129). kova_lfapress_1202: these pin the LFA target with
  LFA_ONLY_ENGAGED off (kept whenever the sync runs, a new budget per driver press); the default (LFA only with openpilot cruise
  engaged) is pinned in test_stock_hda_sync_lfapress_1202.py."""
  # kova_hdaset_1202: also with CAMERA_SET_KEEP and MAIN_ONLY_ENGAGED off (the MAIN kept without engagement, no SET); the
  # default is pinned in test_stock_hda_sync_hdaset_1202.py
  def setUp(self):
    for name, value in (("KEEP_CAMERA_HDA", True), ("LFA_ONLY_ENGAGED", False), ("CAMERA_SET_KEEP", False),
                        ("MAIN_ONLY_ENGAGED", False)):
      patcher = mock.patch.object(hs, name, value)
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

  def test_driver_lfa_off_stays_off(self):
    # kova_txfix_1202 (janpoo 12/02 05:16, plan 1B): the driver turned the steering off with LFA (hudControl.lateralOff, the
    # cluster hides LFA): the camera LFA his press turned off is not pressed back on; his next LFA press turns both on again
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()

    def off():
      d.lat_active = False
      d.lateral_off = True
    d.driver_press(hs.LFA, off)  # the real press turns the camera LFA off 0.3 s later
    d.run(10)
    self.assertEqual(d.ours, [])
    self.assertFalse(d.camera.state[hs.LFA])

    def on():
      d.lat_active = True
      d.lateral_off = False
    d.driver_press(hs.LFA, on)
    d.run(10)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.LFA])

  def test_driver_lfa_off_until_new_engagement(self):
    # a new cruise engagement turns the steering on again (kovapilot always_lateral_runtime.py): then the camera LFA too
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()

    def off():
      d.lat_active = False
      d.lateral_off = True
    d.driver_press(hs.LFA, off)
    d.enabled = False  # a brake: still off
    d.run(10)
    self.assertEqual(d.ours, [])
    d.enabled = d.lat_active = True
    d.lateral_off = False
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])
    self.assertTrue(d.camera.state[hs.LFA])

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

  def test_driver_lfa_press_that_leaves_steering_on_is_pressed_back(self):
    # a driver LFA press that did not turn the openpilot steering off (hudControl.lateralOff stays off) still reached the
    # camera: pressed back on DRIVER_HOLDOFF_S after it
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    d.ours.clear()
    d.driver_press(hs.LFA, lambda: None)
    d.run(5)
    self.assertEqual(d.names(), [hs.LFA])
    self.assertTrue(d.camera.state[hs.LFA])
    driver = d.driver
    assert driver is not None
    self.assertGreaterEqual(d.ours[0][0] - driver[1], int(hs.DRIVER_HOLDOFF_S * 100) - 1)

  def test_driver_main_off_stays_off(self):
    # kova_txfix_1202 (plan 1B, cruise rule 4): the driver MAIN off (CarState.driver_main_off) is his choice: the camera MAIN his
    # press turned off is not pressed back on (before: 1.5 s later, rlog 000007c8 4 of 4); his next MAIN press turns both on
    for lat_active in (False, True):
      d = Drive(always_on_lateral=True)
      d.lat_active = lat_active
      d.run(10)
      d.ours.clear()

      def off(d=d):
        d.available = False
        d.driver_main_off = True
      d.driver_press(hs.MAIN, off)  # the real press turns the camera MAIN off
      d.run(10)
      self.assertTrue(d.sync.keep_camera)
      self.assertEqual(d.ours, [], lat_active)
      self.assertFalse(d.camera.state[hs.MAIN])
      self.assertTrue(d.camera.state[hs.LFA])

      def on(d=d):
        d.available = True
        d.driver_main_off = False
      d.driver_press(hs.MAIN, on)
      d.run(10)
      self.assertEqual(d.ours, [], lat_active)
      self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])

  def test_camera_main_dropped_without_driver_is_pressed_back(self):
    # the camera MAIN went off without a driver MAIN off (openpilot MAIN still on): pressed back on as before
    d = Drive(always_on_lateral=True)
    d.run(10)
    d.ours.clear()
    d.driver_press(hs.MAIN, lambda: None)
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN])
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_no_main_on_press_at_low_speed(self):
    d = Drive(always_on_lateral=True)
    d.v_ego = 2.0
    d.run(10)
    self.assertNotIn(hs.MAIN, d.names())

  def test_no_set_press(self):
    # kova_hdasync_1201 (janpoo 12/01 20:53): SET in the camera standby is on again with the STANDBY_SET switch
    # (test_stock_hda_sync_hdasync_1201.py); with the switch off nothing presses SET, as decided 11/29 22:43
    with mock.patch.object(hs, "STANDBY_SET", False):
      d = StandbyDrive(camera=StandbyCamera())
    d.enabled = d.lat_active = True
    d.run(60)
    self.assertNotIn(hs.SET, d.names())


class TestDefaults(unittest.TestCase):
  def test_defaults(self):
    # kova_camhda_1129: our 3-copy LFA press was ignored by the camera (000007b0 19 of 19), the driver press is 8 to 11 frames
    # (000007ab 8 of 8): the LFA press is 10 copies now and the camera is kept in HDA
    self.assertTrue(hs.KEEP_CAMERA_HDA)
    self.assertFalse(hs.PRESS_SET)
    self.assertEqual((hs.PRESS_COPIES, hs.LFA_PRESS_COPIES), (3, 10))

  def test_default_keeps_the_camera(self):
    d = Drive(always_on_lateral=True)
    d.run(10)  # openpilot MAIN on, not engaged, no steering
    # kova_lfapress_1202 (janpoo 12/02 07:04): the camera LFA only once openpilot cruise is engaged; kova_hdaset_1202 (janpoo
    # 12/02 10:27): the camera MAIN too (MAIN_ONLY_ENGAGED)
    self.assertEqual(d.names(), [])
    self.assertTrue(d.sync.keep_camera)
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])


class TestLfaPressCopies(unittest.TestCase):
  """kova_camhda_1129: an LFA press is LFA_PRESS_COPIES copies 20 ms apart (0.2 s) like a driver LFA press; MAIN keeps 3."""
  @staticmethod
  def _cs(driver=False):
    return SimpleNamespace(cruise_buttons=[0], main_buttons=[0], lda_button=1 if driver else 0)

  def _copies(self, press, button, driver_at=None):
    press.start(100, button)
    return [f for f in range(100, 140) if press.copy(f, f == driver_at) == button]

  def test_lfa_ten_copies_main_three(self):
    sync = hs.StockHdaSync(None, False)
    # kova_hdasync_1201: the button every frame for the press time (10 or 3 x 20 ms), panda puts it into the driver frames
    self.assertEqual(self._copies(sync.press, hs.LFA), list(range(100, 120)))
    self.assertEqual(self._copies(sync.press, hs.MAIN), list(range(100, 106)))
    self.assertEqual(self._copies(sync.press, hs.SET), list(range(100, 106)))

  def test_driver_cancels_lfa_copies(self):
    sync = hs.StockHdaSync(None, False)
    self.assertEqual(self._copies(sync.press, hs.LFA, driver_at=107), [100, 101, 102, 103, 104, 105, 106])

  def test_auto_cruise_keeps_three(self):
    # stock longitudinal (panda allows 3 there)
    self.assertEqual(StockAutoCruise().press.copies(hs.LFA), hs.PRESS_COPIES)
    self.assertEqual(self._copies(hs.ButtonPress(), hs.LFA), [100, 102, 104])

  def test_drive_sends_ten_lfa_copies(self):
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True  # kova_lfapress_1202: the LFA is pressed with openpilot cruise engaged
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])
    lfa_frame = [f for f, name, _ in d.sync.presses if name == hs.LFA][0]
    self.assertEqual(d.sync.press.copies(hs.LFA), 10)
    self.assertEqual(d.sync.press.frame, lfa_frame)


class TestEngagementRearms(unittest.TestCase):
  def test_new_engagement_rearms_a_camera_that_ignored(self):
    d = Drive(always_on_lateral=False)
    d.camera.reacts = False
    d.run(120)  # the camera ignores every press: at most MAX_TRIES * MAX_ROUNDS per button
    tried = len(d.ours)
    self.assertLessEqual(tried, 2 * hs.MAX_TRIES * hs.MAX_ROUNDS)
    d.run(30)
    self.assertEqual(len(d.ours), tried)  # spent
    d.camera.reacts = True
    d.enabled = d.lat_active = True  # a new engagement
    d.run(10)
    self.assertGreater(len(d.ours), tried)
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])
    count = len(d.ours)
    d.run(10)  # staying engaged does not re-arm again
    self.assertEqual(len(d.ours), count)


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

  def test_ready_without_authority_gray_hda_hides_lead(self):
    # kova_camhda_1129 (janpoo 23:33): without control authority the camera's own lead is hidden (panda lets such a copy
    # only clear it); the cruise display is gray. kova_standby_1130 (janpoo 11/30 05:58): the HDA icon is gray there too
    # (before: hidden without control authority, so it changed with always-on steering, 000007b2).
    for stock in (STOCK_STANDBY, {**STOCK_STANDBY, "HDA_ICON": 2, "DISTANCE_LEAD": 2, "DISTANCE_SPACING": 1}):
      copy = self._copy(cc(False, False), stock=stock)
      self.assertEqual((copy["HDA_ICON"], copy["DISTANCE_LEAD"], copy["DISTANCE_SPACING"]),
                       (hyundaicanfd.CCNC_HDA_ICON_READY, 0, 0))
      for name in ("SETSPEED", "SETSPEED_HUD", "DISTANCE_CAR", "NAV_ICON", "LFA_ICON"):
        self.assertLessEqual(copy[name], 1, name)

  def test_ready_with_steering_hides_camera_lead(self):
    # the kept camera cruise draws its own followed lead: hidden until openpilot cruise is engaged
    copy = self._copy(cc(False, True), stock={**STOCK_STANDBY, "DISTANCE_LEAD": 2, "DISTANCE_SPACING": 1})
    self.assertEqual((copy["DISTANCE_LEAD"], copy["DISTANCE_SPACING"]), (0, 0))
    engaged = self._copy(cc(True, True), stock={**STOCK_STANDBY, "DISTANCE_LEAD": 2, "DISTANCE_SPACING": 1})
    self.assertEqual(engaged["DISTANCE_LEAD"], 2)

  def test_main_off_with_steering_hides_cruise_hda_and_lead(self):
    with mock.patch.object(hs, "KEEP_CAMERA_HDA", True):
      copy = self._copy(cc(False, True), available=False)
    self.assertEqual((copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"], copy["NAV_ICON"]), (0, 0, 0, 0))
    self.assertEqual((copy["HDA_ICON"], copy["DISTANCE_LEAD"], copy["DISTANCE"]), (0, 0, STOCK_STANDBY["DISTANCE"]))
    self.assertEqual(copy["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_ACTIVE)

  def test_main_off_without_steering(self):
    # kept camera (default): the copy hides the cruise, HDA, LFA and lead icons; without the kept camera nothing is drawn
    copy = self._copy(cc(False, False), available=False)
    self.assertEqual((copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"], copy["NAV_ICON"], copy["LFA_ICON"]),
                     (0, 0, 0, 0, 0))
    self.assertEqual((copy["HDA_ICON"], copy["DISTANCE_LEAD"], copy["DISTANCE_SPACING"]), (0, 0, 0))
    with mock.patch.object(hs, "KEEP_CAMERA_HDA", False):
      self.assertIsNone(self._copy(cc(False, False), available=False))

  def test_lfa_off_by_driver_hidden_with_camera_lfa_kept(self):
    copy = self._copy(cc(True, False, lateral_off=True))
    self.assertEqual(copy["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_HIDDEN)
    self.assertEqual(copy["HDA_ICON"], hyundaicanfd.CCNC_HDA_ICON_ACTIVE)


if __name__ == "__main__":
  unittest.main()
