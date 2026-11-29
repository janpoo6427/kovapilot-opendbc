"""KOVA cluster three states (kova_clustate_1129, janpoo 11/29 22:06 "active 상태와 enable 상태를 나누면 될 거야"):

- cruise: engaged = engaged icons, openpilot cruise MAIN on but not engaged (after a brake, a cancel, from ignition) = gray
  icons also while the camera MAIN is off, openpilot cruise MAIN off (the driver MAIN off) = no cruise icons; a driver MAIN
  press toggles the openpilot MAIN whatever the camera MAIN shows (carrot main_enabled = not main_enabled);
- LFA: steering active = green, steering paused or ready = gray, steering off with the LFA button (hudControl.lateralOff)
  = hidden; the camera LFA stays off with it while cruise is engaged (stock_hda_sync).

KOVA: 크루즈 켜짐=평소 색·대기=회색(카메라 MAIN 꺼져도)·운전자 끔=숨김, LFA 조향 중=녹색·잠깐 꺼짐=회색·LFA 버튼 끔=숨김."""
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car
from opendbc.car.hyundai.tests.test_hyundai_cluster_speed import signals
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
GRAY_CRUISE = (1, 1, 1)
ENGAGED_CRUISE = (3, 2, 2)
NO_CRUISE = (0, 0, 0)


def cc(enabled, lat_active, lateral_off=False):
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.latActive = lat_active
  CC.longActive = enabled
  CC.hudControl.setSpeed = 60.0 * CV.KPH_TO_MS
  CC.hudControl.leadDistanceBars = 3
  CC.hudControl.lateralOff = lateral_off
  return CC.as_reader()


def cruise(copy):
  return (copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"])


class TestCruiseStates(unittest.TestCase):
  def _car(self, camera_main):
    car = Car(alt_exp=SYNC)
    car.camera_main = camera_main
    car.step()
    return car

  def test_ready_is_gray_also_with_camera_main_off(self):
    # 000007b0/000007b1: openpilot cruise MAIN on and not engaged, camera MAIN off (after ignition, a brake at low speed):
    # the old copy showed no cruise icons at all. 대기(콤마 MAIN 켜짐·작동 안 함)는 카메라 MAIN과 상관없이 회색.
    for camera_main in (0, 1):
      copy = self._car(camera_main).copy(cc(False, False), STOCK_MAIN_OFF)
      self.assertEqual(cruise(copy), GRAY_CRUISE, camera_main)
      self.assertEqual(copy["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_READY, camera_main)

  def test_brake_disengage_goes_gray(self):
    # engaged, then a brake ends cruise (CC.enabled False) with the MAIN still on: gray, not hidden
    for camera_main in (0, 1):
      car = self._car(camera_main)
      self.assertEqual(cruise(car.copy(cc(True, True), STOCK_MAIN_OFF)), ENGAGED_CRUISE)
      for lat_active in (True, False):  # always-on lateral may keep steering over the brake
        self.assertEqual(cruise(car.copy(cc(False, lat_active), STOCK_MAIN_OFF)), GRAY_CRUISE, (camera_main, lat_active))

  def test_driver_main_off_hides_and_next_press_shows_gray(self):
    car = self._car(0)
    self.assertTrue(car.step().cruiseState.available)
    self.assertFalse(car.press_main().cruiseState.available)  # the camera MAIN was off: still the driver MAIN off
    self.assertIsNone(car.copy(cc(False, False), STOCK_MAIN_OFF))  # nothing drawn: the stock frame (MAIN off) goes through
    steering = car.copy(cc(False, True), STOCK_MAIN_OFF)  # always-on lateral steering with the MAIN off
    self.assertEqual(cruise(steering), NO_CRUISE)
    self.assertEqual(steering["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_ACTIVE)
    self.assertTrue(car.press_main().cruiseState.available)
    self.assertEqual(cruise(car.copy(cc(False, False), STOCK_MAIN_OFF)), GRAY_CRUISE)

  def test_main_press_toggles_whatever_the_camera_main(self):
    car = self._car(1)
    states = []
    for camera_main in (1, 0, 0, 1):
      car.camera_main = camera_main
      states.append(car.press_main().cruiseState.available)
    self.assertEqual(states, [False, True, False, True])

  def test_engaged_press_still_turns_cruise_off(self):
    car = self._car(0)
    car.acc_req = 1
    car.step()
    self.assertFalse(car.press_main().cruiseState.available)


class TestLfaStates(unittest.TestCase):
  def _copy(self, CC, camera_main=1):
    car = Car(alt_exp=SYNC)
    car.camera_main = camera_main
    car.step()
    return car.copy(CC, STOCK_MAIN_OFF)

  def test_icon_per_state(self):
    cases = [
      # (CC.enabled, CC.latActive, lateralOff) -> LFA_ICON
      ((True, True, False), hyundaicanfd.CCNC_LFA_ICON_ACTIVE),   # cruise steering: green
      ((True, False, False), hyundaicanfd.CCNC_LFA_ICON_READY),   # cruise, steering paused (standstill, fault): gray
      ((False, True, False), hyundaicanfd.CCNC_LFA_ICON_ACTIVE),  # always-on lateral steering: green
      ((False, False, False), hyundaicanfd.CCNC_LFA_ICON_READY),  # ready or paused: gray
      ((True, False, True), hyundaicanfd.CCNC_LFA_ICON_HIDDEN),   # LFA button off with cruise engaged: hidden
      ((False, False, True), hyundaicanfd.CCNC_LFA_ICON_HIDDEN),  # LFA button off, MAIN on: hidden
    ]
    for (enabled, lat_active, lateral_off), icon in cases:
      copy = self._copy(cc(enabled, lat_active, lateral_off))
      self.assertEqual(copy["LFA_ICON"], icon, (enabled, lat_active, lateral_off))
    # the cruise icons keep their own state
    self.assertEqual(cruise(self._copy(cc(True, False, True))), ENGAGED_CRUISE)
    self.assertEqual(cruise(self._copy(cc(False, False, True))), GRAY_CRUISE)

  def test_lfa_on_again_is_green(self):
    self.assertEqual(self._copy(cc(True, True, False))["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_ACTIVE)

  def test_hidden_lfa_copy_is_display_only(self):
    # without control authority panda passes copies with the cruise display icons hidden or gray only (0 or 1)
    copy = self._copy(cc(False, False, True))
    for name in ("SETSPEED", "SETSPEED_HUD", "DISTANCE_CAR", "NAV_ICON", "LFA_ICON"):
      self.assertLessEqual(copy[name], 1, name)

  def test_helper_default_keeps_gray(self):
    car = Car()
    values = dict(STOCK_MAIN_OFF)
    for lateral_off, icon in ((False, hyundaicanfd.CCNC_LFA_ICON_READY), (True, hyundaicanfd.CCNC_LFA_ICON_HIDDEN)):
      msg = hyundaicanfd.create_ccnc_hands_on_cleared(car.packer, car.bus, values, cruise_icons=hyundaicanfd.CCNC_CRUISE_READY,
                                                      lateral_off=lateral_off)
      self.assertEqual(signals([msg], 0x161, "CCNC_0x161")["LFA_ICON"], icon)
    msg = hyundaicanfd.create_ccnc_hands_on_cleared(car.packer, car.bus, values, cruise_icons=hyundaicanfd.CCNC_CRUISE_READY)
    self.assertEqual(signals([msg], 0x161, "CCNC_0x161")["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_READY)


class LateralOffDrive(Drive):
  lateral_off = False

  def run(self, seconds):
    for _ in range(int(seconds * 100)):
      self.frame += 1
      if self.driver is not None and self.frame == self.driver[0]:
        self.camera.press(self.frame, self.driver[2])
      self.camera.step(self.frame)
      CC = SimpleNamespace(enabled=self.enabled, latActive=self.lat_active, hudControl=SimpleNamespace(lateralOff=self.lateral_off))
      button = self.sync.update(self.frame, CC, self.cs(), self.frame * 10_000_000)
      if button is not None:
        self.ours.append((self.frame, button))
        self.camera.press(self.frame, button)
    return self


class TestSyncLateralOff(unittest.TestCase):
  """Without KEEP_CAMERA_HDA (the camera LFA follows openpilot steering); with it see test_stock_hda_sync_keep_1129.py."""
  def setUp(self):
    from unittest import mock
    patcher = mock.patch.object(hs, "KEEP_CAMERA_HDA", False)
    patcher.start()
    self.addCleanup(patcher.stop)

  def _engaged(self, always_on_lateral):
    d = LateralOffDrive(always_on_lateral=always_on_lateral)
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])
    d.ours.clear()
    return d

  def test_driver_lfa_off_with_cruise_engaged_is_not_pressed_on_again(self):
    # before: the LFA target followed CC.enabled, so the sync pressed the camera LFA on again after the driver turned it off
    for always_on_lateral in (False, True):
      d = self._engaged(always_on_lateral)

      def off(d=d):
        d.lat_active = False
        d.lateral_off = True
      d.driver_press(hs.LFA, off)  # the real press turns the camera LFA off
      d.run(60)
      self.assertEqual(d.ours, [], always_on_lateral)
      self.assertFalse(d.camera.state[hs.LFA])
      self.assertTrue(d.camera.state[hs.MAIN])  # cruise MAIN untouched

  def test_lfa_on_again_follows(self):
    d = self._engaged(True)

    def off():
      d.lat_active = False
      d.lateral_off = True
    d.driver_press(hs.LFA, off)
    d.run(5)

    def on():
      d.lat_active = True
      d.lateral_off = False
    d.driver_press(hs.LFA, on)  # the real press turns the camera LFA on again
    d.run(10)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.LFA])

  def test_camera_lfa_on_while_driver_keeps_it_off_is_pressed_off(self):
    d = self._engaged(False)
    d.lat_active = False
    d.lateral_off = True  # camera LFA still on (no real press seen): the sync turns it off
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])
    self.assertFalse(d.camera.state[hs.LFA])


if __name__ == "__main__":
  unittest.main()
