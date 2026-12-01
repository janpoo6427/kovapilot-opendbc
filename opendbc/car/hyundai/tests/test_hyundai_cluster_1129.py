"""KOVA cluster fixes (kova_cluster_1129, IONIQ 9 rlog 000007ab 2026-11-29):

- the driver MAIN off always wins (vault 10-Rules/FEATURE_DEFINITIONS.md): with openpilot longitudinal on the CAN-FD camera
  SCC angle steering cars a driver MAIN press while the camera MAIN is on or openpilot cruise is engaged makes cruise
  unavailable until the next driver MAIN press (CarState.driver_main_off);
- with the stock MAIN sync the engaged cruise icons at once (000007b0) and, since kova_clustate_1129, the ready (gray) ones
  while the openpilot cruise MAIN is on whatever the camera MAIN (test_hyundai_cluster_states_1129.py);
- while openpilot steers the cluster lane lines are gray (not seen), white (seen) or green (lane change allowed there)
  and the LCA icons green (lane change allowed), white (line seen, no lane change) or gray (line not seen) (janpoo 11/29
  17:44, 12/01 00:52).

KOVA: 운전자 MAIN 끄기는 언제나 이김, MAIN 꺼지면 크루즈 아이콘 숨김, 조향 중 차선 회색·흰색·초록과 LCA 아이콘."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS, ioniq9
from opendbc.car.hyundai.tests.test_hyundai_cluster_speed import ioniq9_long, signals
from opendbc.safety import ALTERNATIVE_EXPERIENCE

LANE_SIGNALS = ("LANELINE_LEFT", "LANELINE_RIGHT", "LCA_LEFT_ICON", "LCA_RIGHT_ICON")
CRUISE_ICON_SIGNALS = ("SETSPEED", "SETSPEED_HUD", "DISTANCE_CAR", "NAV_ICON", "SETSPEED_SPEED", "DISTANCE_LEAD")
# the stock camera frame with its MAIN off (rlog 000007ab: no HDA, NAV, my car, lead or set speed) and gray lane lines
STOCK_MAIN_OFF = {"SETSPEED": 0, "SETSPEED_HUD": 0, "DISTANCE_CAR": 0, "DISTANCE": 0, "SETSPEED_SPEED": 255, "NAV_ICON": 0,
                  "DISTANCE_LEAD": 0, "LFA_ICON": 1, "LANELINE_LEFT": 0, "LANELINE_RIGHT": 0, "LCA_LEFT_ICON": 0,
                  "LCA_RIGHT_ICON": 0}


class Car:
  def __init__(self, long=True, alt_exp=ALTERNATIVE_EXPERIENCE.DEFAULT):
    self.CP, self.CI, self.packer = ioniq9_long() if long else ioniq9()
    self.CI.CP.alternativeExperience = alt_exp  # card sets the flags after the interface exists
    self.bus = CanBus(self.CP)
    self.i = 0
    self.camera_main = 0
    self.acc_req = 0
    self.CS = None

  def step(self, main_btn=0, ccnc=None):
    self.i += 1
    msgs = [self.packer.make_can_msg("SCC_CONTROL", self.bus.CAM, {"COUNTER": self.i % 256, "MainMode_ACC": self.camera_main}),
            self.packer.make_can_msg("TCS", self.bus.ECAN, {"ACCEnable": 0, "ACC_REQ": self.acc_req}),
            self.packer.make_can_msg("CRUISE_BUTTONS", self.bus.ECAN, {"COUNTER": self.i % 15, "SET_ME_1": 1,
                                                                      "ADAPTIVE_CRUISE_MAIN_BTN": main_btn})]
    if ccnc is not None:
      msgs.append(self.packer.make_can_msg("CCNC_0x161", self.bus.CAM, {"COUNTER": self.i % 256, **ccnc}))
    self.CS = self.CI.update([(self.i * STEP_NS, [CanData(*m) for m in msgs])])
    return self.CS

  def press_main(self):
    for _ in range(3):  # a driver MAIN press is 3 frames (rlogs 7a4/7a5)
      self.step(main_btn=1)
    for _ in range(3):
      self.step()
    return self.CS

  def copy(self, CC, ccnc):
    self.step(ccnc=ccnc)
    _, sends = self.CI.apply(CC, self.i * STEP_NS)
    copies = [s for s in sends if s[0] == 0x161]
    return signals(copies, 0x161, "CCNC_0x161") if copies else None


def car_control(enabled, lat_active, lanes=(False, False, False, False), set_speed_kph=60.0, navigation=True):
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.latActive = lat_active
  CC.longActive = enabled
  CC.hudControl.setSpeed = set_speed_kph * CV.KPH_TO_MS
  CC.hudControl.leadDistanceBars = 3
  CC.hudControl.leadVisible = True
  CC.hudControl.navigationActive = navigation
  (CC.hudControl.leftLaneLineSeen, CC.hudControl.rightLaneLineSeen,
   CC.hudControl.leftLaneChangeAvailable, CC.hudControl.rightLaneChangeAvailable) = lanes
  return CC.as_reader()


class TestDriverMainOff(unittest.TestCase):
  def test_main_off_with_camera_main_on_until_next_press(self):
    car = Car()
    car.camera_main = 1
    for _ in range(5):
      self.assertTrue(car.step().cruiseState.available)
    self.assertFalse(car.press_main().cruiseState.available)
    car.camera_main = 0  # the camera follows the driver press
    for _ in range(200):
      self.assertFalse(car.step().cruiseState.available)
    self.assertTrue(car.press_main().cruiseState.available)  # the next press: the driver turns it on again

  def test_main_off_while_engaged_with_camera_main_off(self):
    # openpilot cruise engaged (TCS ACC_REQ) before the camera MAIN is on: the press still turns cruise off
    car = Car()
    car.acc_req = 1
    car.step()
    self.assertFalse(car.press_main().cruiseState.available)

  def test_main_press_with_camera_main_off_toggles_the_openpilot_main(self):
    # kova_clustate_1129 (janpoo 11/29 22:06): the cluster draws the openpilot MAIN (gray from ignition), so a press with the
    # camera MAIN off turns it off too (before: it stayed on while the cluster showed nothing); the next press turns it on
    car = Car()
    car.step()
    self.assertFalse(car.press_main().cruiseState.available)
    self.assertFalse(car.step().cruiseState.available)
    self.assertTrue(car.press_main().cruiseState.available)

  def test_mainCruise_button_event(self):
    car = Car()
    car.camera_main = 1
    car.step()
    events = [car.step(main_btn=1)]
    self.assertTrue(any(be.type == structs.CarState.ButtonEvent.Type.mainCruise and be.pressed for be in events[0].buttonEvents))
    self.assertFalse(events[0].cruiseState.available)

  def test_stock_longitudinal_unchanged(self):
    car = Car(long=False)
    car.camera_main = 1
    car.step()
    available = car.press_main().cruiseState.available
    car.camera_main = 0
    self.assertEqual(car.step().cruiseState.available, available)
    self.assertEqual(car.CI.CS.driver_main_off, False)


class TestCruiseIconsWithCameraMain(unittest.TestCase):
  def _copy(self, camera_main, CC, alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC):
    car = Car(alt_exp=alt_exp)
    car.camera_main = camera_main
    car.step()
    return car.copy(CC, STOCK_MAIN_OFF)

  def test_ready_icons_gray_with_camera_main_off(self):
    # kova_clustate_1129: ready = the openpilot cruise MAIN on and not engaged, gray also with the camera MAIN off
    # (before: hidden until the camera MAIN was on, also after a brake at low speed, 000007b0/000007b1)
    for lat_active in (True, False):
      copy = self._copy(0, car_control(False, lat_active))
      self.assertEqual((copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"], copy["NAV_ICON"]), (1, 1, 1, 1), lat_active)

  def test_cruise_icons_hidden_with_the_driver_main_off(self):
    car = Car(alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
    car.step()
    self.assertFalse(car.press_main().cruiseState.available)
    for lat_active in (True, False):
      copy = car.copy(car_control(False, lat_active), STOCK_MAIN_OFF)
      # without steering the kept camera (kova_camhda_1129) still gets a copy, with the cruise icons hidden like stock
      for name in CRUISE_ICON_SIGNALS:
        self.assertEqual(copy[name], STOCK_MAIN_OFF[name], name)

  def test_engaged_icons_do_not_wait_for_camera_main(self):
    # 000007b0 (11/29 20:4x): the engaged icons waited for the camera MAIN press, 1.6 s after SET and longer at low speed.
    # Engaged openpilot cruise draws them at once, like carrot and sunnypilot (cluster from the openpilot cruise state).
    # 000007b0: SET 뒤 계기판이 카메라 MAIN을 기다려 1.6초 늦었다. 켜진 크루즈는 바로 그린다.
    for lat_active in (True, False):
      engaged = self._copy(0, car_control(True, lat_active))
      self.assertEqual((engaged["SETSPEED"], engaged["SETSPEED_HUD"], engaged["DISTANCE_CAR"], engaged["NAV_ICON"]), (3, 2, 2, 2),
                       lat_active)
      self.assertEqual(engaged["SETSPEED_SPEED"], 60)

  def test_icons_shown_with_camera_main_on(self):
    engaged = self._copy(1, car_control(True, True))
    self.assertEqual((engaged["SETSPEED"], engaged["SETSPEED_HUD"], engaged["DISTANCE_CAR"], engaged["NAV_ICON"]), (3, 2, 2, 2))
    self.assertEqual(engaged["SETSPEED_SPEED"], 60)
    ready = self._copy(1, car_control(False, False))
    self.assertEqual((ready["SETSPEED"], ready["SETSPEED_HUD"], ready["DISTANCE_CAR"], ready["NAV_ICON"]), (1, 1, 1, 1))

  def test_without_the_sync_unchanged(self):
    # without the stock MAIN sync the camera MAIN does not follow openpilot: the icons show as before
    for camera_main in (0, 1):
      engaged = self._copy(camera_main, car_control(True, True), ALTERNATIVE_EXPERIENCE.DEFAULT)
      self.assertEqual((engaged["SETSPEED"], engaged["SETSPEED_HUD"], engaged["DISTANCE_CAR"]), (3, 2, 2), camera_main)
      ready = self._copy(camera_main, car_control(False, False), ALTERNATIVE_EXPERIENCE.DEFAULT)
      self.assertEqual((ready["SETSPEED"], ready["SETSPEED_HUD"], ready["DISTANCE_CAR"]), (1, 1, 1), camera_main)


class TestClusterLanes(unittest.TestCase):
  def _lanes(self, CC, camera_main=1, alt_exp=ALTERNATIVE_EXPERIENCE.DEFAULT):
    car = Car(alt_exp=alt_exp)
    car.camera_main = camera_main
    car.step()
    copy = car.copy(CC, STOCK_MAIN_OFF)
    return None if copy is None else tuple(copy[name] for name in LANE_SIGNALS)

  def test_codes(self):
    self.assertEqual((hyundaicanfd.CCNC_LANE_LINE_UNSEEN, hyundaicanfd.CCNC_LANE_LINE_SEEN, hyundaicanfd.CCNC_LANE_LINE_CHANGE),
                     (0, 2, 6))  # DBC VAL_ 353 LANELINE_*: GRAY, WHITE, GREEN
    self.assertEqual((hyundaicanfd.CCNC_LCA_ICON_UNSEEN, hyundaicanfd.CCNC_LCA_ICON_BLOCKED, hyundaicanfd.CCNC_LCA_ICON_AVAILABLE),
                     (1, 4, 2))  # GRAY, WHITE, GREEN (KOVA 12/01)

  def test_lanes_while_steering(self):
    # KOVA 12/01 (janpoo 11/30 00:42): LCA icon gray = that line not seen, white = seen but no lane change, green = lane change
    cases = {
      (False, False, False, False): (0, 0, 1, 1),
      (True, False, False, False): (2, 0, 4, 1),
      (False, True, False, False): (0, 2, 1, 4),
      (True, True, False, False): (2, 2, 4, 4),
      (True, True, True, False): (6, 2, 2, 4),
      (True, True, False, True): (2, 6, 4, 2),
      (True, True, True, True): (6, 6, 2, 2),
      # a line not seen stays gray, the LCA icon still shows the lane change
      (False, True, True, False): (0, 2, 2, 4),
      (True, False, False, True): (2, 0, 4, 2),
    }
    for lanes, expected in cases.items():
      # cruise steering, or always-on lateral alone
      self.assertEqual(self._lanes(car_control(True, True, lanes)), expected, lanes)
      self.assertEqual(self._lanes(car_control(False, True, lanes), alt_exp=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL), expected, lanes)

  def test_stock_lanes_without_steering(self):
    # cruise ready without steering: the copy draws only the cruise display, the lanes stay as the camera draws them
    for lanes in ((True, True, True, True), (False, False, False, False)):
      self.assertEqual(self._lanes(car_control(False, False, lanes)), (0, 0, 0, 0), lanes)

  def test_lca_icons_with_the_driver_main_off(self):
    # KOVA 12/01 (janpoo 12/01 00:52, decision 1 A): with the cruise MAIN off always-on lateral keeps steering and the copy
    # still draws the LCA icons; no lane change is allowed then (kovapilot lane_display), so seen = white, not seen = gray
    # (kova_txfix_1202: a new car for each case, the LCA icons of one car change only after 1 s, test_hyundai_lca_hold_1202.py)
    for lanes, expected in (((True, True, False, False), (2, 2, 4, 4)), ((False, False, False, False), (0, 0, 1, 1)),
                            ((True, False, False, False), (2, 0, 4, 1))):
      car = Car(alt_exp=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
      car.step()
      self.assertFalse(car.press_main().cruiseState.available)
      copy = car.copy(car_control(False, True, lanes), STOCK_MAIN_OFF)
      self.assertIsNotNone(copy, lanes)
      self.assertEqual(tuple(copy[name] for name in LANE_SIGNALS), expected, lanes)

  def test_helpers(self):
    self.assertEqual(hyundaicanfd.ccnc_lane_line(False, False), 0)
    self.assertEqual(hyundaicanfd.ccnc_lane_line(False, True), 0)
    self.assertEqual(hyundaicanfd.ccnc_lane_line(True, False), 2)
    self.assertEqual(hyundaicanfd.ccnc_lane_line(True, True), 6)
    self.assertEqual(hyundaicanfd.ccnc_lca_icon(False, False), 1)
    self.assertEqual(hyundaicanfd.ccnc_lca_icon(True, False), 4)
    self.assertEqual(hyundaicanfd.ccnc_lca_icon(False, True), 2)
    self.assertEqual(hyundaicanfd.ccnc_lca_icon(True, True), 2)


if __name__ == "__main__":
  unittest.main()
