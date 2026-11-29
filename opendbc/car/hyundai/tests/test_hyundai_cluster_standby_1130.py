"""KOVA kova_standby_1130 (janpoo 11/30 05:58, rlog 000007b2): the cluster while openpilot longitudinal is ready (standby).

- ready before any set speed (from ignition, after a MAIN off and on): the set speed is 0 gray in either unit instead of
  the unset value 255, which the cluster did not show gray (janpoo 11/30 07:05 "0으로 해줘", before 40 km/h, 25 mph);
- with the stock HDA sync the HDA icon follows the openpilot MAIN alone: ready gray, also without control authority and
  whether always-on steering is active or paused (000007b2: 113 HDA changes in standby), engaged green, MAIN off hidden;
- the NAV icon stays gray while ready.

KOVA: 대기(콤마 MAIN 켜짐·크루즈 작동 안 함)면 계기판 설정 속도·HDA·NAV 모두 회색으로 가만히. 시동 뒤 설정 속도가 아직 없으면
0을 회색으로(km/h·mph 같음, janpoo 11/30 07:05, 전에는 40 km/h·25 mph), 항시 조향이 켜졌다 멈췄다 해도 HDA는 회색 그대로, 작동하면 녹색, MAIN 끄면 숨김."""
import unittest
from unittest import mock

from opendbc.car.hyundai import hyundaicanfd, stock_hda_sync as hs
from opendbc.car.hyundai.carcontroller import CCNC_READY_SET_SPEED, CCNC_SET_SPEED_UNSET
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car, car_control
from opendbc.car.hyundai.tests.test_hyundai_cluster_speed import signals
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
# the kept camera in standby or with its own cruise engaged (000007b2: camera HDA_ICON 0, 1 or 2 while openpilot was ready)
STOCK_FRAMES = (STOCK_MAIN_OFF, {**STOCK_MAIN_OFF, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "SETSPEED_SPEED": 30},
                {**STOCK_MAIN_OFF, "SETSPEED": 1, "SETSPEED_HUD": 1, "DISTANCE_CAR": 1, "SETSPEED_SPEED": 35, "HDA_ICON": 1},
                {**STOCK_MAIN_OFF, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "SETSPEED_SPEED": 30, "HDA_ICON": 2})


class TestStandbyCluster(unittest.TestCase):
  def setUp(self):
    patcher = mock.patch.object(hs, "KEEP_CAMERA_HDA", True)
    patcher.start()
    self.addCleanup(patcher.stop)

  def _car(self, alt_exp=SYNC):
    car = Car(alt_exp=alt_exp)
    car.camera_main = 1
    car.step()
    car.copy(car_control(False, False, set_speed_kph=44.0), STOCK_MAIN_OFF)  # the sync exists from its first update
    return car

  def test_ready_unset_set_speed_gray_0(self):
    for alt_exp in (SYNC, ALTERNATIVE_EXPERIENCE.DEFAULT):
      car = self._car(alt_exp)
      for stock in STOCK_FRAMES:
        copy = car.copy(car_control(False, False, set_speed_kph=255.0), stock)
        assert copy is not None
        self.assertEqual((copy["SETSPEED"], copy["SETSPEED_HUD"], copy["DISTANCE_CAR"]), (1, 1, 1))
        self.assertEqual(copy["SETSPEED_SPEED"], CCNC_READY_SET_SPEED)
        self.assertEqual(copy["SETSPEED_SPEED"], 0)

  def test_ready_unset_set_speed_mph(self):
    car = self._car()
    car.copy(car_control(False, False, set_speed_kph=255.0), STOCK_MAIN_OFF)
    car.step(ccnc=STOCK_MAIN_OFF)
    car.CI.CS.is_metric = False
    _, sends = car.CI.apply(car_control(False, False, set_speed_kph=255.0), car.i * STEP_NS)
    copy = signals([s for s in sends if s[0] == 0x161], 0x161, "CCNC_0x161")
    self.assertEqual(copy["SETSPEED_SPEED"], 0)

  def test_ready_keeps_last_set_speed(self):
    car = self._car()
    copy = car.copy(car_control(False, False, set_speed_kph=57.0), STOCK_MAIN_OFF)
    assert copy is not None
    self.assertEqual((copy["SETSPEED_SPEED"], copy["SETSPEED"]), (57, 1))

  def test_engaged_unset_and_main_off_unchanged(self):
    car = self._car()
    copy = car.copy(car_control(True, True, set_speed_kph=255.0), STOCK_MAIN_OFF)
    assert copy is not None
    self.assertEqual((copy["SETSPEED"], copy["SETSPEED_SPEED"]), (3, CCNC_SET_SPEED_UNSET))
    car.press_main()  # the driver MAIN off: no cruise icons, no set speed, no HDA
    copy = car.copy(car_control(False, False, set_speed_kph=255.0), STOCK_MAIN_OFF)
    assert copy is not None
    self.assertEqual((copy["SETSPEED"], copy["SETSPEED_SPEED"], copy["HDA_ICON"], copy["NAV_ICON"]), (0, CCNC_SET_SPEED_UNSET, 0, 0))

  def test_ready_hda_and_nav_gray_whatever_the_steering(self):
    car = self._car()
    shown = set()
    for i in range(40):  # always-on steering active and paused in turns, the camera HDA in all its states
      lat = (i // 3) % 2 == 0
      copy = car.copy(car_control(False, lat, set_speed_kph=44.0), STOCK_FRAMES[i % len(STOCK_FRAMES)])
      assert copy is not None
      shown.add((copy["HDA_ICON"], copy["NAV_ICON"], copy["SETSPEED"], copy["SETSPEED_SPEED"]))
      self.assertEqual(copy["LFA_ICON"], hyundaicanfd.CCNC_LFA_ICON_ACTIVE if lat else hyundaicanfd.CCNC_LFA_ICON_READY)
    self.assertEqual(shown, {(hyundaicanfd.CCNC_HDA_ICON_READY, hyundaicanfd.CCNC_NAV_ICON_READY, 1, 44)})

  def test_engaged_hda_green(self):
    car = self._car()
    copy = car.copy(car_control(True, True, set_speed_kph=60.0), STOCK_MAIN_OFF)
    assert copy is not None
    self.assertEqual((copy["HDA_ICON"], copy["NAV_ICON"]), (hyundaicanfd.CCNC_HDA_ICON_ACTIVE, hyundaicanfd.CCNC_NAV_ICON_ACTIVE))

  def test_without_sync_hda_stays_stock(self):
    car = self._car(ALTERNATIVE_EXPERIENCE.DEFAULT)
    for stock in STOCK_FRAMES:
      copy = car.copy(car_control(False, False, set_speed_kph=44.0), stock)
      assert copy is not None
      self.assertEqual(copy["HDA_ICON"], stock.get("HDA_ICON", 0))


if __name__ == "__main__":
  unittest.main()
