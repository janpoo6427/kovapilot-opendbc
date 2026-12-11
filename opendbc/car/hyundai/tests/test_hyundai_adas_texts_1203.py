"""KOVA kova_advmsg_1203 (janpoo 12/03 10:31 "크루즈 , 차선 변경 등의 종방향 제어 안내는 모두 종방향 제어가 켜져있을 때는 제거하면되",
"경고들말이야", 10:52 plan A): with openpilot longitudinal the cluster copy of CCNC_0x161 drops the stock camera's own cruise,
lane change assist and HDA/LFA off texts (hyundaicanfd.CCNC_ADAS_TEXTS), with or without openpilot steering; every other bit
and the sounds stay. panda clears the same values in every camera frame it forwards (opendbc/safety/tests/test_hyundai_canfd.py
test_ccnc_texts_every_value checks both lists are equal).

KOVA: 종방향 켬이면 순정 크루즈·차로 변경 보조·HDA/LFA 꺼짐 글을 사본에서 뺌(조향 안 해도), 다른 비트·소리는 그대로."""
import random
import unittest

from opendbc.can import CANDefine, CANPacker
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car, car_control
from opendbc.car.hyundai.tests.test_hyundai_hands_on import (ADAS_TEXT_FIELDS as FIELDS, CHECKSUM_BITS, DBC_NAME, bits, copy_of,
                                                            random_ccnc)

NAMES = {
  "ALERTS_2": {3: "LANE_FOLLOWING_ASSIST_DEACTIVATED", 4: "HIGHWAY_DRIVING_ASSIST_DEACTIVATED",
               6: "PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST"},
  "ALERTS_3": {1: "AUTOMATICALLY_ADJUSTING_TO_THE_POSTED_SPEED_LIMIT", 2: "SET_SPEED_CHANGED",
               3: "AUTOMATICALLY_ADJUSTING_TO_THE_POSTED_SPEED_LIMIT", 4: "SET_SPEED_CHANGED", 7: "DISTANCE_1",
               8: "DISTANCE_2", 9: "DISTANCE_3", 10: "DISTANCE_4", 19: "CONDITIONS_NOT_MET", 20: "LANES_NOT_DETECTED",
               21: "CURVE_TOO_SHARP", 22: "LANE_TOO_NARROW", 23: "ROAD_TYPE_NOT_SUPPORTED",
               24: "UNAVAILABLE_WITH_HAZARD_LIGHTS_ON", 25: "VEHICLE_SPEED_IS_TOO_LOW", 27: "LANE_TYPE_NOT_SUPPORTED",
               28: "LANE_ASSIST_CANCELED_STEERING_INPUT_DETECTED"},
  "ALERTS_4": {1: "TAKE_FOOT_OFF_THE_ACCELERATOR_PEDAL", 2: "TAKE_FOOT_OFF_THE_BRAKE_PEDAL", 16: "SET_SPEED_CHANGED",
               19: "VEHICLE_SPEED_REDUCED_FOR_SAFETY_MERGING_LANES_AHEAD", 20: "SPEED_REDUCED_FOR_SAFETY_CONSTRUCTION_ZONE_DETECTED",
               21: "VEHICLE_SPEED_LIMITED_SENSOR_DETECTION_RANGE_LIMITED", 29: "VEHICLE_SPEED_LIMITED_MERGING_LANES_AHEAD",
               30: "VEHICLE_SPEED_LIMITED_CONSTRUCTION_ZONE_DETECTED", 31: "VEHICLE_SPEED_TEMPORARILY_LIMITED_FOR_SAFETY"},
  "ALERTS_5": {3: "SMART_CRUISE_CONTROL_DEACTIVATED", 4: "SMART_CRUISE_CONTROL_CONDITIONS_NOT_MET",
               5: "USE_SWITCH_OR_PEDAL_TO_ACCELERATE",
               6: "DRIVER_ASSISTNCE_SYSTEM_LIMITED_TRAILER_ATTACHED"},  # KOVA kova_trailerwarnfix_1211 (janpoo 12/11 '1. A')
}
SOUND_BYTES = slice(20, 22)  # SOUNDS_1 to SOUNDS_4 (bits 160-174)
# KOVA kova_advmsg2_1203 (janpoo 12/03 12:37 "2. A"): the stock cruise's own speed reduced or limited texts (ALERTS_4 19 to 21
# and 29 to 31) are listed too; "3. A": ALERTS_3 17 and 18 and ALERTS_5 2, 11 and 12 stay (test_kept_by_decision_1203)
# KOVA: 순정 크루즈의 속도 줄임·제한 글(ALERTS_4 19·20·21·29·30·31)도 지움, ALERTS_3 17·18·ALERTS_5 2·11·12는 남김
SPEED_TEXTS = (19, 20, 21, 29, 30, 31)
KEPT_BY_DECISION = {"ALERTS_3": (17, 18), "ALERTS_5": (2, 11, 12)}


def field_bits(name):
  start, size = FIELDS[name]
  return set(range(start, start + size))


def unlisted(name, exclude=()):
  size = FIELDS[name][1]
  return [v for v in range(1 << size) if v not in hyundaicanfd.CCNC_ADAS_TEXTS[name] and v not in exclude]


class TestAdasTextsList(unittest.TestCase):
  def test_names(self):
    dv = CANDefine(DBC_NAME).dv["CCNC_0x161"]
    self.assertEqual(set(hyundaicanfd.CCNC_ADAS_TEXTS), set(FIELDS))
    for name, values in hyundaicanfd.CCNC_ADAS_TEXTS.items():
      self.assertEqual({v: dv[name][v] for v in values}, NAMES[name], name)
      self.assertEqual(list(values), sorted(set(values)), name)

  def test_fields(self):
    sigs = CANPacker(DBC_NAME).dbc.name_to_msg["CCNC_0x161"].sigs
    for name, (start, size) in FIELDS.items():
      self.assertEqual((sigs[name].start_bit, sigs[name].size, sigs[name].is_little_endian), (start, size, True), name)

  def test_warnings_kept(self):
    # collision and emergency warnings, hands on, take a break, take control, eyes on the road and the sounds are not listed
    listed = hyundaicanfd.CCNC_ADAS_TEXTS
    self.assertNotIn("ALERTS_1", listed)
    for name in ("MUTE", "SOUNDS_1", "SOUNDS_2", "SOUNDS_3", "SOUNDS_4"):
      self.assertNotIn(name, listed)
    for value in (1, 2, 5, 7, 8, 9, 10, 12, 14, 16, 21):
      self.assertNotIn(value, listed["ALERTS_2"])
    self.assertNotIn(26, listed["ALERTS_3"])  # KEEP_HANDS_ON_STEERING_WHEEL
    self.assertNotIn(1, listed["ALERTS_5"])  # DRIVERS_GRASP_NOT_DETECTED_DRIVING_SPEED_WILL_BE_LIMITED

  def test_speed_texts_listed_1203(self):
    # kova_advmsg2_1203: ALERTS_4 19 to 21 and 29 to 31 listed (by number, not from the list itself); the values next to them
    # (windshield defog, wiper and lights auto, prepare to take control, emergency vehicle, too slow, HDP) stay
    listed = hyundaicanfd.CCNC_ADAS_TEXTS
    for value in SPEED_TEXTS:
      self.assertTrue(value in listed["ALERTS_4"], value)
    for value in (3, 4, 5, 6, 7, 17, 18, 22, 23, 24, 25, 26, 27, 28, 32, 40, 64, 89, 128, 161):
      self.assertNotIn(value, listed["ALERTS_4"])
    self.assertEqual(listed["ALERTS_4"], (1, 2, 16) + SPEED_TEXTS)

  def test_kept_by_decision_1203(self):
    # kova_advmsg2_1203 "3. A": DRIVE_CAREFULLY and CHECK_SURROUNDINGS (ALERTS_3 17, 18), WATCH_FOR_SURROUNDING_VEHICLES
    # (ALERTS_5 2), LEADING_VEHICLE_IS_DRIVING_AWAY (11) and STOP_VEHICLE_THEN_TRY_AGAIN (12) stay stock
    dv = CANDefine(DBC_NAME).dv["CCNC_0x161"]
    self.assertEqual({name: {v: dv[name][v] for v in values} for name, values in KEPT_BY_DECISION.items()},
                     {"ALERTS_3": {17: "DRIVE_CAREFULLY", 18: "CHECK_SURROUNDINGS"},
                      "ALERTS_5": {2: "WATCH_FOR_SURROUNDING_VEHICLES", 11: "LEADING_VEHICLE_IS_DRIVING_AWAY",
                                   12: "STOP_VEHICLE_THEN_TRY_AGAIN"}})
    for name, values in KEPT_BY_DECISION.items():
      for value in values:
        self.assertNotIn(value, hyundaicanfd.CCNC_ADAS_TEXTS[name], (name, value))


class TestAdasTextsCopy(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.rng = random.Random(0x1203)

  def test_listed_removed_only(self):
    edited = set().union(*(field_bits(name) for name in FIELDS))
    for clear_hands_on in (False, True):
      for _ in range(300):
        fixed = {name: self.rng.choice(values) for name, values in hyundaicanfd.CCNC_ADAS_TEXTS.items()}
        _, dat, _ = random_ccnc(self.packer, self.rng, **fixed)
        _, out, _ = copy_of(self.packer, dat, clear_hands_on=clear_hands_on, clear_adas_texts=True)
        before, after = bits(dat), bits(out)
        changed = {i for i in range(len(before)) if before[i] != after[i]}
        self.assertTrue(changed <= (edited | CHECKSUM_BITS), changed - edited - CHECKSUM_BITS)
        for name in FIELDS:
          self.assertEqual([after[i] for i in sorted(field_bits(name))], [0] * len(field_bits(name)), name)
        self.assertEqual(out[2], dat[2])  # stock COUNTER kept
        self.assertEqual(out[SOUND_BYTES], dat[SOUND_BYTES])  # the sounds stay

  def test_other_values_kept(self):
    for _ in range(500):
      fixed = {name: self.rng.choice(unlisted(name)) for name in FIELDS}
      fixed["ALERTS_2"] = self.rng.choice(unlisted("ALERTS_2", exclude=hyundaicanfd.CCNC_HANDS_ON_ALERTS))
      _, dat, _ = random_ccnc(self.packer, self.rng, **fixed)
      _, out, _ = copy_of(self.packer, dat, clear_adas_texts=True)
      self.assertEqual(out, dat, fixed)

  def test_kept_without_longitudinal(self):
    # clear_adas_texts False (openpilot longitudinal off): every listed text stays, as before (ALERTS_2 6 only while steering,
    # clear_lane_change_prompt, kova_lfapress2_1202)
    for _ in range(300):
      fixed = {name: self.rng.choice(values) for name, values in hyundaicanfd.CCNC_ADAS_TEXTS.items()}
      fixed["ALERTS_2"] = self.rng.choice((3, 4))
      _, dat, _ = random_ccnc(self.packer, self.rng, **fixed)
      _, out, _ = copy_of(self.packer, dat)
      self.assertEqual(out, dat, fixed)


class TestAdasTextsController(unittest.TestCase):
  STOCK = {**STOCK_MAIN_OFF, "ALERTS_1": 11, "ALERTS_2": 6, "ALERTS_3": 10, "ALERTS_4": 16, "ALERTS_5": 3, "SOUNDS_1": 3}
  TEXTS = ("ALERTS_1", "ALERTS_2", "ALERTS_3", "ALERTS_4", "ALERTS_5", "SOUNDS_1")

  def _copy(self, long, enabled, lat_active):
    car = Car(long=long)
    car.step()
    copy = car.copy(car_control(enabled, lat_active), self.STOCK)
    return None if copy is None else tuple(copy[name] for name in self.TEXTS)

  def test_ioniq9_long_texts_removed_also_without_steering(self):
    # the collision warning (ALERTS_1 11 EMERGENCY_BRAKING_CAR_CENTER) and its sound stay
    sent = 0
    for enabled, lat_active in ((True, True), (True, False), (False, True), (False, False)):
      copy = self._copy(True, enabled, lat_active)
      if copy is not None:
        sent += 1
        self.assertEqual(copy, (11, 0, 0, 0, 0, 3), (enabled, lat_active))
    self.assertGreaterEqual(sent, 3)
    self.assertIsNotNone(self._copy(True, True, False))  # engaged without steering: a copy, without the texts

  def test_ioniq9_without_longitudinal_as_before(self):
    # openpilot longitudinal off: only the OK prompt while steering (kova_lfapress2_1202), every other text stays
    self.assertEqual(self._copy(False, True, True), (11, 0, 10, 16, 3, 3))
    self.assertIsNone(self._copy(False, False, False))

  def test_ioniq9_speed_texts_1203(self):
    # kova_advmsg2_1203: each speed reduced or limited text (ALERTS_4 19 to 21, 29 to 31) goes 0 with openpilot longitudinal,
    # also without steering; without it the stock value stays. A kept neighbor (17, 22) stays either way.
    for value in SPEED_TEXTS + (17, 22):
      for long, enabled, lat_active in ((True, True, True), (True, True, False), (False, True, True)):
        car = Car(long=long)
        car.step()
        copy = car.copy(car_control(enabled, lat_active), {**self.STOCK, "ALERTS_4": value})
        self.assertIsNotNone(copy, (value, long, enabled, lat_active))
        expected = 0 if long and value in SPEED_TEXTS else value
        self.assertEqual(copy["ALERTS_4"], expected, (value, long, enabled, lat_active))
        self.assertEqual((copy["ALERTS_1"], copy["SOUNDS_1"]), (11, 3), (value, long, enabled, lat_active))


if __name__ == "__main__":
  unittest.main()
