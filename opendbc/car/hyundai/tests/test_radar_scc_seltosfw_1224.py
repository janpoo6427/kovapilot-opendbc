"""KOVA kova_seltosfw_1224 (janpoo 2026-12-24 20:48:22 'C안으로해', 20:26:18 'VIN 앞으로도 쓰지마'): the Kia Seltos check result
(radar_scc_moved.py BOUND_CARS) is bound to the vehicle by its ECU answers (car_fw_table of CarParams.carFw), not the VIN.

- car_fw_table: every field of every entry counts (ECU name, address, subAddress, bus, request, obdMultiplexing, fwVersion), the
  logging answers too, the order does not; no answers = unknown (None); opendbc's CarFw list, the CarParams list and a reader
  from bytes give the same table. Cheol's Seltos: its 10 recorded answers (12/20 to 12/24, the same bytes at 4 starts).
- get_car: a record with this start's table is this vehicle's (moved: the Sorento's camera SCC path, CAMERA_SCC, panda param 8,
  + LONG and openpilot longitudinal with the setting; stock: as before); another table, no answers at this start or a record
  without a table (the 12/20 form) rest, the clean moved one with the receive hint (as now); the answers in another order are
  the same; the VIN unknown, a real-looking one or another one gives the same result. The 12/07 True / False and every other
  car are as before.
KOVA: 셀토스 확인값을 VIN 대신 ECU 답 묶음에 묶음 — 표 만들기·같음/다름/모름·순서 무관·VIN 무관·다른 차·12/07 그대로.
"""
import copy
import itertools
import random
import unittest
from unittest import mock

from opendbc.car import car_helpers, structs
from opendbc.car.car_helpers import get_car
from opendbc.car.hyundai.radar_scc_moved import (FwTable, RadarSccKept, SccRxHint, car_fw_table, kept_for_start,
                                                 radar_scc_longitudinal_rests)
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import FINGERPRINTS, params
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.vin import VIN_UNKNOWN
from opendbc.safety.tests import test_hyundai as panda_tests

SafetyModel = structs.CarParams.SafetyModel
SELTOS = str(CAR.KIA_SELTOS)
LONG = int(HyundaiSafetyFlags.LONG)
CAM = int(HyundaiSafetyFlags.CAMERA_SCC)
VINS = (VIN_UNKNOWN, "KNAZZZZZZZZ000001", "KNAZZZZZZZZ000002")  # unknown and made-up VINs (the VIN pattern, not a car)

# Cheol's Seltos: CarParams.carFw of its rlogs (12/20 11a/11b, 12/22 124, 12/24 12a: the same bytes, fwsame_1224.log), as recorded:
# (ecu, address, subAddress, bus, request, obdMultiplexing, logging, fwVersion)
CHEOL_FW = (
  ("combinationMeter", 0x7c6, 0, 0, "22f100", True, True, "f100393333"),
  ("eps", 0x7d4, 0, 0, "22f100", True, False, "f100535032204d445053204320312e303120312e3035203536333030513532303120202020202020202020"),
  ("fwdRadar", 0x7d0, 0, 0, "22f100", True, False,
   "f1005350325f20534343204648435550202020202020312e303120312e30342039393131302d5135303030202020202020202020"),
  ("fwdCamera", 0x7c4, 0, 0, "22f100", True, False,
   "f100535032204d464320204154204b4f52204c484420312e303020312e30302039393231302d513531303020323130323039"),
  ("fwdRadar", 0x7d0, 0, 0, "22f100", False, False,
   "f1005350325f20534343204648435550202020202020312e303120312e30342039393131302d5135303030202020202020202020"),
  ("fwdCamera", 0x7c4, 0, 2, "22f100", False, False,
   "f100535032204d464320204154204b4f52204c484420312e303020312e30302039393231302d513531303020323130323039"),
  ("fwdRadar", 0x7d0, 0, 0, "22f18b", True, True, "f18b20210708"),
  ("combinationMeter", 0x7c6, 0, 0, "22f18b", True, True, "f18b20210716"),
  ("fwdCamera", 0x7c4, 0, 0, "22f18b", True, True, "f18b20210713"),
  ("fwdRadar", 0x7d0, 0, 0, "22f110", True, True, "f1101fdf0100"),
)
# the table of those 10 answers (car_fw_table at kova_seltosfw_1224): what a record of that car keeps; a change of this pin
# would turn every kept record into another vehicle's (two starts rest)
CHEOL_SHA256 = "67358f6bf000f3c80b47f32b17991e83cec9a6c9ce6f883a443a5c65e4f11ed1"


def cheol_fw(entries=CHEOL_FW, order=None):
  """opendbc CarFw messages of the given entries (in the given order of indexes)."""
  out = []
  for i in (range(len(entries)) if order is None else order):
    ecu, addr, sub, bus, req, obd, logging, fw = entries[i]
    out.append(structs.CarParams.CarFw(ecu=ecu, fwVersion=bytes.fromhex(fw), address=addr, subAddress=sub,
                                       request=[bytes.fromhex(req)], brand="hyundai", bus=bus, logging=logging,
                                       obdMultiplexing=obd))
  return out


def changed(i, field, value):
  rows = [list(r) for r in CHEOL_FW]
  rows[i][field] = value
  return cheol_fw(tuple(tuple(r) for r in rows))


TABLE = car_fw_table(cheol_fw())
MOVED = RadarSccKept(SELTOS, TABLE, True, rx_clean=True)
STOCK = RadarSccKept(SELTOS, TABLE, False)


def run_get_car(candidate, vin, fp, car_fw, alpha_long=True, **kw):
  with mock.patch.object(car_helpers, "fingerprint",
                         return_value=(candidate, copy.deepcopy(fp), vin, list(car_fw), structs.CarParams.FingerprintSource.fw, True)):
    return get_car(lambda *a, **k: [], lambda msgs: None, lambda obd: None, alpha_long, False, **kw).CP


def summary(CP):
  """What a start of the car takes from get_car (the VIN and the answers themselves left out)."""
  return (int(CP.flags), tuple((str(c.safetyModel), c.safetyParam) for c in CP.safetyConfigs), CP.openpilotLongitudinalControl,
          CP.pcmCruise, CP.alphaLongitudinalAvailable, CP.radarUnavailable)


class TestCarFwTable(unittest.TestCase):
  def test_cheols_answers(self):
    self.assertEqual(TABLE, FwTable(CHEOL_SHA256, 10))
    self.assertEqual(len(TABLE.sha256), 64)

  def test_any_order(self):
    rng = random.Random(1224)
    for _ in range(50):
      order = list(range(len(CHEOL_FW)))
      rng.shuffle(order)
      self.assertEqual(car_fw_table(cheol_fw(order=order)), TABLE, order)
    self.assertEqual(car_fw_table(list(reversed(cheol_fw()))), TABLE)

  def test_every_field_counts(self):
    seen = {TABLE}
    for i, row in enumerate(CHEOL_FW):
      ecu, addr, sub, bus, req, obd, logging, fw = row
      for field, value in ((0, "fwdCamera" if ecu != "fwdCamera" else "eps"), (1, addr + 1), (2, 1), (3, 1 if bus != 1 else 0),
                           (4, req[:-1] + ("1" if req[-1] != "1" else "2")), (5, not obd),
                           (7, fw[:-2] + ("00" if fw[-2:] != "00" else "01"))):
        with self.subTest(entry=i, field=field):
          table = car_fw_table(changed(i, field, value))
          self.assertNotEqual(table, TABLE)
          self.assertEqual(table.count, 10)
          seen.add(table)
      # the logging flag is no part of an entry (the request tells the logging answers apart)
      self.assertEqual(car_fw_table(changed(i, 6, not logging)), TABLE)
    self.assertEqual(len(seen), 1 + 7 * len(CHEOL_FW))

  def test_the_logging_answers_and_every_entry_count(self):
    for i in range(len(CHEOL_FW)):
      fewer = [r for j, r in enumerate(CHEOL_FW) if j != i]
      with self.subTest(dropped=i, logging=CHEOL_FW[i][6]):
        table = car_fw_table(cheol_fw(tuple(fewer)))
        self.assertNotEqual(table, TABLE)
        self.assertEqual(table.count, 9)
    self.assertEqual(car_fw_table(cheol_fw(CHEOL_FW + CHEOL_FW[-1:])).count, 11)

  def test_no_answers_is_unknown(self):
    for empty in ([], (), None):
      self.assertIsNone(car_fw_table(empty))
    CP = structs.CarParams.new_message()
    self.assertIsNone(car_fw_table(CP.carFw))

  def test_capnp_list_builder_and_reader_alike(self):
    CP = structs.CarParams.new_message()
    CP.carFw = cheol_fw()
    self.assertEqual(car_fw_table(CP.carFw), TABLE)
    with structs.CarParams.from_bytes(CP.to_bytes()) as reader:
      self.assertEqual(car_fw_table(reader.carFw), TABLE)
    self.assertEqual(car_fw_table(CP.as_reader().carFw), TABLE)


class TestBindingByTheAnswers(unittest.TestCase):
  FP = FINGERPRINTS["fca_bus2"]

  def start(self, car_fw, alpha_long, kept, vin=VIN_UNKNOWN, candidate=SELTOS):
    return run_get_car(candidate, vin, self.FP, car_fw, alpha_long, kova_radar_scc_moved=kept)

  def test_kept_for_start(self):
    self.assertIs(kept_for_start(MOVED, SELTOS, TABLE), MOVED)
    self.assertIs(kept_for_start(STOCK, SELTOS, car_fw_table(cheol_fw(order=range(9, -1, -1)))), STOCK)
    other = car_fw_table(changed(0, 7, "f100393334"))
    for fw in (other, None):
      self.assertEqual(kept_for_start(MOVED, SELTOS, fw), SccRxHint(SELTOS))
      self.assertIs(kept_for_start(STOCK, SELTOS, fw), False)
    for record in (RadarSccKept(SELTOS, None, True, rx_clean=True), RadarSccKept(SELTOS, None, True)):
      for fw in (None, TABLE):
        got = kept_for_start(record, SELTOS, fw)  # the 12/20 form (no table): never this vehicle's
        if record.rx_clean:
          self.assertEqual(got, SccRxHint(SELTOS))
        else:
          self.assertIs(got, False)
    # another car's start, the 12/07 values: as before
    for candidate in ("KIA_SORENTO", "HYUNDAI_SONATA", "MOCK"):
      self.assertIs(kept_for_start(MOVED, candidate, TABLE), False)
    self.assertIs(kept_for_start(RadarSccKept("KIA_SORENTO", TABLE, True, rx_clean=True), "KIA_SORENTO", TABLE), False)
    for value in (True, False, None):
      self.assertIs(kept_for_start(value, SELTOS, TABLE), value)

  def test_same_answers_take_the_decided_path(self):
    for alpha_long, vin in itertools.product((False, True), VINS):
      with self.subTest(alpha_long=alpha_long, vin=vin):
        base = self.start(cheol_fw(), False, False, vin)
        moved = self.start(cheol_fw(order=[3, 1, 4, 0, 9, 2, 6, 5, 8, 7]), alpha_long, MOVED, vin)
        self.assertEqual(moved.flags, base.flags | HyundaiFlags.CAMERA_SCC.value)
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in moved.safetyConfigs],
                         [(SafetyModel.hyundai, base.safetyConfigs[0].safetyParam | CAM | (LONG if alpha_long else 0))])
        self.assertEqual(moved.openpilotLongitudinalControl, alpha_long)
        self.assertEqual(moved.pcmCruise, not alpha_long)
        self.assertTrue(moved.alphaLongitudinalAvailable)
        self.assertFalse(radar_scc_longitudinal_rests(moved, MOVED))
        # the same CarParams the interface gives that record directly (the Sorento's camera SCC path of 12/20)
        direct = params(CAR.KIA_SELTOS, self.FP, alpha_long, False, kova_radar_scc_moved=MOVED)
        self.assertEqual(summary(moved), summary(direct))
        stock = self.start(cheol_fw(), alpha_long, STOCK, vin)
        self.assertFalse(stock.flags & HyundaiFlags.CAMERA_SCC)
        self.assertEqual(stock.openpilotLongitudinalControl, alpha_long)
        self.assertEqual([c.safetyParam & (LONG | CAM) for c in stock.safetyConfigs], [LONG if alpha_long else 0])

  def test_other_or_no_answers_rest_with_the_receive_hint(self):
    other_answers = {
      "one_byte": changed(1, 7, CHEOL_FW[1][7][:-2] + "21"),
      "one_missing": cheol_fw(CHEOL_FW[:-1]),
      "none": [],
    }
    old_record = RadarSccKept(SELTOS, None, True, rx_clean=True)  # the 12/20 form: a VIN, no table
    for (name, car_fw), alpha_long, vin in itertools.product(other_answers.items(), (False, True), VINS):
      with self.subTest(answers=name, alpha_long=alpha_long, vin=vin):
        plain = self.start(car_fw, alpha_long, False, vin)
        hint = self.start(car_fw, alpha_long, SccRxHint(SELTOS), vin)
        for kept in (MOVED, old_record):
          cp = self.start(car_fw, alpha_long, kept, vin)
          self.assertEqual(cp.to_bytes(), hint.to_bytes())
          self.assertFalse(cp.openpilotLongitudinalControl)
          self.assertTrue(cp.pcmCruise and cp.alphaLongitudinalAvailable)
          self.assertEqual([c.safetyParam & (LONG | CAM) for c in cp.safetyConfigs], [CAM])
        self.assertEqual(self.start(car_fw, alpha_long, STOCK, vin).to_bytes(), plain.to_bytes())
        self.assertEqual(self.start(car_fw, alpha_long, RadarSccKept(SELTOS, TABLE, True), vin).to_bytes(), plain.to_bytes())
    # the old record at Cheol's own answers: rests with the hint too (its check then writes the table)
    for alpha_long in (False, True):
      self.assertEqual(self.start(cheol_fw(), alpha_long, old_record).to_bytes(),
                       self.start(cheol_fw(), alpha_long, SccRxHint(SELTOS)).to_bytes())

  def test_the_vin_changes_nothing(self):
    for car_fw, kept, alpha_long in itertools.product((cheol_fw(), changed(4, 5, True), []), (MOVED, STOCK, False), (False, True)):
      results = {summary(self.start(car_fw, alpha_long, kept, vin)) for vin in VINS}
      self.assertEqual(len(results), 1, (kept, alpha_long))

  def test_other_cars_and_the_1207_values_as_before(self):
    for platform, alpha_long in itertools.product(sorted(map(str, CAR)), (False, True)):
      if platform == SELTOS:
        continue
      with self.subTest(platform=platform, alpha_long=alpha_long):
        none = self.start(cheol_fw(), alpha_long, False, candidate=platform).to_bytes()
        for kept in (MOVED, STOCK, SccRxHint(SELTOS)):
          self.assertEqual(self.start(cheol_fw(), alpha_long, kept, candidate=platform).to_bytes(), none)
    # the 12/07 values on the Seltos and on the Sorento: what the interface gives them directly, the answers changing nothing
    for alpha_long, value in itertools.product((False, True), (False, True)):
      for car in (CAR.KIA_SELTOS, CAR.KIA_SORENTO):
        with self.subTest(car=car, value=value, alpha_long=alpha_long):
          got = self.start(cheol_fw(), alpha_long, value, candidate=str(car))
          self.assertEqual(summary(got), summary(params(car, self.FP, alpha_long, False, kova_radar_scc_moved=value)))
          self.assertEqual(summary(got), summary(self.start([], alpha_long, value, candidate=str(car))))

  def test_panda_params_are_the_tested_ones(self):
    moved_off = self.start(cheol_fw(), False, MOVED).safetyConfigs[0]
    moved_on = self.start(cheol_fw(), True, MOVED).safetyConfigs[0]
    hint = self.start([], True, MOVED).safetyConfigs[0]
    self.assertEqual(moved_off.safetyParam, panda_tests.TestHyundaiSafetyCameraSCC.SAFETY_PARAM)
    self.assertEqual(moved_on.safetyParam, panda_tests.TestHyundaiLongitudinalSafetyCameraSCC.SAFETY_PARAM)
    self.assertEqual(hint.safetyParam, panda_tests.TestHyundaiSafetyCameraSCC.SAFETY_PARAM)
    for cfg in (moved_off, moved_on, hint):
      self.assertEqual(cfg.safetyModel, SafetyModel.hyundai)


if __name__ == "__main__":
  unittest.main()
