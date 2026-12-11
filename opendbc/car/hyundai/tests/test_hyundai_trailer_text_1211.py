"""KOVA kova_trailerwarnfix_1211 (janpoo 12/11 14:29 "1. A", "3. A"): with openpilot longitudinal the cluster copy of CCNC_0x161 drops
the stock camera's ALERTS_5 6 (DRIVER_ASSISTNCE_SYSTEM_LIMITED_TRAILER_ATTACHED; IONIQ 9 rlog 00000808 with a trailer, like carrot
_suppress_trailer_mode_warning), with or without openpilot steering; every other bit, the sounds and other cars stay. panda clears
the same value (opendbc/safety/tests/test_hyundai_canfd_trailer_text_1211.py). New tests only.

KOVA: 종방향 켬이면 트레일러 '주행보조 제한' 글(ALERTS_5 6)을 사본에서 뺌, 다른 비트·소리·다른 차는 그대로 — 새 시험."""
import random
import unittest

from opendbc.can import CANDefine, CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car, car_control
from opendbc.car.hyundai.tests.test_hyundai_hands_on import CHECKSUM_BITS, DBC_NAME, bits, copy_of, random_ccnc
from opendbc.car.hyundai.values import CAR, DBC

TRAILER = 6
ALERTS_5_BITS = set(range(152, 157))
SOUND_BYTES = slice(20, 22)
# the other text fields at a value the copy never changes, so only ALERTS_5 can change
OTHER_TEXTS = {"ALERTS_2": 0, "ALERTS_3": 0, "ALERTS_4": 0}


class TestTrailerTextList(unittest.TestCase):
  def test_listed(self):
    dv = CANDefine(DBC_NAME).dv["CCNC_0x161"]
    self.assertEqual(dv["ALERTS_5"][TRAILER], "DRIVER_ASSISTNCE_SYSTEM_LIMITED_TRAILER_ATTACHED")
    self.assertIn(TRAILER, hyundaicanfd.CCNC_ADAS_TEXTS["ALERTS_5"])
    for value in (1, 2, 7, 11, 12, 19, 20, 21, 22, 23):  # the neighbors stay
      self.assertNotIn(value, hyundaicanfd.CCNC_ADAS_TEXTS["ALERTS_5"], value)


class TestTrailerTextCopy(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.rng = random.Random(0x1211)

  def test_trailer_text_removed_only(self):
    for clear_hands_on in (False, True):
      for _ in range(300):
        _, dat, _ = random_ccnc(self.packer, self.rng, **OTHER_TEXTS, ALERTS_5=TRAILER)
        _, out, _ = copy_of(self.packer, dat, clear_hands_on=clear_hands_on, clear_adas_texts=True)
        before, after = bits(dat), bits(out)
        changed = {i for i in range(len(before)) if before[i] != after[i]}
        self.assertTrue(changed <= (ALERTS_5_BITS | CHECKSUM_BITS), changed - ALERTS_5_BITS - CHECKSUM_BITS)
        self.assertEqual([after[i] for i in sorted(ALERTS_5_BITS)], [0] * 5)
        self.assertEqual(out[2], dat[2])  # stock COUNTER kept
        self.assertEqual(out[SOUND_BYTES], dat[SOUND_BYTES])  # the sounds stay
        self.assertEqual(out[19] & 0xE0, dat[19] & 0xE0)  # MUTE stays

  def test_kept_without_longitudinal(self):
    for _ in range(300):
      _, dat, _ = random_ccnc(self.packer, self.rng, **OTHER_TEXTS, ALERTS_5=TRAILER)
      _, out, _ = copy_of(self.packer, dat)
      self.assertEqual(out, dat)


class TestTrailerTextController(unittest.TestCase):
  STOCK = {**STOCK_MAIN_OFF, "ALERTS_1": 11, "ALERTS_5": TRAILER, "SOUNDS_1": 3}

  def test_ioniq9_long_removed_also_without_steering(self):
    sent = 0
    for enabled, lat_active in ((True, True), (True, False), (False, True), (False, False)):
      car = Car(long=True)
      car.step()
      copy = car.copy(car_control(enabled, lat_active), self.STOCK)
      if copy is not None:
        sent += 1
        self.assertEqual((copy["ALERTS_1"], copy["ALERTS_5"], copy["SOUNDS_1"]), (11, 0, 3), (enabled, lat_active))
    self.assertGreaterEqual(sent, 3)

  def test_ioniq9_without_longitudinal_as_before(self):
    car = Car(long=False)
    car.step()
    copy = car.copy(car_control(True, True), self.STOCK)
    self.assertEqual((copy["ALERTS_1"], copy["ALERTS_5"], copy["SOUNDS_1"]), (11, TRAILER, 3))

  def test_other_cars_no_copy(self):
    # a CAN-FD torque steering car and a CAN car never send a CCNC_0x161 copy, with or without openpilot longitudinal
    for name in (CAR.HYUNDAI_IONIQ_5, CAR.KIA_SORENTO):
      for long in (False, True):
        CP = CarInterface.get_params(name, gen_empty_fingerprint(), [], long, False, False)
        CI = CarInterface(CP)
        packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
        msgs = []
        if "CCNC_0x161" in packer.dbc.name_to_msg:
          msgs.append(packer.make_can_msg("CCNC_0x161", CanBus(CP).CAM, {"COUNTER": 1, **self.STOCK}))
        sends = []
        for i in range(1, 11):
          CI.update([(i * STEP_NS, [CanData(*m) for m in msgs])])
          _, out = CI.apply(car_control(True, True), i * STEP_NS)
          sends += out
        self.assertEqual([s for s in sends if s[0] == 0x161], [], (name, long))


if __name__ == "__main__":
  unittest.main()
