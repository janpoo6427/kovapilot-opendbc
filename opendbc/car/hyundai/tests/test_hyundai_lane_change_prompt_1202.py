"""KOVA kova_lfapress2_1202 (janpoo 12/02 08:01): the cluster copy of CCNC_0x161 drops only the stock camera text
ALERTS_2 6 PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST while openpilot steers; every other bit stays stock."""
import random
import unittest
from unittest import mock

from opendbc.can import CANDefine, CANParser
from opendbc.can import CANPacker
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.tests.test_hyundai_hands_on import (CHECKSUM_BITS, DBC_NAME, TestCcncController, bits, copy_of,
                                                            random_ccnc)
from opendbc.car.hyundai.tests.test_hyundai_blindspot import ioniq9

ALERTS_2_BITS = set(range(134, 139))
OTHER_ALERTS_2 = [0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 21, 31]


class TestLaneChangePromptCopy(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.rng = random.Random(0x1202)

  def test_signal(self):
    values = CANDefine(DBC_NAME).dv["CCNC_0x161"]["ALERTS_2"]
    self.assertEqual(values[hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT], "PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST")
    self.assertTrue(hyundaicanfd.CLEAR_LANE_CHANGE_OK_PROMPT)

  def test_prompt_removed_only(self):
    for clear_hands_on in (False, True):
      for _ in range(300):
        _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_2=hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT)
        _, out, _ = copy_of(self.packer, dat, clear_hands_on=clear_hands_on, clear_lane_change_prompt=True)
        before, after = bits(dat), bits(out)
        changed = {i for i in range(len(before)) if before[i] != after[i]}
        self.assertTrue(changed <= (ALERTS_2_BITS | CHECKSUM_BITS), changed - ALERTS_2_BITS - CHECKSUM_BITS)
        self.assertEqual([after[i] for i in sorted(ALERTS_2_BITS)], [0] * 5)
        self.assertEqual(out[2], dat[2])  # stock COUNTER kept
        self.assertEqual(out[20] & 0xF0, dat[20] & 0xF0)  # SOUNDS_2 kept

  def test_other_texts_kept(self):
    for _ in range(500):
      alerts_2 = self.rng.choice(OTHER_ALERTS_2)
      _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_2=alerts_2)
      _, out, _ = copy_of(self.packer, dat, clear_hands_on=False, clear_lane_change_prompt=True)
      self.assertEqual(out, dat, alerts_2)

  def test_kept_when_not_asked_or_switched_off(self):
    for _ in range(200):
      _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_2=hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT)
      _, out, _ = copy_of(self.packer, dat)  # default: not steering
      self.assertEqual(out, dat)
      with mock.patch.object(hyundaicanfd, "CLEAR_LANE_CHANGE_OK_PROMPT", False):
        _, out, _ = copy_of(self.packer, dat, clear_lane_change_prompt=True)
      self.assertEqual(out, dat)


class TestLaneChangePromptController(unittest.TestCase):
  def _alerts_2(self, lat_active, alerts_2):
    _, CI, packer = ioniq9()
    parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], CanBus(CI.CP).ECAN)
    out = []
    for frame in range(20):
      ccnc = {"COUNTER": frame // 5, "ALERTS_2": alerts_2, "LKA_ICON": 4} if frame % 5 == 0 else None
      for s in TestCcncController.step(None, CI, packer, frame, lat_active, ccnc):
        parser.update([(frame + 1, [s])])
        out.append(parser.vl["CCNC_0x161"]["ALERTS_2"])
    return out

  def test_ioniq9_prompt_removed_while_steering(self):
    self.assertEqual(self._alerts_2(True, hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT), [0] * 4)
    self.assertEqual(self._alerts_2(True, 4), [4] * 4)  # HIGHWAY_DRIVING_ASSIST_DEACTIVATED stays

  def test_ioniq9_no_copy_when_not_steering(self):
    # no openpilot steering: no copy at all (the stock frame and its text go to the cluster)
    self.assertEqual(self._alerts_2(False, hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT), [])


if __name__ == "__main__":
  unittest.main()
