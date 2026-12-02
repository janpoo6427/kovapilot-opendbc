"""KOVA kova_lanemode2_1202 (janpoo 12/02 10:47, decision 2 A): while openpilot steers, the cluster LKA icon (CCNC_0x161
LKA_ICON bits 30-32) shows the kovapilot lane centering (hudControl.laneCentering): green 4 while it acts, gray 3 while it
rests or with the setting off; without openpilot steering the camera's value stays.

KOVA: 콤마가 조향 중이면 계기판 LKA 아이콘을 가운데 보정 상태로(들어가면 초록 4, 쉬면 회색 3), 조향 안 하면 카메라 값 그대로."""
import random
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_hands_on import CHECKSUM_BITS, DBC_NAME, bits, copy_of, random_ccnc
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.safety import ALTERNATIVE_EXPERIENCE

LKA_BITS = {30, 31, 32}


def raw_lka(dat):
  return (dat[3] >> 6) | ((dat[4] & 1) << 2)


class TestLkaIconValue(unittest.TestCase):
  def test_switch_and_values(self):
    self.assertTrue(hyundaicanfd.DRAW_LKA_ICON)
    self.assertEqual((hyundaicanfd.CCNC_LKA_ICON_GREEN, hyundaicanfd.CCNC_LKA_ICON_GRAY), (4, 3))
    self.assertEqual(hyundaicanfd.ccnc_lka_icon(True), 4)
    self.assertEqual(hyundaicanfd.ccnc_lka_icon(False), 3)

  def test_copy_changes_only_the_lka_icon(self):
    packer = CANPacker(DBC_NAME)
    rng = random.Random(0x1202)
    for _ in range(300):
      _, dat, _ = random_ccnc(packer, rng)
      icon = rng.choice((3, 4))
      _, out, _ = copy_of(packer, dat, clear_hands_on=False, lka_icon=icon)
      before, after = bits(dat), bits(out)
      changed = {i for i in range(len(before)) if before[i] != after[i]}
      self.assertTrue(changed <= (LKA_BITS | CHECKSUM_BITS), changed - LKA_BITS - CHECKSUM_BITS)
      self.assertEqual(raw_lka(out), icon)
      self.assertEqual(out[2], dat[2])  # stock COUNTER
      # without lka_icon the camera's icon stays
      _, out, _ = copy_of(packer, dat, clear_hands_on=False)
      self.assertEqual(raw_lka(out), raw_lka(dat))


def car_control(enabled, lat_active, lane_centering):
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.latActive = lat_active
  CC.hudControl.laneCentering = lane_centering
  return CC.as_reader()


class TestLkaIconController(unittest.TestCase):
  def _copies(self, alt_exp, enabled, lat_active, lane_centering, stock_icon=3, frames=40):
    helper = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), True, False, False)
    CI = CarInterface(CP)
    CP.alternativeExperience = alt_exp
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    icons = []
    for frame in range(frames):
      msgs = []
      if frame % 5 == 0:
        msgs.append(CanData(*packer.make_can_msg("CCNC_0x161", CanBus(CP).CAM, {"COUNTER": frame // 5, "LKA_ICON": stock_icon})))
      t = (frame + 1) * STEP_NS
      CI.update([(t, msgs)])
      _, sends = CI.apply(car_control(enabled, lat_active, lane_centering), t)
      icons += [raw_lka(s[1]) for s in sends if s[0] == 0x161]
    return icons

  def test_green_while_centering_gray_while_resting(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC):
      icons = self._copies(alt_exp, True, True, True, stock_icon=3)
      self.assertGreater(len(icons), 3)
      self.assertEqual(set(icons), {4}, alt_exp)
      icons = self._copies(alt_exp, True, True, False, stock_icon=4)
      self.assertGreater(len(icons), 3)
      self.assertEqual(set(icons), {3}, alt_exp)

  def test_always_on_lateral_without_cruise(self):
    icons = self._copies(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, False, True, True, stock_icon=3)
    self.assertGreater(len(icons), 3)
    self.assertEqual(set(icons), {4})
    # latActive without cruise and without always-on lateral (no lateral HUD, no green LFA): the camera's icon
    icons = self._copies(ALTERNATIVE_EXPERIENCE.DEFAULT, False, True, True, stock_icon=3)
    self.assertEqual(set(icons), {3})

  def test_camera_icon_when_not_steering(self):
    # openpilot cruise engaged without steering: the copy keeps the camera's icon, also with laneCentering set
    for stock_icon in (0, 1, 3, 4):
      icons = self._copies(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True, False, True, stock_icon=stock_icon)
      self.assertGreater(len(icons), 3)
      self.assertEqual(set(icons), {stock_icon})

  def test_switch_off_keeps_the_camera_icon(self):
    with mock.patch.object(hyundaicanfd, "DRAW_LKA_ICON", False):
      icons = self._copies(ALTERNATIVE_EXPERIENCE.DEFAULT, True, True, True, stock_icon=3)
    self.assertGreater(len(icons), 3)
    self.assertEqual(set(icons), {3})


if __name__ == "__main__":
  unittest.main()
