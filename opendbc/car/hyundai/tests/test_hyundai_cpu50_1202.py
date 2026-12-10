"""KOVA kova_cpu50_1202: the per-step shortcuts in card give what the code before them gave.

- clip_one/interp_one: the same float, bit for bit, as float(np.clip(...)) and float(np.interp(...)).
- flags tested once when CarState and CarController are made: the same as testing CarParams.flags every step.
- stock_hda_sync_supported/stock_hands_off_clear_supported worked out once per CarParams combination: the same answer.
"""
import math
import random
import struct
import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai import stock_hda_road, stock_hda_sync
from opendbc.car.hyundai.carcontroller import ANGLE_FILTER_RC_BP, ANGLE_FILTER_RC_V, clip_one, interp_one
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags

EDGES = [0.0, -0.0, 1.0, -1.0, 0.5, 1e-300, -1e-300, math.inf, -math.inf, math.nan, 175.0, -175.0]

CS_FLAGS = {
  "flag_canfd": HyundaiFlags.CANFD,
  "flag_ev": HyundaiFlags.EV,
  "flag_ev_or_hybrid": HyundaiFlags.EV | HyundaiFlags.HYBRID,
  "flag_has_bsm": HyundaiFlags.HAS_BSM,
  "flag_canfd_camera_scc": HyundaiFlags.CANFD_CAMERA_SCC,
  "flag_lka_steer_msg": HyundaiFlags.CANFD_LKA_STEER_MSG,
  "flag_lka_steer_msg_alt": HyundaiFlags.CANFD_LKA_STEER_MSG_ALT,
}
CC_FLAGS = {
  "flag_canfd": HyundaiFlags.CANFD,
  "flag_lka_steering": HyundaiFlags.CANFD_LKA_STEER_MSG,
}
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
CS_KOVA_FLAGS = {
  "flag_angle_steering": HyundaiKovaFlags.CANFD_ANGLE_STEERING,
  "flag_long_candidate": HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE,
  "flag_side_cells": HyundaiKovaFlags.CANFD_SIDE_CELLS,
}
CC_KOVA_FLAGS = {
  "flag_angle_steering": HyundaiKovaFlags.CANFD_ANGLE_STEERING,
  "flag_long_candidate": HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE,
}


def bits(x):
  return struct.pack("<d", x)


class TestNumberShortcuts(unittest.TestCase):
  def test_clip_one_is_np_clip(self):
    rng = random.Random(1202)
    values = EDGES + [rng.uniform(-300, 300) for _ in range(200)] + [0.004 * rng.randint(0, 250) for _ in range(30)]
    limits = EDGES + [rng.uniform(-200, 200) for _ in range(8)]
    for x in values:
      for lo in limits:
        for hi in limits:
          got, want = clip_one(x, lo, hi), float(np.clip(x, lo, hi))
          self.assertIs(type(got), float)
          self.assertEqual(bits(got), bits(want), (x, lo, hi))
    for x in range(-3, 4):
      self.assertEqual(bits(clip_one(x, 0, 1)), bits(float(np.clip(x, 0, 1))))

  def test_interp_one_is_np_interp(self):
    rng = random.Random(1202)
    for xp, fp in (([0.5, 1.5], [1.0, 0.85]), ([2.0, 22.0], [0.1, 0.3]), (ANGLE_FILTER_RC_BP, ANGLE_FILTER_RC_V)):
      points = list(xp) + [math.nextafter(v, math.inf) for v in xp] + [math.nextafter(v, -math.inf) for v in xp]
      for x in EDGES + points + [rng.uniform(-5, 60) for _ in range(2000)]:
        got, want = interp_one(x, xp, fp), float(np.interp(x, xp, fp))
        self.assertIs(type(got), float)
        self.assertEqual(bits(got), bits(want), (x, xp, fp))


class TestFlagsOnce(unittest.TestCase):
  def car_params(self):
    helper = test_hyundai.TestHyundaiFingerprint
    yield CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), False, False, False)
    yield CarInterface.get_params(CAR.KIA_SELTOS, gen_empty_fingerprint(), [], False, False, False)
    for car in (CAR.KIA_EV6, CAR.HYUNDAI_IONIQ_5, CAR.HYUNDAI_SONATA, CAR.HYUNDAI_TUCSON_4TH_GEN):
      yield CarInterface.get_non_essential_params(car)

  def test_flags_match_carparams(self):
    for CP in self.car_params():
      CI = CarInterface(CP)
      for name, flag in CS_FLAGS.items():
        self.assertEqual(getattr(CI.CS, name), bool(CP.flags & flag), (CP.carFingerprint, name))
      for name, flag in CC_FLAGS.items():
        self.assertEqual(getattr(CI.CC, name), bool(CP.flags & flag), (CP.carFingerprint, name))
      for name, flag in CS_KOVA_FLAGS.items():
        self.assertEqual(getattr(CI.CS, name), bool(CP.kovaFlags & flag), (CP.carFingerprint, name))
      for name, flag in CC_KOVA_FLAGS.items():
        self.assertEqual(getattr(CI.CC, name), bool(CP.kovaFlags & flag), (CP.carFingerprint, name))

  def test_flags_changed_after_the_interface_are_followed(self):
    CP = next(iter(self.car_params()))
    CI = CarInterface(CP)
    self.assertTrue(CI.CC.flag_angle_steering and CI.CS.flag_angle_steering)
    CP.kovaFlags &= ~HyundaiKovaFlags.CANFD_ANGLE_STEERING.value
    CI.CC.read_flags()
    CI.CS.read_flags()
    self.assertFalse(CI.CC.flag_angle_steering)
    self.assertFalse(CI.CS.flag_angle_steering)

  def test_supported_once_matches(self):
    rng = random.Random(1202)
    members = [int(f) for f in HyundaiFlags]
    for _ in range(3000):
      flags = sum(f for f in members if rng.random() < 0.4)
      CP = SimpleNamespace(brand=rng.choice(("hyundai", "toyota")), flags=flags, openpilotLongitudinalControl=rng.random() < 0.5)
      for _ in range(2):  # the second answer comes from the stored one
        self.assertEqual(stock_hda_sync.stock_hda_sync_supported(CP), stock_hda_sync._stock_hda_sync_supported(CP))
        self.assertEqual(stock_hda_road.stock_hands_off_clear_supported(CP), stock_hda_road._stock_hands_off_clear_supported(CP))


if __name__ == "__main__":
  unittest.main()
