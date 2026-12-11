#!/usr/bin/env python3
# KOVA kova_stocklfachime_1209 (janpoo 12/09 00:39·01:26 'A'): the host side of removing the stock camera's double chime
# (CCNC_0x161 SOUNDS_4 2) with the stock LFA green flag, while openpilot steers and no text is left on the cluster.
# New tests only; the old car tests are unchanged.
# KOVA kova_stocklfachime_1209: 순정 LFA 초록 때 카메라 '두 번 울림'만 지우는 호스트 쪽 새 시험(옛 시험은 안 고침).
import itertools
import math
import random
import unittest
from unittest import mock

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CCNC_ADAS_TEXTS, create_ccnc_hands_on_cleared, hkg_can_fd_checksum
from opendbc.car.hyundai.tests import test_hyundai

DBC_NAME = "hyundai_canfd_generated"
# a camera frame while the stock camera believes it steers: LFA green, HDA, no text, the double chime
CAMERA = {"COUNTER": 7, "LFA_ICON": 2, "HDA_ICON": 2, "LKA_ICON": 1, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2,
          "SETSPEED_SPEED": 60, "ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": 0, "ALERTS_4": 0, "ALERTS_5": 0,
          "SOUNDS_1": 0, "SOUNDS_2": 0, "SOUNDS_3": 0, "SOUNDS_4": 2, "LANELINE_LEFT": 2, "LANELINE_RIGHT": 2}
SIGNALS = ("SOUNDS_1", "SOUNDS_2", "SOUNDS_3", "SOUNDS_4", "MUTE", "ALERTS_1", "ALERTS_2", "ALERTS_3", "ALERTS_4", "ALERTS_5")


class TestStockLfaChime(unittest.TestCase):
  def setUp(self):
    self.controller, _, _ = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.packer = CANPacker(DBC_NAME)

  def _copy(self, ccnc, steering=True, green=True, long=False, **kwargs):
    """The cluster copy as carcontroller makes it (clear_hands_on and clear_lane_change_prompt = CC.latActive)."""
    args = dict(lateral_active=steering, clear_hands_on=steering, clear_lane_change_prompt=steering, clear_adas_texts=long,
                stock_lfa_green=green)
    args.update(kwargs)
    _, dat, _ = create_ccnc_hands_on_cleared(self.packer, self.CAN, dict(ccnc), **args)
    return dat

  def _old(self, ccnc, **kwargs):
    """The copy without the kova_stocklfachime_1209 block (its value made impossible): the function as in 6b9c4796c."""
    with mock.patch.object(hyundaicanfd, "CCNC_DOUBLE_CHIME", -1):
      return self._copy(ccnc, **kwargs)

  @staticmethod
  def _signals(dat):
    parser = CANParser(DBC_NAME, [("CCNC_0x161", math.nan)], 0)
    parser.update([(1, [(0x161, dat, 0)])])
    return parser.vl["CCNC_0x161"]

  def _sound(self, dat):
    return self._signals(dat)["SOUNDS_4"]

  def _check_cleared(self, ccnc, **kwargs):
    """Cleared: SOUNDS_4 0, and the copy is the old copy of the same frame without the chime (byte 21 bits 4-6 and the checksum
    are the only bytes that differ from the old copy of the chiming frame)."""
    new = self._copy(ccnc, **kwargs)
    self.assertEqual(self._sound(new), 0)
    self.assertEqual(new, self._old({**ccnc, "SOUNDS_4": 0}, **kwargs))
    old = self._old(ccnc, **kwargs)
    self.assertEqual(self._sound(old), 2)
    diff = {i for i in range(32) if new[i] != old[i]}
    self.assertIn(21, diff)
    self.assertLessEqual(diff, {0, 1, 21})
    self.assertEqual(new[21] ^ old[21], 0x20)
    self.assertEqual(int.from_bytes(new[0:2], "little"), hkg_can_fd_checksum(0x161, None, bytearray(new)))

  def _check_kept(self, ccnc, sound=2, **kwargs):
    """Kept: the copy is the old copy byte for byte, SOUNDS_4 as the camera's."""
    new = self._copy(ccnc, **kwargs)
    self.assertEqual(self._sound(new), sound)
    self.assertEqual(new, self._old(ccnc, **kwargs))

  def test_chime_without_text_cleared_while_steering(self):
    self._check_cleared(CAMERA)
    self._check_cleared(CAMERA, long=True)

  def test_chime_cleared_after_texts_kova_removes(self):
    # the hands-on texts (while openpilot steers), the 'press OK' text 6, and with openpilot longitudinal the listed ADAS texts:
    # removed first, then no text is left
    for alert in hyundaicanfd.CCNC_HANDS_ON_ALERTS:
      self._check_cleared({**CAMERA, "ALERTS_2": alert, "SOUNDS_2": 3})
    self._check_cleared({**CAMERA, "ALERTS_2": hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT})
    for name, listed in CCNC_ADAS_TEXTS.items():
      for value in listed:
        self._check_cleared({**CAMERA, name: value}, long=True)
        if name == "ALERTS_2" and value == hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT:
          # the 'press OK' text also goes without openpilot longitudinal while openpilot steers (kova_lfapress2_1202)
          self._check_cleared({**CAMERA, name: value}, long=False)
        else:
          # without openpilot longitudinal that text stays, so the chime stays
          self._check_kept({**CAMERA, name: value}, long=False)

  def test_chime_with_a_text_left_stays(self):
    texts = [("ALERTS_1", v) for v in (1, 2, 11, 21, 33)] + [("ALERTS_2", v) for v in (5, 7, 8, 9, 10, 12, 16, 21)]
    texts += [("ALERTS_3", v) for v in (17, 18, 26)] + [("ALERTS_4", v) for v in (3, 5, 64, 120, 245)]
    texts += [("ALERTS_5", v) for v in (1, 2, 7, 11, 12)]  # KOVA kova_trailerwarnfix_1211: 6 (trailer) is listed now, 7 stays
    for (name, value), long in itertools.product(texts, (False, True)):
      self._check_kept({**CAMERA, name: value}, long=long)
    # a listed ADAS text with a text that stays
    self._check_kept({**CAMERA, "ALERTS_3": 8, "ALERTS_1": 1}, long=True)

  def test_flag_off_chime_stays(self):
    for steering, long in itertools.product((False, True), repeat=2):
      self._check_kept(CAMERA, green=False, steering=steering, long=long)

  def test_not_steering_chime_stays(self):
    for long in (False, True):
      self._check_kept(CAMERA, steering=False, long=long)
    # the hands-on argument alone decides (carcontroller passes CC.latActive)
    self._check_kept(CAMERA, clear_hands_on=False)

  def test_other_sound_values_stay(self):
    for value in (0, 1, 3, 4, 5, 6, 7):
      for green, steering in itertools.product((False, True), repeat=2):
        self._check_kept({**CAMERA, "SOUNDS_4": value}, sound=value, green=green, steering=steering)

  def test_other_sounds_and_fields_as_before(self):
    for s1, s2, s3 in itertools.product((0, 3, 6), (0, 2, 3, 6), (0, 3, 5)):
      ccnc = {**CAMERA, "SOUNDS_1": s1, "SOUNDS_2": s2, "SOUNDS_3": s3, "MUTE": 1}
      self._check_cleared(ccnc)
      got, want = self._signals(self._copy(ccnc)), self._signals(self._old(ccnc))
      for name in SIGNALS:
        if name != "SOUNDS_4":
          self.assertEqual(got[name], want[name], (name, s1, s2, s3))

  def test_flag_off_is_the_old_copy_byte_for_byte(self):
    rng = random.Random(1209)
    texts = [0, 0, 0, 1, 2, 3, 6, 8, 17, 21]
    for _ in range(400):
      ccnc = {**CAMERA, "COUNTER": rng.randrange(256), "LFA_ICON": rng.randrange(4), "SOUNDS_4": rng.choice((0, 2, 2, 3)),
              "SOUNDS_2": rng.choice((0, 3)), "ALERTS_1": rng.choice((0, 0, 0, 1)), "ALERTS_2": rng.choice(texts),
              "ALERTS_3": rng.choice(texts), "ALERTS_4": rng.choice((0, 0, 1, 16, 3)), "ALERTS_5": rng.choice((0, 0, 3, 2))}
      kwargs = dict(steering=rng.random() < 0.7, long=rng.random() < 0.5, stock_hands_off=rng.random() < 0.3)
      new_off = self._copy(ccnc, green=False, **kwargs)
      self.assertEqual(new_off, self._old(ccnc, green=False, **kwargs))
      self.assertEqual(self._sound(new_off), ccnc["SOUNDS_4"])
      # with the flag on only the double chime without a text left goes, byte 21 bits 4-6 and the checksum
      new_on, old_on = self._copy(ccnc, **kwargs), self._old(ccnc, **kwargs)
      if new_on != old_on:
        self.assertEqual(self._sound(old_on), 2)
        self.assertEqual(self._sound(new_on), 0)
        self.assertTrue(kwargs["steering"])
        diff = {i for i in range(32) if new_on[i] != old_on[i]}
        self.assertIn(21, diff)
        self.assertLessEqual(diff, {0, 1, 21})
        self.assertTrue(all(self._signals(new_on)[name] == 0 for name in hyundaicanfd.CCNC_ALERT_FIELDS))

  def test_checksum(self):
    for ccnc in (CAMERA, {**CAMERA, "ALERTS_2": 1}, {**CAMERA, "SOUNDS_4": 3}):
      dat = self._copy(ccnc)
      self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x161, None, bytearray(dat)))


if __name__ == "__main__":
  unittest.main()
