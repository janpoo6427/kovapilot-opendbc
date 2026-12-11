#!/usr/bin/env python3
# KOVA kova_trailerwarnfix_1211 (janpoo 12/11 14:29 '1. A', '3. A'): panda side of the trailer text. With openpilot longitudinal
# (HyundaiSafetyFlags.LONG) panda writes the stock camera's CCNC_0x161 ALERTS_5 6 (DRIVER_ASSISTNCE_SYSTEM_LIMITED_TRAILER_ATTACHED,
# 152|5) as 0 in every frame it forwards to the cluster (hyundai_canfd_ccnc_text_listed), with or without control and a host
# copy; every other bit, value and mode stays. New tests only; the old safety tests are unchanged.
# KOVA kova_trailerwarnfix_1211: 판다가 트레일러 '주행보조 제한' 글(ALERTS_5 6)을 콤마 종방향일 때만 0 으로 — 새 시험(옛 시험 안 고침).
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

TRAILER = 6
# the values next to it that stay (2 WATCH_FOR_SURROUNDING_VEHICLES, 7 driver's face not visible, 11, 12, 19 to 23 HDP)
KEPT = (0, 1, 2, 7, 11, 12, 19, 20, 21, 22, 23)


def alerts_5(dat):
  return (int.from_bytes(dat, "little") >> 152) & 0x1F


class TrailerTextCases:
  LONG = False

  def _check_checksum(self, dat):
    self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x161, None, bytearray(dat)))

  def test_trailer_text(self):
    dat, stock, replaced = self._ccnc_frame(self.CCNC_PERIOD_US, 1, ALERTS_5=TRAILER)
    self.assertEqual(alerts_5(stock), TRAILER)
    self.assertEqual(alerts_5(dat), 0 if self.LONG else TRAILER)
    self.assertEqual(replaced, self.LONG)
    diff = {i for i in range(32) if dat[i] != stock[i]}
    self.assertLessEqual(diff, {0, 1, 19} if self.LONG else set())
    self.assertEqual(dat[19] & 0xE0, stock[19] & 0xE0)  # MUTE (157|3) stays
    self.assertEqual(dat[2], stock[2])  # the stock counter
    self._check_checksum(dat)

  def test_trailer_text_with_warnings_and_sounds(self):
    # a collision warning, the sounds, MUTE and a kept text in the same frame stay; only the ALERTS_5 bits change
    values = {"ALERTS_1": 11, "SOUNDS_1": 3, "SOUNDS_3": 5, "SOUNDS_4": 2, "MUTE": 1, "ALERTS_3": 17}
    for counter in (3, 200):
      dat, stock, _ = self._ccnc_frame(counter * self.CCNC_PERIOD_US, counter, **values, ALERTS_5=TRAILER)
      expected = bytes(self._ccnc_stock_msg(counter, 2, **values, ALERTS_5=0 if self.LONG else TRAILER)[0].data[0:32])
      self.assertEqual(dat, expected, counter)
      self._check_checksum(dat)

  def test_neighbors_stay(self):
    frame = 0
    for value in KEPT:
      frame += 1
      dat, stock, replaced = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame, ALERTS_5=value)
      self.assertEqual((alerts_5(dat), replaced, dat), (value, False, stock), value)
    for value in (3, 4, 5):  # the stock cruise texts as before (kova_advmsg_1203)
      frame += 1
      dat, _, replaced = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame, ALERTS_5=value)
      self.assertEqual((alerts_5(dat), replaced), (0, True) if self.LONG else (value, False), value)

  def test_trailer_text_with_copy_and_control(self):
    # with lateral control and a fresh kept host copy: the host fields from the copy, then the trailer text 0 with LONG
    self.safety.set_controls_allowed(True)
    self._ccnc_frame(self.CCNC_PERIOD_US, 1, ALERTS_5=TRAILER)
    copy = self._ccnc_stock_msg(1, 0, **{**self.CCNC_ENGAGED, "ALERTS_5": TRAILER})
    self.assertTrue(self._ccnc_keep(self.CCNC_PERIOD_US + self.CCNC_HOST_DELAY_US, copy))
    dat, stock, replaced = self._ccnc_frame(2 * self.CCNC_PERIOD_US, 2, ALERTS_5=TRAILER)
    self.assertTrue(replaced)
    self.assertEqual(alerts_5(dat), 0 if self.LONG else TRAILER)
    self.assertEqual(dat[19] & 0xE0, stock[19] & 0xE0)
    self._check_checksum(dat)

  def test_follow_longitudinal(self):
    # the setting comes with a new session (the next start): off, on, off
    for on in (False, True, False):
      self._set_longitudinal(on)
      dat, _, replaced = self._ccnc_frame(5 * self.CCNC_PERIOD_US, 5, ALERTS_5=TRAILER)
      self.assertEqual((alerts_5(dat), replaced), (0, True) if on else (TRAILER, False), on)


class TestHyundaiCanfdTrailerText(TrailerTextCases, base_tests.TestHyundaiCanfdAngleSteering):
  LONG = False

  def test_trailer_text_with_stock_lfa_green(self):
    # ALT_EXP_STOCK_LFA_GREEN does not change it: without openpilot longitudinal the trailer text stays
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)
    dat, stock, replaced = self._ccnc_frame(self.CCNC_PERIOD_US, 1, ALERTS_5=TRAILER)
    self.assertEqual((alerts_5(dat), replaced, dat), (TRAILER, False, stock))


class TestHyundaiCanfdTrailerTextLong(TrailerTextCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  LONG = True

  def test_copy_without_control(self):
    # display only (no control): a copy may carry the trailer text as 0 (the host clears the same list) or as the stock 6,
    # not another value; the cluster gets 0 either way
    self._ccnc_display_mode()
    self.safety.set_controls_allowed(False)
    frame = 0
    for copy_value, accepted in ((0, True), (TRAILER, True), (7, False), (2, False)):
      frame += 1
      self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame, ALERTS_5=TRAILER)
      copy = self._ccnc_stock_msg(frame, 0, **{**self.CCNC_GRAY, "ALERTS_5": copy_value})
      self.assertEqual(self._ccnc_keep(frame * self.CCNC_PERIOD_US + self.CCNC_HOST_DELAY_US, copy), accepted, copy_value)
      frame += 1
      dat, _, _ = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame, ALERTS_5=TRAILER)
      self.assertEqual(alerts_5(dat), 0, copy_value)
      self._check_checksum(dat)

  def test_trailer_text_with_stock_lfa_green(self):
    # the IONIQ 9 of rlog 00000808: openpilot longitudinal and ALT_EXP_STOCK_LFA_GREEN (alternativeExperience 32192)
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)
    dat, stock, replaced = self._ccnc_frame(self.CCNC_PERIOD_US, 1, ALERTS_5=TRAILER)
    self.assertEqual((alerts_5(dat), replaced), (0, True))
    self.assertLessEqual({i for i in range(32) if dat[i] != stock[i]}, {0, 1, 19})
    self._check_checksum(dat)

  def test_double_chime_with_only_the_trailer_text(self):
    # kova_stocklfachime_1209 with ALT_EXP_STOCK_LFA_GREEN: with the trailer text cleared no text is left, so a camera double
    # chime that the kept copy took down to 0 goes 0 too (like carrot: SOUNDS_4 0 when ALERTS_1 is 0); with a text left it stays
    camera = {"SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "SETSPEED_SPEED": 60, "LFA_ICON": 2, "HDA_ICON": 2,
              "LKA_ICON": 1, "FCA_ICON": 0, "ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": 0, "ALERTS_4": 0, "SOUNDS_4": 2}
    for extra, chime in (({}, 0), ({"ALERTS_1": 11}, 2), ({"ALERTS_3": 17}, 2)):
      self.setUp()
      self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)
      self.safety.set_controls_allowed(True)
      cam = {**camera, **extra, "ALERTS_5": TRAILER}
      self._ccnc_frame(1_000_000, 1, 2, **cam)
      self.assertTrue(self._ccnc_keep(1_010_000, self._ccnc_stock_msg(2, 0, **{**cam, "SOUNDS_4": 0})))
      dat, _, _ = self._ccnc_frame(1_030_000, 3, 2, **cam)
      self.assertEqual(((dat[21] >> 4) & 0x7, alerts_5(dat)), (chime, 0), extra)

  def test_other_cars_not_touched(self):
    # other CAN-FD cars (torque steering, openpilot longitudinal: no angle steering harness): panda never changes a CCNC_0x161
    for param in (base_tests.TestHyundaiCanfdLKASteeringLongEV.SAFETY_PARAM, int(HyundaiSafetyFlags.LONG),
                  int(HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC)):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, int(param))
      self.safety.init_tests()
      for value in (TRAILER, 3):
        self.safety.set_timer(self.CCNC_PERIOD_US)
        msg = self.packer.make_can_msg_safety("CCNC_0x161", 2, {"ALERTS_5": value, "COUNTER": 1})
        out = libsafety_py.make_CANPacket(0x161, 2, bytes(msg[0].data[0:32]))
        self.assertFalse(self.safety.safety_fwd_replace(msg, out), (param, value))
        self.assertEqual(bytes(out[0].data[0:32]), bytes(msg[0].data[0:32]), (param, value))


if __name__ == "__main__":
  unittest.main()
