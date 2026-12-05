#!/usr/bin/env python3
"""KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B'): panda takes the cluster lane change arrows (CCNC_0x161 LCA_LEFT_ARROW /
LCA_RIGHT_ARROW, byte 7 bits 1-6) and the target lane (LANE_LEFT / LANE_RIGHT, byte 15 bits 0-5) from the kept host copy only
with lateral control (HYUNDAI_CANFD_CCNC_HOST_BITS). Without control the stock values go to the cluster and a copy that changes
them is refused (they are not display bits). Run in every angle steering setup of test_hyundai_canfd.py (their own helpers,
without running their tests again).

KOVA: 계기판 화살표·넘어갈 차로 칸은 조향 허락 때만 사본 값, 허락 없으면 순정 값, 허락 없이 바꾼 사본은 거절."""
import random
import re
import unittest
from pathlib import Path

from opendbc.safety.tests import test_hyundai_canfd as canfd

ANGLE_CLASSES = sorted((cls for name, cls in vars(canfd).items()
                        if name.startswith("Test") and isinstance(cls, type) and issubclass(cls, canfd.TestHyundaiCanfdAngleSteering)),
                       key=lambda cls: cls.__name__)
HELPER_METHOD = "test_ccnc_copy_never_goes_out_itself"  # any test of the class: only to build an instance with its setUp
FIELDS = ("LCA_LEFT_ARROW", "LCA_RIGHT_ARROW", "LANE_LEFT", "LANE_RIGHT")
HEADER = Path(canfd.__file__).resolve().parents[1] / "modes" / "hyundai_canfd.h"


def fields(dat):
  return ((dat[7] >> 1) & 0x7, (dat[7] >> 4) & 0x7, dat[15] & 0x7, (dat[15] >> 3) & 0x7)


def table(text, name):
  body = re.search(name + r"\[32\] = \{(.*?)\};", text, re.S).group(1)
  return [int(v, 16) for v in re.findall(r"0x([0-9A-F]{2})U", body)]


class TestCcncLaneChangeDisplaySafety(unittest.TestCase):
  def _setups(self):
    for cls in ANGLE_CLASSES:
      helper = cls(HELPER_METHOD)
      helper.setUp()
      yield cls.__name__, helper

  def test_angle_setups_found(self):
    names = [cls.__name__ for cls in ANGLE_CLASSES]
    self.assertTrue("TestHyundaiCanfdAngleSteering" in names)
    self.assertTrue("TestHyundaiCanfdAngleSteeringLong" in names)
    self.assertGreaterEqual(len(names), 10)

  def test_host_bits_table(self):
    text = HEADER.read_text()
    host = table(text, "HYUNDAI_CANFD_CCNC_HOST_BITS")
    display = table(text, "HYUNDAI_CANFD_CCNC_DISPLAY_BITS")
    self.assertEqual(len(host), 32)
    self.assertEqual((host[7], host[15]), (0x7E, 0x3F))
    self.assertEqual((display[7], display[15]), (0x00, 0x00))  # not display bits

  def test_copy_values_with_control(self):
    rng = random.Random(0x1205)
    cases: list[tuple[tuple[int, ...], tuple[int, ...]]] = [
      ((2, 0, 1, 0), (0, 0, 0, 0)), ((0, 2, 0, 1), (0, 0, 0, 0)), ((2, 2, 0, 0), (0, 0, 0, 0)), ((0, 0, 0, 0), (1, 1, 1, 1)),
      ((7, 7, 7, 7), (0, 0, 0, 0))]
    cases.extend((tuple(rng.randrange(8) for _ in FIELDS), tuple(rng.randrange(8) for _ in FIELDS)) for _ in range(10))
    for name, h in self._setups():
      h.safety.set_controls_allowed(True)
      t = 0
      for frame, (copy, stock) in enumerate(cases, start=1):
        stock_values = dict(zip(FIELDS, stock, strict=True))
        t += h.CCNC_PERIOD_US
        h._ccnc_frame(t, frame & 0xFF, **stock_values)
        msg = h._ccnc_stock_msg(frame & 0xFF, 0, **{**h.CCNC_ENGAGED, **dict(zip(FIELDS, copy, strict=True))})
        self.assertEqual(fields(bytes(msg[0].data[0:32])), copy)
        self.assertTrue(h._ccnc_keep(t + h.CCNC_HOST_DELAY_US, msg), name)
        dat, stock_dat, replaced = h._ccnc_frame(t + h.CCNC_HOST_DELAY_US + 5000, (frame + 1) & 0xFF, **stock_values)
        self.assertTrue(replaced, name)
        self.assertEqual(fields(dat), copy, (name, copy, stock))
        self.assertEqual(fields(stock_dat), stock)
        # every other bit of bytes 7 and 15 (BCA_RIGHT's top bit, ZEROS_5, LANE_ZOOM) stays stock
        self.assertEqual(dat[7] & 0x81, stock_dat[7] & 0x81, name)
        self.assertEqual(dat[15] & 0xC0, stock_dat[15] & 0xC0, name)

  def test_stock_values_without_control(self):
    for name, h in self._setups():
      h.safety.set_controls_allowed(False)
      t = h.CCNC_PERIOD_US
      stock = {"LCA_LEFT_ARROW": 1, "LCA_RIGHT_ARROW": 0, "LANE_LEFT": 0, "LANE_RIGHT": 1}
      h._ccnc_frame(t, 1, **stock)
      h._ccnc_keep(t + h.CCNC_HOST_DELAY_US, h._ccnc_stock_msg(1, 0, **{**h.CCNC_GRAY, "LCA_LEFT_ARROW": 2, "LCA_RIGHT_ARROW": 2,
                                                                      "LANE_LEFT": 1, "LANE_RIGHT": 0}))
      dat, _, _ = h._ccnc_frame(2 * h.CCNC_PERIOD_US, 2, **stock)
      self.assertEqual(fields(dat), (1, 0, 0, 1), name)

  def test_copy_changing_them_needs_control(self):
    checked = 0
    for name, h in self._setups():
      if not h.CCNC_DISPLAY_WITHOUT_CONTROL:
        continue  # no cluster copy without control in this setup (test_hyundai_canfd _ccnc_display_mode)
      h.safety.set_controls_allowed(False)
      self.assertEqual(h._ccnc_display_cycles(1, 3, **h.CCNC_GRAY)[1:], [(True, True)] * 2, name)
      frame = 4
      for field, value in (("LCA_LEFT_ARROW", 2), ("LCA_RIGHT_ARROW", 2), ("LANE_LEFT", 1), ("LANE_RIGHT", 1), ("LCA_LEFT_ARROW", 1)):
        self.assertEqual(h._ccnc_display_cycles(frame, 1, **{**h.CCNC_GRAY, field: value}), [(True, False)], (name, field))
        dat, _, _ = h._ccnc_frame((frame + 1) * h.CCNC_PERIOD_US, (frame + 1) & 0xFF)
        self.assertEqual(fields(dat), (0, 0, 0, 0), (name, field))
        self.assertEqual(h._ccnc_display_cycles(frame + 2, 2, **h.CCNC_GRAY)[1:], [(True, True)], (name, field))
        frame += 4
      checked += 1
    self.assertGreater(checked, 0)


if __name__ == "__main__":
  unittest.main()
