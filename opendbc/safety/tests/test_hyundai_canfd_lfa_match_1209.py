#!/usr/bin/env python3
# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 21:03 판다 A): panda LFAHDA_CLUSTER 0x1E0
# LFA_ICON with ALT_EXP_STOCK_LFA_GREEN (Hyundai CAN FD angle steering): green (2) only from a fresh host green copy with lateral
# control (openpilot steers); otherwise the camera's green (2) and green blink (3) show gray (1), 0 and 1 stay. The camera counter
# stays, the checksum is redone, every other field is the camera's. CCNC_0x161 keeps its LFA_ICON 3 (white). Flag off: as before.
# New tests only (the two changed expectations of the old tests are in test_hyundai_canfd_stock_lfa_1208.py).
# KOVA kova_lfamatch2_1209: 판다 0x1E0 LFA 칸 새 시험(비트 켬: 콤마 조향 = 2, 아니면 카메라 2·3 → 1, 0·1 그대로 / 0x161 의 3 그대로 /
# 비트 끔 = 그대로 / 카운터 그대로·체크섬 다시·다른 칸 카메라 것).
import unittest

import opendbc.safety.tests.test_hyundai_canfd as base_tests
import opendbc.safety.tests.test_hyundai_canfd_stock_lfa_1208 as lfa1208

HOST_MAX_AGE_US = lfa1208.LFAHDA_HOST_MAX_AGE_US
lfahda_icon = lfa1208.lfahda_icon

# camera LFA_ICON -> the cluster's while openpilot does not steer (no fresh host green copy with lateral control)
NOT_STEERING = {0: 0, 1: 1, 2: 1, 3: 1}
CAMERAS = (0, 1, 2, 3)


class LfaMatchBase(lfa1208.StockLfaGreenBase):
  def _fresh(self, allowed=True):
    self.setUp()
    self.safety.set_controls_allowed(allowed)

  def _expect(self, out, camera, shown, counter):
    dat, stock, replaced = out
    msg = f"camera {camera} shown {shown} counter {counter}"
    self.assertEqual(lfahda_icon(stock), camera, msg)
    self.assertEqual(lfahda_icon(dat), shown, msg)
    self.assertEqual(replaced, camera != shown, msg)
    # what the cluster gets = the camera frame with only LFA_ICON as shown (camera counter, checksum redone, the camera's fields)
    self.assertEqual(dat, bytes(self._lfahda_msg(counter, 2, LFA_ICON=shown)[0].data[0:16]), msg)
    self.assertEqual(dat[2], stock[2], msg)
    self.assertTrue({i for i in range(16) if dat[i] != stock[i]} <= {0, 1, 5, 6}, msg)


class TestLfaMatchOn(LfaMatchBase):
  """ALT_EXP_STOCK_LFA_GREEN set."""

  def test_host_green_copy_with_control_shows_green(self):
    for camera in CAMERAS:
      self._fresh()
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      self._expect(self._lfahda_forward(1_010_000, 2, LFA_ICON=camera), camera, 2, 2)
      # still fresh just before the age limit
      self._expect(self._lfahda_forward(1_000_000 + HOST_MAX_AGE_US - 1, 3, LFA_ICON=camera), camera, 2, 3)

  def test_host_gray_copy(self):
    for camera in CAMERAS:
      self._fresh()
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=1))
      self._expect(self._lfahda_forward(1_010_000, 2, LFA_ICON=camera), camera, NOT_STEERING[camera], 2)

  def test_no_host_copy(self):
    for camera in CAMERAS:
      self._fresh()
      self._expect(self._lfahda_forward(1_000_000, 1, LFA_ICON=camera), camera, NOT_STEERING[camera], 1)

  def test_old_host_copy(self):
    for camera in CAMERAS:
      self._fresh()
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      self._expect(self._lfahda_forward(1_000_000 + HOST_MAX_AGE_US, 2, LFA_ICON=camera), camera, NOT_STEERING[camera], 2)

  def test_without_lateral_control(self):
    for camera in CAMERAS:
      # a green copy kept while openpilot steered, then lateral control ends: gray at once, the copy still fresh
      self._fresh()
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      self.safety.set_controls_allowed(False)
      self._expect(self._lfahda_forward(1_010_000, 2, LFA_ICON=camera), camera, NOT_STEERING[camera], 2)
      # never allowed: a green copy is refused, a gray one changes nothing
      self._fresh(allowed=False)
      self.assertFalse(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=1))
      self._expect(self._lfahda_forward(1_010_000, 2, LFA_ICON=camera), camera, NOT_STEERING[camera], 2)

  def test_counters_and_checksum(self):
    for counter in (0, 1, 2, 7, 128, 254, 255):
      for camera in CAMERAS:
        self._fresh()
        self._expect(self._lfahda_forward(1_000_000, counter, LFA_ICON=camera), camera, NOT_STEERING[camera], counter)

  def test_blink_back_to_green_while_steering(self):
    # a camera blink while openpilot steers is green, like the camera green; when it stops steering the blink is gray
    self._fresh()
    self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
    self._expect(self._lfahda_forward(1_010_000, 2, LFA_ICON=3), 3, 2, 2)
    self.assertTrue(self._lfahda_keep(1_020_000, 3, LFA_ICON=1))
    self._expect(self._lfahda_forward(1_030_000, 4, LFA_ICON=3), 3, 1, 4)
    self.assertTrue(self._lfahda_keep(1_040_000, 5, LFA_ICON=2))
    self._expect(self._lfahda_forward(1_050_000, 6, LFA_ICON=3), 3, 2, 6)

  def test_ccnc_0x161_icon_3_unchanged(self):
    # CCNC_0x161 LFA_ICON 3 is white (DBC VAL_ 353): not the 0x1E0 blink, it goes to the cluster as the camera sent it
    for allowed in (True, False):
      self._fresh(allowed)
      dat, _, replaced = self._ccnc_frame(1_000_000, 1, 2, LFA_ICON=3)
      self.assertFalse(replaced, allowed)
      self.assertEqual(dat[28] & 0xF, 3, allowed)


class TestLfaMatchOff(LfaMatchBase):
  """Without ALT_EXP_STOCK_LFA_GREEN the camera frames go as they are."""
  GREEN = False

  def test_flag_off_camera_unchanged(self):
    for allowed in (True, False):
      for camera in CAMERAS:
        self._fresh(allowed)
        self.assertFalse(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
        dat, stock, replaced = self._lfahda_forward(1_010_000, 2, LFA_ICON=camera)
        self.assertFalse(replaced, (allowed, camera))
        self.assertEqual(dat, stock, (allowed, camera))

  def test_flag_off_ccnc_unchanged(self):
    for camera in CAMERAS:
      self._fresh()
      dat, stock, replaced = self._ccnc_frame(1_000_000, 1, 2, LFA_ICON=camera)
      self.assertFalse(replaced, camera)
      self.assertEqual(dat, stock, camera)


# only the classes above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (LfaMatchBase, TestLfaMatchOn, TestLfaMatchOff):
  for _name in dir(base_tests.TestHyundaiCanfdAngleSteering):
    if _name.startswith("test") and _name not in _cls.__dict__:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
