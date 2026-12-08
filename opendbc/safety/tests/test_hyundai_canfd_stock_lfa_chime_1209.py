#!/usr/bin/env python3
# KOVA kova_stocklfachime_1209 (janpoo 12/09 00:39·01:26 'A'): panda side of removing the stock camera's double chime
# (CCNC_0x161 SOUNDS_4 2, byte 21 bits 4-6) with ALT_EXP_STOCK_LFA_GREEN: only 2 to 0, only with lateral control, a fresh kept host
# copy that took it down to 0 and no text in the frame the cluster gets. New tests only; the old safety tests are unchanged.
# KOVA kova_stocklfachime_1209: 판다 쪽 '두 번 울림' 2→0 새 시험(옛 safety 시험은 안 고침).
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.safety import ALTERNATIVE_EXPERIENCE
import opendbc.safety.tests.test_hyundai_canfd as base_tests

# the stock camera frame while it believes it steers: LFA green, no text, the double chime
CAMERA = {"SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "SETSPEED_SPEED": 60, "LFA_ICON": 2, "HDA_ICON": 2,
          "LKA_ICON": 1, "FCA_ICON": 0, "ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": 0, "ALERTS_4": 0, "ALERTS_5": 0,
          "SOUNDS_1": 0, "SOUNDS_2": 0, "SOUNDS_3": 0, "SOUNDS_4": 2}
# the host copy of it with the chime taken down (hyundaicanfd.py create_ccnc_hands_on_cleared)
COPY = {**CAMERA, "SOUNDS_4": 0}


def sound(dat):
  return (dat[21] >> 4) & 0x7


class StockLfaChimeCases:
  GREEN = True
  LONG = False

  def setUp(self):
    super().setUp()
    if self.GREEN:
      self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)

  def _exchange(self, camera=None, copy=None, allowed=True, forward_allowed=None, copy_age_us=20_000, keep=True):
    """A fresh panda: a camera frame, the host copy (kept like the firmware), then the next camera frame to the cluster.
    Returns (copy accepted, bytes the cluster gets, camera bytes, replaced)."""
    self.setUp()
    self.safety.set_controls_allowed(allowed)
    cam = {**CAMERA, **(camera or {})}
    self._ccnc_frame(1_000_000, 1, 2, **cam)
    accepted = None
    if keep:
      accepted = self._ccnc_keep(1_010_000, self._ccnc_stock_msg(2, 0, **{**COPY, **(copy or {})}))
    if forward_allowed is not None:
      self.safety.set_controls_allowed(forward_allowed)
    dat, stock, replaced = self._ccnc_frame(1_010_000 + copy_age_us, 3, 2, **cam)
    return accepted, dat, stock, replaced

  def _check_checksum(self, dat):
    self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x161, None, bytearray(dat)))

  def test_chime_without_text_with_control(self):
    accepted, dat, stock, replaced = self._exchange()
    self.assertTrue(accepted)  # a SOUNDS_4 0 copy is accepted with lateral control (hyundai_canfd_ccnc_host_valid)
    self.assertTrue(replaced)
    self.assertEqual(sound(stock), 2)
    # the same exchange with a camera frame without the chime: the old forwarding (the new check does not run)
    _, dat0, stock0, _ = self._exchange(camera={"SOUNDS_4": 0})
    self.assertEqual(sound(dat0), 0)
    if self.GREEN:
      self.assertEqual(sound(dat), 0)
      self.assertEqual(dat, dat0)  # every other byte as without the chime, the checksum redone
    else:
      self.assertEqual(sound(dat), 2)
      diff = {i for i in range(32) if dat[i] != dat0[i]}
      self.assertIn(21, diff)
      self.assertLessEqual(diff, {0, 1, 21})
    self._check_checksum(dat)

  def test_copy_with_the_chime_keeps_it(self):
    _, dat, _, _ = self._exchange(copy={"SOUNDS_4": 2})
    self.assertEqual(sound(dat), 2)
    self._check_checksum(dat)

  def test_no_chime_stays_no_chime(self):
    _, dat, stock, _ = self._exchange(camera={"SOUNDS_4": 0})
    self.assertEqual(sound(dat), 0)
    self.assertEqual(dat[21], stock[21])

  def test_copy_cannot_make_a_sound(self):
    for value in (1, 2, 3, 5, 7):
      _, dat, stock, _ = self._exchange(camera={"SOUNDS_4": 0}, copy={"SOUNDS_4": value})
      self.assertEqual(sound(dat), 0, value)
      self.assertEqual(dat[21], stock[21], value)

  def test_copy_cannot_change_another_value(self):
    for value in (1, 3, 4, 5, 6, 7):
      for copy_value in (0, 2):
        _, dat, stock, _ = self._exchange(camera={"SOUNDS_4": value}, copy={"SOUNDS_4": copy_value})
        self.assertEqual(sound(dat), value, (value, copy_value))
        self.assertEqual(dat[21], stock[21], (value, copy_value))

  def test_text_shown_keeps_the_chime(self):
    # texts panda never clears, from the camera (ALERTS_1, ALERTS_3 17, ALERTS_4 3, ALERTS_5 2) or from the copy (ALERTS_2 9)
    for camera, copy in (({"ALERTS_1": 1}, {"ALERTS_1": 1}), ({"ALERTS_1": 11}, {"ALERTS_1": 11}),
                         ({"ALERTS_3": 17}, {"ALERTS_3": 17}), ({"ALERTS_4": 3}, {"ALERTS_4": 3}),
                         ({"ALERTS_5": 2}, {"ALERTS_5": 2}), ({"ALERTS_2": 9}, {"ALERTS_2": 9}), ({}, {"ALERTS_2": 9})):
      _, dat, _, _ = self._exchange(camera=camera, copy=copy)
      self.assertEqual(sound(dat), 2, (camera, copy))

  def test_listed_text_cleared_only_with_longitudinal(self):
    # ALERTS_3 8 (DISTANCE_2): panda clears it with openpilot longitudinal, then no text is left
    _, dat, _, _ = self._exchange(camera={"ALERTS_3": 8}, copy={"ALERTS_3": 0 if self.LONG else 8})
    self.assertEqual(sound(dat), 0 if (self.GREEN and self.LONG) else 2)

  def test_without_control_the_camera_chime(self):
    accepted, dat, stock, _ = self._exchange(allowed=False)
    self.assertFalse(accepted)  # the copy differs from the held stock frame in SOUNDS_4: not display only
    self.assertEqual(sound(dat), 2)
    self.assertEqual(dat[21], stock[21])
    # a copy kept with control, then no control: the camera value
    accepted, dat, stock, _ = self._exchange(allowed=True, forward_allowed=False)
    self.assertTrue(accepted)
    self.assertEqual(sound(dat), 2)

  def test_old_copy_the_camera_chime(self):
    _, dat, stock, _ = self._exchange(copy_age_us=self.CCNC_HOST_MAX_AGE_US + 50_000)
    self.assertEqual(sound(dat), 2)
    self.assertEqual(dat[21], stock[21])
    _, dat, _, _ = self._exchange(keep=False)
    self.assertEqual(sound(dat), 2)


class TestStockLfaChimeOn(StockLfaChimeCases, base_tests.TestHyundaiCanfdAngleSteering):
  GREEN = True


class TestStockLfaChimeOff(StockLfaChimeCases, base_tests.TestHyundaiCanfdAngleSteering):
  GREEN = False


class TestStockLfaChimeLongOn(StockLfaChimeCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  GREEN = True
  LONG = True


class TestStockLfaChimeLongOff(StockLfaChimeCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  GREEN = False
  LONG = True


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (TestStockLfaChimeOn, TestStockLfaChimeOff, TestStockLfaChimeLongOn, TestStockLfaChimeLongOff):
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in StockLfaChimeCases.__dict__:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
