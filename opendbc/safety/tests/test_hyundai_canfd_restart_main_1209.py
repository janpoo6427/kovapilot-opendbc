#!/usr/bin/env python3
# KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): the panda side of the camera cruise
# restart (opendbc/car/hyundai/stock_hda_sync.py RESTART): our MAIN copy towards the camera is a driver-like MAIN press that panda
# puts into the idle driver frames (hyundai_canfd_stock_hda_button_press) also while the camera's own cruise is engaged, with the
# rules of every MAIN press (3 copies, a new press only HYUNDAI_CANFD_HDA_PRESS_GAP_US after the start of the last one) and the same
# with or without ALT_EXP_STEER_STOCK_INFO - no panda change for it. New tests only; the old safety tests are unchanged.
# KOVA kova_stockinfo_1209: 판다 쪽 다시 시작 새 시험(카메라 크루즈 붙은 중에도 우리 MAIN 사본 받음·3장·1초 간격 그대로, 비트와 상관없이 같음).
import unittest

from opendbc.safety import ALTERNATIVE_EXPERIENCE
import opendbc.safety.tests.test_hyundai_canfd as base_tests

FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO
GAP_US = base_tests.HYUNDAI_HDA_PRESS_GAP_US
PERIOD_US = base_tests.HYUNDAI_DRIVER_PERIOD_US
MAIN_BIT = 0x08


class RestartMainCases:
  ALT = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | FLAG

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(self.ALT)

  def _engaged_camera(self, acc_mode=1):
    self._cam_scc(acc_mode)  # the camera's own cruise engaged (1) or overridden (2), its MAIN on

  def test_main_copy_into_driver_frames_with_camera_cruise_engaged(self):
    for acc_mode in (1, 2):
      for controls in (False, True):
        self.setUp()
        self.safety.set_controls_allowed(controls)
        self._engaged_camera(acc_mode)
        fwd, acc = self._press_drive(copies=3, frames=8, button="ADAPTIVE_CRUISE_MAIN_BTN")
        self.assertEqual(acc, [True] * 3, (acc_mode, controls))
        self.assertEqual(fwd, [True] * 8, (acc_mode, controls))
        self.assertEqual(self._out_buttons(), [0, 0, MAIN_BIT, MAIN_BIT, MAIN_BIT, 0, 0, 0], (acc_mode, controls))

  def test_only_three_copies(self):
    self._engaged_camera()
    fwd, acc = self._press_drive(copies=5, frames=10, button="ADAPTIVE_CRUISE_MAIN_BTN")
    self.assertEqual(acc, [True] * 5)
    self.assertEqual(self._out_buttons(), [0, 0] + [MAIN_BIT] * 3 + [0] * 5)

  def test_next_press_only_after_the_gap(self):
    self._engaged_camera()
    self._press_drive(copies=3, frames=8, button="ADAPTIVE_CRUISE_MAIN_BTN")
    t0 = 2 * PERIOD_US  # the first copy went into this driver frame
    # the MAIN on press of the kept camera right after our restart: within the gap it is kept but not used, at the gap it is
    self.assertTrue(self._press(t0 + GAP_US - 10000))
    self._driver(t0 + GAP_US - 5000, counter=12)
    self.assertTrue(self._press(t0 + GAP_US))
    self._driver(t0 + GAP_US + 5000, counter=13)
    self.assertEqual(self._out_buttons()[8:], [0, MAIN_BIT])

  def test_driver_frame_with_a_button_goes_out_as_it_is(self):
    self._engaged_camera()
    self._driver(0, counter=0)
    self.assertTrue(self._press(5000, counter=1))
    self._driver(PERIOD_US, counter=1, ADAPTIVE_CRUISE_MAIN_BTN=1)  # the driver presses MAIN himself
    self.assertEqual(self.out[1], bytes(self._driver_msg(1, ADAPTIVE_CRUISE_MAIN_BTN=1)[0].data[0:8]))


class TestRestartMainCopyFlag(RestartMainCases, base_tests.TestHyundaiCanfdAngleSteeringLongStockHdaSync):
  ALT = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | FLAG


class TestRestartMainCopyNoFlag(RestartMainCases, base_tests.TestHyundaiCanfdAngleSteeringLongStockHdaSync):
  """The same panda decisions without ALT_EXP_STEER_STOCK_INFO (the press rules do not look at it)."""
  ALT = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
_OWN = set(RestartMainCases.__dict__)
for _cls in (TestRestartMainCopyFlag, TestRestartMainCopyNoFlag):
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _OWN:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
