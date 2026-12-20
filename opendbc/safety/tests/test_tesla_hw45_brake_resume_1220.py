#!/usr/bin/env python3
"""KOVA kova_teslabrakeresume_1220 (janpoo 12/20 21:57:38 글 1584193061741924464 'A', 22:02:37 글 1584194316480552971 '진행해' = plan
1584194139782651925): panda tesla.h automatic cruise press (Gen2 layout, ALT_EXP_STOCK_AUTO_CRUISE) also within TESLA_AUTO_CRUISE_GAS_US
(0.5 s) of a brake release while moving (ESP_B ESP_vehicleStandstillSts 0 = vehicle_moving at the release frame): let through at 10,
480 and 499 ms, blocked at 501 and 900 ms. A release at standstill (also when the car moves off after it), the brake still pressed, no
release, the bit off at the release, the Gen1 layout and a new safety mode set block it; every other condition as before (STANDBY, not
engaged, 1 s after the last one and after a real driver press, the press form, bus 1); the press never allows controls; openpilot
longitudinal the same; the accelerator window as before.
KOVA kova_teslabrakeresume_1220: 판다 — 달리며 브레이크 뗀 지 0.5 s 안 허용(10·480·499 ms) / 501·900 ms·서서 뗌(그 뒤 움직여도)·밟는 중·안 뗌·뗄 때
비트 끔·Gen1·모드 다시 정함 = 막음 / 그 밖 조건 그대로 · 허락 0 · 콤마 종방향 같음 · 악셀 창 그대로."""
import unittest

from opendbc.safety.tests.test_tesla_hw45_auto_cruise_1211 import (AUTO, ENABLED, GEN2, IDLE, LONG, OFF, OVERRIDE, PAUSE, PRESS,
                                                                    STANDBY, TeslaHW45AutoCruisePandaBase)


class TestTeslaHW45BrakeResumePanda(TeslaHW45AutoCruisePandaBase):
  def _moving(self, moving: bool):
    return self.packer.make_can_msg_safety("ESP_B", 0, {"ESP_vehicleStandstillSts": 0 if moving else 1, "ESP_wheelSpeedsQF": 1})

  def _released(self, moving: bool = True):
    """STANDBY, the accelerator not pressed, the brake pressed then released 10 ms later (moving or standing at the release)"""
    self._rx_at(self._state(STANDBY))
    self._rx_at(self._moving(moving))
    self._rx_at(self._gas(False))
    self._rx_at(self._brake(True))
    self._rx_at(self._brake(False), dt_ms=10)

  def test_receive_checks_and_param_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.assertEqual(self.safety.get_current_safety_param(), self.SAFETY_PARAM)

  def test_window_after_a_moving_release(self):
    for released_ms, ok in ((10, True), (480, True), (499, True), (501, False), (900, False)):
      with self.subTest(released_ms=released_ms):
        self._start()
        self._released()
        self.assertEqual(ok, self._press(dt_ms=released_ms))
        self.assertFalse(self.safety.get_controls_allowed())

  def test_release_at_standstill_blocks(self):
    self._released(moving=False)
    self.assertFalse(self._press())
    self._rx_at(self._moving(True))  # moving off after that release: still none
    self.assertFalse(self._press())

  def test_brake_still_pressed_blocks(self):
    self._rx_at(self._state(STANDBY))
    self._rx_at(self._moving(True))
    self._rx_at(self._gas(False))
    self._rx_at(self._brake(True))
    self.assertFalse(self._press())
    self._rx_at(self._brake(True))
    self.assertFalse(self._press(dt_ms=100))
    self._rx_at(self._brake(False))
    self.assertTrue(self._press())

  def test_no_release_blocks(self):
    self._rx_at(self._state(STANDBY))
    self._rx_at(self._moving(True))
    self._rx_at(self._gas(False))
    for _ in range(5):
      self._rx_at(self._brake(False))
      self.assertFalse(self._press())

  def test_other_conditions_as_before(self):
    for state in (OFF, ENABLED, OVERRIDE):
      with self.subTest(state=state):
        self._start()
        self._released()
        self._rx_at(self._state(state))
        self.assertFalse(self._press())
    with self.subTest(case="1 s after the last one"):
      self._start()
      self._released()
      self.assertTrue(self._press())
      self._rx_at(self._brake(True))
      self._rx_at(self._brake(False))  # a new release at once
      self.assertFalse(self._press(dt_ms=100))  # 0.1 s after ours
      self._rx_at(self._brake(True), dt_ms=890)
      self._rx_at(self._brake(False))  # 0.99 s after ours
      self.assertFalse(self._press(dt_ms=5))  # 0.995 s after ours
      self.assertTrue(self._press(dt_ms=10))  # 1.005 s after ours, 15 ms after that release
    with self.subTest(case="1 s after a real driver press"):
      self._start()
      self._rx_at(self._swc(PRESS))  # the driver presses (bus 1 page 1)
      self._released()
      self.assertFalse(self._press())
    for dat, bus in ((IDLE, 1), (PRESS, 0), (PRESS, 2), (bytes.fromhex("2965000000003101"), 1)):
      with self.subTest(dat=dat.hex(), bus=bus):
        self._start()
        self._released()
        self.assertFalse(self._press(dat, bus))

  def test_bit_off_at_the_release_gen1_and_a_new_mode_block(self):
    for param, alt_exp in ((GEN2 | PAUSE, 0), (0, AUTO), (LONG, AUTO), (PAUSE, AUTO)):
      with self.subTest(param=param, alt_exp=alt_exp):
        self._start(param, alt_exp)
        self._released()
        self.safety.set_alternative_experience(AUTO)  # the bit on after the release (Gen2): that release was not kept
        self.assertFalse(self._press())
    self._start()
    self._released()
    self._start()  # the safety mode set again: the release is gone (set_hooks_copy, tesla_init)
    self._rx_at(self._state(STANDBY))
    self._rx_at(self._moving(True))
    self.assertFalse(self._press())

  def test_no_controls_from_the_press(self):
    self._released()
    self.assertTrue(self._press())
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx_at(self._state(ENABLED))  # TACC turns on
    self.assertTrue(self.safety.get_controls_allowed())

  def test_accelerator_window_as_before(self):
    self._rx_at(self._moving(True))
    self._ready(gas=True)
    self._rx_at(self._gas(False), dt_ms=10)
    self.assertTrue(self._press(dt_ms=480))
    self._start()
    self._rx_at(self._moving(True))
    self._ready(gas=True)
    self._rx_at(self._gas(False), dt_ms=10)
    self.assertFalse(self._press(dt_ms=510))


class TestTeslaHW45BrakeResumePandaLongitudinal(TestTeslaHW45BrakeResumePanda):
  SAFETY_PARAM = GEN2 | PAUSE | LONG


if __name__ == "__main__":
  unittest.main()
