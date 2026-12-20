#!/usr/bin/env python3
"""KOVA kova_modelyl_1218_ilufix (janpoo 12/18 12:44:04 글 1583328973851463804 '2.B'): panda tesla.h automatic cruise press forms. On bus 1
the press frame may be the HW4.5 one 29 65 00 00 00 00 31 00 (as before) or the Model Y L one 29 65 00 00 00 00 31 15 (byte 7 0x15, the
12/18 Model Y L log), all 8 bytes the same as one of them; the rest of tesla_auto_cruise_press_ok as before (STANDBY, brake released,
the accelerator within 0.5 s, 1 s after the last one and after a real driver press, the bit, the Gen2 layout, autopark). The Model Y L
idle frame, the 254 other byte 7 values, bus 0 and 2 and other lengths block it; the press never allows controls; receive checks and
the param unchanged; the real driver press of the Model Y L (its 0x15 form) is seen as before (page 1, right pressed 2).
KOVA kova_modelyl_1218_ilufix: 판다 자동 크루즈 누름 꼴 둘 — Y L 누름(바이트 7 0x15) 버스 1 받음 · HW4.5 누름 그대로 · Y L 쉼·바이트 7 다른 254 값·
버스 0·2·길이 다름 = 막음 · 나머지 조건(TACC 대기·브레이크·악셀·1 s 간격·비트·Gen1·자동주차) 그대로 · 흉내로 허락 0 · Y L 진짜 누름도 운전자 누름으로 봄."""
import unittest

from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_tesla_hw45_auto_cruise_1211 import (ALWAYS_ON, AUTO, ENABLED, GEN2, IDLE, LONG, PAUSE, PRESS, STANDBY,
                                                                    TeslaHW45AutoCruisePandaBase)

YL_PRESS = bytes.fromhex("2965000000003115")
YL_IDLE = bytes.fromhex("2955000000003115")


class TestTeslaModelYLAutoCruisePanda(TeslaHW45AutoCruisePandaBase):
  def test_receive_checks_and_param_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.assertEqual(self.safety.get_current_safety_param(), self.SAFETY_PARAM)

  def test_model_y_l_press_on_bus_1(self):
    self._ready()
    self.assertTrue(self._press(YL_PRESS))

  def test_hw45_press_as_before(self):
    self._ready()
    self.assertTrue(self._press(PRESS))

  def test_model_y_l_idle_and_the_other_byte_7_values_block(self):
    for value in range(256):
      if value in (0x00, 0x15):
        continue
      with self.subTest(byte7=value):
        self._start()
        self._ready()
        self.assertFalse(self._press(PRESS[:7] + bytes([value])))
    for dat in (YL_IDLE, IDLE, bytes.fromhex("2965000000002115"), bytes.fromhex("2865000000003115"), bytes.fromhex("2975000000003115")):
      with self.subTest(dat=dat.hex()):
        self._start()
        self._ready()
        self.assertFalse(self._press(dat))

  def test_every_other_byte_of_the_model_y_l_press_blocks(self):
    for i in range(7):
      for bit in range(8):
        dat = bytearray(YL_PRESS)
        dat[i] ^= 1 << bit
        with self.subTest(byte=i, bit=bit):
          self._start()
          self._ready()
          self.assertFalse(self._press(bytes(dat)))

  def test_other_buses_and_lengths_block(self):
    for bus in (0, 2, 3):
      with self.subTest(bus=bus):
        self._start()
        self._ready()
        self.assertFalse(self._press(YL_PRESS, bus=bus))
    for length in (7, 6):
      with self.subTest(length=length):
        self._start()
        self._ready()
        self._at()
        self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x3C2, 1, YL_PRESS[:length])))

  def test_the_same_rules_for_the_model_y_l_press(self):
    for kw in ({"cruise_state": ENABLED}, {"brake": True}, {"gas": False}):
      with self.subTest(**kw):
        self._start()
        self._ready(**kw)
        self.assertFalse(self._press(YL_PRESS))
    # one press a second, whichever form
    self._start()
    self._ready()
    self.assertTrue(self._press(PRESS))
    self._ready()
    self.assertFalse(self._press(YL_PRESS, dt_ms=500))
    self._ready()
    self.assertTrue(self._press(YL_PRESS, dt_ms=500))
    self._ready()
    self.assertFalse(self._press(PRESS, dt_ms=500))

  def test_one_second_after_a_real_model_y_l_driver_press(self):
    self._ready()
    self._rx_at(self._swc(YL_PRESS))  # the driver presses (bus 1 page 1, the Model Y L form)
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(YL_PRESS, dt_ms=500))
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(YL_PRESS, dt_ms=480))
    self._rx_at(self._gas(True))
    self.assertTrue(self._press(YL_PRESS, dt_ms=20))

  def test_the_model_y_l_idle_is_no_driver_press(self):
    self._ready()
    self._rx_at(self._swc(YL_IDLE))
    self.assertTrue(self._press(YL_PRESS))

  def test_bit_off_and_gen1_block(self):
    for param, alt_exp in ((GEN2 | PAUSE, 0), (GEN2 | PAUSE, ALWAYS_ON), (0, AUTO), (LONG, AUTO), (PAUSE, AUTO)):
      with self.subTest(param=param, alt_exp=alt_exp):
        self._start(param, alt_exp)
        self._ready()
        self.assertFalse(self._press(YL_PRESS))

  def test_autopark_blocks(self):
    self._rx_at(self._brake(False))
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(YL_PRESS))  # autopark assumed until the first DI_state
    self._rx_at(self._state(STANDBY, autopark=3))  # ACTIVE
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(YL_PRESS))
    self._rx_at(self._state(STANDBY, autopark=0))
    self._rx_at(self._gas(True))
    self.assertTrue(self._press(YL_PRESS))

  def test_no_controls_from_the_model_y_l_press(self):
    self._ready()
    self.assertTrue(self._press(YL_PRESS))
    for _ in range(20):
      self._ready()
      self.assertFalse(self.safety.get_controls_allowed())
    self._ready(ENABLED)  # TACC turns on
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._press(YL_PRESS, dt_ms=1500))  # not while engaged


class TestTeslaModelYLAutoCruisePandaLongitudinal(TestTeslaModelYLAutoCruisePanda):
  SAFETY_PARAM = GEN2 | PAUSE | LONG


if __name__ == "__main__":
  unittest.main()
