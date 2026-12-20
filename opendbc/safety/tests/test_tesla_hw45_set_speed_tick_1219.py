#!/usr/bin/env python3
"""KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A' 글 1583760594555904041, 17:27:18 '추천대로 진행해봐' 글 1583762639761444874 = plan
1583761776565293089 'up only'): panda tesla.h accelerator sync wheel tick on the Gen2 layout with openpilot longitudinal and
ALT_EXP_STOCK_HDA_SYNC (its Tesla meaning). New tests only. The host may send only 29 55 00 01 00 00 31 00 (the idle frame with
VCLEFT_swcRightScrollTicks +1) as 0x3C2 on bus 1, only with controls allowed, DI_cruiseState ENABLED or OVERRIDE, the brake released, no
autopark, 0.5 s after our last 0x3C2 let through (press or tick) and 1.0 s after a real page 1 frame on bus 1 that is not the idle frame.
Any other byte (the byte 6 0x21 form, +2, a tick down, the press while engaged), bus 0/2/3, length 7, the bit off, without openpilot
longitudinal and the Gen1 layout block it. The tick never allows controls. The press rule as before (its tests unchanged), also with
the tick bit set. Receive checks unchanged.
KOVA kova_teslatick_1219: 판다 휠 한 칸 올림 — 그 꼴만·버스 1·허락 중·TACC ENABLED/OVERRIDE·브레이크 뗌·앞 흉내 뒤 0.5 s·진짜 운전자 장(쉼 꼴 아님) 뒤 1 s ·
바이트 하나 다름·내림·+2·다른 버스·비트 끔·콤마 종방향 끔·Gen1 = 막음 · 허락 안 줌 · 누름 규칙 그대로."""
import unittest

from opendbc.car.tesla.values import TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_tesla_hw45_auto_cruise_1211 import (ENABLED, FAULT, IDLE, OFF, OVERRIDE, PRE_CANCEL, PRE_FAULT, PRESS,
                                                                   STANDBY, STANDSTILL, TeslaHW45AutoCruisePandaBase)

GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
LONG = TeslaSafetyFlags.LONG_CONTROL
AUTO = ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
ALWAYS_ON = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
TICK = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
UP = bytes.fromhex("2955000100003100")
UP_21 = bytes.fromhex("2955000100002100")  # the other +1 form of the logs (byte 6 0x21): not ours, blocked


class TeslaHW45SetSpeedTickPandaBase(TeslaHW45AutoCruisePandaBase):
  SAFETY_PARAM = GEN2 | PAUSE | LONG
  ALT_EXP = TICK | AUTO | ALWAYS_ON  # the car's 1536 + the tick bit

  def _engaged(self, cruise_state: int = ENABLED):
    """TACC on (its rising edge allows controls), brake released, accelerator not pressed"""
    self._rx_at(self._state(STANDBY))  # also ends the autopark assumed at start
    self._rx_at(self._brake(False))
    self._rx_at(self._gas(False))
    self._rx_at(self._state(cruise_state))

  def _tick(self, dat: bytes = UP, bus: int = 1, dt_ms: float = 10.0) -> bool:
    self._at(dt_ms)
    return self._tx(self._swc(dat, bus))


class TestTeslaHW45SetSpeedTickPanda(TeslaHW45SetSpeedTickPandaBase):
  def test_receive_checks_and_param_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.assertEqual(self.safety.get_current_safety_param(), GEN2 | PAUSE | LONG)

  def test_tick_while_engaged_and_override(self):
    for state in (ENABLED, OVERRIDE):
      with self.subTest(state=state):
        self._start()
        self._engaged(state)
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertTrue(self._tick())

  def test_other_cruise_states_block(self):
    for state in (OFF, STANDBY, STANDSTILL, FAULT, PRE_FAULT, PRE_CANCEL):
      with self.subTest(state=state):
        self._start()
        self._engaged(state)
        self.safety.set_controls_allowed(True)  # only the cruise state differs
        self.assertFalse(self._tick())
    self._start()
    self._engaged(PRE_FAULT)
    self._rx_at(self._state(ENABLED))  # back to ENABLED
    self.assertTrue(self._tick())

  def test_controls_not_allowed_blocks(self):
    self._engaged()
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tick())
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tick())

  def test_brake_blocks(self):
    self._engaged()
    self._rx_at(self._brake(True))
    self.safety.set_controls_allowed(True)  # only the brake differs
    self.assertFalse(self._tick())
    self._rx_at(self._brake(False))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tick())

  def test_half_a_second_after_our_last_tick(self):
    self._engaged()
    self.assertTrue(self._tick())
    self.assertFalse(self._tick(dt_ms=480))
    self.assertFalse(self._tick(dt_ms=10))   # 0.49 s
    self.assertTrue(self._tick(dt_ms=10))    # 0.50 s
    self.assertFalse(self._tick(dt_ms=10))

  def test_blocked_tick_does_not_count_for_the_gap(self):
    self._engaged()
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tick())
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tick(dt_ms=10))

  def test_half_a_second_after_the_press(self):
    self._rx_at(self._state(STANDBY))
    self._rx_at(self._brake(False))
    self._rx_at(self._gas(True))
    self.assertTrue(self._press())  # the automatic cruise press (STANDBY, accelerator)
    self._rx_at(self._gas(False))
    self._rx_at(self._state(ENABLED))  # the car turns TACC on
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._tick(dt_ms=400))  # 0.40 s after the press (the rx frames take no time here)
    self.assertFalse(self._tick(dt_ms=90))   # 0.49 s
    self.assertTrue(self._tick(dt_ms=10))    # 0.50 s

  def test_no_press_within_a_second_after_a_tick(self):
    self._engaged()
    self.assertTrue(self._tick())
    self._rx_at(self._state(STANDBY))  # TACC off
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=500))  # the press rule: 1 s after our last 0x3C2 (as before)
    self._rx_at(self._gas(True))
    self.assertTrue(self._press(dt_ms=500))

  def test_one_second_after_a_real_driver_frame(self):
    for dat in (UP_21, bytes.fromhex("2955003f00002100"), PRESS, bytes.fromhex("2956000000003100"), bytes.fromhex("2959000000003100"),
                bytes.fromhex("2955800000003100"), bytes.fromhex("2955000000003900"), bytes.fromhex("2955000000003115")):
      with self.subTest(dat=dat.hex()):
        self._start()
        self._engaged()
        self._rx_at(self._swc(dat))  # the driver (bus 1 page 1, not the idle frame)
        self.assertFalse(self._tick(dt_ms=500))
        self.assertFalse(self._tick(dt_ms=490))  # 0.99 s
        self.assertTrue(self._tick(dt_ms=10))    # 1.0 s

  def test_idle_page_0_and_other_buses_are_no_driver_frame(self):
    for dat, bus in ((IDLE, 1), (bytes.fromhex("2855000100003100"), 1), (bytes.fromhex("2a55000100003100"), 1), (UP_21, 0), (UP_21, 2)):
      with self.subTest(dat=dat.hex(), bus=bus):
        self._start()
        self._engaged()
        self._rx_at(self._swc(dat, bus))
        self.assertTrue(self._tick())

  def test_every_other_byte_blocks(self):
    for i in range(8):
      for bit in range(8):
        dat = bytearray(UP)
        dat[i] ^= 1 << bit
        with self.subTest(byte=i, bit=bit):
          self._start()
          self._engaged()
          self.assertFalse(self._tick(bytes(dat)))
    for dat in (IDLE, PRESS, UP_21, bytes.fromhex("2955000200003100"), bytes.fromhex("2955003f00003100"), bytes.fromhex("2955003f00002100"),
                bytes.fromhex("2965000100003100"), bytes.fromhex("2955000100003115"), bytes(8), b"\xff" * 8):
      with self.subTest(dat=dat.hex()):
        self._start()
        self._engaged()
        self.assertFalse(self._tick(dat))

  def test_other_buses_and_lengths_block(self):
    for bus in (0, 2, 3):
      with self.subTest(bus=bus):
        self._start()
        self._engaged()
        self.assertFalse(self._tick(bus=bus))
    self._start()
    self._engaged()
    self._at()
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x3C2, 1, UP[:7])))

  def test_bit_off_no_longitudinal_and_gen1_block(self):
    for param, alt_exp in ((GEN2 | PAUSE | LONG, AUTO | ALWAYS_ON), (GEN2 | PAUSE | LONG, 0), (GEN2 | PAUSE, TICK | AUTO | ALWAYS_ON),
                           (GEN2, TICK), (LONG, TICK), (0, TICK), (PAUSE | LONG, TICK | AUTO)):
      with self.subTest(param=param, alt_exp=alt_exp):
        self._start(param, alt_exp)
        self._engaged()
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tick())

  def test_autopark_blocks(self):
    self._rx_at(self._brake(False))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tick())  # autopark assumed until the first DI_state
    self._rx_at(self._state(ENABLED, autopark=3))  # ACTIVE
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tick())

  def test_no_controls_from_the_tick(self):
    self._engaged()
    self.safety.set_controls_allowed(False)
    lateral_engaged = self.safety.get_lateral_engaged()  # latched by the TACC engagement above, not by a tick
    for _ in range(5):
      self._tick(dt_ms=600)
      self._rx_at(self._state(ENABLED))
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertEqual(self.safety.get_lateral_engaged(), lateral_engaged)

  def test_the_press_rule_with_the_tick_bit(self):
    self._ready()  # STANDBY, the accelerator pressed
    self.assertFalse(self._tick())  # no tick in STANDBY
    self.assertTrue(self._press())
    self._start()
    self._engaged()
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=1500))  # not while engaged


class TestTeslaHW45SetSpeedTickPandaNoAutoCruise(TestTeslaHW45SetSpeedTickPanda):
  ALT_EXP = TICK | ALWAYS_ON  # the automatic cruise off: the tick alone

  def test_half_a_second_after_the_press(self):
    pass  # no press without the automatic cruise bit

  def test_no_press_within_a_second_after_a_tick(self):
    pass

  def test_the_press_rule_with_the_tick_bit(self):
    self._ready()
    self.assertFalse(self._press())  # no press without its bit (as before)
    self.assertFalse(self._tick())


if __name__ == "__main__":
  unittest.main()
