#!/usr/bin/env python3
"""KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): panda tesla.h automatic
cruise step 1 on the Gen2 layout with ALT_EXP_STOCK_AUTO_CRUISE. The host may send only the right scroll wheel press frame
29 65 00 00 00 00 31 00 as 0x3C2 on bus 1, only in DI_cruiseState STANDBY with the brake released and the accelerator pressed or
released within 0.5 s, 1 s after the last one let through and 1 s after a real driver press frame on bus 1 (page 1, VCLEFT_swcRightPressed
2). Any other byte, a scroll tick, bus 0 or 2, the bit off, the Gen1 layout and autopark block it. The press never allows controls:
only a TACC rising edge does, as before. Openpilot longitudinal (param 13) the same. Receive checks unchanged.
KOVA kova_teslaautocruiseimpl_1211: 판다 자동 크루즈 휠 누름 — 누름 장 바이트 그대로·버스 1·TACC 대기·브레이크 뗌·악셀 0.5 s·1 s 간격·진짜 누름 뒤 1 s ·
바이트 하나 다름·굴림 틱·버스 0·2·비트 끔·Gen1·자동주차 = 막음 · 흉내로 허락 0(TACC 오름만) · 콤마 종방향 같음 · 받기 검사 그대로."""
import unittest

from opendbc.car.tesla.values import TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_tesla_hw45_lateral_1210 import TeslaHW45PandaBase

GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
LONG = TeslaSafetyFlags.LONG_CONTROL
AUTO = ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
ALWAYS_ON = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
PRESS = bytes.fromhex("2965000000003100")
IDLE = bytes.fromhex("2955000000003100")
OFF, STANDBY, ENABLED, STANDSTILL, OVERRIDE, FAULT, PRE_FAULT, PRE_CANCEL = range(8)  # DI_cruiseState
MS = 1000  # us


class TeslaHW45AutoCruisePandaBase(TeslaHW45PandaBase):
  SAFETY_PARAM = GEN2 | PAUSE
  ALT_EXP = AUTO

  def setUp(self):
    super().setUp()
    self._start()

  def _start(self, param=None, alt_exp=None):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM if param is None else param)
    self.safety.init_tests()
    self.safety.set_alternative_experience(self.ALT_EXP if alt_exp is None else alt_exp)
    self.t = 10_000_000  # us, our own clock (set before every frame)

  def _at(self, dt_ms: float = 10.0):
    self.t += int(dt_ms * MS)
    self.safety.set_timer(self.t)

  def _rx_at(self, msg, dt_ms: float = 0.0):
    self._at(dt_ms)
    self.assertTrue(self._rx(msg))

  def _state(self, cruise_state: int, autopark: int = 0):
    return self.packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": cruise_state, "DI_autoparkState": autopark})

  def _gas(self, pressed: bool):
    return self.packer.make_can_msg_safety("DI_systemStatus", 0, {"DI_accelPedalPos": 20 if pressed else 0})

  def _brake(self, pressed: bool):
    return self.packer.make_can_msg_safety("ESP_status", 0, {"ESP_driverBrakeApply": 2 if pressed else 1})

  def _swc(self, dat: bytes, bus: int = 1):
    return libsafety_py.make_CANPacket(0x3C2, bus, dat)

  def _ready(self, cruise_state: int = STANDBY, gas: bool = True, brake: bool = False):
    """the car: DI_state (also ends the autopark assumed at start), brake, accelerator"""
    self._rx_at(self._state(cruise_state))
    self._rx_at(self._brake(brake))
    self._rx_at(self._gas(gas))

  def _press(self, dat: bytes = PRESS, bus: int = 1, dt_ms: float = 10.0) -> bool:
    self._at(dt_ms)
    return self._tx(self._swc(dat, bus))


class TestTeslaHW45AutoCruisePanda(TeslaHW45AutoCruisePandaBase):
  def test_receive_checks_and_param_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.assertEqual(self.safety.get_current_safety_param(), GEN2 | PAUSE)

  def test_press_in_standby_with_the_accelerator(self):
    self._ready()
    self.assertTrue(self._press())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_states(self):
    for state in (OFF, ENABLED, STANDSTILL, OVERRIDE, FAULT, PRE_FAULT, PRE_CANCEL):
      with self.subTest(state=state):
        self._start()
        self._ready(state)
        self.assertFalse(self._press())
    self._start()
    self._ready(ENABLED)
    self._ready(STANDBY)  # TACC off again: standby
    self.assertTrue(self._press())

  def test_brake_blocks(self):
    self._ready(brake=True)
    self.assertFalse(self._press())
    self._rx_at(self._brake(False))
    self.assertTrue(self._press())

  def test_accelerator_window(self):
    self._ready(gas=False)
    self.assertFalse(self._press())  # never pressed
    for released_ms, ok in ((10, True), (480, True), (499, True), (501, False), (900, False)):
      with self.subTest(released_ms=released_ms):
        self._start()
        self._ready(gas=True)
        self._rx_at(self._gas(False), dt_ms=10)  # the last pressed frame was 10 ms before this release frame
        self.assertEqual(ok, self._press(dt_ms=released_ms - 10))

  def test_one_second_between_presses(self):
    self._ready()
    self.assertTrue(self._press())
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=500))
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=480))  # 0.99 s after the first
    self._rx_at(self._gas(True))
    self.assertTrue(self._press(dt_ms=20))  # 1.0 s
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=10))

  def test_blocked_press_does_not_count_for_the_gap(self):
    self._ready(brake=True)
    self.assertFalse(self._press())
    self._rx_at(self._brake(False))
    self._rx_at(self._gas(True))
    self.assertTrue(self._press())

  def test_one_second_after_a_real_driver_press(self):
    self._ready()
    self._rx_at(self._swc(PRESS))  # the driver presses (bus 1 page 1)
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=500))
    self._rx_at(self._gas(True))
    self.assertFalse(self._press(dt_ms=480))
    self._rx_at(self._gas(True))
    self.assertTrue(self._press(dt_ms=20))

  def test_idle_and_other_pages_are_no_driver_press(self):
    for dat in (IDLE, bytes.fromhex("2865000000003100"), bytes.fromhex("2a65000000003100"),
                bytes.fromhex("2945000000003100"), bytes.fromhex("2975000000003100")):
      with self.subTest(dat=dat.hex()):
        self._start()
        self._ready()
        self._rx_at(self._swc(dat))
        self.assertTrue(self._press())
    for bus in (0, 2):
      with self.subTest(bus=bus):
        self._start()
        self._ready()
        self._rx_at(self._swc(PRESS, bus))
        self.assertTrue(self._press())

  def test_every_other_byte_blocks(self):
    for i in range(8):
      for bit in range(8):
        dat = bytearray(PRESS)
        dat[i] ^= 1 << bit
        with self.subTest(byte=i, bit=bit):
          self._start()
          self._ready()
          self.assertFalse(self._press(bytes(dat)))
    for dat in (IDLE, bytes.fromhex("2965000100003100"), bytes.fromhex("2965003f00003100"), bytes.fromhex("2955000100003100"),
                bytes(8), b"\xff" * 8):
      with self.subTest(dat=dat.hex()):
        self._start()
        self._ready()
        self.assertFalse(self._press(dat))

  def test_other_buses_and_lengths_block(self):
    for bus in (0, 2, 3):
      with self.subTest(bus=bus):
        self._start()
        self._ready()
        self.assertFalse(self._press(bus=bus))
    self._start()
    self._ready()
    self._at()
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x3C2, 1, PRESS[:7])))

  def test_bit_off_and_gen1_block(self):
    for param, alt_exp in ((GEN2 | PAUSE, 0), (GEN2 | PAUSE, ALWAYS_ON), (0, AUTO), (LONG, AUTO), (PAUSE, AUTO)):
      with self.subTest(param=param, alt_exp=alt_exp):
        self._start(param, alt_exp)
        self._ready()
        self.assertFalse(self._press())

  def test_autopark_blocks(self):
    self._rx_at(self._brake(False))
    self._rx_at(self._gas(True))
    self.assertFalse(self._press())  # autopark assumed until the first DI_state
    self._rx_at(self._state(STANDBY, autopark=3))  # ACTIVE
    self._rx_at(self._gas(True))
    self.assertFalse(self._press())
    self._rx_at(self._state(STANDBY, autopark=0))
    self._rx_at(self._gas(True))
    self.assertTrue(self._press())

  def test_no_controls_from_the_press(self):
    self._ready()
    self.assertTrue(self._press())
    for _ in range(20):
      self._ready()
      self.assertFalse(self.safety.get_controls_allowed())
    self._ready(ENABLED)  # TACC turns on
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._press(dt_ms=1500))  # not while engaged

  def test_with_always_on_lateral(self):
    self._start(alt_exp=AUTO | ALWAYS_ON)
    self._ready()
    self.assertTrue(self._press())
    self.assertFalse(self.safety.get_lateral_engaged())


class TestTeslaHW45AutoCruisePandaLongitudinal(TestTeslaHW45AutoCruisePanda):
  SAFETY_PARAM = GEN2 | PAUSE | LONG

  def test_receive_checks_and_param_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.assertEqual(self.safety.get_current_safety_param(), GEN2 | PAUSE | LONG)


if __name__ == "__main__":
  unittest.main()
