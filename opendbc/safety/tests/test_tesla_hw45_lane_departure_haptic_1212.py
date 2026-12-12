#!/usr/bin/env python3
"""KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190, plan 1581152935012733114):
panda tesla.h and the lane departure vibration of the Tesla Model Y HW4.5 - panda code not changed.
- ① DAS_steeringControl (0x488) with DAS_steeringHapticRequest 1 is let through exactly like the same frame with 0: controls allowed or
  not, ANGLE_CONTROL or NONE, inside and outside the angle limits, at standstill and moving, with the Gen2 params and the Gen1 ones (the
  angle is read as bytes 0-1 masked 0x7FFF and the type from byte 2: tesla.h never reads the bit), with and without the flag
- ② ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC (128) on: the tesla safety test classes of test_tesla.py run unchanged (tesla.h reads
  alternative_experience only for ALT_EXP_STOCK_AUTO_CRUISE 512, lateral.h for 1024 | 32); the flag is kept on through init_tests
  (which clears it) and set_alternative_experience
KOVA kova_teslasettingsimpl_1212: 판다 tesla.h 는 진동 칸을 안 봄 — 진동 1 인 0x488 = 같은 장의 진동 0 과 보냄 판단 같음(허락 켬·끔, ANGLE·NONE,
각 한계 안·밖, 정지·주행, Gen2·Gen1, 비트 있음·없음) · 비트 128 을 켠 채 test_tesla.py 테슬라 안전 시험 그대로 통과(판다 코드 손 0)."""
import itertools
import unittest

from opendbc.car.tesla.values import TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests import test_tesla as tt  # the module: its test classes are not collected here twice
from opendbc.safety.tests.libsafety import libsafety_py

HAPTIC = int(ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
GEN2 = int(TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE)  # the HW4.5 car's param (interface.py)
LONG = int(TeslaSafetyFlags.LONG_CONTROL)


def helper(cls, param):
  """an instance of a test_tesla.py class as a helper (its message builders, set up for the given param)"""
  t = cls("test_rx_hook")
  t.SAFETY_PARAM = param
  t.setUp()
  return t


def haptic_msg(t, angle, control_type, haptic):
  values = {"DAS_steeringAngleRequest": angle, "DAS_steeringControlType": control_type, "DAS_steeringHapticRequest": haptic}
  return t.packer.make_can_msg_safety("DAS_steeringControl", 0, values)


def tx_sequence(cls, param, haptic, alt_exp):
  """the tx results of one fixed sequence of states and 0x488 frames, every frame with DAS_steeringHapticRequest = haptic"""
  t = helper(cls, param)
  t.safety.set_alternative_experience(alt_exp)
  out = []
  step = 0
  for allowed, speed, angle_meas in itertools.product((False, True), (0.0, 8.0, 25.0), (0.0, 15.0)):
    t.safety.set_controls_allowed(allowed)
    for _ in range(6):
      t._rx(t._speed_msg(speed))
      t._rx(t._speed_msg_2(speed))
      t._rx(t._vehicle_moving_msg(speed))
      t._rx(t._angle_meas_msg(angle_meas))
    for control_type in (0, 1):
      for angle in (angle_meas, angle_meas + 0.3, angle_meas + 2.0, angle_meas + 40.0, -angle_meas - 0.3, angle_meas):
        step += 1
        t.safety.set_timer(step * int(1e6 / t.LATERAL_FREQUENCY))
        msg = haptic_msg(t, angle, control_type, haptic)
        out.append((allowed, speed, angle_meas, control_type, angle, bool(t._tx(msg)), bool(t.safety.get_controls_allowed())))
  return out


class TestHapticBitNeverDecides(unittest.TestCase):
  def test_the_same_tx_with_the_bit(self):
    for cls, param in ((tt.TestTeslaGen2StockSafety, GEN2), (tt.TestTeslaGen2LongitudinalSafety, GEN2 | LONG),
                       (tt.TestTeslaStockSafety, 0), (tt.TestTeslaLongitudinalSafety, LONG)):
      for alt_exp in (0, HAPTIC):
        base = tx_sequence(cls, param, 0, alt_exp)
        with_bit = tx_sequence(cls, param, 1, alt_exp)
        self.assertEqual(base, with_bit, (cls.__name__, param, alt_exp))
        self.assertTrue(any(r[5] for r in base) and not all(r[5] for r in base))  # the sequence has passes and blocks

  def test_the_bit_is_the_top_bit_of_byte_0(self):
    from opendbc.safety.tests.common import CANPackerSafety
    t = helper(tt.TestTeslaGen2StockSafety, GEN2)
    on = haptic_msg(t, 5.0, 1, 1)
    t.packer = CANPackerSafety(tt.TESLA_DBC)  # a fresh packer: the same counter
    off = haptic_msg(t, 5.0, 1, 0)
    self.assertEqual(off.data[0] | 0x80, on.data[0])
    self.assertEqual([off.data[1], off.data[2]], [on.data[1], on.data[2]])


class _KeepHaptic:
  """libsafety with ALT_EXP_LANE_DEPARTURE_HAPTIC kept on: init_tests (which clears alternative_experience) and
  set_alternative_experience put it back; everything else is libsafety itself."""

  def __init__(self, lib):
    self.__dict__["_lib"] = lib

  def __getattr__(self, name):
    return getattr(self._lib, name)

  def init_tests(self):
    self._lib.init_tests()
    self._lib.set_alternative_experience(HAPTIC)

  def set_alternative_experience(self, mode):
    self._lib.set_alternative_experience(int(mode) | HAPTIC)


class HapticOnMixin:
  def setUp(self):
    super().setUp()
    self.safety = _KeepHaptic(self.safety)
    self.safety.set_alternative_experience(0)

  def test_zz_the_flag_is_on(self):
    lib = libsafety_py.libsafety
    self.assertEqual(HAPTIC, lib.safety_a.setup.alternative_experience & HAPTIC)
    self.safety.init_tests()
    self.assertEqual(HAPTIC, lib.safety_a.setup.alternative_experience & HAPTIC)


class TestTeslaGen2StockSafetyHapticOn(HapticOnMixin, tt.TestTeslaGen2StockSafety):
  pass


class TestTeslaGen2LongitudinalSafetyHapticOn(HapticOnMixin, tt.TestTeslaGen2LongitudinalSafety):
  pass


class TestTeslaStockSafetyHapticOn(HapticOnMixin, tt.TestTeslaStockSafety):
  pass


class TestTeslaLongitudinalSafetyHapticOn(HapticOnMixin, tt.TestTeslaLongitudinalSafety):
  pass


if __name__ == "__main__":
  unittest.main()
