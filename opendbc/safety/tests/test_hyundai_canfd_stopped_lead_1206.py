#!/usr/bin/env python3
"""KOVA kova_stopaeb2_1206 (janpoo 12/05 23:49:19, E1): panda takes the SCC_CONTROL frames that go down at jerk 10 (aReqValue
0.2 m/s^2 a frame, JerkLowerLimit 10, CarControl.kovaStoppedLeadBrake) exactly as the jerk 5 ones: hyundai_canfd.h checks
aReqRaw and aReqValue against HYUNDAI_LONG_LIMITS only, no jerk check, so panda is unchanged. Run in every angle steering
longitudinal setup of test_hyundai_canfd.py (their own helpers, without running their tests again).

KOVA: 판다는 저크 10 프레임도 저크 5 프레임과 똑같이 받는다(값 범위만 봄, 판다 0줄)."""
import itertools
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import create_acc_control_from_stock
from opendbc.safety.tests import test_hyundai_canfd as canfd
from opendbc.safety.tests.libsafety import libsafety_py

LONG_CLASSES = sorted((cls for name, cls in vars(canfd).items()
                       if name.startswith("Test") and isinstance(cls, type) and issubclass(cls, canfd.TestHyundaiCanfdAngleSteeringLong)),
                      key=lambda cls: cls.__name__)
HELPER_METHOD = "test_accel_signals_checked_independently"  # any test of the class: only to build an instance with its setUp
CAN = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
STOCK = {"COUNTER": 0x10, "ACCMode": 1, "MainMode_ACC": 1, "ACC_ObjDist": 40.0, "ACC_ObjRelSpd": -15.0, "SET_ME_3": 2, "ObjValid": 0}


class TestStoppedLeadJerkSafety(unittest.TestCase):
  def _setups(self):
    for cls in LONG_CLASSES:
      helper = cls(HELPER_METHOD)
      helper.setUp()
      yield cls.__name__, helper

  def test_long_setups_found(self):
    names = [cls.__name__ for cls in LONG_CLASSES]
    self.assertIn("TestHyundaiCanfdAngleSteeringLong", names)
    self.assertGreaterEqual(len(names), 3)

  def test_jerk_10_frames_taken_as_jerk_5(self):
    packer = CANPacker("hyundai_canfd_generated")
    hud = SimpleNamespace(leadDistanceBars=2)
    cases = list(itertools.product((0.0, -0.5, -1.0, -2.0, -3.3, -3.5), (-3.5, -3.0, -1.0, 0.0, 0.5), (False, True)))
    for name, h in self._setups():
      for controls in (True, False):
        h.safety.set_controls_allowed(controls)
        for accel_last, accel, gas in cases:
          got = []
          for emergency in (False, True):
            _, dat, _ = create_acc_control_from_stock(packer, CAN, True, accel_last, accel, False, gas, 70, hud, STOCK, 0x11,
                                                      emergency=emergency)
            got.append(h._tx(libsafety_py.make_CANPacket(0x1A0, 0, dat)))
          self.assertEqual(got[0], got[1], (name, controls, accel_last, accel, gas))
          if controls:
            self.assertTrue(got[1], (name, accel_last, accel, gas))

  def test_ramp_to_the_limit_with_controls(self):
    # E1 from 0 to -3.5 (accel_last = the last request, as carcontroller): every frame goes out
    packer = CANPacker("hyundai_canfd_generated")
    hud = SimpleNamespace(leadDistanceBars=2)
    for name, h in self._setups():
      h.safety.set_controls_allowed(True)
      last = 0.0
      for k in range(40):
        accel = max(-3.5, -0.2 * (k + 1))
        _, dat, _ = create_acc_control_from_stock(packer, CAN, True, last, accel, False, False, 70, hud, STOCK, k % 256,
                                                  emergency=True)
        self.assertTrue(h._tx(libsafety_py.make_CANPacket(0x1A0, 0, dat)), (name, k, accel))
        last = accel


if __name__ == "__main__":
  unittest.main()
