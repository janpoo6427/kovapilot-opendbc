#!/usr/bin/env python3
# KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): panda side of 'keep the stock camera
# info while openpilot steers' with ALT_EXP_STEER_STOCK_INFO on Hyundai CAN FD angle steering (card sets it on the supported cars,
# always, no setting): while lateral control is allowed the car's own 0x4B9 (bus 0) is not forwarded to the camera; without
# lateral control, or with the flag off, it is forwarded as before. Every other address and direction, our 0x4B9 wake up allowance
# and the car 0x4B9 time it waits for are the same with the flag. The cases of kova_labinfo_1209 (senior/lab-stock-info 6508509b),
# new tests only; the old safety tests are unchanged.
# KOVA kova_stockinfo_1209: 판다 쪽 조향 중 순정 정보 새 시험(비트 켬 ∧ 조향 허락 중이면 차 0x4B9 안 넘김, 그 밖은 비트와 상관없이 같음).
import unittest

from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO
WAKE_4B9 = bytes([0x00, 0x00, 0x80, 0x8A, 0x32, 0x30, 0x01, 0x00])  # hyundai_canfd.h hyundai_canfd_4b9_allowed
FF_4B9 = bytes([0xFF] * 8)
CAR_4B9 = b"\x00\x00\x39\x06\x11\x30\xfc\xff"  # a car 0x4B9 frame (test_hyundai_canfd.py test_4b9_car_quiet)
CAR_QUIET_US = base_tests.HYUNDAI_4B9_CAR_QUIET_US
# the other frames of the forwarding hook (stock and kova), the stock cruise and camera frames, and any others
OTHER_ADDRS = (0x4A3, 0x162, 0x161, 0x1EA, 0x1E0, 0x1CF, 0xEA, 0xCB, 0x12A, 0x2AF, 0x175, 0x1A0, 0x4B8, 0x4BA, 0x100, 0x500, 0x7FF)


class SteerStockInfoCases:
  FLAG_ON = True
  BASE_ALT = 0  # the alternative experience of the base class setUp (STOCK_HDA_SYNC for the wake up class)

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(self.BASE_ALT | (FLAG if self.FLAG_ON else 0))

  def _fresh(self, flag_on):
    """A fresh panda of this class with the flag on or off."""
    super().setUp()
    self.safety.set_alternative_experience(self.BASE_ALT | (FLAG if flag_on else 0))

  def _car_4b9(self, t_us):
    """A car 0x4B9 like panda (fdcan.h): the forwarding decision, then the RX hook. Returns the destination bus (-1 = not)."""
    self.safety.set_timer(t_us)
    fwd = self.safety.safety_fwd_hook(0, 0x4B9)
    self._rx(libsafety_py.make_CANPacket(0x4B9, 0, CAR_4B9))
    return fwd

  def test_car_4b9_not_to_the_camera_while_steering(self):
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._car_4b9(1_000_000), -1 if self.FLAG_ON else 2)

  def test_car_4b9_to_the_camera_without_steering(self):
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._car_4b9(1_000_000), 2)

  def test_steering_on_and_off_moments(self):
    # a car burst of 3 + 3 frames 0.1 s apart; lateral control on from the 3rd frame, off again from the 5th
    got = []
    for k, allowed in enumerate((False, False, True, True, False, False)):
      self.safety.set_controls_allowed(allowed)
      got.append(self._car_4b9(1_000_000 + k * 100_000))
    self.assertEqual(got, [2, 2, -1, -1, 2, 2] if self.FLAG_ON else [2] * 6)

  def test_other_addresses_and_directions_as_without_the_flag(self):
    for allowed in (False, True):
      for bus in (0, 2):
        for addr in OTHER_ADDRS + ((0x4B9,) if bus == 2 else ()):
          got = []
          for flag_on in (False, True):
            self._fresh(flag_on)
            self.safety.set_controls_allowed(allowed)
            self.safety.set_timer(2_000_000)
            got.append(self.safety.safety_fwd_hook(bus, addr))
          self.assertEqual(got[0], got[1], (hex(addr), bus, allowed))
    self.setUp()

  def test_camera_to_car_4b9_unchanged(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertEqual(self.safety.safety_fwd_hook(2, 0x4B9), 0, allowed)

  def _wake_sequence(self, flag_on, allowed):
    """Our wake up frames around a car 0x4B9 while the camera HDA is off: the allowance of each (hyundai_canfd_4b9_allowed)."""
    self._fresh(flag_on)
    self.safety.set_controls_allowed(allowed)
    got = []
    t = 1_000_000
    for dt, dat in ((0, None), (1000, WAKE_4B9), (60_000, FF_4B9), (500_000, WAKE_4B9), (CAR_QUIET_US - 1, WAKE_4B9),
                    (CAR_QUIET_US, WAKE_4B9), (CAR_QUIET_US + 60_000, FF_4B9)):
      self.safety.set_timer(t + dt)
      self._rx(self.packer.make_can_msg_safety("LFAHDA_CLUSTER", 2, {"NEW_SIGNAL_2": 0, "HDA_ICON": 0}))  # camera HDA off
      if dat is None:
        got.append(self._car_4b9(t))  # the car 0x4B9 our wake up waits for (read in the rx hook)
      else:
        got.append(self._tx(libsafety_py.make_CANPacket(0x4B9, 2, dat)))
    return got

  def test_our_wake_up_allowance_as_without_the_flag(self):
    for allowed in (False, True):
      off, on = self._wake_sequence(False, allowed), self._wake_sequence(True, allowed)
      self.assertEqual(off[1:], on[1:], allowed)  # the wake up decisions after the car frame
      self.assertEqual((off[0], on[0]), (2, -1 if allowed else 2), allowed)  # the car frame itself
      if self.BASE_ALT & ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC:
        # the car frame is still read: no wake up within CAR_QUIET_US of it, then again (test_4b9_car_quiet)
        self.assertEqual(on[1:], [False, False, False, False, True, True], allowed)
      else:
        self.assertEqual(on[1:], [False] * 6, allowed)  # no wake up without the stock HDA sync, as before
    self.setUp()


class TestSteerStockInfoOn(SteerStockInfoCases, base_tests.TestHyundaiCanfdAngleSteering):
  FLAG_ON = True


class TestSteerStockInfoOff(SteerStockInfoCases, base_tests.TestHyundaiCanfdAngleSteering):
  FLAG_ON = False


class TestSteerStockInfoLongOn(SteerStockInfoCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  FLAG_ON = True


class TestSteerStockInfoLongOff(SteerStockInfoCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  FLAG_ON = False


class TestSteerStockInfoWakeUpOn(SteerStockInfoCases, base_tests.TestHyundaiCanfdAngleSteeringLongStockHdaSync):
  FLAG_ON = True
  BASE_ALT = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC


class TestSteerStockInfoWakeUpOff(SteerStockInfoCases, base_tests.TestHyundaiCanfdAngleSteeringLongStockHdaSync):
  FLAG_ON = False
  BASE_ALT = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC


class TestSteerStockInfoTorqueSteering(base_tests.TestHyundaiCanfdLKASteeringEV):
  """A CAN FD torque steering car: the car 0x4B9 goes to the camera as before, with the flag too."""

  def test_car_4b9_forwarded_with_the_flag(self):
    for alt in (0, FLAG):
      for allowed in (False, True):
        self.setUp()
        self.safety.set_alternative_experience(alt)
        self.safety.set_controls_allowed(allowed)
        self.assertEqual(self.safety.safety_fwd_hook(0, 0x4B9), 2, (alt, allowed))


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
_OWN = set(SteerStockInfoCases.__dict__) | set(TestSteerStockInfoTorqueSteering.__dict__)
for _cls in (TestSteerStockInfoOn, TestSteerStockInfoOff, TestSteerStockInfoLongOn, TestSteerStockInfoLongOff,
             TestSteerStockInfoWakeUpOn, TestSteerStockInfoWakeUpOff, TestSteerStockInfoTorqueSteering):
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _OWN:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
