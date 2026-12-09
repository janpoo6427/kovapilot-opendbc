#!/usr/bin/env python3
# KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): panda side of the lane departure wheel vibration with
# ALT_EXP_LANE_DEPARTURE_HAPTIC on Hyundai CAN FD angle steering: the kept host CCNC_0x162 copy (VIBRATE 0 or 1, never sent itself)
# only sets VIBRATE bit 52 (byte 6 bit 4) of the camera frames forwarded to the car while it is fresh and at 1 and the camera's
# VIBRATE is 0, checksum redone; no lateral control needed; flag off: the copy is refused and the forwarding is as before.
# New tests only; the old safety tests are unchanged.
# KOVA kova_ldwvib_1209: 판다 쪽 차선 이탈 진동 새 시험(사본이 1·카메라 0 이면 진동 비트만 켬, 비트 끔이면 사본 거절·넘김 그대로).
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

FLAG = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
PERIOD_US = 50_000  # the camera CCNC_0x162 every 50 ms


def vibrate(dat):
  return (dat[6] >> 4) & 0x7


def ccnc_162(counter, vib=0, seed=3):
  """Raw CCNC_0x162 bytes: a payload, the counter (byte 2), VIBRATE (byte 6 bits 4-6) and the checksum (bytes 0-1)."""
  d = bytearray((i * 7 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0x8F) | ((vib & 0x7) << 4)
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def copy_of(dat, vib=1):
  """The host copy (opendbc hyundaicanfd.create_ccnc_vibrate_copy form): the camera bytes with VIBRATE, checksum redone."""
  d = bytearray(dat)
  d[6] = (d[6] & 0x8F) | ((vib & 0x7) << 4)
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class LdwVibrateCases:
  FLAG_ON = True

  def setUp(self):
    super().setUp()
    if self.FLAG_ON:
      self.safety.set_alternative_experience(FLAG)

  def _camera(self, t_us, dat):
    """A camera frame like panda (fdcan.h): the forwarding decision, the RX hook, then the copy it forwards (safety_fwd_replace).
    Returns (bytes the car gets, replaced)."""
    self.safety.set_timer(t_us)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x162), 0)
    msg = libsafety_py.make_CANPacket(0x162, 2, dat)
    self._rx(msg)
    out = libsafety_py.make_CANPacket(0x162, 2, dat)
    replaced = self.safety.safety_fwd_replace(msg, out)
    sent = bytes(out[0].data[0:32])
    if not replaced:
      self.assertEqual(sent, dat)
    return sent, replaced

  def _copy(self, t_us, dat):
    """A host copy like the firmware: the TX hook, then safety_tx_kept (an accepted copy is always kept, never sent)."""
    self.safety.set_timer(t_us)
    msg = libsafety_py.make_CANPacket(0x162, 0, dat)
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
      self.assertTrue(self.safety.safety_fwd_replace_source(msg))
    return accepted

  def _exchange(self, camera_vib=0, copy_vib=1, copy_age_us=20_000, allowed=True, keep=True, seed=3):
    """A fresh panda: camera frame 1, the host copy of it, then camera frame 2 towards the car. (accepted, sent, camera 2, replaced)"""
    self.setUp()
    self.safety.set_controls_allowed(allowed)
    first = ccnc_162(1, camera_vib)
    self._camera(1_000_000, first)
    accepted = self._copy(1_010_000, copy_of(first, copy_vib)) if keep else None
    second = ccnc_162(2, camera_vib, seed)
    sent, replaced = self._camera(1_010_000 + copy_age_us, second)
    return accepted, sent, second, replaced

  def _check(self, sent, camera):
    self.assertEqual(int.from_bytes(sent[0:2], "little"), hkg_can_fd_checksum(0x162, None, bytearray(sent)))
    self.assertEqual(sent[2], camera[2])  # the camera counter

  def test_copy_at_1_sets_only_the_vibrate_bit(self):
    accepted, sent, camera, replaced = self._exchange()
    self.assertEqual(accepted, self.FLAG_ON)
    self.assertEqual(replaced, self.FLAG_ON)
    if self.FLAG_ON:
      self.assertEqual(vibrate(sent), 1)
      self.assertEqual({i for i in range(32) if sent[i] != camera[i]} - {0, 1}, {6})
      self.assertEqual(sent[6] ^ camera[6], 0x10)
    else:
      self.assertEqual(sent, camera)
    self._check(sent, camera)

  def test_copy_at_0_keeps_the_camera_frame(self):
    accepted, sent, camera, _ = self._exchange(copy_vib=0)
    self.assertEqual(accepted, self.FLAG_ON)
    self.assertEqual(sent, camera)

  def test_camera_vibration_is_never_changed(self):
    for vib in range(1, 8):
      for copy_vib in (0, 1):
        _, sent, camera, replaced = self._exchange(camera_vib=vib, copy_vib=copy_vib)
        self.assertFalse(replaced, (vib, copy_vib))
        self.assertEqual(sent, camera, (vib, copy_vib))

  def test_old_copy_keeps_the_camera_frame(self):
    for age, expected in ((HOST_MAX_AGE_US - 1, True), (HOST_MAX_AGE_US, False), (HOST_MAX_AGE_US + 50_000, False)):
      _, sent, camera, replaced = self._exchange(copy_age_us=age)
      self.assertEqual(replaced, expected and self.FLAG_ON, age)
      self.assertEqual(vibrate(sent), int(expected and self.FLAG_ON), age)
    _, sent, camera, replaced = self._exchange(keep=False)
    self.assertFalse(replaced)
    self.assertEqual(sent, camera)

  def test_bit_goes_within_0_15_s_after_the_last_copy(self):
    # the vibration ends at the host: no more copies; the camera frames 50 and 100 ms after the last copy still get the bit,
    # the one 150 ms after does not (HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US)
    self.safety.set_controls_allowed(False)
    t = 1_000_000
    first = ccnc_162(1)
    self._camera(t, first)
    self.assertEqual(self._copy(t + 5_000, copy_of(first)), self.FLAG_ON)
    got = [vibrate(self._camera(t + 5_000 + k * PERIOD_US, ccnc_162(k + 1))[0]) for k in (1, 2, 3, 4)]
    self.assertEqual(got, [1, 1, 0, 0] if self.FLAG_ON else [0, 0, 0, 0])

  def test_without_lateral_control_too(self):
    for allowed in (False, True):
      accepted, sent, _, replaced = self._exchange(allowed=allowed)
      self.assertEqual((accepted, replaced, vibrate(sent)), (self.FLAG_ON, self.FLAG_ON, int(self.FLAG_ON)), allowed)

  def test_copy_vibrate_2_to_7_and_bad_checksum_refused(self):
    for vib in range(2, 8):
      accepted, sent, camera, replaced = self._exchange(copy_vib=vib)
      self.assertFalse(accepted, vib)
      self.assertFalse(replaced, vib)
      self.assertEqual(sent, camera, vib)
    first = ccnc_162(1)
    bad = bytearray(copy_of(first))
    bad[0] ^= 0x01
    self.setUp()
    self.assertFalse(self._copy(1_000_000, bytes(bad)))
    # an invalid copy also ends the kept one
    self.setUp()
    self._camera(1_000_000, first)
    self.assertEqual(self._copy(1_005_000, copy_of(first)), self.FLAG_ON)
    self.assertFalse(self._copy(1_006_000, copy_of(first, 3)))
    sent, replaced = self._camera(1_020_000, ccnc_162(2))
    self.assertFalse(replaced)

  def test_other_bytes_of_the_copy_never_reach_the_car(self):
    first = ccnc_162(1)
    for seed in (5, 77, 200):
      other = bytearray(ccnc_162(9, 0, seed))  # every other byte different from the camera's
      copy = copy_of(bytes(other), 1)
      self.setUp()
      self._camera(1_000_000, first)
      self.assertEqual(self._copy(1_005_000, copy), self.FLAG_ON)
      camera = ccnc_162(2)
      sent, replaced = self._camera(1_020_000, camera)
      self.assertEqual(replaced, self.FLAG_ON)
      self.assertLessEqual({i for i in range(32) if sent[i] != camera[i]}, {0, 1, 6} if self.FLAG_ON else set())
      self._check(sent, camera)

  def test_other_buses_and_directions_unchanged(self):
    first = ccnc_162(1)
    self._camera(1_000_000, first)
    self._copy(1_005_000, copy_of(first))
    self.safety.set_timer(1_020_000)
    dat = ccnc_162(2)
    for bus in (0, 1):
      msg = libsafety_py.make_CANPacket(0x162, bus, dat)
      out = libsafety_py.make_CANPacket(0x162, bus, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), bus)
      self.assertEqual(bytes(out[0].data[0:32]), dat, bus)
    for bus in (1, 2):
      self.assertFalse(self.safety.safety_fwd_replace_source(libsafety_py.make_CANPacket(0x162, bus, dat)), bus)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x162, bus, copy_of(dat))), bus)

  def test_the_four_named_frames_still_named(self):
    # the old fwd_replace ids keep their buses (their behavior: the old safety tests in test_hyundai_canfd.py)
    dat = bytes(32)
    for addr, bus in ((0x1CF, 0), (0x161, 2), (0x1EA, 2), (0x1E0, 2), (0x162, 2)):
      self.assertTrue(self.safety.safety_fwd_replace_wanted(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr))


HOST_MAX_AGE_US = base_tests.TestHyundaiCanfdAngleSteering.CCNC_HOST_MAX_AGE_US


class TestLdwVibrateOn(LdwVibrateCases, base_tests.TestHyundaiCanfdAngleSteering):
  FLAG_ON = True


class TestLdwVibrateOff(LdwVibrateCases, base_tests.TestHyundaiCanfdAngleSteering):
  FLAG_ON = False


class TestLdwVibrateLongOn(LdwVibrateCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  FLAG_ON = True


class TestLdwVibrateLongOff(LdwVibrateCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  FLAG_ON = False


class TestLdwVibrateTorqueSteering(base_tests.TestHyundaiCanfdLKASteeringEV):
  """A CAN FD torque steering car: no CCNC_0x162 copy, the camera frame as before, with the flag too."""

  def test_copy_refused_and_camera_frame_as_before(self):
    for alt in (0, FLAG):
      self.setUp()
      self.safety.set_alternative_experience(alt)
      self.safety.set_controls_allowed(True)
      dat = ccnc_162(1)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x162, 0, copy_of(dat))), alt)
      self.safety.set_timer(1_000_000)
      msg = libsafety_py.make_CANPacket(0x162, 2, dat)
      out = libsafety_py.make_CANPacket(0x162, 2, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), alt)
      self.assertEqual(bytes(out[0].data[0:32]), dat, alt)


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (TestLdwVibrateOn, TestLdwVibrateOff, TestLdwVibrateLongOn, TestLdwVibrateLongOff, TestLdwVibrateTorqueSteering):
  _own = set(LdwVibrateCases.__dict__) | set(TestLdwVibrateTorqueSteering.__dict__)
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _own:
      setattr(_cls, _name, None)
del _cls, _name, _own


if __name__ == "__main__":
  unittest.main()
