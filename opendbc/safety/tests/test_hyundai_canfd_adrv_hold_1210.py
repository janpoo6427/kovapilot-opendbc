#!/usr/bin/env python3
# KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): panda side of the driver's turn signal hold by the camera ADRV_0x1ea
# with the session flag CANFD_ADRV_BLINK_HOLD (with CANFD_SPAS_BLINKER) on Hyundai CAN FD angle steering: the kept host ADRV_0x1ea
# copy (bus 0, never sent itself) only ORs its byte 3 bits 5-6 (0x20 left, 0x40 right) into the camera frames forwarded to the car
# while it is fresh, checksum redone, the camera bits kept; at most one side, the checksum and a camera frame within 100 ms; no
# lateral control needed (as the SPAS turn signal); flag off: the copy is refused and the forwarding is as before.
# New tests only; the old safety tests are unchanged.
# KOVA kova_adrvhold2_1209: 판다 쪽 0x1EA 유지 비트 새 시험(사본의 byte 3 비트 5·6 만 카메라 값에 OR, 끔이면 사본 거절·넘김 그대로).
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

SPAS = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
HOLD = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value
LEFT, RIGHT, BOTH = 0x20, 0x40, 0x60
PERIOD_US = 50_000  # the camera ADRV_0x1ea every 50 ms (IONIQ 9 rlogs, kova_adrvhold_1209)


def hold_bits(dat):
  return dat[3] & BOTH


def adrv_1ea(counter, hold=0, seed=3):
  """Raw ADRV_0x1ea bytes: a payload, the counter (byte 2), byte 3 with the hold bits and the checksum (bytes 0-1)."""
  d = bytearray((i * 11 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[3] = (d[3] & ~BOTH & 0xFF) | hold
  chk = hkg_can_fd_checksum(0x1EA, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def copy_of(dat, hold=LEFT):
  """The host copy (opendbc spas_blinker.create_adrv_hold_copy form): the camera bytes with only our side, checksum redone."""
  d = bytearray(dat)
  d[3] = (d[3] & ~BOTH & 0xFF) | hold
  chk = hkg_can_fd_checksum(0x1EA, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class AdrvHoldCases:
  FLAG_ON = True

  def _camera(self, t_us, dat):
    """A camera frame like panda (fdcan.h): the forwarding decision, the RX hook, then the copy it forwards (safety_fwd_replace).
    Returns (bytes the car gets, replaced)."""
    self.safety.set_timer(t_us)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1EA), 0)
    msg = libsafety_py.make_CANPacket(0x1EA, 2, dat)
    self._rx(msg)
    out = libsafety_py.make_CANPacket(0x1EA, 2, dat)
    replaced = self.safety.safety_fwd_replace(msg, out)
    sent = bytes(out[0].data[0:32])
    if not replaced:
      self.assertEqual(sent, dat)
    return sent, replaced

  def _copy(self, t_us, dat):
    """A host copy like the firmware: the TX hook, then safety_tx_kept (an accepted copy is always kept, never sent)."""
    self.safety.set_timer(t_us)
    msg = libsafety_py.make_CANPacket(0x1EA, 0, dat)
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
      self.assertTrue(self.safety.safety_fwd_replace_source(msg))
    return accepted

  def _exchange(self, camera_hold=0, copy_hold=LEFT, copy_age_us=20_000, allowed=True, keep=True, seed=3, camera=True):
    """A fresh panda: camera frame 1, the host copy of it, then camera frame 2 towards the car. (accepted, sent, camera 2, replaced)"""
    self.setUp()
    self.safety.set_controls_allowed(allowed)
    first = adrv_1ea(1, camera_hold)
    if camera:
      self._camera(1_000_000, first)
    accepted = self._copy(1_010_000, copy_of(first, copy_hold)) if keep else None
    second = adrv_1ea(2, camera_hold, seed)
    sent, replaced = self._camera(1_010_000 + copy_age_us, second)
    return accepted, sent, second, replaced

  def _check(self, sent, camera):
    self.assertEqual(int.from_bytes(sent[0:2], "little"), hkg_can_fd_checksum(0x1EA, None, bytearray(sent)))
    self.assertEqual(sent[2], camera[2])  # the camera counter

  def test_copy_sets_only_its_hold_bit(self):
    for side in (LEFT, RIGHT):
      accepted, sent, camera, replaced = self._exchange(copy_hold=side)
      self.assertEqual(accepted, self.FLAG_ON, side)
      self.assertEqual(replaced, self.FLAG_ON, side)
      if self.FLAG_ON:
        self.assertEqual(hold_bits(sent), side)
        self.assertEqual({i for i in range(32) if sent[i] != camera[i]} - {0, 1}, {3})
        self.assertEqual(sent[3] ^ camera[3], side)
      else:
        self.assertEqual(sent, camera)
      self._check(sent, camera)

  def test_copy_at_0_keeps_the_camera_frame(self):
    for camera_hold in (0, LEFT, RIGHT):
      accepted, sent, camera, replaced = self._exchange(camera_hold=camera_hold, copy_hold=0)
      self.assertEqual(accepted, self.FLAG_ON)
      self.assertFalse(replaced)
      self.assertEqual(sent, camera)

  def test_camera_bits_are_kept_or(self):
    # the camera's own hold bit stays (㉡A): the same side unchanged, the other side ORed in
    for camera_hold, copy_hold in ((LEFT, LEFT), (RIGHT, RIGHT), (LEFT, RIGHT), (RIGHT, LEFT), (BOTH, LEFT)):
      accepted, sent, camera, replaced = self._exchange(camera_hold=camera_hold, copy_hold=copy_hold)
      expected = camera_hold | (copy_hold if self.FLAG_ON else 0)
      self.assertEqual(hold_bits(sent), expected, (camera_hold, copy_hold))
      self.assertEqual(replaced, expected != camera_hold, (camera_hold, copy_hold))
      self.assertEqual(sent[3] & ~BOTH & 0xFF, camera[3] & ~BOTH & 0xFF)
      self._check(sent, camera)

  def test_old_copy_keeps_the_camera_frame(self):
    for age, expected in ((HOST_MAX_AGE_US - 1, True), (HOST_MAX_AGE_US, False), (HOST_MAX_AGE_US + 50_000, False)):
      _, sent, camera, replaced = self._exchange(copy_age_us=age)
      self.assertEqual(replaced, expected and self.FLAG_ON, age)
      self.assertEqual(hold_bits(sent), LEFT if (expected and self.FLAG_ON) else 0, age)
    _, sent, camera, replaced = self._exchange(keep=False)
    self.assertFalse(replaced)
    self.assertEqual(sent, camera)

  def test_bit_goes_within_0_15_s_after_the_last_copy(self):
    # the copies stop: the camera frames 50 and 100 ms after the last copy still get the bit, the one 150 ms after does not
    self.safety.set_controls_allowed(False)
    t = 1_000_000
    first = adrv_1ea(1)
    self._camera(t, first)
    self.assertEqual(self._copy(t + 5_000, copy_of(first)), self.FLAG_ON)
    got = [hold_bits(self._camera(t + 5_000 + k * PERIOD_US, adrv_1ea(k + 1))[0]) for k in (1, 2, 3, 4)]
    self.assertEqual(got, [LEFT, LEFT, 0, 0] if self.FLAG_ON else [0, 0, 0, 0])

  def test_a_0_copy_drops_the_bit_at_the_next_frame(self):
    # the host sends 0 copies when the hold ends (the stalk, the end of the lane change): the next forwarded frame has no bit
    t = 1_000_000
    first = adrv_1ea(1)
    self._camera(t, first)
    self.assertEqual(self._copy(t + 5_000, copy_of(first, LEFT)), self.FLAG_ON)
    second = adrv_1ea(2)
    self.assertEqual(hold_bits(self._camera(t + PERIOD_US, second)[0]), LEFT if self.FLAG_ON else 0)
    self.assertEqual(self._copy(t + PERIOD_US + 5_000, copy_of(second, 0)), self.FLAG_ON)
    sent, replaced = self._camera(t + 2 * PERIOD_US, adrv_1ea(3))
    self.assertFalse(replaced)
    self.assertEqual(hold_bits(sent), 0)

  def test_without_lateral_control_too(self):
    for allowed in (False, True):
      accepted, sent, _, replaced = self._exchange(allowed=allowed)
      self.assertEqual((accepted, replaced, hold_bits(sent)), (self.FLAG_ON, self.FLAG_ON, LEFT if self.FLAG_ON else 0), allowed)

  def test_both_sides_bad_checksum_or_no_camera_refused(self):
    accepted, sent, camera, replaced = self._exchange(copy_hold=BOTH)
    self.assertFalse(accepted)
    self.assertFalse(replaced)
    self.assertEqual(sent, camera)
    first = adrv_1ea(1)
    bad = bytearray(copy_of(first))
    bad[0] ^= 0x01
    self.setUp()
    self._camera(1_000_000, first)
    self.assertFalse(self._copy(1_005_000, bytes(bad)))
    # no camera frame within 100 ms: refused
    accepted, sent, camera, replaced = self._exchange(camera=False)
    self.assertFalse(accepted)
    self.assertEqual(sent, camera)
    self.setUp()
    self._camera(1_000_000, first)
    self.assertFalse(self._copy(1_100_000, copy_of(first)))
    self.assertEqual(self._copy(1_099_000, copy_of(first)), self.FLAG_ON)
    # an invalid copy also ends the kept one
    self.setUp()
    self._camera(1_000_000, first)
    self.assertEqual(self._copy(1_005_000, copy_of(first)), self.FLAG_ON)
    self.assertFalse(self._copy(1_006_000, copy_of(first, BOTH)))
    sent, replaced = self._camera(1_020_000, adrv_1ea(2))
    self.assertFalse(replaced)

  def test_other_bytes_of_the_copy_never_reach_the_car(self):
    first = adrv_1ea(1)
    for seed in (5, 77, 200):
      other = bytearray(adrv_1ea(9, 0, seed))  # every other byte different from the camera's
      copy = copy_of(bytes(other), RIGHT)
      self.setUp()
      self._camera(1_000_000, first)
      self.assertEqual(self._copy(1_005_000, copy), self.FLAG_ON)
      camera = adrv_1ea(2)
      sent, replaced = self._camera(1_020_000, camera)
      self.assertEqual(replaced, self.FLAG_ON)
      self.assertLessEqual({i for i in range(32) if sent[i] != camera[i]}, {0, 1, 3} if self.FLAG_ON else set())
      self._check(sent, camera)

  def test_copy_never_goes_out(self):
    # with the flag every host ADRV_0x1ea on bus 0 is kept (not queued) and only gives bytes (not waiting for a received frame),
    # refused or not; without it none is (it is refused by the TX hook, as before: no host source for ADRV_0x1ea)
    first = adrv_1ea(1)
    self._camera(1_000_000, first)
    for hold in (0, LEFT, RIGHT, BOTH):
      msg = libsafety_py.make_CANPacket(0x1EA, 0, copy_of(first, hold))
      self.assertEqual(self.safety.safety_tx_kept(msg), self.FLAG_ON, hold)
      self.assertEqual(self.safety.safety_fwd_replace_source(msg), self.FLAG_ON, hold)
      if not self.FLAG_ON:
        self.assertFalse(self._tx(msg), hold)

  def test_other_buses_and_directions_unchanged(self):
    first = adrv_1ea(1)
    self._camera(1_000_000, first)
    self._copy(1_005_000, copy_of(first))
    self.safety.set_timer(1_020_000)
    dat = adrv_1ea(2)
    for bus in (0, 1):
      msg = libsafety_py.make_CANPacket(0x1EA, bus, dat)
      out = libsafety_py.make_CANPacket(0x1EA, bus, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), bus)
      self.assertEqual(bytes(out[0].data[0:32]), dat, bus)
    for bus in (1, 2):
      self.assertFalse(self.safety.safety_fwd_replace_source(libsafety_py.make_CANPacket(0x1EA, bus, dat)), bus)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x1EA, bus, copy_of(dat))), bus)

  def test_the_named_frames_still_named(self):
    # the old fwd_replace ids keep their buses (their behavior: the old safety tests in test_hyundai_canfd.py)
    dat = bytes(32)
    for addr, bus in ((0x1CF, 0), (0x161, 2), (0x1EA, 2), (0x1E0, 2), (0x162, 2)):
      self.assertTrue(self.safety.safety_fwd_replace_wanted(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr))


HOST_MAX_AGE_US = base_tests.TestHyundaiCanfdAngleSteering.CCNC_HOST_MAX_AGE_US


ANGLE = base_tests.TestHyundaiCanfdAngleSteering.SAFETY_PARAM
ANGLE_LONG = base_tests.TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM


class TestHyundaiCanfdAdrvHoldOn(AdrvHoldCases, base_tests.TestHyundaiCanfdAngleSteering):
  SAFETY_PARAM = ANGLE | SPAS | HOLD
  FLAG_ON = True


class TestHyundaiCanfdAdrvHoldOff(AdrvHoldCases, base_tests.TestHyundaiCanfdAngleSteering):
  """CANFD_SPAS_BLINKER without CANFD_ADRV_BLINK_HOLD: as before."""
  SAFETY_PARAM = ANGLE | SPAS
  FLAG_ON = False


class TestHyundaiCanfdAdrvHoldWithoutSpas(AdrvHoldCases, base_tests.TestHyundaiCanfdAngleSteering):
  """CANFD_ADRV_BLINK_HOLD alone (no turn signal frames): off, as before."""
  SAFETY_PARAM = ANGLE | HOLD
  FLAG_ON = False


class TestHyundaiCanfdAdrvHoldNoFlags(AdrvHoldCases, base_tests.TestHyundaiCanfdAngleSteering):
  SAFETY_PARAM = ANGLE
  FLAG_ON = False


class TestHyundaiCanfdAdrvHoldLongOn(AdrvHoldCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = ANGLE_LONG | SPAS | HOLD
  FLAG_ON = True


class TestHyundaiCanfdAdrvHoldLongOff(AdrvHoldCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = ANGLE_LONG | SPAS
  FLAG_ON = False


class TestHyundaiCanfdAdrvHoldTorqueSteering(base_tests.TestHyundaiCanfdLKASteeringLongEV):
  """A CAN FD torque steering car with openpilot longitudinal: our own ADRV_0x1ea goes on bus 1 as before (not kept), a bus 0 copy is
  refused and the camera frame forwarded as before, with the flags too."""
  TX_MSGS = None  # no TX list of its own (the wrong safety mode test of the other modes skips it; its own runs in test_hyundai_canfd.py)

  def test_own_frame_as_before_and_copy_refused(self):
    for extra in (0, SPAS | HOLD):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | extra)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      dat = adrv_1ea(1)
      own = libsafety_py.make_CANPacket(0x1EA, 1, dat)
      self.assertTrue(self._tx(own), extra)
      self.assertFalse(self.safety.safety_tx_kept(own), extra)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x1EA, 0, copy_of(dat))), extra)
      self.safety.set_timer(1_000_000)
      msg = libsafety_py.make_CANPacket(0x1EA, 2, dat)
      out = libsafety_py.make_CANPacket(0x1EA, 2, dat)
      self.safety.safety_fwd_replace(msg, out)
      self.assertEqual(hold_bits(bytes(out[0].data[0:32])), 0, extra)


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (TestHyundaiCanfdAdrvHoldOn, TestHyundaiCanfdAdrvHoldOff, TestHyundaiCanfdAdrvHoldWithoutSpas,
             TestHyundaiCanfdAdrvHoldNoFlags, TestHyundaiCanfdAdrvHoldLongOn, TestHyundaiCanfdAdrvHoldLongOff,
             TestHyundaiCanfdAdrvHoldTorqueSteering):
  _own = set(AdrvHoldCases.__dict__) | set(TestHyundaiCanfdAdrvHoldTorqueSteering.__dict__)
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _own:
      setattr(_cls, _name, None)
del _cls, _name, _own


if __name__ == "__main__":
  unittest.main()
