#!/usr/bin/env python3
# KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the car side of the driver's turn signal hold by the camera ADRV_0x1ea
# with the session flags CANFD_SPAS_BLINKER and CANFD_ADRV_BLINK_HOLD on angle steering: a driver's turn signal
# (CarControl.kovaTurnSignalHold: the one-touch hold or its lane change) gets no SPAS request and one copy of each camera ADRV_0x1ea
# frame towards the car with only that side in byte 3 bits 5-6 (0 copies otherwise); the navigation turn signal stays SPAS; the
# driver's other stalk ends it in that frame, his same stalk keeps it (janpoo 12/10 00:58); without a fresh camera frame or without
# the flag SPAS as before. New tests only.
# KOVA kova_adrvhold2_1209: 차 쪽 0x1EA 유지 새 시험(운전자 깜빡이 = SPAS 0·0x1EA 사본 그 쪽, 내비 = SPAS, 레버 = 그 장 0, 끔 = 지금 그대로).
import unittest

from opendbc.car import structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.spas_blinker import (ADRV_CAM_FRESH_NS, BLINKER_LEFT, BLINKER_OFF, BLINKER_RIGHT, SPAS1_ADDR, SPAS2_ADDR,
                                              SpasStock, adrv_blinker_hold_enabled, adrv_hold_request, create_adrv_hold_copy)
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import CAR, DBC, HyundaiSafetyFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags

SPAS = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
HOLD = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value
LEFT, RIGHT, BOTH = 0x20, 0x40, 0x60
GearShifter = structs.CarState.GearShifter
T0 = 10**9


def adrv_1ea(counter, hold=0, seed=3):
  d = bytearray((i * 11 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[3] = (d[3] & ~BOTH & 0xFF) | hold
  chk = hkg_can_fd_checksum(0x1EA, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def _stock():
  stock = SpasStock()
  stock.counter = {SPAS1_ADDR: 7, SPAS2_ADDR: 27}
  stock.fresh = {SPAS1_ADDR: True, SPAS2_ADDR: True}
  stock.blinker = 0
  return stock


class TestAdrvHoldCar(unittest.TestCase):
  def setUp(self, flags=SPAS | HOLD, spas_car=True):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(60 / 3.6)
    CP = self.controller.CP
    CP.kovaFlags = (CP.kovaFlags | HyundaiKovaFlags.SPAS_BLINKER.value) if spas_car else (CP.kovaFlags & ~HyundaiKovaFlags.SPAS_BLINKER.value)
    CP.safetyConfigs[-1].safetyParam |= flags
    self.CAN = self.controller.CAN
    self.CS.spas_stock = _stock()
    self.CS.out.gearShifter = GearShifter.drive
    self.CS.out.blinkerStalkFresh = True
    self.now = T0

  def _step(self, left=False, right=False, hold=False, stalk_left=False, stalk_right=False, camera=True, cam_hold=0, gear=None):
    """One controller frame (10 ms): the camera ADRV_0x1ea in this step's CAN (fast_sends) when camera, then update.
    Returns (SPAS2 BLINKER_CONTROL sent or None, the ADRV_0x1ea copies of fast_sends, the camera frame)."""
    self.now += 10_000_000
    self.CC.kovaLeftTurnSignal, self.CC.kovaRightTurnSignal, self.CC.kovaTurnSignalHold = left, right, hold
    self.CS.out.leftBlinkerStalk, self.CS.out.rightBlinkerStalk = stalk_left, stalk_right
    self.CS.out.gearShifter = GearShifter.drive if gear is None else gear
    cam = adrv_1ea(self.now // 10_000_000, cam_hold)
    packets = [(self.now, [(0x1EA, cam, self.CAN.CAM)])] if camera else [(self.now, [])]
    copies = [s for s in self.controller.fast_sends(packets, self.CS) if s[0] == 0x1EA]
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, self.now)
    spas2 = [dat for address, dat, _ in msgs if address == SPAS2_ADDR]
    blinker = (spas2[0][16] >> 5) if spas2 else None
    return blinker, copies, cam

  def _warm(self):
    # the first update reads the flags, the first camera frame makes the camera fresh
    self._step()
    self._step()

  def test_copy_bytes(self):
    for seed in (3, 11, 250):
      for cam_hold in (0, LEFT, RIGHT, BOTH):
        cam = adrv_1ea(7, cam_hold, seed)
        for side, bits in ((BLINKER_LEFT, LEFT), (BLINKER_RIGHT, RIGHT), (BLINKER_OFF, 0)):
          address, dat, bus = create_adrv_hold_copy(self.CAN, cam, side)
          self.assertEqual((address, bus, len(dat)), (0x1EA, self.CAN.ECAN, 32))
          self.assertEqual(dat[3] & BOTH, bits)  # only our side, the camera bits taken out
          self.assertEqual(dat[3] & ~BOTH & 0xFF, cam[3] & ~BOTH & 0xFF)
          self.assertLessEqual({i for i in range(32) if dat[i] != cam[i]}, {0, 1, 3})
          self.assertEqual(dat[2], cam[2])  # the camera counter
          self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x1EA, None, bytearray(dat)))

  def test_enabled_needs_both_flags_the_car_and_angle_steering(self):
    self.assertTrue(adrv_blinker_hold_enabled(self.controller.CP))
    for flags, spas_car in ((SPAS, True), (HOLD, True), (0, True), (SPAS | HOLD, False)):
      self.setUp(flags=flags, spas_car=spas_car)
      self.assertFalse(adrv_blinker_hold_enabled(self.controller.CP), (flags, spas_car))
    self.setUp()
    self.controller.CP.kovaFlags &= ~int(HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.assertFalse(adrv_blinker_hold_enabled(self.controller.CP))

  def test_request_follows_the_spas_request_of_a_driver_turn_signal(self):
    CS = structs.CarState.new_message()
    CS.gearShifter, CS.blinkerStalkFresh = GearShifter.drive, True
    CC = structs.CarControl.new_message()
    CC.kovaLeftTurnSignal = True
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_OFF)  # the navigation turn signal: not ours
    CC.kovaTurnSignalHold = True
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_LEFT)
    CC.kovaLeftTurnSignal, CC.kovaRightTurnSignal = False, True
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_RIGHT)
    CS.leftBlinkerStalk = True
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_OFF)  # the other stalk always wins
    CS.leftBlinkerStalk, CS.rightBlinkerStalk = False, True
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_RIGHT)  # the same stalk keeps it (janpoo 12/10 00:58)
    CS.rightBlinkerStalk = False
    CC.kovaLeftTurnSignal = True
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_OFF)  # both sides: none
    CC.kovaLeftTurnSignal = False
    CS.blinkerStalkFresh = False
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_OFF)
    CS.blinkerStalkFresh, CS.gearShifter = True, GearShifter.reverse
    self.assertEqual(adrv_hold_request(CC, CS), BLINKER_OFF)

  def test_driver_turn_signal_goes_by_0x1ea_not_spas(self):
    self._warm()
    for left, right, bits in ((True, False, LEFT), (False, True, RIGHT)):
      blinker, copies, cam = self._step(left=left, right=right, hold=True)
      self.assertIsNone(blinker)  # no SPAS request
      self.assertEqual(self.controller.adrv_hold_side, BLINKER_LEFT if left else BLINKER_RIGHT)
      # the copies of the next camera frame carry it (fast_sends runs before update in a step)
      blinker, copies, cam = self._step(left=left, right=right, hold=True)
      self.assertIsNone(blinker)
      self.assertEqual(len(copies), 1)
      self.assertEqual(copies[0][1][3] & BOTH, bits)
      self.assertEqual(copies[0][2], self.CAN.ECAN)

  def test_navigation_turn_signal_stays_spas_and_copies_are_0(self):
    self._warm()
    for left, right, spas in ((True, False, 3), (False, True, 4)):
      for _ in range(2):
        blinker, copies, _ = self._step(left=left, right=right, hold=False)
      self.assertEqual(blinker, spas)
      self.assertEqual(len(copies), 1)
      self.assertEqual(copies[0][1][3] & BOTH, 0)

  def test_the_other_stalk_ends_it_in_that_frame_the_same_stalk_keeps_it(self):
    # janpoo 12/10 00:58: the driver's other stalk wins at once; his same stalk keeps a driver's turn signal (kovapilot ends it
    # where it should: while the hold waits, and the other way)
    self._warm()
    self._step(left=True, hold=True)
    _, copies, _ = self._step(left=True, hold=True)
    self.assertEqual(copies[0][1][3] & BOTH, LEFT)
    blinker, _, _ = self._step(left=True, hold=True, stalk_right=True)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF)
    self.assertIsNone(blinker)  # SPAS neither: the stalk always wins
    _, copies, _ = self._step(left=True, hold=True, stalk_right=True)
    self.assertEqual(copies[0][1][3] & BOTH, 0)  # the next camera frame's copy drops it
    self._step(left=True, hold=True)
    blinker, _, _ = self._step(left=True, hold=True, stalk_left=True)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_LEFT)
    self.assertIsNone(blinker)
    _, copies, _ = self._step(left=True, hold=True, stalk_left=True)
    self.assertEqual(copies[0][1][3] & BOTH, LEFT)
    # the navigation turn signal (SPAS): the stalk always wins, also the same side, as before
    blinker, _, _ = self._step(left=True, hold=False, stalk_left=True)
    self.assertIsNone(blinker)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF)

  def test_request_end_drops_the_bit_at_the_next_camera_frame(self):
    self._warm()
    self._step(left=True, hold=True)
    self._step(left=True, hold=True)
    self._step()  # the hold or its lane change ended (nav_blinker): no request
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF)
    _, copies, _ = self._step()
    self.assertEqual(copies[0][1][3] & BOTH, 0)

  def test_no_fresh_camera_frame_falls_back_to_spas(self):
    self._warm()
    blinker = None
    for _ in range(int(ADRV_CAM_FRESH_NS // 10_000_000) + 2):
      blinker, copies, _ = self._step(left=True, hold=True, camera=False)
      self.assertEqual(copies, [])
    # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가' 4): no SPAS while the camera frame is lost (the stock lamp as is)
    self.assertIsNone(blinker)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF)

  def test_flag_off_as_before(self):
    # CANFD_SPAS_BLINKER only: kovaTurnSignalHold changes nothing, no ADRV_0x1ea copy
    runs = []
    for hold in (False, True):
      self.setUp(flags=SPAS)
      sends = []
      for frame in range(30):
        left = frame % 10 < 6
        blinker, copies, _ = self._step(left=left, hold=hold, stalk_right=frame % 13 == 0)
        sends.append((blinker, copies))
        self.assertEqual(copies, [])
      runs.append(sends)
    self.assertEqual(runs[0], runs[1])
    self.assertEqual([b for b, _ in runs[0] if b is not None][:3], [3, 3, 3])

  def test_not_in_drive_nothing(self):
    self._warm()
    for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
      blinker, _, _ = self._step(left=True, hold=True, gear=gear)
      self.assertIsNone(blinker, gear)
      _, copies, _ = self._step(left=True, hold=True, gear=gear)
      self.assertEqual(copies[0][1][3] & BOTH, 0, gear)

  def test_camera_bits_never_in_our_copy(self):
    # the camera's own hold bit is the panda's to keep (OR); our copy carries only ours
    self._warm()
    for cam_hold in (LEFT, RIGHT, BOTH):
      self._step(right=True, hold=True, cam_hold=cam_hold)
      _, copies, _ = self._step(right=True, hold=True, cam_hold=cam_hold)
      self.assertEqual(copies[0][1][3] & BOTH, RIGHT, cam_hold)
      _, copies, _ = self._step(cam_hold=cam_hold)
      _, copies, _ = self._step(cam_hold=cam_hold)
      self.assertEqual(copies[0][1][3] & BOTH, 0, cam_hold)

  def test_other_cars_no_copy(self):
    # without angle steering (CAN FD torque steering): fast_sends sends nothing, the flag is not taken
    self.controller.CP.kovaFlags &= ~int(HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.assertFalse(adrv_blinker_hold_enabled(self.controller.CP))
    packets = [(T0, [(0x1EA, adrv_1ea(1), self.CAN.CAM)])]
    self.assertEqual([s for s in self.controller.fast_sends(packets, self.CS) if s[0] == 0x1EA], [])
    # the CAN FD torque steering car of the old tests: its controller sends no ADRV_0x1ea copy either
    CP = CarInterface.get_params(CAR.KIA_EV6, test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint(), [], False, False, False)
    CP.kovaFlags |= HyundaiKovaFlags.SPAS_BLINKER.value
    CP.safetyConfigs[-1].safetyParam |= SPAS | HOLD
    if not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
      self.assertFalse(adrv_blinker_hold_enabled(CP))
      controller = CarController(DBC[CP.carFingerprint], CP)
      self.assertEqual([s for s in controller.fast_sends(packets, self.CS) if s[0] == 0x1EA], [])


if __name__ == "__main__":
  unittest.main()
