#!/usr/bin/env python3
# KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): the car side of the lane departure wheel vibration with
# ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC: one copy of each new camera CCNC_0x162 frame towards the car with only VIBRATE 1
# (byte 6 bit 4) and the checksum changed, while hudControl asks for it on a side whose turn signal is off, none while the camera
# vibrates itself; flag off, CAN cars and CAN FD torque steering cars: nothing changes. New tests only.
# KOVA kova_ldwvib_1209: 차 쪽 차선 이탈 진동 새 시험(0x162 사본 진동 비트만·같은 쪽 깜빡이 0·카메라 진동 1~7 이면 0·끔/CAN/토크 차 0).
import copy
import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.hyundaicanfd import ccnc_162_vibrate, create_ccnc_vibrate_copy, hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

FLAG = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC


def ccnc_162(counter, vib=0, seed=3):
  d = bytearray((i * 7 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0x8F) | ((vib & 0x7) << 4)
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class TestLdwVibrateCopy(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(60 / 3.6)
    self.CAN = self.controller.CAN

  def _enable(self, side_cells=True):
    self.controller.CP.alternativeExperience |= FLAG
    if side_cells:
      self.controller.CP.kovaFlags |= int(HyundaiKovaFlags.CANFD_SIDE_CELLS)
    self.controller.lane_departure_haptic = None

  def _update(self, left=False, right=False, left_blinker=False, right_blinker=False, now_nanos=10**9):
    self.CC.hudControl.leftLaneDepart = left
    self.CC.hudControl.rightLaneDepart = right
    self.CS.out.leftBlinker = left_blinker
    self.CS.out.rightBlinker = right_blinker
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, now_nanos)
    return msgs

  def _fast(self, frames, src=None):
    packets = [(1, [(0x162, dat, self.CAN.CAM if src is None else src) for dat in frames])]
    return [s for s in self.controller.fast_sends(packets, self.CS) if s[0] == 0x162]

  def test_copy_bytes(self):
    for vib_seed in (3, 11, 250):
      cam = ccnc_162(7, 0, vib_seed)
      address, dat, bus = create_ccnc_vibrate_copy(self.CAN, cam)
      self.assertEqual((address, bus, len(dat)), (0x162, self.CAN.ECAN, 32))
      self.assertEqual(ccnc_162_vibrate(dat), 1)
      self.assertEqual({i for i in range(32) if dat[i] != cam[i]} - {0, 1}, {6})
      self.assertEqual(dat[6] ^ cam[6], 0x10)
      self.assertEqual(dat[2], cam[2])  # the camera counter
      self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x162, None, bytearray(dat)))

  def test_flag_off_nothing(self):
    for left, right in ((True, False), (False, True), (True, True)):
      msgs = self._update(left, right)
      self.assertFalse(self.controller.ldw_vibrate)
      self.assertEqual([m for m in msgs if m[0] == 0x162], [])
      self.assertEqual(self._fast([ccnc_162(1)]), [])
    self.assertFalse(self.controller.lane_departure_haptic_enabled())
    # the flag without the camera CCNC_0x162 on this car (no CANFD_SIDE_CELLS): nothing either
    self.controller.CP.alternativeExperience |= FLAG
    self.controller.CP.kovaFlags &= ~int(HyundaiKovaFlags.CANFD_SIDE_CELLS)
    self.controller.lane_departure_haptic = None
    self._update(True, True)
    self.assertFalse(self.controller.ldw_vibrate)
    self.assertEqual(self._fast([ccnc_162(1)]), [])

  def test_flag_off_sends_do_not_depend_on_the_departure_fields(self):
    runs = []
    for with_departure in (True, False):
      self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(60 / 3.6)
      sends = []
      for frame in range(30):
        left, right = (bool(frame % 2), bool(frame % 3)) if with_departure else (False, False)
        sends.append(self._update(left=left, right=right, now_nanos=10**9 + frame * 10**7))
        sends.append(self._fast([ccnc_162(frame)]))
      runs.append(sends)
    self.assertEqual(runs[0], runs[1])

  def test_departure_copy_per_camera_frame(self):
    self._enable()
    self.assertTrue(self.controller.lane_departure_haptic_enabled())
    self._update(left=True)
    self.assertTrue(self.controller.ldw_vibrate)
    self.assertEqual([m for m in self._update(left=True) if m[0] == 0x162], [])  # update itself sends none
    cam = ccnc_162(5)
    sends = self._fast([cam])
    self.assertEqual(len(sends), 1)
    address, dat, bus = sends[0]
    self.assertEqual((address, bus), (0x162, self.CAN.ECAN))
    self.assertEqual(ccnc_162_vibrate(dat), 1)
    self.assertEqual({i for i in range(32) if dat[i] != cam[i]} - {0, 1}, {6})
    self.assertEqual(len(self._fast([ccnc_162(6), ccnc_162(7)])), 2)  # each camera frame
    self.assertEqual(self._fast([]), [])  # no new camera frame: no copy
    self.assertEqual(self._fast([cam], src=self.CAN.ECAN), [])  # not the camera's
    # right side the same
    self._update(right=True)
    self.assertEqual(len(self._fast([cam])), 1)
    # the departure ends: no more copies
    self._update()
    self.assertFalse(self.controller.ldw_vibrate)
    self.assertEqual(self._fast([cam]), [])

  def test_same_side_turn_signal_no_copy(self):
    self._enable()
    self._update(left=True, left_blinker=True)
    self.assertFalse(self.controller.ldw_vibrate)
    self.assertEqual(self._fast([ccnc_162(1)]), [])
    self._update(right=True, right_blinker=True)
    self.assertEqual(self._fast([ccnc_162(1)]), [])
    # the other side's turn signal does not stop it
    self._update(left=True, right_blinker=True)
    self.assertEqual(len(self._fast([ccnc_162(1)])), 1)

  def test_camera_vibrating_no_copy(self):
    self._enable()
    self._update(left=True)
    for vib in range(1, 8):
      self.assertEqual(self._fast([ccnc_162(1, vib)]), [], vib)
    self.assertEqual(len(self._fast([ccnc_162(1, 0)])), 1)

  def test_can_car_and_torque_steering_car_nothing(self):
    for name in (CAR.KIA_SORENTO, CAR.HYUNDAI_IONIQ_5):
      CP = CarInterface.get_params(name, gen_empty_fingerprint(), [], False, False, False)
      self.assertFalse(CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING, name)
      outs = []
      for alt in (0, FLAG):
        CP.alternativeExperience = alt
        controller = CarController(DBC[CP.carFingerprint], copy.deepcopy(CP))
        self.assertFalse(controller.lane_departure_haptic_enabled(), name)
        self.assertEqual(controller.vibrate_copies([(1, [(0x162, ccnc_162(1), 2)])]), [], name)
        outs.append(controller.ldw_vibrate)
      self.assertEqual(outs, [False, False], name)

  def test_parsers_same_with_the_flag(self):
    CP = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(0)[0].CP
    states = []
    for alt in (0, FLAG):
      CP.alternativeExperience = alt
      CI = CarInterface(CP)
      states.append({bus: sorted(parser.message_states) for bus, parser in CI.CS.get_can_parsers(CP).items()})
    self.assertEqual(states[0], states[1])

  def test_supported_needs_the_camera_frame(self):
    CP = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(0)[0].CP
    CP.kovaFlags |= int(HyundaiKovaFlags.CANFD_SIDE_CELLS)
    self.assertTrue(hyundaicanfd.lane_departure_haptic_supported(CP))
    CP.kovaFlags &= ~int(HyundaiKovaFlags.CANFD_SIDE_CELLS)
    self.assertFalse(hyundaicanfd.lane_departure_haptic_supported(CP))


if __name__ == "__main__":
  unittest.main()
