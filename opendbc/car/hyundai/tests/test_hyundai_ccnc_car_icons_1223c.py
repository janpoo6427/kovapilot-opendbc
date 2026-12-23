#!/usr/bin/env python3
# KOVA kova_caricons_1223c (janpoo 12/23 17:59:13 글 1585220225354178623 '사용자 설정으로 네모상자인 경우에만 보여주고 어떤 모양으로
# 표시할건지 선택해서 반영되게 … 운전자가 바꿔서 적용하고 나오는걸로', 18:11:40 글 1585223357798813769 'A' = while driving): the car side
# of the driver's two cluster box pictures. With the panda flag CANFD_CCNC_CAR_ICONS (kovapilot sets it every start on a supported
# car) the controller sends one copy of each new camera CCNC_0x162 frame towards the car (panda keeps it) carrying VIBRATE 0/1 and
# the two pictures (the copy's LEAD cell = the white box picture, LEAD_LEFT cell = the gray box picture, 0 or 3-12), while a
# picture is chosen or the lane departure vibration is asked; both 0 and no vibration: no copy. Without the flag: the lane departure
# copies as before. Every other frame it sends is the same. New tests only.
# KOVA kova_caricons_1223c: 차 쪽 그림 번호 사본 새 시험(카메라 새 장마다 0/1개·번호·진동·체크섬, 비트 없으면 지금 그대로, 다른 장 같음).
import copy
import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.hyundaicanfd import (ccnc_162_picture, ccnc_162_vibrate, create_ccnc_162_copy, create_ccnc_vibrate_copy,
                                             hkg_can_fd_checksum)
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import CAR, DBC, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ICONS = int(HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS)
HAPTIC = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC


def ccnc_162(counter, vib=0, seed=3, lead=2, left=1):
  """Camera CCNC_0x162 bytes: a payload, the counter, VIBRATE, the LEAD and LEAD_LEFT cells, the checksum."""
  d = bytearray((i * 7 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0x8F) | ((vib & 0x7) << 4)
  d[8] = (d[8] & 0xE0) | lead
  d[14] = (d[14] & 0xE0) | left
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class TestCarIconsCopy(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(60 / 3.6)
    self.CAN = self.controller.CAN
    self.controller.CP.kovaFlags |= int(HyundaiKovaFlags.CANFD_SIDE_CELLS)  # the camera CCNC_0x162 seen at the start

  def _flag(self, on=True):
    config = self.controller.CP.safetyConfigs[-1]
    config.safetyParam = (int(config.safetyParam) | ICONS) if on else (int(config.safetyParam) & ~ICONS)
    self.controller.car_icons = None

  def _haptic(self):
    self.controller.CP.alternativeExperience |= HAPTIC
    self.controller.lane_departure_haptic = None

  def _update(self, left=False, now_nanos=10**9):
    self.CC.hudControl.leftLaneDepart = left
    self.CC.hudControl.rightLaneDepart = False
    self.CS.out.leftBlinker = False
    self.CS.out.rightBlinker = False
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, now_nanos)
    return msgs

  def _fast(self, frames, src=None, only_162=True):
    packets = [(1, [(0x162, dat, self.CAN.CAM if src is None else src) for dat in frames])]
    sends = self.controller.fast_sends(packets, self.CS)
    return [s for s in sends if s[0] == 0x162] if only_162 else sends

  def _set(self, white, gray):
    self.controller.cluster_white_icon, self.controller.cluster_gray_icon = white, gray

  def test_picture_numbers(self):
    for value in range(-2, 40):
      self.assertEqual(ccnc_162_picture(value), value if 3 <= value <= 12 else 0, value)
    for odd in (True, False, None, "4", 4.0, [4]):
      self.assertEqual(ccnc_162_picture(odd), 0, odd)

  def test_copy_bytes(self):
    for seed in (3, 11, 250):
      for vib_cam in (0, 1, 5):
        cam = ccnc_162(7, vib_cam, seed)
        for vibrate, white, gray in ((False, 4, 0), (True, 4, 0), (False, 3, 12), (True, 0, 0), (False, 13, 30)):
          address, dat, bus = create_ccnc_162_copy(self.CAN, cam, vibrate, white, gray)
          self.assertEqual((address, bus, len(dat)), (0x162, self.CAN.ECAN, 32))
          self.assertEqual(ccnc_162_vibrate(dat), int(vibrate))
          self.assertEqual((dat[8] & 0x1F, dat[14] & 0x1F), (ccnc_162_picture(white), ccnc_162_picture(gray)))
          self.assertEqual((dat[8] & 0xE0, dat[14] & 0xE0, dat[6] & 0x8F), (cam[8] & 0xE0, cam[14] & 0xE0, cam[6] & 0x8F))
          self.assertEqual({i for i in range(32) if dat[i] != cam[i]} - {0, 1, 6, 8, 14}, set())
          self.assertEqual(dat[2], cam[2])  # the camera counter
          self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x162, None, bytearray(dat)))

  def test_no_flag_no_picture_copy_and_the_vibration_as_before(self):
    self._flag(False)
    self._set(4, 3)
    self.assertFalse(self.controller.car_icons_enabled())
    self.assertEqual(self._fast([ccnc_162(1), ccnc_162(2)]), [])
    # with the vibration asked: the copies of kova_ldwvib_1209, byte for byte
    self._haptic()
    self._update(left=True)
    self.assertTrue(self.controller.ldw_vibrate)
    cams = [ccnc_162(3), ccnc_162(4, vib=2), ccnc_162(5)]
    self.assertEqual(self._fast(cams), [create_ccnc_vibrate_copy(self.CAN, c) for c in (cams[0], cams[2])])

  def test_flag_copy_per_camera_frame(self):
    self._flag()
    self.assertTrue(self.controller.car_icons_enabled())
    self._set(0, 0)
    self.assertEqual(self._fast([ccnc_162(1)]), [])  # nothing chosen, no vibration: no copy (as before)
    for white, gray in ((4, 0), (0, 3), (3, 12), (12, 11), (4, 13), (31, 6)):
      self._set(white, gray)
      cams = [ccnc_162(k, seed=k) for k in range(3)]
      sends = self._fast(cams)
      want_w, want_g = ccnc_162_picture(white), ccnc_162_picture(gray)
      self.assertEqual(sends, [create_ccnc_162_copy(self.CAN, c, False, want_w, want_g) for c in cams], (white, gray))
      self.assertEqual(len(sends), 3)  # one copy for each new camera frame
      for (_, dat, _), cam in zip(sends, cams, strict=True):
        self.assertEqual((ccnc_162_vibrate(dat), dat[8] & 0x1F, dat[14] & 0x1F), (0, want_w, want_g))
        self.assertEqual(dat[2], cam[2])
    self._set(13, 1)  # no picture at all: no copy
    self.assertEqual(self._fast([ccnc_162(1)]), [])
    self._set(4, 0)
    self.assertEqual(self._fast([]), [])  # no new camera frame: no copy
    self.assertEqual(self._fast([ccnc_162(1)], src=self.CAN.ECAN), [])  # not the camera's
    self.assertEqual(self._fast([ccnc_162(1)[:24]]), [])  # not its length

  def test_flag_with_the_vibration_one_copy(self):
    self._flag()
    self._haptic()
    self._update(left=True)
    self.assertTrue(self.controller.ldw_vibrate)
    for white, gray in ((0, 0), (4, 0), (4, 3)):
      self._set(white, gray)
      for vib_cam in range(8):
        cam = ccnc_162(vib_cam, vib=vib_cam)
        sends = self._fast([cam])
        if vib_cam == 0:
          self.assertEqual(sends, [create_ccnc_162_copy(self.CAN, cam, True, white, gray)], (white, gray))
        elif white or gray:
          self.assertEqual(sends, [create_ccnc_162_copy(self.CAN, cam, False, white, gray)], (white, gray, vib_cam))
        else:
          self.assertEqual(sends, [], vib_cam)  # the camera vibrates itself and nothing chosen: none (as before)
    self._update()  # the vibration ends: the picture copies stay, VIBRATE 0
    self.assertFalse(self.controller.ldw_vibrate)
    self._set(4, 3)
    cam = ccnc_162(9)
    self.assertEqual(self._fast([cam]), [create_ccnc_162_copy(self.CAN, cam, False, 4, 3)])
    self._set(0, 0)
    self.assertEqual(self._fast([cam]), [])

  def test_other_frames_the_same(self):
    runs = []
    for white, gray in ((0, 0), (4, 3)):
      self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(60 / 3.6)
      self.CAN = self.controller.CAN
      self.controller.CP.kovaFlags |= int(HyundaiKovaFlags.CANFD_SIDE_CELLS)
      self._flag()
      self._set(white, gray)
      sends = []
      for frame in range(40):
        sends.append(self._update(now_nanos=10**9 + frame * 10**7))
        sends.append([s for s in self._fast([ccnc_162(frame)], only_162=False) if s[0] != 0x162])
      runs.append(sends)
    self.assertEqual(runs[0], runs[1])

  def test_can_car_and_torque_steering_car_no_copy(self):
    for name in (CAR.KIA_SORENTO, CAR.HYUNDAI_IONIQ_5):
      CP = CarInterface.get_params(name, gen_empty_fingerprint(), [], False, False, False)
      CP.safetyConfigs[-1].safetyParam = int(CP.safetyConfigs[-1].safetyParam) | ICONS
      controller = CarController(DBC[CP.carFingerprint], copy.deepcopy(CP))
      controller.read_flags()
      controller.cluster_white_icon, controller.cluster_gray_icon = 4, 3
      self.assertFalse(controller.car_icons_enabled(), name)
      self.assertEqual(controller.vibrate_copies([(1, [(0x162, ccnc_162(1), 2)])]), [], name)

  def test_supported_needs_the_camera_frame(self):
    self._flag()
    self.controller.CP.kovaFlags &= ~int(HyundaiKovaFlags.CANFD_SIDE_CELLS)
    self.controller.car_icons = None
    self._set(4, 3)
    self.assertFalse(hyundaicanfd.lane_departure_haptic_supported(self.controller.CP))
    self.assertEqual(self._fast([ccnc_162(1)]), [])


if __name__ == "__main__":
  unittest.main()
