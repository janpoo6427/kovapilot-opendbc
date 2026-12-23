#!/usr/bin/env python3
# KOVA kova_caricons_1223c (janpoo 12/23 17:59:13 글 1585220225354178623 '주변 차량이 아예 안나온다 … 사용자 설정으로 네모상자인
# 경우에만 보여주고 어떤 모양으로 표시할건지 선택해서 반영되게 … 운전자가 바꿔서 적용하고 나오는걸로', 18:11:40 글 1585223357798813769
# '주변 차량이 나오긴하는데 네모다. 우선 수정해줘 A' = applied while driving): panda side of the driver's two cluster box pictures on
# Hyundai CAN FD angle steering with CANFD_CCNC_CAR_ICONS. The host copy of each camera CCNC_0x162 frame (bus 0, 32 bytes, kept, never
# sent) carries the picture for a white box in its LEAD cell (byte 8 bits 0-4) and the picture for a gray box in its LEAD_LEFT cell
# (byte 14 bits 0-4), with VIBRATE 0/1 of the lane departure haptic in the same copy. While that copy is fresh (less than 150 ms old)
# the camera frame forwarded to the car shows its five cells' white box (2) as the white box picture and gray box (1) as the gray
# box picture, each only when it is 3-12; no copy, a stale one, 0 or any other number: the box stays. Every other value and bit as
# the camera sent it, one checksum when something changed, the vibration judged as before. New tests only.
# KOVA kova_caricons_1223c: 판다 쪽 운전자 그림 고르기 새 시험(사본 번호대로·사본 없음/낡음/밖 번호 → 네모 그대로·진동 같이·다른 것 그대로).
import random
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests
from opendbc.safety.tests.test_hyundai_canfd_ccnc_car_icons_1223 import (ALT, CELL_MASK, CELLS, CHECKSUM_MASK, REAL_FRAMES, REAL_GRAY_ONLY,
                                                                         REAL_WHITE, ccnc_162, cell, random_frame)

ICONS = HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS.value
HAPTIC = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
PICTURES = tuple(range(3, 13))  # DBC VAL_ 354: 3/4 car, 5/6 truck, 7/8 person, 9/10 bicycle, 11/12 motorcycle
OUTSIDE = (0, 1, 2, 13, 14, 30, 31)  # keep the box (0) or not a picture
MAX_AGE_US = 150_000  # HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US
VIB_BIT = 0x10 << 48  # byte 6 bit 4


def checksum(d: bytearray) -> bytes:
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def host_copy(camera: bytes, white: int, gray: int, vib: int = 0, bad_checksum: bool = False) -> bytes:
  """The host copy of a camera frame: VIBRATE vib, the copy's LEAD cell = white, LEAD_LEFT cell = gray, the checksum redone."""
  d = bytearray(camera)
  d[6] = (d[6] & 0x8F) | ((vib & 0x7) << 4)
  d[8] = (d[8] & 0xE0) | (white & 0x1F)
  d[14] = (d[14] & 0xE0) | (gray & 0x1F)
  out = bytearray(checksum(d))
  if bad_checksum:
    out[1] ^= 0x33
  return bytes(out)


def expected_frame(camera: bytes, white: int | None, gray: int | None, vibrate: bool = False) -> bytes:
  """The model: with a fresh copy (white, gray not None) the five cells 2 -> white and 1 -> gray, each only 3-12; VIBRATE bit
  if vibrate; the checksum redone once if anything changed, else the camera bytes."""
  v = int.from_bytes(camera, "little")
  nv = v
  if white is not None:
    for bit in CELLS.values():
      t = (v >> bit) & 0x1F
      pic = white if t == 2 else gray if t == 1 else 0
      if pic in PICTURES:
        nv = (nv & ~(0x1F << bit)) | (pic << bit)
  if vibrate:
    nv |= VIB_BIT
  if nv == v:
    return camera
  return checksum(bytearray(nv.to_bytes(32, "little")))


class CarIconsCCases:
  ICONS_ON = True
  HAPTIC_ON = False

  def setUp(self):
    super().setUp()
    if self.HAPTIC_ON:
      self.safety.set_alternative_experience(HAPTIC)

  def _camera(self, t_us, dat, bus=2, addr=0x162):
    """A camera frame like panda: the forwarding decision, the RX hook, then the copy it forwards (safety_fwd_replace)."""
    self.safety.set_timer(t_us)
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    if bus == 2 and addr == 0x162:
      self.assertEqual(self.safety.safety_fwd_hook(2, 0x162), 0)
      self._rx(msg)
    out = libsafety_py.make_CANPacket(addr, bus, dat)
    replaced = self.safety.safety_fwd_replace(msg, out)
    sent = bytes(out[0].data[0:len(dat)])
    if not replaced:
      self.assertEqual(sent, dat)
    return sent, replaced

  def _copy(self, t_us, dat, bus=0):
    """A host copy like the firmware: the TX hook, then safety_tx_kept (an accepted copy is kept, never sent)."""
    self.safety.set_timer(t_us)
    msg = libsafety_py.make_CANPacket(0x162, bus, dat)
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
    return accepted

  def _accepts(self, vib=0):
    return (self.ICONS_ON or self.HAPTIC_ON) and vib <= 1

  def _check(self, camera, sent, replaced, white, gray, vibrate=False):
    use = self.ICONS_ON and white is not None
    want = expected_frame(camera, white if use else None, gray if use else None, vibrate and self.HAPTIC_ON)
    self.assertEqual(sent.hex(), want.hex())
    self.assertEqual(replaced, sent != camera)
    diff = int.from_bytes(sent, "little") ^ int.from_bytes(camera, "little")
    self.assertEqual(diff & ~(CELL_MASK | CHECKSUM_MASK | VIB_BIT), 0)  # nothing outside the five cells, VIBRATE and the checksum
    self.assertEqual(sent[2], camera[2])  # the camera counter
    self.assertEqual(cell(sent, ALT), cell(camera, ALT))  # the cone cell
    if replaced:
      self.assertEqual(int.from_bytes(sent[0:2], "little"), hkg_can_fd_checksum(0x162, None, bytearray(sent)))

  def _drive(self, frames, white, gray, vib=0, t0=1_000_000):
    """Camera frames every 50 ms, each followed 10 ms later by the host copy of it (so a copy acts on the next camera frame)."""
    results = []
    for k, camera in enumerate(frames):
      t = t0 + k * 50_000
      sent, replaced = self._camera(t, camera)
      results.append((camera, sent, replaced, k > 0))
      if white is not None:
        self.assertEqual(self._copy(t + 10_000, host_copy(camera, white, gray, vib)), self._accepts(vib))
    return results

  def test_no_copy_keeps_every_box(self):
    rng = random.Random(1223)
    frames = [random_frame(rng, k) for k in range(300)] + [bytes.fromhex(h) for h in REAL_FRAMES]
    for camera, sent, replaced, _ in self._drive(frames, None, None):
      self.assertFalse(replaced)
      self.assertEqual(sent, camera)

  def test_copy_4_0_is_the_1223b_picture(self):
    # the defaults (white 4, gray 0): white box -> white car, gray boxes stay (the picture of kova_caricons_1223b)
    frames = [bytes.fromhex(h) for h in REAL_FRAMES]
    frames = frames[:1] + frames  # the first frame comes before any copy
    changed = gray_kept = 0
    for camera, sent, replaced, after_copy in self._drive(frames, 4, 0):
      self._check(camera, sent, replaced, 4 if after_copy else None, 0 if after_copy else None)
      if after_copy:
        cells = [cell(camera, bit) for bit in CELLS.values()]
        changed += replaced
        gray_kept += (1 in cells and 2 not in cells and sent == camera)
    self.assertEqual(changed, REAL_WHITE if self.ICONS_ON else 0)
    self.assertEqual(gray_kept, REAL_GRAY_ONLY)

  def test_every_white_picture(self):
    for pic in PICTURES:
      camera = ccnc_162(pic, values={"FF": 2, "LF": 1, "RF": 2, "LR": 0, "RR": 30}, alt=2)
      self.assertEqual(self._copy(1_000_000, host_copy(camera, pic, 0)), self._accepts())
      sent, replaced = self._camera(1_040_000, camera)
      self._check(camera, sent, replaced, pic, 0)
      self.assertEqual((cell(sent, CELLS["FF"]), cell(sent, CELLS["RF"])), (pic, pic) if self.ICONS_ON else (2, 2), pic)
      self.assertEqual((cell(sent, CELLS["LF"]), cell(sent, CELLS["LR"]), cell(sent, CELLS["RR"])), (1, 0, 30), pic)

  def test_every_gray_picture(self):
    for pic in PICTURES:
      camera = ccnc_162(pic, values={"FF": 1, "LF": 1, "RF": 2, "LR": 1, "RR": 1}, alt=1)
      self.assertEqual(self._copy(1_000_000, host_copy(camera, 0, pic)), self._accepts())
      sent, replaced = self._camera(1_040_000, camera)
      self._check(camera, sent, replaced, 0, pic)
      for name in ("FF", "LF", "LR", "RR"):
        self.assertEqual(cell(sent, CELLS[name]), pic if self.ICONS_ON else 1, (pic, name))
      self.assertEqual(cell(sent, CELLS["RF"]), 2, pic)

  def test_white_and_gray_each_cell(self):
    # every cell alone at 1 and at 2 with the copy (12, 11): only that cell changes
    t = 1_000_000
    for name in CELLS:
      for box, pic in ((2, 12), (1, 11)):
        camera = ccnc_162(t // 1000, values={n: (box if n == name else 0) for n in CELLS})
        self._copy(t, host_copy(camera, 12, 11))
        sent, replaced = self._camera(t + 40_000, camera)
        self._check(camera, sent, replaced, 12, 11)
        self.assertEqual(cell(sent, CELLS[name]), pic if self.ICONS_ON else box, (name, box))
        t += 50_000

  def test_numbers_outside_3_12_keep_the_boxes(self):
    t = 1_000_000
    for value in OUTSIDE:
      for white, gray in ((value, 0), (0, value), (value, value)):
        camera = ccnc_162(value, values={"FF": 2, "LF": 1, "RF": 1, "LR": 2, "RR": 1})
        self.assertEqual(self._copy(t, host_copy(camera, white, gray)), self._accepts(), (white, gray))
        sent, replaced = self._camera(t + 40_000, camera)
        self.assertFalse(replaced, (white, gray))
        self.assertEqual(sent, camera, (white, gray))
        t += 50_000

  def test_stale_copy_keeps_the_boxes_and_a_new_copy_changes_again(self):
    camera = ccnc_162(4, values={"FF": 2, "LF": 1, "RF": 0, "LR": 1, "RR": 30})
    t = 2_000_000
    self.assertEqual(self._copy(t, host_copy(camera, 6, 5)), self._accepts())
    for age, fresh in ((10_000, True), (100_000, True), (MAX_AGE_US - 1, True), (MAX_AGE_US, False), (400_000, False),
                       (2_000_000, False)):
      sent, replaced = self._camera(t + age, camera)
      self._check(camera, sent, replaced, 6 if fresh else None, 5 if fresh else None)
      self.assertEqual(replaced, self.ICONS_ON and fresh, age)
    t += 3_000_000
    self.assertEqual(self._copy(t, host_copy(camera, 6, 5)), self._accepts())
    sent, replaced = self._camera(t + 40_000, camera)
    self._check(camera, sent, replaced, 6, 5)
    self.assertEqual(replaced, self.ICONS_ON)

  def test_invalid_copy_ends_the_kept_one(self):
    # a copy with a bad checksum or VIBRATE 2-7 is refused (as the lane departure haptic copy) and ends the kept one
    camera = ccnc_162(8, values={"FF": 2, "LF": 1, "RF": 2, "LR": 1, "RR": 1})
    for bad in (host_copy(camera, 4, 3, bad_checksum=True), host_copy(camera, 4, 3, vib=2), host_copy(camera, 4, 3, vib=7)):
      t = 1_000_000
      self.assertEqual(self._copy(t, host_copy(camera, 4, 3)), self._accepts())
      sent, replaced = self._camera(t + 40_000, camera)
      self.assertEqual(replaced, self.ICONS_ON)
      self.assertFalse(self._copy(t + 50_000, bad))
      sent, replaced = self._camera(t + 90_000, camera)
      self.assertFalse(replaced)
      self.assertEqual(sent, camera)

  def test_vibration_and_pictures_in_one_copy(self):
    # one copy carries VIBRATE 1 and (4, 3): the vibration only with its flag (as before), the pictures only with theirs,
    # one checksum; a camera that vibrates itself keeps its own VIBRATE
    t = 1_000_000
    for vib_cam in (0, 1, 3):
      camera = ccnc_162(vib_cam, values={"FF": 2, "LF": 1, "RF": 0, "LR": 30, "RR": 1}, vib=vib_cam)
      self.assertEqual(self._copy(t, host_copy(camera, 4, 3, vib=1)), self._accepts(1))
      sent, replaced = self._camera(t + 40_000, camera)
      self._check(camera, sent, replaced, 4, 3, vibrate=(vib_cam == 0))
      self.assertEqual((sent[6] >> 4) & 0x7, (1 if self.HAPTIC_ON else 0) if vib_cam == 0 else vib_cam)
      t += 50_000
    # VIBRATE 0 with the pictures: no vibration bit, the pictures as chosen
    camera = ccnc_162(5, values={"FF": 2, "LF": 1})
    self.assertEqual(self._copy(t, host_copy(camera, 4, 3, vib=0)), self._accepts(0))
    sent, replaced = self._camera(t + 40_000, camera)
    self._check(camera, sent, replaced, 4, 3)
    self.assertEqual((sent[6] >> 4) & 0x7, 0)

  def test_random_frames_with_copies(self):
    rng = random.Random(23)
    t = 1_000_000
    for k in range(300):
      white, gray = rng.choice(PICTURES + OUTSIDE), rng.choice(PICTURES + OUTSIDE)
      camera = random_frame(rng, k)
      self._copy(t, host_copy(camera, white, gray))
      sent, replaced = self._camera(t + 40_000, camera)
      self._check(camera, sent, replaced, white, gray)
      t += 50_000

  def test_copies_every_frame_change_nothing_else(self):
    # a copy with every camera frame (20 Hz): all kept (none blocked, none sent), controls_allowed and the relay check as they were
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      blocked = 0
      for k in range(100):
        camera = ccnc_162(k, values={"FF": 2, "LF": 1})
        t = 1_000_000 + k * 50_000
        self._camera(t, camera)
        blocked += not self._copy(t + 10_000, host_copy(camera, 4, 3))
      self.assertEqual(blocked, 0 if self._accepts() else 100)
      self.assertEqual(self.safety.get_controls_allowed(), allowed)
      self.assertFalse(self.safety.get_relay_malfunction())

  def test_other_buses_ids_and_lengths(self):
    camera = ccnc_162(3, values=dict.fromkeys(CELLS, 2))
    self._copy(1_000_000, host_copy(camera, 4, 3))
    for bus in (0, 1):
      sent, replaced = self._camera(1_040_000, camera, bus=bus)
      self.assertFalse(replaced, bus)
      self.assertEqual(sent, camera, bus)
    for addr in (0x163, 0x160, 0x2A0):
      sent, replaced = self._camera(1_040_000, camera, addr=addr)
      self.assertFalse(replaced, hex(addr))
    for length in (8, 16, 24, 48, 64):
      dat = (camera * 2)[:length]
      msg = libsafety_py.make_CANPacket(0x162, 2, dat)
      out = libsafety_py.make_CANPacket(0x162, 2, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), length)
      self.assertEqual(bytes(out[0].data[0:length]), dat, length)
    # a copy on another bus or with another length is not the copy (not kept as one)
    self.safety.set_timer(3_000_000)
    for bus, dat in ((1, host_copy(camera, 4, 3)), (2, host_copy(camera, 4, 3)), (0, host_copy(camera, 4, 3)[:24])):
      msg = libsafety_py.make_CANPacket(0x162, bus, dat)
      self.assertFalse(self.safety.safety_tx_kept(msg), (bus, len(dat)))
    sent, replaced = self._camera(3_040_000, camera)
    self.assertFalse(replaced)


ANGLE = base_tests.TestHyundaiCanfdAngleSteering.SAFETY_PARAM
ANGLE_LONG = base_tests.TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM
SPAS = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
HOLD = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value


class TestCarIconsCPictures(CarIconsCCases, base_tests.TestHyundaiCanfdAngleSteering):
  """The pictures flag only (angle steering)."""
  SAFETY_PARAM = ANGLE | ICONS


class TestCarIconsCPicturesLong(CarIconsCCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  """The pictures flag only (angle steering, openpilot longitudinal)."""
  SAFETY_PARAM = ANGLE_LONG | ICONS


class TestCarIconsCBoth(CarIconsCCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  """The pictures and the vibration (the IONIQ 9 flags of the rlogs: + the turn signal frames and their hold)."""
  SAFETY_PARAM = ANGLE_LONG | SPAS | HOLD | ICONS
  HAPTIC_ON = True


class TestCarIconsCVibrationOnly(CarIconsCCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  """The vibration only: copies judged as before, their picture cells never used."""
  SAFETY_PARAM = ANGLE_LONG | SPAS | HOLD
  ICONS_ON = False
  HAPTIC_ON = True


class TestCarIconsCNeither(CarIconsCCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  """Neither flag: every copy refused, the camera frame as before."""
  SAFETY_PARAM = ANGLE_LONG
  ICONS_ON = False


class TestCarIconsCTorqueSteering(base_tests.TestHyundaiCanfdLKASteeringEV):
  """A CAN FD torque steering car: the flag does nothing (angle steering only), no copy is taken, the camera frame as before."""

  def test_flag_ignored_and_copies_refused(self):
    rng = random.Random(5)
    for extra in (0, ICONS):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | extra)
      self.safety.init_tests()
      for k in range(50):
        dat = random_frame(rng, k)
        self.safety.set_timer(1_000_000 + k * 50_000)
        copy = libsafety_py.make_CANPacket(0x162, 0, host_copy(dat, 4, 3))
        self.assertFalse(self._tx(copy), extra)
        self.assertFalse(self.safety.safety_tx_kept(copy), extra)
        msg = libsafety_py.make_CANPacket(0x162, 2, dat)
        out = libsafety_py.make_CANPacket(0x162, 2, dat)
        self.assertFalse(self.safety.safety_fwd_replace(msg, out), extra)
        self.assertEqual(bytes(out[0].data[0:32]), dat, extra)


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (TestCarIconsCPictures, TestCarIconsCPicturesLong, TestCarIconsCBoth, TestCarIconsCVibrationOnly, TestCarIconsCNeither,
             TestCarIconsCTorqueSteering):
  _own = set(CarIconsCCases.__dict__) | set(TestCarIconsCTorqueSteering.__dict__)
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _own:
      setattr(_cls, _name, None)
del _cls, _name, _own


if __name__ == "__main__":
  unittest.main()
