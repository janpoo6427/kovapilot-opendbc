#!/usr/bin/env python3
# KOVA kova_caricons_1223b (janpoo 12/23 14:14:25 글 1585163651411615745 '앞차·옆 앞뒤 차가 네모로만 보임 → 최소 승용 형태',
# 14:55:38 글 1585174023539789946 'D', 15:56:39 글 1585189378257461290 '사용자 설정없이 카메라에서 전달되는 데이터가 흰색 네모인 경우는
# 바꿔서 보내게'): panda side of the cluster white box as a white car with the flag CANFD_CCNC_CAR_ICONS (no setting - kovapilot
# sets it every start on a supported car) on Hyundai CAN FD angle steering: the camera CCNC_0x162 (bus 2, 32 bytes) forwarded to
# the car shows the white box (2, the car the camera follows) in its five cells (front, front left, front right, rear left, rear
# right) as a white car (4); the gray box (1) and every other value and bit (0, 3-31, the cone cell LEAD_ALT, distances, lateral
# positions, faults, VIBRATE, the counter) as the camera sent it, the checksum redone only when a cell changed; with the lane
# departure haptic copy both changes and one checksum; without the flag, other cars, buses, ids and lengths: the camera bytes as
# before. New tests only; the old safety tests are unchanged.
# KOVA kova_caricons_1223b: 판다 쪽 계기판 흰 네모→흰 승용 새 시험(다섯 칸 2→4 만, 회색 1·그 밖 바이트·비트 그대로, 비트 없으면 지금 그대로).
# KOVA kova_caricons_1223d (janpoo 12/23 21:43:07 글 1585276571076268043 '사용자 설정에서 다시 빼자 … 흰색 네모는 흰색 승용 회색 네모는
# 회색 승용으로 표시하고 만약 카메라에서 데이터가 차량모양에 맞게 나온다면 그대로 쓰고'): the gray box (1) now also as a gray car (3)
# (CAR_OF {1: 3, 2: 4}); a cell the camera already sends as a shape (3-14) or any other value stays. Only the cells this rule
# changes got new expectations, plus two new cases (test_camera_shapes_stay, test_mixed_frame_boxes_and_shapes).
# KOVA kova_caricons_1223d: 회색 네모(1)→회색 승용(3)도. 바뀐 규칙에 걸리는 칸만 기대를 고치고 새 칸 둘(카메라가 보낸 모양 3~14 그대로·섞인 장).
import random
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

ICONS = HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS.value
HAPTIC = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
# the five object type cells (our DBC BO_ 354, little endian bit of the lowest bit): LEAD 64|5, LEAD_LEFT 112|5, LEAD_RIGHT 136|5,
# LEAD_LEFT_REAR_STATUS 167|5@0 (= bits 163-167), LEAD_RIGHT_REAR_STATUS 196|5@0 (= bits 192-196)
CELLS = {"FF": 64, "LF": 112, "RF": 136, "LR": 163, "RR": 192}
ALT = 88  # LEAD_ALT 88|5: 1-2 boxes, 3-4 cones - never changed
CELL_MASK = sum(0x1F << b for b in CELLS.values())
CHECKSUM_MASK = 0xFFFF
CAR_OF = {1: 3, 2: 4}  # KOVA kova_caricons_1223d: the gray box 1 -> gray car 3, the white box 2 -> white car 4; every other value stays


def cell(dat, bit):
  return (int.from_bytes(dat, "little") >> bit) & 0x1F


def with_cells(dat, values, alt=None):
  """dat with the given cell values (dict name -> 0-31), LEAD_ALT if given, the checksum redone (a camera frame)."""
  v = int.from_bytes(dat, "little")
  for name, t in values.items():
    v = (v & ~(0x1F << CELLS[name])) | ((t & 0x1F) << CELLS[name])
  if alt is not None:
    v = (v & ~(0x1F << ALT)) | ((alt & 0x1F) << ALT)
  d = bytearray(v.to_bytes(32, "little"))
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def ccnc_162(counter, seed=3, values=None, vib=0, alt=None):
  """Raw CCNC_0x162 bytes: a payload, the counter (byte 2), VIBRATE (byte 6 bits 4-6), cell values, the checksum (bytes 0-1)."""
  d = bytearray((i * 7 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0x8F) | ((vib & 0x7) << 4)
  return with_cells(bytes(d), values or {}, alt)


def expected_cars(dat):
  """The model of the change: the five cells 1 -> 3 and 2 -> 4 (every other value stays); checksum redone only if a cell changed."""
  v = int.from_bytes(dat, "little")
  nv = v
  for bit in CELLS.values():
    t = (v >> bit) & 0x1F
    if t in CAR_OF:
      nv = (nv & ~(0x1F << bit)) | (CAR_OF[t] << bit)
  if nv == v:
    return dat
  d = bytearray(nv.to_bytes(32, "little"))
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def random_frame(rng, counter):
  """Random camera bytes with every cell (and LEAD_ALT) any 0-31, weighted to the values the IONIQ 9 sends (0, 1, 2, 30)."""
  d = bytes(rng.randrange(256) for _ in range(32))

  def pick():
    return rng.choice((0, 1, 2, 30, rng.randrange(32)))

  d = bytearray(with_cells(d, {name: pick() for name in CELLS}, alt=pick()))
  d[2] = counter & 0xFF
  chk = hkg_can_fd_checksum(0x162, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


# camera CCNC_0x162 frames of the IONIQ 9 rlogs (kova_carrotobj2_1223 23 segments 12/17~12/23, the first frame of each of the 45
# cell/VIBRATE combinations there, s/ext162.py; taken again for kova_caricons_1223b, the same 45): cells only 0, 1, 2 and 30, as on
# the car - 17 of them with a white box (front 14, front right 3), 26 with gray boxes only, 2 with neither
REAL_WHITE = 17
REAL_GRAY_ONLY = 26
REAL_NEITHER = 2  # KOVA kova_caricons_1223d: with the flag the 17 + 26 = 43 frames with a box change, these 2 stay
REAL_FRAMES: list[str] = [
  '7d45992100000000c0ff00000000000000000000000000000000000000000000', '1f3d8741321b0000c0ff000000000000000000000000000041df010000000000',
  '7bd3812100000000c0ff0000000000000000000008fa02000000000000000000', '54f5352100000000c0ff0000000000000021121e000000000000000000000000',
  'c40d7f2100000000c0ff00000000000000c110180000000081f7020000000000', '5b9dad2100000000c0ff0000000000000021241808fa2a002151040000000000',
  '42b49e2100000000c0ff0000000000000022271d000000000000000000000000', '7d71e82100000000c0ff0000000061091d000000000000000000000000000000',
  'fa6ff32100000000c0ff00000000a1171d0000000000000061ba030000000000', 'eb073d2100000000c0ff0000000001131d00000008fa1d000000000000000000',
  '6f5e172100000000c0ff00000000611a1d00000008fa280021fa010000000000', '04a5012100000000c0ff00000000a13f21e15e1a000000000000000000000000',
  '0637e32100000000c0ff00000000c14121215e190000000041df040000000000', 'd013af2100000000c0ff00000000e1432be15a0f08fa1d0041ff010000000000',
  'a520ad2132000000c0ff000000001e061d1e0000f00000001e00000000000000', 'f230482100000000e12e00000000000000000000000000000000000000000000',
  '72084d2100000000212f000000000000000000000000000041ff010000000000', '2ec2292150000000c1700000000000000000000008fa24000000000000000000',
  'f3b3f1215000000021177700000000000000000008fa310061b8030000000000', '9392772100000000c12c00000000000000214e1e000000000000000000000000',
  '722fd12150000000a1147000000000000041560c00000000c15a020000000000', 'e180db215000000041157100000000000001530108f01d0041da010000000000',
  'b318772100000000814a7c000000000000c21f1408fa1c000000000000000000', 'b7bf6b2100000000a1300900000001131d000000000000000000000000000000',
  'a8127f2100000000615200000000c1121d00000008fa25000000000000000000', 'd6a1972100000000412300000000a1001d0000000886100021b5030000000000',
  '76649f2100000000e10b0000000081091da1111d0000000041bf030000000000', 'cb169e2100000000411200000000210b1dc10b1d08fa1d000000000000000000',
  '256703215000000061187b000000e12f3261582108f82300c196030000000000', '1f11b1210000000041377600000081191d822b0d000000000000000000000000',
  '3b3ddb2100000000610800000000be0d1d1e0000f0fa1d001e00000000000000', 'f51c792100000000c21e12000000000000000000000000000000000000000000',
  '86c8f32100000000e22e000000000000000000000000000041bf030000000000', '048f332150000000e21800000000000000000000083a1d000000000000000000',
  '792caf2100000000021d00000000000000610d1d000000000000000000000000', '15f2e52150000000221674000000000000c156110000000081d9020000000000',
  '2dd4e92150000000821675000000000000a15b1108fa34002139030000000000', '0d9341215000000082180000000021001d000000000000000000000000000000',
  '00e7e52100000000821e00000000611d1d00000000000000419f010000000000', '7bdd2e2150000000021900000000615d1d00000008501d000000000000000000',
  'b2839b2100000000620d00000000410f1e00000008621e0041df030000000000', '486cff210000000022110000000041001d21011d00000000c1a8030000000000',
  '59a5fc2100000000020c0000000081051e81151e08631e000000000000000000', '8714292150000000421900000000015c1d215a1d08641d00e1b4030000000000',
  'd91c2d21000000008209000000005e281d1e0000f0f51d001e00000000000000',
]


class CarIconsCases:
  FLAG_ON = True
  HAPTIC_ON = False

  def setUp(self):
    super().setUp()
    if self.HAPTIC_ON:
      self.safety.set_alternative_experience(HAPTIC)

  def _camera(self, t_us, dat, bus=2, addr=0x162):
    """A camera frame like panda (fdcan.h): the forwarding decision, the RX hook, then the copy it forwards (safety_fwd_replace).
    Returns (bytes the car gets, replaced)."""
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

  def _copy(self, t_us, dat):
    """A host copy like the firmware: the TX hook, then safety_tx_kept (an accepted copy is always kept, never sent)."""
    self.safety.set_timer(t_us)
    msg = libsafety_py.make_CANPacket(0x162, 0, dat)
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
    return accepted

  def _check_cars(self, camera, sent, replaced):
    want = expected_cars(camera) if self.FLAG_ON else camera
    self.assertEqual(sent.hex(), want.hex())
    self.assertEqual(replaced, sent != camera)
    diff = int.from_bytes(sent, "little") ^ int.from_bytes(camera, "little")
    self.assertEqual(diff & ~(CELL_MASK | CHECKSUM_MASK), 0)  # no bit outside the five cells and the checksum
    self.assertEqual(sent[2], camera[2])  # the camera counter
    self.assertEqual(cell(sent, ALT), cell(camera, ALT))  # the cone cell
    if replaced:
      self.assertEqual(int.from_bytes(sent[0:2], "little"), hkg_can_fd_checksum(0x162, None, bytearray(sent)))
    for name, bit in CELLS.items():
      t, s = cell(camera, bit), cell(sent, bit)
      self.assertEqual(s, CAR_OF.get(t, t) if self.FLAG_ON else t, name)

  def test_random_frames(self):
    rng = random.Random(1223)
    t = 1_000_000
    for k in range(400):
      camera = random_frame(rng, k)
      sent, replaced = self._camera(t + k * 50_000, camera)
      self._check_cars(camera, sent, replaced)

  def test_real_ioniq9_frames(self):
    self.assertEqual(len(REAL_FRAMES), 45)
    t = 1_000_000
    changed = gray_kept = neither_kept = 0
    for k, h in enumerate(REAL_FRAMES):
      camera = bytes.fromhex(h)
      sent, replaced = self._camera(t + k * 50_000, camera)
      self._check_cars(camera, sent, replaced)
      cells = [cell(camera, bit) for bit in CELLS.values()]
      changed += replaced
      gray_kept += (1 in cells and 2 not in cells and sent == camera)
      neither_kept += (1 not in cells and 2 not in cells and sent == camera)
    # KOVA kova_caricons_1223d: with the flag the gray boxes change too (17 + 26 = 43 frames); without it the camera bytes
    self.assertEqual(changed, REAL_WHITE + REAL_GRAY_ONLY if self.FLAG_ON else 0)
    self.assertEqual(gray_kept, 0 if self.FLAG_ON else REAL_GRAY_ONLY)  # gray boxes only: gray cars with the flag
    self.assertEqual(neither_kept, REAL_NEITHER)  # no box: the bytes as the camera sent them, flag or not

  def test_every_value_of_each_cell(self):
    # one cell at a time 0-31, the others hidden: only 1 -> 3 and 2 -> 4 change (kova_caricons_1223d; 0, 3-31 stay); LEAD_ALT
    # 0-31 never changes
    t = 1_000_000
    for name in CELLS:
      for value in range(32):
        camera = ccnc_162(value, values={n: (value if n == name else 0) for n in CELLS})
        sent, replaced = self._camera(t, camera)
        t += 50_000
        self._check_cars(camera, sent, replaced)
        self.assertEqual(replaced, self.FLAG_ON and value in (1, 2), (name, value))
    for value in range(32):
      camera = ccnc_162(value, values=dict.fromkeys(CELLS, 0), alt=value)
      sent, replaced = self._camera(t, camera)
      t += 50_000
      self.assertFalse(replaced, value)
      self.assertEqual(sent, camera, value)

  def test_all_boxes_at_once(self):
    # KOVA kova_caricons_1223d: all gray boxes now change too (1 -> 3)
    for values, boxed in (({n: 1 for n in CELLS}, True), ({n: 2 for n in CELLS}, True),
                          ({"FF": 2, "LF": 1, "RF": 2, "LR": 1, "RR": 1}, True)):
      camera = ccnc_162(7, values=values, alt=2)
      sent, replaced = self._camera(1_000_000, camera)
      self._check_cars(camera, sent, replaced)
      self.assertEqual(replaced, self.FLAG_ON and boxed)

  def test_gray_boxes_stay_gray(self):
    # KOVA kova_caricons_1223d: gray boxes (1) on every cell, alone or with hidden (0) and standstill (30) cells, stay gray - as
    # gray cars (3) with the flag, 0 and 30 as they are, the checksum redone (from a bad camera checksum too, like a white box);
    # without the flag the bytes as the camera sent them, a bad checksum not redone
    for values in (dict.fromkeys(CELLS, 1), {"FF": 1, "LF": 0, "RF": 30, "LR": 1, "RR": 30}, {"FF": 0, "LF": 1, "RF": 1, "LR": 0, "RR": 1}):
      camera = ccnc_162(5, values=values, alt=1)
      sent, replaced = self._camera(1_000_000, camera)
      self._check_cars(camera, sent, replaced)
      self.assertEqual(replaced, self.FLAG_ON, values)
      bad = bytearray(camera)
      bad[1] ^= 0x33
      sent, replaced = self._camera(1_050_000, bytes(bad))
      self._check_cars(bytes(bad), sent, replaced)
      self.assertEqual(replaced, self.FLAG_ON, values)
      for bit in CELLS.values():
        t = cell(camera, bit)
        self.assertEqual(cell(sent, bit), (3 if t == 1 else t) if self.FLAG_ON else t)

  def test_camera_shapes_stay(self):
    # KOVA kova_caricons_1223d: a cell the camera already sends as a shape (3 gray car, 4 white car, 5/6 truck, 7/8 person,
    # 9/10 bicycle, 11/12 motorcycle, 13/14 cone) is used as it is: one cell at a time and on all five cells, flag or not
    t = 1_000_000
    for value in range(3, 15):
      for name in CELLS:
        camera = ccnc_162(value, values={n: (value if n == name else 0) for n in CELLS}, alt=value)
        sent, replaced = self._camera(t, camera)
        t += 50_000
        self._check_cars(camera, sent, replaced)
        self.assertFalse(replaced, (name, value))
        self.assertEqual(sent, camera, (name, value))
      camera = ccnc_162(value, values=dict.fromkeys(CELLS, value))
      sent, replaced = self._camera(t, camera)
      t += 50_000
      self.assertFalse(replaced, value)
      self.assertEqual(sent, camera, value)

  def test_mixed_frame_boxes_and_shapes(self):
    # KOVA kova_caricons_1223d: one frame with 1, 2, 3, 4 and 13 on the five cells (every rotation): only the boxes change
    # (1 -> 3, 2 -> 4), the camera's car shapes 3, 4 and the cone 13 stay, one checksum
    order = [1, 2, 3, 4, 13]
    names = list(CELLS)
    for k in range(len(order)):
      values = dict(zip(names, order[k:] + order[:k], strict=True))
      camera = ccnc_162(11 + k, values=values, alt=4)
      sent, replaced = self._camera(1_000_000 + k * 50_000, camera)
      self._check_cars(camera, sent, replaced)
      self.assertEqual(replaced, self.FLAG_ON, values)
      for name in names:
        t = values[name]
        self.assertEqual(cell(sent, CELLS[name]), {1: 3, 2: 4}.get(t, t) if self.FLAG_ON else t, (name, values))

  def test_no_box_keeps_the_bytes_even_a_bad_checksum(self):
    # no cell at 2 (stopped: 30 on the four side cells): the bytes as the camera sent them, checksum not redone
    camera = bytearray(ccnc_162(9, values={"FF": 0, "LF": 30, "RF": 30, "LR": 30, "RR": 30}))
    camera[0] ^= 0x5A
    sent, replaced = self._camera(1_000_000, bytes(camera))
    self.assertFalse(replaced)
    self.assertEqual(sent, bytes(camera))

  def test_other_buses_ids_and_lengths_unchanged(self):
    camera = ccnc_162(3, values=dict.fromkeys(CELLS, 1))
    for bus in (0, 1):
      sent, replaced = self._camera(1_000_000, camera, bus=bus)
      self.assertFalse(replaced, bus)
      self.assertEqual(sent, camera, bus)
    for addr in (0x163, 0x160, 0x2A0):
      sent, replaced = self._camera(1_000_000, camera, addr=addr)
      self.assertFalse(replaced, hex(addr))
    for length in (8, 16, 24, 48, 64):
      dat = (camera * 2)[:length]
      msg = libsafety_py.make_CANPacket(0x162, 2, dat)
      out = libsafety_py.make_CANPacket(0x162, 2, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), length)
      self.assertEqual(bytes(out[0].data[0:length]), dat, length)

  def test_host_copies_judged_as_before(self):
    # the host 0x162 copy is only the lane departure haptic copy (VIBRATE 0/1, valid checksum, with that flag); a copy with
    # other cells (3/4) is judged the same, and its cells never reach the car
    first = ccnc_162(1, values=dict.fromkeys(CELLS, 1))
    self._camera(1_000_000, first)
    for values in ({}, dict.fromkeys(CELLS, 3), dict.fromkeys(CELLS, 4)):
      d = bytearray(with_cells(first, values))
      d[6] = (d[6] & 0x8F) | 0x10
      chk = hkg_can_fd_checksum(0x162, None, d)
      d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
      self.assertEqual(self._copy(1_005_000, bytes(d)), self.HAPTIC_ON, values)
    camera = ccnc_162(2, values=dict.fromkeys(CELLS, 2))
    sent, replaced = self._camera(1_020_000, camera)
    for name, bit in CELLS.items():
      self.assertEqual(cell(sent, bit), 4 if self.FLAG_ON else 2, name)
    self.assertEqual((sent[6] >> 4) & 0x7, int(self.HAPTIC_ON))
    self.assertEqual(replaced, self.FLAG_ON or self.HAPTIC_ON)
    if replaced:
      self.assertEqual(int.from_bytes(sent[0:2], "little"), hkg_can_fd_checksum(0x162, None, bytearray(sent)))

  def test_with_the_haptic_copy_both_changes_one_checksum(self):
    if not self.HAPTIC_ON:
      self.skipTest("haptic flag off")
    first = ccnc_162(1)
    self._camera(1_000_000, first)
    d = bytearray(first)
    d[6] = (d[6] & 0x8F) | 0x10
    chk = hkg_can_fd_checksum(0x162, None, d)
    d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
    self.assertTrue(self._copy(1_005_000, bytes(d)))
    camera = ccnc_162(2, values={"FF": 2, "LF": 1, "RF": 0, "LR": 30, "RR": 1})
    sent, replaced = self._camera(1_020_000, camera)
    self.assertTrue(replaced)
    self.assertEqual((sent[6] >> 4) & 0x7, 1)
    want = bytearray(expected_cars(camera) if self.FLAG_ON else camera)
    want[6] |= 0x10
    chk = hkg_can_fd_checksum(0x162, None, want)
    want[0], want[1] = chk & 0xFF, (chk >> 8) & 0xFF
    self.assertEqual(sent.hex(), bytes(want).hex())
    diff = int.from_bytes(sent, "little") ^ int.from_bytes(camera, "little")
    self.assertEqual(diff & ~(CELL_MASK | CHECKSUM_MASK | (0x10 << 48)), 0)


ANGLE = base_tests.TestHyundaiCanfdAngleSteering.SAFETY_PARAM
ANGLE_LONG = base_tests.TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM
SPAS = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
HOLD = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value


class TestCarIconsOn(CarIconsCases, base_tests.TestHyundaiCanfdAngleSteering):
  SAFETY_PARAM = ANGLE | ICONS
  FLAG_ON = True


class TestCarIconsOff(CarIconsCases, base_tests.TestHyundaiCanfdAngleSteering):
  SAFETY_PARAM = ANGLE
  FLAG_ON = False


class TestCarIconsLongOn(CarIconsCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = ANGLE_LONG | ICONS
  FLAG_ON = True


class TestCarIconsLongOff(CarIconsCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = ANGLE_LONG
  FLAG_ON = False


class TestCarIconsHapticOn(CarIconsCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  """With the lane departure haptic flag too (the IONIQ 9 flags of the rlogs: + the turn signal frames and their hold)."""
  SAFETY_PARAM = ANGLE_LONG | SPAS | HOLD | ICONS
  FLAG_ON = True
  HAPTIC_ON = True


class TestCarIconsHapticOff(CarIconsCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = ANGLE_LONG | SPAS | HOLD
  FLAG_ON = False
  HAPTIC_ON = True


class TestCarIconsTorqueSteering(base_tests.TestHyundaiCanfdLKASteeringEV):
  """A CAN FD torque steering car: the flag does nothing (angle steering only), the camera frame as before."""

  def test_flag_ignored_camera_frame_as_before(self):
    rng = random.Random(23)
    for extra in (0, ICONS):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | extra)
      self.safety.init_tests()
      for k in range(50):
        dat = random_frame(rng, k)
        self.safety.set_timer(1_000_000 + k * 50_000)
        msg = libsafety_py.make_CANPacket(0x162, 2, dat)
        out = libsafety_py.make_CANPacket(0x162, 2, dat)
        self.assertFalse(self.safety.safety_fwd_replace(msg, out), extra)
        self.assertEqual(bytes(out[0].data[0:32]), dat, extra)


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (TestCarIconsOn, TestCarIconsOff, TestCarIconsLongOn, TestCarIconsLongOff, TestCarIconsHapticOn, TestCarIconsHapticOff,
             TestCarIconsTorqueSteering):
  _own = set(CarIconsCases.__dict__) | set(TestCarIconsTorqueSteering.__dict__)
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _own:
      setattr(_cls, _name, None)
del _cls, _name, _own


if __name__ == "__main__":
  unittest.main()
