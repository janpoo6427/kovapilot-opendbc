#!/usr/bin/env python3
# KOVA kova_ioniq5mdpslka_1226 (janpoo 12/26 15:06:08 글 1586263830898671617 '1. A', 16:00:04 글 1586277401766395997 '차량에 특정 짓지 않고
# 이 신호가 나오면 적용하는걸로 안되나?', 16:10:36 글 1586280052583305287 '승인'): panda side of the car MDPS frame (0xEA, bus 0, 24 bytes)
# that goes to the camera on Hyundai CAN FD without angle steering. MDPS_LkaToiActvSta (byte 6 bits 0-1) 1 becomes 0 and the checksum
# is redone only while the newest camera LFA 0x12A (bus 2, 16 bytes, valid checksum) is less than 0.1 s old and its ActToiSta (byte 6
# bits 4-5) is 0 (the camera asks no steering); everything else goes as the car sends it. Cause: IONIQ 5 rlog 00000006, the camera
# (ADRV) shows 'lane change assist check' 0.6 s after the MDPS reports LKA steering it did not ask for (kova_ioniq5lca3_1226).
# Every non-angle safety param of the old tests; angle steering does not forward this frame. New tests only, the old tests unchanged.
# KOVA kova_ioniq5mdpslka_1226: 판다 새 시험 — 각도 아닌 모든 꼴에서 카메라로 가는 차 MDPS 'LKA 조향 중' 1 → 0(카메라 0x12A 맞는 장·0.1초 안·
# 요청 0 일 때만, 검사값 다시, 카운터·다른 바이트 그대로). 그 밖엔 그대로, 각도 꼴·다른 모드 바뀜 0. 옛 시험 손 0.
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

F = HyundaiSafetyFlags
MODE = CarParams.SafetyModel.hyundaiCanfd
MAX_AGE_US = 100_000  # HYUNDAI_CANFD_MDPS_CAM_LFA_MAX_AGE_US
PERIOD_US = 10_000  # MDPS and camera LFA at 100 Hz
MDPS_LEN = 24
LFA_LEN = 16

# every non-angle safety param the old tests use (test_hyundai_canfd.py): radar/camera SCC x gas/hybrid/EV, with and without
# openpilot longitudinal and the alt buttons, and the HDA2 LKA steering message classes
_EXTRAS = [int(c["EXTRA_SAFETY_PARAM"]) for c in base_tests.ALL_GAS_EV_HYBRID_COMBOS]
TORQUE_PARAMS = []
for _e in _EXTRAS:
  TORQUE_PARAMS += [_e, int(F.CANFD_ALT_BUTTONS) | _e, int(F.LONG) | _e, int(F.LONG) | int(F.CANFD_ALT_BUTTONS) | _e]
TORQUE_PARAMS += [int(base_tests.TestHyundaiCanfdLKASteeringEV.SAFETY_PARAM), int(base_tests.TestHyundaiCanfdLKASteeringHybrid.SAFETY_PARAM),
                  int(base_tests.TestHyundaiCanfdLKASteeringAltEV.SAFETY_PARAM), int(base_tests.TestHyundaiCanfdLKASteeringLongEV.SAFETY_PARAM)]
ANGLE_PARAMS = [int(base_tests.TestHyundaiCanfdAngleSteering.SAFETY_PARAM), int(base_tests.TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM)]
IONIQ5_PARAM = int(F.EV_GAS) | int(F.LONG) | int(F.CAMERA_SCC)  # 13, IONIQ 5 rlog 00000006 carParams

# IONIQ 5 rlog 00000006--188be265a5 segment 1, 111.154~111.394 s (drive time): the car MDPS (bus 0) and the camera LFA (bus 2) in
# their order, around the first steering start (MDPS_LkaToiActvSta 0 -> 1 at 111.234 s, camera ActToiSta 0 all the time).
REAL = [
  (111.1542, 2, 0x12A, "bf170202400008000000010000640000"), (111.1542, 0, 0xEA, "f451f81041430000fc07e00f200000012000000000000000"),
  (111.1641, 2, 0x12A, "9bbf0302400008000000010000640000"), (111.1641, 0, 0xEA, "d7d2f91041430000fc07de0f200000012000000000000000"),
  (111.1739, 2, 0x12A, "04d70402400008000000010000640000"), (111.1739, 0, 0xEA, "f153fa1041430000fb07db0f200000012000000000000000"),
  (111.1837, 2, 0x12A, "207f0502400008000000010000640000"), (111.1837, 0, 0xEA, "e605fb1041430000f907d70f200000012000000000000000"),
  (111.1934, 2, 0x12A, "6d970602400008000000010000640000"), (111.1934, 0, 0xEA, "c530fc1041430000fb07d50f200000012000000000000000"),
  (111.2048, 2, 0x12A, "493f0702400008000000010000640000"), (111.2048, 0, 0xEA, "5777fd1041430000f907d10f200000012000000000000000"),
  (111.2136, 2, 0x12A, "53460802400008000000010000640000"), (111.2136, 0, 0xEA, "3d4ffe1041430000f907ce0f1f0000011f00000000000000"),
  (111.2244, 2, 0x12A, "77ee0902400008000000010000640000"), (111.2244, 0, 0xEA, "f9a0ff1041430000f807cb0f1f0000011f00000000000000"),
  (111.2343, 2, 0x12A, "3a060a02400008000000010000640000"), (111.2343, 0, 0xEA, "2d13001041430100f907ca0f1f0000011f00000000000000"),
  (111.2447, 2, 0x12A, "1eae0b02400008000000010000640000"), (111.2447, 0, 0xEA, "6d68011041430100fb07cb0f1e0000011e00000000000000"),
  (111.2537, 2, 0x12A, "81c60c02400008000000010000640000"), (111.2537, 0, 0xEA, "35fd021041430100fa07cb0f1d0000011d00000000000000"),
  (111.2641, 2, 0x12A, "a56e0d02400008000000010000640000"), (111.2641, 0, 0xEA, "87c10310414301000408cb0f1c0000011c00000000000000"),
  (111.2741, 2, 0x12A, "e8860e02400008000000010000640000"), (111.2741, 0, 0xEA, "197d0410414301000208c60f1c0000011c00000000000000"),
  (111.2837, 2, 0x12A, "cc2e0f02400008000000010000640000"), (111.2837, 0, 0xEA, "eb7b0510414301000308b30f1c0000011c00000000000000"),
  (111.2934, 2, 0x12A, "dc741002400008000000010000640000"), (111.2934, 0, 0xEA, "d5f10610414301000208a30f1c0000011c00000000000000"),
  (111.3056, 2, 0x12A, "f8dc1102400008000000010000640000"), (111.3056, 0, 0xEA, "6a05071041430100f9079a0f1c0000011c00000000000000"),
  (111.3143, 2, 0x12A, "b5341202400008000000010000640000"), (111.3143, 0, 0xEA, "505f08104143010007089d0f1c0000011c00000000000000"),
  (111.3244, 2, 0x12A, "919c1302400008000000010000640000"), (111.3244, 0, 0xEA, "0fc40910414301000608a00f1c0000011c00000000000000"),
  (111.3341, 2, 0x12A, "0ef41402400008000000010000640000"), (111.3341, 0, 0xEA, "a5c40a10414301000808a10f1c0000011c00000000000000"),
  (111.3446, 2, 0x12A, "2a5c1502400008000000010000640000"), (111.3446, 0, 0xEA, "086b0b10414301000908a60f1c0000011c00000000000000"),
  (111.3545, 2, 0x12A, "67b41602400008000000010000640000"), (111.3545, 0, 0xEA, "087e0c10414301000008aa0f1c0000011c00000000000000"),
  (111.3642, 2, 0x12A, "431c1702400008000000010000640000"), (111.3642, 0, 0xEA, "b8200d10414301000a08ad0f1c0000011c00000000000000"),
  (111.3741, 2, 0x12A, "59651802400008000000010000640000"), (111.3741, 0, 0xEA, "d4390e10414301000a08af0f1c0000011c00000000000000"),
  (111.3838, 2, 0x12A, "7dcd1902400008000000010000640000"), (111.3838, 0, 0xEA, "c7540f10414301000a08b00f1c0000011c00000000000000"),
  (111.3935, 2, 0x12A, "30251a02400008000000010000640000"), (111.3935, 0, 0xEA, "c6631010414301000908af0f1c0000011c00000000000000"),
]


def lka(dat):
  return dat[6] & 0x3


def checksum_ok(addr, dat):
  return int.from_bytes(dat[0:2], "little") == hkg_can_fd_checksum(addr, None, bytearray(dat))


def mdps(value=1, counter=0, seed=5, valid=True, size=MDPS_LEN):
  """Raw car MDPS bytes: a payload, the counter (byte 2), MDPS_LkaToiActvSta (byte 6 bits 0-1) and the checksum (bytes 0-1)."""
  d = bytearray((i * 11 + seed) & 0xFF for i in range(size))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0xFC) | (value & 0x3)
  chk = hkg_can_fd_checksum(0xEA, None, d) ^ (0 if valid else 0x0100)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def lfa(act=0, counter=0, seed=9, valid=True, size=LFA_LEN):
  """Raw camera LFA 0x12A bytes: a payload, the counter (byte 2), ActToiSta (byte 6 bits 4-5) and the checksum (bytes 0-1)."""
  d = bytearray((i * 13 + seed) & 0xFF for i in range(size))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0xCF) | ((act & 0x3) << 4)
  chk = hkg_can_fd_checksum(0x12A, None, d) ^ (0 if valid else 0x0100)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class MdpsLkaBase(unittest.TestCase):

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self._hooks(IONIQ5_PARAM)

  def _hooks(self, param, mode=MODE):
    self.assertEqual(self.safety.set_safety_hooks(mode, int(param)), 0)
    self.safety.init_tests()

  def _camera(self, t_us, dat, bus=2, addr=0x12A):
    """A camera frame like panda (fdcan.h): the forwarding decision, then the RX hook."""
    self.safety.set_timer(t_us)
    self.safety.safety_fwd_hook(bus, addr)
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def _car(self, t_us, dat, bus=0, addr=0xEA):
    """A car frame like panda: the forwarding decision, the RX hook, then the copy it forwards (safety_fwd_replace).
    Returns (destination bus, bytes the other side gets, replaced)."""
    self.safety.set_timer(t_us)
    dest = self.safety.safety_fwd_hook(bus, addr)
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    self.safety.safety_rx_hook(msg)
    out = libsafety_py.make_CANPacket(addr, bus, dat)
    replaced = bool(self.safety.safety_fwd_replace(msg, out))
    sent = bytes(out[0].data[0:len(dat)])
    if not replaced:
      self.assertEqual(sent, dat)
    return dest, sent, replaced

  def _assert_cleared(self, dat, sent):
    self.assertEqual(lka(dat), 1)
    self.assertEqual(lka(sent), 0)
    self.assertEqual(sent[6] & 0xFC, dat[6] & 0xFC)  # the other bits of byte 6
    self.assertEqual(sent[2:6] + sent[7:], dat[2:6] + dat[7:])  # counter and every other byte
    self.assertTrue(checksum_ok(0xEA, sent))
    self.assertFalse(self.safety.safety_redundancy_fault)

  def _pair(self, act=0, value=1, cam_age_us=5_000, cam_valid=True, cam_size=LFA_LEN, t_us=1_000_000):
    """One camera LFA frame, then one car MDPS frame cam_age_us later. Returns (car bytes, (dest, sent, replaced))."""
    self._camera(t_us, lfa(act, valid=cam_valid, size=cam_size))
    dat = mdps(value)
    return dat, self._car(t_us + cam_age_us, dat)


class TestMdpsLkaTorqueParams(MdpsLkaBase):

  def test_param_list(self):
    self.assertEqual(len(TORQUE_PARAMS), 28)
    self.assertEqual(len(set(TORQUE_PARAMS)), 28)
    for param in TORQUE_PARAMS:
      self.assertFalse(param & int(F.CANFD_ANGLE_STEERING), param)
    self.assertIn(IONIQ5_PARAM, TORQUE_PARAMS)

  def test_cleared_with_a_fresh_camera_without_request(self):
    # 1: LKA active 1 and a fresh valid camera LFA asking no steering -> 0, checksum redone, the rest as the car's
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        dat, (dest, sent, replaced) = self._pair(act=0, value=1)
        self.assertEqual(dest, 2)
        self.assertTrue(replaced)
        self._assert_cleared(dat, sent)

  def test_camera_request_keeps_the_car_value(self):
    # 2: the camera asks for steering (ActToiSta 1, also 2 and 3) -> the car's bytes
    for param in TORQUE_PARAMS:
      for act in (1, 2, 3):
        with self.subTest(param=param, act=act):
          self._hooks(param)
          dat, (_, sent, replaced) = self._pair(act=act, value=1)
          self.assertFalse(replaced)
          self.assertEqual(sent, dat)

  def test_no_old_or_invalid_camera_frame_keeps_the_car_value(self):
    # 3: no camera frame, one 0.1 s old or older, an invalid checksum or another length -> the car's bytes
    for param in TORQUE_PARAMS:
      with self.subTest(param=param, case="none"):
        self._hooks(param)
        dat = mdps(1)
        self.assertFalse(self._car(1_000_000, dat)[2])
      for age, want in ((MAX_AGE_US - 1, True), (MAX_AGE_US, False), (MAX_AGE_US + 1, False), (1_000_000, False)):
        with self.subTest(param=param, age=age):
          self._hooks(param)
          self.assertEqual(self._pair(cam_age_us=age)[1][2], want)
      with self.subTest(param=param, case="checksum"):
        self._hooks(param)
        self.assertFalse(self._pair(cam_valid=False)[1][2])
      for size in (8, 12, 20, 24, 32):
        with self.subTest(param=param, size=size):
          self._hooks(param)
          self.assertFalse(self._pair(cam_size=size)[1][2])

  def test_an_invalid_camera_frame_ends_the_valid_one(self):
    for param in TORQUE_PARAMS:
      for bad in (lfa(0, valid=False), lfa(0, size=24)):
        with self.subTest(param=param, size=len(bad)):
          self._hooks(param)
          self._camera(1_000_000, lfa(0))
          self.assertTrue(self._car(1_005_000, mdps(1))[2])
          self._camera(1_010_000, bad)
          self.assertFalse(self._car(1_015_000, mdps(1, counter=1))[2])
          self._camera(1_020_000, lfa(0, counter=2))
          self.assertTrue(self._car(1_025_000, mdps(1, counter=2))[2])

  def test_the_newest_camera_frame_counts(self):
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(0))
        self._camera(1_010_000, lfa(1, counter=1))
        self.assertFalse(self._car(1_015_000, mdps(1))[2])
        self._camera(1_020_000, lfa(0, counter=2))
        self.assertTrue(self._car(1_025_000, mdps(1, counter=1))[2])

  def test_other_values_keep_the_car_value(self):
    # 4: MDPS_LkaToiActvSta 0, 2, 3 -> the car's bytes (never 0 -> 1)
    for param in TORQUE_PARAMS:
      for value in (0, 2, 3):
        for act in (0, 1):
          with self.subTest(param=param, value=value, act=act):
            self._hooks(param)
            dat, (_, sent, replaced) = self._pair(act=act, value=value)
            self.assertFalse(replaced)
            self.assertEqual(sent, dat)

  def test_other_ids_buses_lengths_and_an_invalid_car_frame(self):
    # 5: another id, bus or length, or a car frame with an invalid checksum -> the car's bytes
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(0))
        t = 1_002_000
        for bus in (1, 2):
          self.assertFalse(self._car(t, mdps(1), bus=bus)[2], bus)
        for addr in (0xEB, 0xE9, 0x1EA, 0x12A):
          msg = libsafety_py.make_CANPacket(addr, 0, mdps(1))
          out = libsafety_py.make_CANPacket(addr, 0, mdps(1))
          self.assertFalse(self.safety.safety_fwd_replace(msg, out), hex(addr))
          self.assertEqual(bytes(out[0].data[0:MDPS_LEN]), mdps(1))
        for size in (8, 16, 32):
          self.assertFalse(self._car(t, mdps(1, size=size))[2], size)
        self.assertFalse(self._car(t, mdps(1, valid=False))[2])
        self.assertTrue(self._car(t + 1_000, mdps(1, counter=1))[2])

  def test_relay_malfunction_keeps_the_car_value(self):
    # 6: a relay malfunction -> nothing forwarded and nothing changed
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(0))
        self.safety.set_relay_malfunction(True)
        dest, sent, replaced = self._car(1_005_000, mdps(1))
        self.assertEqual(dest, -1)
        self.assertFalse(replaced)

  def test_steady_steering_every_frame(self):
    # 100 Hz for 2 s: every car frame with LKA active is cleared, the counters stay the car's
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        for k in range(200):
          t = 1_000_000 + k * PERIOD_US
          self._camera(t, lfa(0, counter=k))
          dat = mdps(1, counter=k, seed=k)
          dest, sent, replaced = self._car(t + 3_000, dat)
          self.assertTrue(replaced, k)
          self._assert_cleared(dat, sent)

  def test_camera_stops_then_the_car_value(self):
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(0))
        results = [self._car(1_000_000 + k * PERIOD_US + 5_000, mdps(1, counter=k))[2] for k in range(15)]
        # frames at 5, 15, ..., 95 ms are less than 0.1 s after the camera frame, the later ones not
        self.assertEqual(results, [True] * 10 + [False] * 5)

  def test_safety_mode_set_again_forgets_the_camera(self):
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(0))
        self._hooks(param)
        self.assertFalse(self._car(1_005_000, mdps(1))[2])

  def test_real_ioniq5_frames(self):
    # 7: IONIQ 5 rlog 00000006 frames around the first steering start: every car frame with LKA active 1 goes to the camera as 0
    t_first = REAL[0][0]
    for param in (IONIQ5_PARAM, *TORQUE_PARAMS):
      with self.subTest(param=param):
        self._hooks(param)
        cleared = 0
        for t, bus, addr, hx in REAL:
          dat = bytes.fromhex(hx)
          self.assertTrue(checksum_ok(addr, dat), (t, hex(addr)))
          t_us = 2_000_000 + int(round((t - t_first) * 1e6))
          if addr == 0x12A:
            self.assertEqual((dat[6] >> 4) & 0x3, 0)
            self._camera(t_us, dat, bus=bus)
            continue
          dest, sent, replaced = self._car(t_us, dat, bus=bus)
          self.assertEqual(dest, 2)
          self.assertEqual(replaced, lka(dat) == 1, t)
          if replaced:
            self._assert_cleared(dat, sent)
            cleared += 1
        self.assertEqual(cleared, 17)  # MDPS_LkaToiActvSta 1 from 111.2343 s on


class TestMdpsLkaOtherModes(MdpsLkaBase):

  def test_angle_steering_does_not_forward_or_change(self):
    # angle steering sends its own camera MDPS mirror: the car frame is not forwarded and never changed here
    for param in ANGLE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        for k in range(20):
          t = 1_000_000 + k * PERIOD_US
          self._camera(t, lfa(0, counter=k))
          dest, sent, replaced = self._car(t + 3_000, mdps(1, counter=k))
          self.assertEqual(dest, -1)
          self.assertFalse(replaced)

  def test_sixth_named_frame(self):
    dat = bytes(32)
    for param in TORQUE_PARAMS + ANGLE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self.assertTrue(self.safety.safety_fwd_replace_wanted(libsafety_py.make_CANPacket(0xEA, 0, bytes(MDPS_LEN))))
        for bus in (1, 2):
          self.assertFalse(self.safety.safety_fwd_replace_wanted(libsafety_py.make_CANPacket(0xEA, bus, bytes(MDPS_LEN))), bus)
        # no host frame for it, on any bus
        for bus in (0, 1, 2):
          self.assertFalse(self.safety.safety_fwd_replace_source(libsafety_py.make_CANPacket(0xEA, bus, bytes(MDPS_LEN))), bus)
        # the old named frames keep their buses
        for addr, bus in ((0x1CF, 0), (0x161, 2), (0x1EA, 2), (0x1E0, 2), (0x162, 2)):
          self.assertTrue(self.safety.safety_fwd_replace_wanted(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr))

  def test_other_modes_have_no_sixth(self):
    for mode, param in ((CarParams.SafetyModel.allOutput, 0), (CarParams.SafetyModel.hyundai, 0), (CarParams.SafetyModel.toyota, 0),
                        (CarParams.SafetyModel.noOutput, 0), (CarParams.SafetyModel.tesla, 0)):
      with self.subTest(mode=mode):
        self._hooks(param, mode=mode)
        self._camera(1_000_000, lfa(0))
        dat = mdps(1)
        msg = libsafety_py.make_CANPacket(0xEA, 0, dat)
        out = libsafety_py.make_CANPacket(0xEA, 0, dat)
        self.safety.set_timer(1_005_000)
        self.assertFalse(self.safety.safety_fwd_replace_wanted(msg))
        self.assertFalse(self.safety.safety_fwd_replace(msg, out))
        self.assertEqual(bytes(out[0].data[0:MDPS_LEN]), dat)


if __name__ == "__main__":
  unittest.main()
