#!/usr/bin/env python3
# KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21, 13:33, 13:37, 14:27): the host side of the stock LFA green flag
# (ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN, the carrot form). New tests only; the old car tests are unchanged.
# KOVA kova_lfagreen3_1208: 순정 LFA 초록 비트의 호스트 쪽 새 시험(옛 시험은 안 고침).
import math
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import (MDPS_LV2_EXTERNAL_FAULT, create_angle_camera_mdps, create_ccnc_hands_on_cleared,
                                              create_lfahda_cluster_copy, create_touch_copy, hkg_can_fd_checksum, touch_crc8)
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

DBC_NAME = "hyundai_canfd_generated"
STOCK = {
  "MDPS_EstStrAnglVal": 12.3,
  "MDPS_PaStrAnglVal": -4.5,
  "MDPS_OutTqVal": 1.5,
  "MDPS_StrTqSnsrVal": 0.0,
  "MDPS_ADASAciActvSta_Lv2": 2,
  "MDPS_ADAS_AciFltSig_Lv2": 0,
  "MDPS_LkaToiActvSta": 1,
  "MDPS_LkaToiUnblSta": 0,
}


def old_create_angle_camera_mdps(packer, CAN, mdps, lfa_alt, hide_external_fault=False):
  """create_angle_camera_mdps as in opendbc 519ac11e4 (before kova_lfagreen3_1208), the reference for the flag off."""
  values = {key: value for key, value in mdps.items() if key != "COUNTER"}
  values.update({
    "MDPS_LkaToiActvSta": 0,
    "MDPS_LkaToiUnblSta": 1,
  })
  requested_state = lfa_alt.get("ADAS_ActvACILvl2Sta")
  if requested_state in (1, 2) and values.get("MDPS_ADASAciActvSta_Lv2") in (1, 2):
    values["MDPS_ADASAciActvSta_Lv2"] = requested_state
  fault = values.get("MDPS_ADAS_AciFltSig_Lv2")
  if fault == 0 or (hide_external_fault and fault == MDPS_LV2_EXTERNAL_FAULT):
    values["MDPS_ADAS_AciFltSig_Lv2"] = 4
  return packer.make_can_msg("MDPS", CAN.CAM, values)


def mdps_signals(dat):
  parser = CANParser(DBC_NAME, [("MDPS", math.nan)], 2)
  parser.update([(1, [(0xEA, dat, 2)])])
  return parser.vl["MDPS"]


def touch_frame(counter, touch=0):
  dat = bytearray([0, counter & 0xFF, touch, 0x07, 0x01, 0x02, 0x33, 0x44])
  dat[0] = touch_crc8(dat[1:8])
  return bytes(dat)


class TestStockLfaGreenMirror(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.packer = CANPacker(DBC_NAME)

  def test_off_is_the_old_mirror_byte_for_byte(self):
    # two packers, called the same number of times, so the packer COUNTER is the same in both
    packer_new, packer_old = CANPacker(DBC_NAME), CANPacker(DBC_NAME)
    for fault in range(8):
      for state in (0, 1, 2, 3):
        for request in (None, 1, 2):
          for hide in (False, True):
            for torque in (0.0, 35.0, -120.0, 4000.0):
              mdps = STOCK | {"MDPS_ADAS_AciFltSig_Lv2": fault, "MDPS_ADASAciActvSta_Lv2": state, "MDPS_StrTqSnsrVal": torque}
              lfa = {} if request is None else {"ADAS_ActvACILvl2Sta": request}
              for frame in (0, 39, 40, 999):
                new = create_angle_camera_mdps(packer_new, self.CAN, mdps, lfa, hide, stock_lfa_green=False, frame=frame)
                old = old_create_angle_camera_mdps(packer_old, self.CAN, mdps, lfa, hide)
                self.assertEqual(new, old, (fault, state, request, hide, torque, frame))
              self.assertEqual(create_angle_camera_mdps(packer_new, self.CAN, mdps, lfa, hide),
                               old_create_angle_camera_mdps(packer_old, self.CAN, mdps, lfa, hide))

  def test_on_keeps_fault_and_lka_toi(self):
    for fault in range(8):
      for lka in ((1, 0), (0, 1), (0, 0)):
        mdps = STOCK | {"MDPS_ADAS_AciFltSig_Lv2": fault, "MDPS_LkaToiActvSta": lka[0], "MDPS_LkaToiUnblSta": lka[1]}
        _, dat, bus = create_angle_camera_mdps(self.packer, self.CAN, mdps, {"ADAS_ActvACILvl2Sta": 1}, False,
                                               stock_lfa_green=True, frame=500)
        sig = mdps_signals(dat)
        self.assertEqual(bus, self.CAN.CAM)
        self.assertEqual(sig["MDPS_ADAS_AciFltSig_Lv2"], fault)
        self.assertEqual((sig["MDPS_LkaToiActvSta"], sig["MDPS_LkaToiUnblSta"]), lka)
        self.assertEqual(sig["MDPS_ADASAciActvSta_Lv2"], 1)  # the camera request, as before
        self.assertEqual(sig["MDPS_StrTqSnsrVal"], 0.0)  # outside the window

  def test_on_hides_short_external_fault_as_zero(self):
    mdps = STOCK | {"MDPS_ADAS_AciFltSig_Lv2": MDPS_LV2_EXTERNAL_FAULT}
    _, dat, _ = create_angle_camera_mdps(self.packer, self.CAN, mdps, {}, True, stock_lfa_green=True, frame=500)
    self.assertEqual(mdps_signals(dat)["MDPS_ADAS_AciFltSig_Lv2"], 0)
    for fault in (1, 3, 4, 5, 6, 7):
      _, dat, _ = create_angle_camera_mdps(self.packer, self.CAN, STOCK | {"MDPS_ADAS_AciFltSig_Lv2": fault}, {}, True,
                                           stock_lfa_green=True, frame=500)
      self.assertEqual(mdps_signals(dat)["MDPS_ADAS_AciFltSig_Lv2"], fault)

  def test_on_torque_plus_220_only_in_the_window(self):
    for torque in (0.0, 35.0, -120.0):
      mdps = STOCK | {"MDPS_StrTqSnsrVal": torque}
      for frame in range(0, 2100, 7):
        _, dat, _ = create_angle_camera_mdps(self.packer, self.CAN, mdps, {}, False, stock_lfa_green=True, frame=frame)
        expected = torque + 220 if frame % 1000 < 40 else torque
        self.assertEqual(mdps_signals(dat)["MDPS_StrTqSnsrVal"], expected, (torque, frame))
      # every other byte as without the window (bytes 0-2: checksum and the packer counter)
      _, inside, _ = create_angle_camera_mdps(self.packer, self.CAN, mdps, {}, False, stock_lfa_green=True, frame=5)
      _, outside, _ = create_angle_camera_mdps(self.packer, self.CAN, mdps, {}, False, stock_lfa_green=True, frame=500)
      self.assertEqual([i for i in range(3, 24) if inside[i] != outside[i]], [10, 11] if inside[11] != outside[11] else [10])

  def test_on_torque_not_past_the_valid_range(self):
    for torque, spoofed in ((3874.0, True), (3875.0, False), (4094.0, False)):
      mdps = STOCK | {"MDPS_StrTqSnsrVal": torque}
      _, dat, _ = create_angle_camera_mdps(self.packer, self.CAN, mdps, {}, False, stock_lfa_green=True, frame=0)
      self.assertEqual(mdps_signals(dat)["MDPS_StrTqSnsrVal"], torque + 220 if spoofed else torque, torque)

  def test_window_matches_carrot(self):
    # carrot 2c380c9be hyundaicanfd.py 176 and 182: frame % 1000 < 40, 100 Hz frames: 0.4 s every 10 s
    self.assertEqual(sum(hyundaicanfd.stock_lfa_green_window(f) for f in range(10_000)), 400)


class TestStockLfaGreenTouch(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.packer = CANPacker(DBC_NAME)

  def test_touch_copy_bytes(self):
    car = touch_frame(0x5A, touch=1)
    for frame in (40, 500, 999, 1040):
      address, dat, bus = create_touch_copy(self.CAN, car, frame)
      self.assertEqual((address, bus, dat), (0x2AF, self.CAN.CAM, car), frame)
    for frame in (0, 39, 1000, 1039):
      address, dat, bus = create_touch_copy(self.CAN, car, frame)
      self.assertEqual((address, bus, len(dat)), (0x2AF, self.CAN.CAM, 8))
      self.assertEqual((dat[2], dat[4], dat[5]), (3, 50, 50))
      self.assertEqual([dat[i] for i in (1, 3, 6, 7)], [car[i] for i in (1, 3, 6, 7)])
      self.assertEqual(dat[0], touch_crc8(dat[1:8]))

  def test_crc8_is_carrot(self):
    # carrot hyundai_crc8: poly 0x2F, init 0xFF, out xor 0xFF (an independent bitwise form)
    def ref(data):
      crc = 0xFF
      for byte in data:
        for bit in range(7, -1, -1):
          top = ((crc >> 7) ^ (byte >> bit)) & 1
          crc = ((crc << 1) & 0xFF) ^ (0x2F if top else 0)
      return crc ^ 0xFF
    for data in (bytes(7), bytes(range(1, 8)), bytes([0xFF] * 7), bytes([0x12, 3, 7, 50, 50, 0x33, 0x44])):
      self.assertEqual(touch_crc8(data), ref(data), data.hex())

  def _fast(self, packets):
    return self.controller.fast_sends(packets, self.CS)

  def _enable(self):
    self.controller.CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN
    self.controller.stock_lfa_green = None

  def test_fast_sends_touch_copies_only_with_the_flag(self):
    car = touch_frame(7)
    packets = [(1, [(0x2AF, car, self.CAN.ECAN)])]
    self.assertEqual([s for s in self._fast(packets) if s[0] == 0x2AF], [])
    self._enable()
    sends = [s for s in self._fast(packets) if s[0] == 0x2AF]
    self.assertEqual(len(sends), 1)
    self.assertEqual(sends[0][2], self.CAN.CAM)
    # a car without 0x2AF (or the camera's own 0x2AF): no copy
    self.assertEqual([s for s in self._fast([(2, [(0x2AF, car, self.CAN.CAM)])]) if s[0] == 0x2AF], [])
    self.assertEqual([s for s in self._fast([(3, [])]) if s[0] == 0x2AF], [])
    # several car frames in one packet: the last two, oldest first
    frames = [touch_frame(c) for c in (1, 2, 3)]
    sends = [s for s in self._fast([(4, [(0x2AF, f, self.CAN.ECAN) for f in frames])]) if s[0] == 0x2AF]
    self.assertEqual([s[1][1] for s in sends], [2, 3])

  def test_no_parser_for_touch(self):
    # the carstate parsers never read 0x2AF (the copy uses the raw CAN packets), with or without the flag
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint(),
                                 test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)
    for alt in (0, ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN):
      CP.alternativeExperience = alt
      CI = CarInterface(CP)
      for parser in CI.CS.get_can_parsers(CP).values():
        self.assertNotIn(0x2AF, parser.message_states)


class TestStockLfaGreenCluster(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.packer = CANPacker(DBC_NAME)

  def _lfahda_values(self, dat):
    parser = CANParser(DBC_NAME, [("LFAHDA_CLUSTER", math.nan)], 0)
    parser.update([(1, [(0x1E0, dat, 0)])])
    return parser.vl["LFAHDA_CLUSTER"]

  def test_lfahda_copy_icon(self):
    camera = {"COUNTER": 17, "HDA_ICON": 1, "NEW_SIGNAL_1": 3, "NEW_SIGNAL_2": 1}
    for icon in range(4):
      for steering, shown in ((True, 2), (False, 1 if icon == 2 else icon)):
        address, dat, bus = create_lfahda_cluster_copy(self.packer, self.CAN, camera | {"LFA_ICON": icon}, steering)
        self.assertEqual((address, bus), (0x1E0, self.CAN.ECAN))
        values = self._lfahda_values(dat)
        self.assertEqual(values["LFA_ICON"], shown, (icon, steering))
        for name in ("COUNTER", "HDA_ICON", "NEW_SIGNAL_1", "NEW_SIGNAL_2"):
          self.assertEqual(values[name], camera[name], name)
        self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x1E0, None, bytearray(dat)))

  def test_ccnc_copy_lfa_icon(self):
    ccnc = {"COUNTER": 3, "LFA_ICON": 2, "HDA_ICON": 1, "ALERTS_2": 0}

    def icon(**kwargs):
      _, dat, _ = create_ccnc_hands_on_cleared(self.packer, self.CAN, ccnc, **kwargs)
      parser = CANParser(DBC_NAME, [("CCNC_0x161", math.nan)], 0)
      parser.update([(1, [(0x161, dat, 0)])])
      return parser.vl["CCNC_0x161"]["LFA_ICON"]
    self.assertEqual(icon(lateral_active=False), 2)  # off: the camera's
    self.assertEqual(icon(lateral_active=False, stock_lfa_green=True), 1)
    self.assertEqual(icon(lateral_active=True, stock_lfa_green=True), 2)
    for camera_icon in (0, 1, 3):
      ccnc["LFA_ICON"] = camera_icon
      self.assertEqual(icon(lateral_active=False, stock_lfa_green=True), camera_icon)

  def _update(self, now_nanos):
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, now_nanos)
    return [m for m in msgs if m[0] == 0x1E0]

  def test_lfahda_copy_per_new_camera_frame_only_with_the_flag(self):
    self.CS.lfahda_cam = {"COUNTER": 1, "LFA_ICON": 1, "HDA_ICON": 1}
    self.CS.lfahda_cam_nanos = 1_000
    self.assertEqual(self._update(2_000), [])
    self.controller.CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN
    self.controller.stock_lfa_green = None
    self.CS.lfahda_cam_nanos = 3_000
    sends = self._update(4_000)
    self.assertEqual(len(sends), 1)
    self.assertEqual(self._lfahda_values(sends[0][1])["LFA_ICON"], 2)  # CC.latActive in _angle_controller
    # the same camera frame again: no second copy; a stale one: none
    self.assertEqual(self._update(5_000), [])
    self.CS.lfahda_cam_nanos = 6_000
    self.assertEqual(self._update(6_000 + 10**9), [])
    # openpilot does not steer: gray for a camera green
    self.CC.latActive = False
    self.CS.lfahda_cam = {"COUNTER": 2, "LFA_ICON": 2, "HDA_ICON": 1}
    self.CS.lfahda_cam_nanos = 7_000
    sends = self._update(8_000)
    self.assertEqual(self._lfahda_values(sends[0][1])["LFA_ICON"], 1)


if __name__ == "__main__":
  unittest.main()
