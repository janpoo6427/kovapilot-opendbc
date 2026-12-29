"""KOVA kova_fcaicon_1229 (janpoo 12/29 10:08:44 글 1587276150751756449 '3. 콤마가 종방향제어를 한다면 경고 아이콘을 끄면되겠어',
10:14:20 글 1587277559333396552 '승인 A'): with openpilot longitudinal on a camera SCC CAN-FD car without LKA steering messages (not HDA2)
and without angle steering, ADRV_0x160 carries AEB_SETTING 3 (the camera's own value, DBC 'active assist') instead of 1 (the AEB
disabled icon - the orange FCA lamp on the cluster). The other fields, the even frames and the bus stay; HDA2
(create_adrv_messages) and radar SCC cars (the radar is disabled for openpilot longitudinal) keep 1; angle steering cars, CAN cars and
cars without openpilot longitudinal send no ADRV_0x160.

KOVA kova_fcaicon_1229: 비 HDA2·비 각도 CAN-FD 카메라 SCC 차에서 콤마가 가감속을 맡을 때 0x160 AEB_SETTING 1→3(카메라 평소 값). 다른 칸·짝수 장·
버스 그대로, HDA2·레이더 SCC 차(콤마 가감속 때 레이더를 끔)는 1 그대로, 각도 조향·CAN 차·콤마 가감속 아닌 차는 0x160 을 안 보냄.
바탕 바이트는 83478626e 함수로 잰 값.

KOVA kova_fcaicon2_1229 (janpoo 12/29 12:11:38 글 1587307078060605683 '1. B', 13:33:43 글 1587327735221588102 '진행해'): the radar SCC cars
send 3 too now (test_radar_scc_lfa_long_sends_active_assist; all five in test_fca_icon2_1229.py). 레이더 SCC 차도 이제 3."""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import (CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, HyundaiFlags,
                                        HyundaiKovaFlags)
from opendbc.car.kova_flags import kova_flags

DBC_NAME = "hyundai_canfd_generated"
ADDR = 0x160
STEP_NS = 10_000_000
FRAMES = 200

# ADRV_0x160 from the base (opendbc 83478626e) create_fca_warning_light with a new packer, frames 0, 2, 4 (COUNTER 0, 1, 2);
# the same bytes are inside the base create_adrv_messages (HDA2, bus 1). Measured with s/basebytes.py before the change.
BASE_0X160 = [bytes.fromhex(h) for h in ("2d84000100000002fffc090000000000", "092c010100000002fffc090000000000",
                                         "44c4020100000002fffc090000000000", "606c030100000002fffc090000000000",
                                         "ff04040100000002fffc090000000000")]
# the whole base create_adrv_messages output for frames 0..9 (frame, address, bus, bytes)
BASE_ADRV = [
  (0, 0x51, 0, "d5a2000000000000000000000000000000000000000000000000000000000000"),
  (0, 0x160, 1, "2d84000100000002fffc090000000000"),
  (0, 0x1EA, 1, "dd22001c0000000000000000000000ff000000000000000000000000000f0f00"),
  (0, 0x200, 1, "677600e13a000000"),
  (0, 0x345, 1, "afd3001500000000"),
  (0, 0x1DA, 1, "6c80002200410000000000000000000000000000000000000000000000000000"),
  (1, 0x51, 0, "93fb010000000000000000000000000000000000000000000000000000000000"),
  (2, 0x51, 0, "5910020000000000000000000000000000000000000000000000000000000000"),
  (2, 0x160, 1, "092c010100000002fffc090000000000"),
  (3, 0x51, 0, "1f49030000000000000000000000000000000000000000000000000000000000"),
  (4, 0x51, 0, "ecd7040000000000000000000000000000000000000000000000000000000000"),
  (4, 0x160, 1, "44c4020100000002fffc090000000000"),
  (5, 0x51, 0, "aa8e050000000000000000000000000000000000000000000000000000000000"),
  (5, 0x1EA, 1, "9b7b011c0000000000000000000000ff000000000000000000000000000f0f00"),
  (5, 0x200, 1, "b43101e13a000000"),
  (6, 0x51, 0, "6065060000000000000000000000000000000000000000000000000000000000"),
  (6, 0x160, 1, "606c030100000002fffc090000000000"),
  (7, 0x51, 0, "263c070000000000000000000000000000000000000000000000000000000000"),
  (8, 0x51, 0, "a748080000000000000000000000000000000000000000000000000000000000"),
  (8, 0x160, 1, "ff04040100000002fffc090000000000"),
  (9, 0x51, 0, "e111090000000000000000000000000000000000000000000000000000000000"),
]
AEB_SETTING_BITS = {24, 25}            # byte 3 bits 0-1 (DBC AEB_SETTING 24|2@1+)
CHECKSUM_BITS = set(range(16))         # bytes 0-1 (DBC CHECKSUM 0|16@1+)
OTHER_FIELDS = {"SET_ME_2": 0x2, "SET_ME_FF": 0xff, "SET_ME_FC": 0xfc, "SET_ME_9": 0x9}


def bits(dat):
  return [(dat[i // 8] >> (i % 8)) & 1 for i in range(len(dat) * 8)]


def changed_bits(a, b):
  return {i for i, (x, y) in enumerate(zip(bits(a), bits(b), strict=True)) if x != y}


def lfa_bus():
  return CanBus(None, gen_empty_fingerprint(), False)


def hda2_bus():
  return CanBus(None, gen_empty_fingerprint(), True)


def decode(frames, bus):
  """ADRV_0x160 frames through a CANParser (counter and checksum checked): [(values, valid)]"""
  parser = CANParser(DBC_NAME, [("ADRV_0x160", 0)], bus)
  out = []
  for k, (_, dat, _) in enumerate(frames):
    parser.update([((k + 1) * STEP_NS, [(ADDR, bytes(dat), bus)])])
    out.append((dict(parser.vl["ADRV_0x160"]), parser.can_valid))
  return out


def fw(candidate, adas=False):
  """the first FW version of each ECU of the platform; adas adds an ADAS ECU (0x730) - an HDA2 car needs it for longitudinal"""
  car_fw = [structs.CarParams.CarFw(ecu=ecu, address=address, subAddress=sub or 0, fwVersion=versions[0])
            for (ecu, address, sub), versions in FW_VERSIONS[candidate].items()]
  if adas:
    car_fw.append(structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.adas, address=0x730, subAddress=0, fwVersion=b"kova_fcaicon_1229"))
  return car_fw


def canfd_fingerprint(lka_steering):
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint, lka_steering)
  fingerprint[CAN.ECAN][0x1CF] = 8
  if lka_steering:
    fingerprint[CAN.CAM][0x50] = 16
  return fingerprint


def angle_fingerprint():
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config in (CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE):
    for requirement in config.required_messages:
      fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  return fingerprint


def car_control():
  CC = structs.CarControl()
  CC.enabled = True
  CC.latActive = True
  CC.longActive = True
  CC.actuators.accel = 0.5
  CC.actuators.torque = 0.2
  return CC.as_reader()


def controller_0x160(CP):
  """the ADRV_0x160 frames of 200 CarInterface steps with the same input: [(step, bus, bytes)]"""
  CI = CarInterface(CP)
  CC = car_control()
  out = []
  for step in range(FRAMES):
    t = (step + 1) * STEP_NS
    CI.update([(t, [])])
    _, sends = CI.apply(CC, t)
    out += [(step, s[2], bytes(s[1])) for s in sends if s[0] == ADDR]
  return out


class TestFcaWarningLightFunction(unittest.TestCase):
  def test_default_is_the_stock_frame(self):
    packer = CANPacker(DBC_NAME)
    frames = [m for frame in range(10) for m in hyundaicanfd.create_fca_warning_light(packer, lfa_bus(), frame)]
    self.assertEqual([(a, b) for a, _, b in frames], [(ADDR, 0)] * 5)
    self.assertEqual([bytes(d) for _, d, _ in frames], BASE_0X160)
    for values, valid in decode(frames, 0):
      self.assertTrue(valid)
      self.assertEqual(values["AEB_SETTING"], 1)

  def test_active_assist_changes_only_aeb_setting(self):
    self.assertEqual(hyundaicanfd.AEB_SETTING_ACTIVE_ASSIST, 3)
    for CAN in (lfa_bus(), hda2_bus()):
      stock_packer, new_packer = CANPacker(DBC_NAME), CANPacker(DBC_NAME)
      stock, new = [], []
      for frame in range(400):
        a = hyundaicanfd.create_fca_warning_light(stock_packer, CAN, frame)
        b = hyundaicanfd.create_fca_warning_light(new_packer, CAN, frame, aeb_setting=hyundaicanfd.AEB_SETTING_ACTIVE_ASSIST)
        self.assertEqual(len(a), 1 - frame % 2)  # even frames only
        self.assertEqual(len(b), len(a))
        stock += a
        new += b
      self.assertEqual(len(new), 200)
      for (sa, sd, sb), (na, nd, nb) in zip(stock, new, strict=True):
        self.assertEqual((na, nb), (sa, sb))
        self.assertEqual(nb, CAN.ECAN)
        self.assertEqual(len(nd), len(sd))
        self.assertEqual(nd[2], sd[2])  # COUNTER
        self.assertTrue(changed_bits(sd, nd) <= AEB_SETTING_BITS | CHECKSUM_BITS)
        self.assertEqual(nd[3] & 3, 3)
        self.assertEqual(sd[3] & 3, 1)
        self.assertEqual(nd[3:], bytes([(sd[3] & ~3) | 3]) + sd[4:])
      for (sv, s_ok), (nv, n_ok) in zip(decode(stock, CAN.ECAN), decode(new, CAN.ECAN), strict=True):
        self.assertTrue(s_ok)
        self.assertTrue(n_ok)  # checksum and counter of the new frames
        self.assertEqual((sv["AEB_SETTING"], nv["AEB_SETTING"]), (1, 3))
        for name, value in OTHER_FIELDS.items():
          self.assertEqual(sv[name], value)
          self.assertEqual(nv[name], value)
        self.assertEqual(nv["COUNTER"], sv["COUNTER"])

  def test_hda2_adrv_messages_keep_the_stock_bytes(self):
    packer = CANPacker(DBC_NAME)
    got = [(frame, a, b, bytes(d).hex()) for frame in range(10) for a, d, b in hyundaicanfd.create_adrv_messages(packer, hda2_bus(), frame)]
    self.assertEqual(got, BASE_ADRV)
    self.assertEqual({bytes.fromhex(h)[3] & 3 for _, a, _, h in got if a == ADDR}, {1})


class TestFcaWarningLightController(unittest.TestCase):
  def _params(self, candidate, fingerprint, car_fw, alpha_long):
    return CarInterface.get_params(candidate, fingerprint, car_fw, alpha_long, False, False)

  def test_ioniq5_lfa_long_sends_active_assist(self):
    CP = self._params(CAR.HYUNDAI_IONIQ_5, canfd_fingerprint(False), fw(CAR.HYUNDAI_IONIQ_5), True)
    self.assertTrue(CP.flags & HyundaiFlags.CANFD)
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.assertFalse(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.assertFalse(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.assertTrue(CP.openpilotLongitudinalControl)
    frames = controller_0x160(CP)
    self.assertEqual([s for s, _, _ in frames], list(range(0, FRAMES, 2)))
    self.assertEqual({b for _, b, _ in frames}, {CanBus(CP).ECAN})
    self.assertEqual({d[3] & 3 for _, _, d in frames}, {3})
    for values, valid in decode([(ADDR, d, b) for _, b, d in frames], CanBus(CP).ECAN):
      self.assertTrue(valid)
      self.assertEqual(values["AEB_SETTING"], 3)
      for name, value in OTHER_FIELDS.items():
        self.assertEqual(values[name], value)

  def test_ioniq5_lfa_without_long_sends_none(self):
    CP = self._params(CAR.HYUNDAI_IONIQ_5, canfd_fingerprint(False), fw(CAR.HYUNDAI_IONIQ_5), False)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertEqual(controller_0x160(CP), [])

  def test_radar_scc_lfa_long_sends_active_assist(self):  # KOVA kova_fcaicon2_1229: was test_radar_scc_lfa_long_keeps_the_disabled_icon
    # a radar SCC CAN-FD car (init disables the radar for openpilot longitudinal): KOVA kova_fcaicon2_1229 (janpoo 12/29 12:11:38 '1. B',
    # 13:33:43 '진행해') 3 like the camera SCC cars - was the stock value 1 with the stock bytes; only AEB_SETTING and the checksum change
    CP = self._params(CAR.KIA_SORENTO_4TH_GEN, canfd_fingerprint(False), fw(CAR.KIA_SORENTO_4TH_GEN), True)
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_RADAR_SCC)
    self.assertFalse(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.assertFalse(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.assertFalse(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.assertTrue(CP.openpilotLongitudinalControl)
    frames = controller_0x160(CP)
    self.assertEqual([s for s, _, _ in frames], list(range(0, FRAMES, 2)))
    self.assertEqual({b for _, b, _ in frames}, {CanBus(CP).ECAN})
    self.assertEqual({d[3] & 3 for _, _, d in frames}, {3})  # KOVA kova_fcaicon2_1229: was {1}
    for stock, (_, _, d) in zip(BASE_0X160, frames[:5], strict=True):  # KOVA kova_fcaicon2_1229: was frames[:5] == BASE_0X160
      self.assertEqual(d[2], stock[2])  # COUNTER
      self.assertTrue(changed_bits(stock, d) <= AEB_SETTING_BITS | CHECKSUM_BITS)
      self.assertEqual(d[3:], bytes([(stock[3] & ~3) | 3]) + stock[4:])
    for values, valid in decode([(ADDR, d, b) for _, b, d in frames], CanBus(CP).ECAN):  # KOVA kova_fcaicon2_1229: checksum, counter
      self.assertTrue(valid)
      self.assertEqual(values["AEB_SETTING"], 3)
      for name, value in OTHER_FIELDS.items():
        self.assertEqual(values[name], value)

  def test_ioniq5_hda2_long_keeps_the_disabled_icon(self):
    CP = self._params(CAR.HYUNDAI_IONIQ_5, canfd_fingerprint(True), fw(CAR.HYUNDAI_IONIQ_5, adas=True), True)
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.assertTrue(CP.openpilotLongitudinalControl)
    frames = controller_0x160(CP)
    self.assertEqual([s for s, _, _ in frames], list(range(0, FRAMES, 2)))
    self.assertEqual({b for _, b, _ in frames}, {CanBus(CP).ECAN})
    self.assertEqual({d[3] & 3 for _, _, d in frames}, {1})
    self.assertEqual([d for _, _, d in frames[:5]], BASE_0X160)

  def test_angle_steering_sends_none(self):
    CP = self._params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), fw(CAR.HYUNDAI_IONIQ_9), True)
    self.assertTrue(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertEqual(controller_0x160(CP), [])

  def test_can_car_sends_none(self):
    # KOVA kova_fcaicon_1229: openpilot longitudinal forced on (kova rests it on CAN cars without a radar check result) - the CAN
    # path has no ADRV_0x160 either way. KOVA: CAN 차는 콤마 종방향을 켜도 0x160 0장.
    for long in (False, True):
      CP = self._params(CAR.HYUNDAI_SONATA, gen_empty_fingerprint(), fw(CAR.HYUNDAI_SONATA), True)
      self.assertFalse(CP.flags & HyundaiFlags.CANFD)
      CP.openpilotLongitudinalControl = long
      self.assertEqual(controller_0x160(CP), [])


if __name__ == "__main__":
  unittest.main()
