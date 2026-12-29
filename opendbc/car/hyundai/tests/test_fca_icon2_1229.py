"""KOVA kova_fcaicon2_1229 (janpoo 12/29 12:11:38 글 1587307078060605683 '1. B 소렌토는 이미 안보이던데', 13:33:43 글 1587327735221588102
'진행해'): the radar SCC CAN-FD cars (the CANFD_RADAR_SCC platforms GENESIS_GV70_1ST_GEN, GENESIS_GV80, KIA_CARNIVAL_4TH_GEN,
KIA_SORENTO_4TH_GEN, KIA_SORENTO_HEV_4TH_GEN) on the non-HDA2, non-angle CAN-FD path send ADRV_0x160 AEB_SETTING 3 ('active assist')
too while openpilot does the longitudinal control, like the camera SCC cars since kova_fcaicon_1229, so the cluster no longer shows the
orange FCA off lamp. Against the stock frames only AEB_SETTING and the checksum change; the even frames, the counter, the other fields
and the bus stay. HDA2 keeps 1 with the stock bytes; angle steering cars, IONIQ_6 / KONA_EV_2ND_GEN (CANFD_NO_RADAR_DISABLE - no
openpilot longitudinal), CAN cars and cars without openpilot longitudinal send no ADRV_0x160.

KOVA kova_fcaicon2_1229: 레이더 SCC CAN-FD 5종도 콤마 가감속 때 0x160 AEB_SETTING 3 — 순정 장과 다른 자리는 AEB_SETTING·검사값뿐, 짝수 장·카운터·
다른 칸·버스 그대로. HDA2 는 1·순정 바이트, 각도 조향·IONIQ_6·KONA_EV_2ND_GEN·CAN 차·콤마 가감속 아닌 차는 0x160 0장. 순정 바이트는 opendbc
83478626e 함수로 잰 값(kova_fcaicon_1229 s/basebytes.py)."""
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
RADAR_SCC_CARS = (CAR.GENESIS_GV70_1ST_GEN, CAR.GENESIS_GV80, CAR.KIA_CARNIVAL_4TH_GEN, CAR.KIA_SORENTO_4TH_GEN, CAR.KIA_SORENTO_HEV_4TH_GEN)
NO_RADAR_DISABLE_CARS = (CAR.HYUNDAI_IONIQ_6, CAR.HYUNDAI_KONA_EV_2ND_GEN)
# ADRV_0x160 of the stock (opendbc 83478626e) create_fca_warning_light with a new packer, frames 0, 2, 4, 6, 8 (COUNTER 0..4)
STOCK_0X160 = [bytes.fromhex(h) for h in ("2d84000100000002fffc090000000000", "092c010100000002fffc090000000000",
                                          "44c4020100000002fffc090000000000", "606c030100000002fffc090000000000",
                                          "ff04040100000002fffc090000000000")]
AEB_SETTING_BITS = {24, 25}            # byte 3 bits 0-1 (DBC AEB_SETTING 24|2@1+)
CHECKSUM_BITS = set(range(16))         # bytes 0-1 (DBC CHECKSUM 0|16@1+)
OTHER_FIELDS = {"SET_ME_2": 0x2, "SET_ME_FF": 0xff, "SET_ME_FC": 0xfc, "SET_ME_9": 0x9}


def changed_bits(a, b):
  return {i for i in range(len(a) * 8) if ((a[i // 8] >> (i % 8)) & 1) != ((b[i // 8] >> (i % 8)) & 1)}


def stock_frames(CAN):
  """create_fca_warning_light with its default (stock) value over the same frames, one packer: [(frame, bus, bytes)]"""
  packer = CANPacker(DBC_NAME)
  return [(frame, msg[2], bytes(msg[1])) for frame in range(FRAMES) for msg in hyundaicanfd.create_fca_warning_light(packer, CAN, frame)]


def decode(frames, bus):
  """ADRV_0x160 frames through a CANParser (counter and checksum checked): [(values, valid)]"""
  parser = CANParser(DBC_NAME, [("ADRV_0x160", 0)], bus)
  out = []
  for k, (_, _, dat) in enumerate(frames):
    parser.update([((k + 1) * STEP_NS, [(ADDR, bytes(dat), bus)])])
    out.append((dict(parser.vl["ADRV_0x160"]), parser.can_valid))
  return out


def fw(candidate, adas=False):
  """the first FW version of each ECU of the platform; adas adds an ADAS ECU (0x730) - an HDA2 car needs it for longitudinal"""
  car_fw = [structs.CarParams.CarFw(ecu=ecu, address=address, subAddress=sub or 0, fwVersion=versions[0])
            for (ecu, address, sub), versions in FW_VERSIONS[candidate].items()]
  if adas:
    car_fw.append(structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.adas, address=0x730, subAddress=0, fwVersion=b"kova_fcaicon2_1229"))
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


def get_params(candidate, fingerprint, car_fw, alpha_long):
  return CarInterface.get_params(candidate, fingerprint, car_fw, alpha_long, False, False)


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


class TestRadarSccFcaIcon(unittest.TestCase):
  def test_radar_scc_platforms_are_the_five(self):
    # a new CANFD_RADAR_SCC platform in values.py would need its own look
    self.assertEqual({c for c in CAR if c.config.flags & HyundaiFlags.CANFD_RADAR_SCC}, set(RADAR_SCC_CARS))
    for candidate in RADAR_SCC_CARS:
      self.assertTrue(candidate.config.flags & HyundaiFlags.CANFD)
      self.assertFalse(candidate.config.flags & HyundaiFlags.CANFD_NO_RADAR_DISABLE)

  def test_radar_scc_long_sends_active_assist(self):
    for candidate in RADAR_SCC_CARS:
      with self.subTest(candidate=candidate):
        CP = get_params(candidate, canfd_fingerprint(False), fw(candidate), True)
        self.assertTrue(CP.flags & HyundaiFlags.CANFD_RADAR_SCC)
        self.assertFalse(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
        self.assertFalse(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
        self.assertFalse(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
        self.assertTrue(CP.openpilotLongitudinalControl)
        CAN = CanBus(CP)
        frames = controller_0x160(CP)
        self.assertEqual([s for s, _, _ in frames], list(range(0, FRAMES, 2)))  # 100 even frames
        self.assertEqual({b for _, b, _ in frames}, {CAN.ECAN})
        self.assertEqual({d[3] & 3 for _, _, d in frames}, {3})
        stock = stock_frames(CAN)
        self.assertEqual([d for _, _, d in stock[:5]], STOCK_0X160)
        self.assertEqual([(f, b) for f, b, _ in stock], [(s, b) for s, b, _ in frames])
        for (_, _, sd), (_, _, nd) in zip(stock, frames, strict=True):
          self.assertEqual(len(nd), len(sd))
          self.assertEqual(nd[2], sd[2])  # COUNTER
          self.assertTrue(changed_bits(sd, nd) <= AEB_SETTING_BITS | CHECKSUM_BITS)
          self.assertEqual(nd[3:], bytes([(sd[3] & ~3) | 3]) + sd[4:])
        for values, valid in decode(frames, CAN.ECAN):
          self.assertTrue(valid)  # checksum and counter of the new frames
          self.assertEqual(values["AEB_SETTING"], 3)
          for name, value in OTHER_FIELDS.items():
            self.assertEqual(values[name], value)

  def test_radar_scc_frames_equal_the_camera_scc_frames(self):
    # the same bytes as a camera SCC car (IONIQ 5 without HDA2, 3 since kova_fcaicon_1229) on the same path
    CP = get_params(CAR.HYUNDAI_IONIQ_5, canfd_fingerprint(False), fw(CAR.HYUNDAI_IONIQ_5), True)
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    camera = controller_0x160(CP)
    self.assertEqual(len(camera), FRAMES // 2)
    for candidate in RADAR_SCC_CARS:
      with self.subTest(candidate=candidate):
        self.assertEqual(controller_0x160(get_params(candidate, canfd_fingerprint(False), fw(candidate), True)), camera)

  def test_radar_scc_without_long_sends_none(self):
    for candidate in RADAR_SCC_CARS:
      with self.subTest(candidate=candidate):
        CP = get_params(candidate, canfd_fingerprint(False), fw(candidate), False)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertEqual(controller_0x160(CP), [])

  def test_hda2_long_keeps_the_stock_frames(self):
    CP = get_params(CAR.HYUNDAI_IONIQ_5, canfd_fingerprint(True), fw(CAR.HYUNDAI_IONIQ_5, adas=True), True)
    self.assertTrue(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.assertTrue(CP.openpilotLongitudinalControl)
    CAN = CanBus(CP)
    frames = controller_0x160(CP)
    self.assertEqual([s for s, _, _ in frames], list(range(0, FRAMES, 2)))
    self.assertEqual({b for _, b, _ in frames}, {CAN.ECAN})
    self.assertEqual({d[3] & 3 for _, _, d in frames}, {1})
    self.assertEqual([d for _, _, d in frames[:5]], STOCK_0X160)
    self.assertEqual(frames, stock_frames(CAN))

  def test_angle_steering_sends_none(self):
    CP = get_params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), fw(CAR.HYUNDAI_IONIQ_9), True)
    self.assertTrue(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertEqual(controller_0x160(CP), [])

  def test_no_radar_disable_cars_send_none(self):
    # CANFD_NO_RADAR_DISABLE: no openpilot longitudinal even when asked, so this path does not send ADRV_0x160 (not added to it)
    for candidate in NO_RADAR_DISABLE_CARS:
      with self.subTest(candidate=candidate):
        self.assertTrue(candidate.config.flags & HyundaiFlags.CANFD_NO_RADAR_DISABLE)
        CP = get_params(candidate, canfd_fingerprint(False), fw(candidate), True)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertEqual(controller_0x160(CP), [])

  def test_can_car_sends_none(self):
    # openpilot longitudinal forced either way on a CAN car: the CAN path has no ADRV_0x160
    for long in (False, True):
      with self.subTest(long=long):
        CP = get_params(CAR.HYUNDAI_PALISADE, gen_empty_fingerprint(), fw(CAR.HYUNDAI_PALISADE), True)
        self.assertFalse(CP.flags & HyundaiFlags.CANFD)
        CP.openpilotLongitudinalControl = long
        self.assertEqual(controller_0x160(CP), [])


if __name__ == "__main__":
  unittest.main()
