"""KOVA kova_ev9impl_1205: the Kia EV9 (KIA_EV9, the car carrot registers), janpoo 2026-12-05 09:29 (decisions 1-5 all A).

kova picks CAN-FD angle steering and longitudinal from the messages a car sends, not from its name, so an EV9 that sends the
IONIQ 9 messages takes the IONIQ 9 path (decision 1A: no EV9 longitudinal line). The EV9 adds only:
- its platform (wheelbase 3.1, steer ratio 16.02, decision 4A) and the five carrot firmware rows, fuzzy rules not widened (2A);
  kova_ev9fw_1216 adds janpoo's two EV9 KOR rows (2026-12-16) as they are, so the fuzzy range is the one the seven rows give
  (2A changed, janpoo 2026-12-16 18:47)
- an EV9 whose messages the angle steering profile does not take (LKA, HDA2 LKAS_ALT, no 0xCB, one length off) is dashcam
  only, dashcamOnly alone: the safety configs and the longitudinal fields stay what the shared code gives (3A)
- turn signals: on the EV9 only, LAMP or LAMP_ALT even when USE_ALT_LAMP is 0 (5A)
No EV9 drive has been seen: the CAN fingerprints are synthetic (the IONIQ 9 test fingerprint and one change at a time).
KOVA: EV9(carrot 등록 차). 각도 조향·종방향은 메시지로 정해져 아이오닉 9 꼴이면 아이오닉 9와 같은 길. FW 5줄(대략 일치 넓히지
않음), 각도 프로필이 안 맞으면 대시캠(dashcamOnly만), 깜빡이는 EV9만 LAMP 또는 LAMP_ALT. EV9 기록이 없어 지문은 합성.
kova_ev9fw_1216: 장푸님 EV9 KOR FW 2줄(12/16)을 그대로 더함 → 대략 일치는 7줄이 주는 범위(카메라 DO000·DO100, 230419~241223).
"""
import copy
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.fingerprints import MIGRATION
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import (CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, DBC,
                                        HyundaiFlags, HyundaiSafetyFlags)
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.interfaces import get_torque_params
from opendbc.car.structs import CarParams
from opendbc.car.tests.routes import non_tested_cars

Ecu = CarParams.Ecu
EV9_NAME = "KIA_EV9"  # a string, so the checks of the other platforms also run on code without the EV9
STEP_NS = 10_000_000
# carrot 66a728ae opendbc_repo/opendbc/car/hyundai/fingerprints.py:1299-1309, written out here so the test pins the rows
CARROT_RADAR = (
  b'\xf1\x00MV__ RDR -----      1.00 1.02 99110-DO700         ',
  b'\xf1\x00MV__ RDR -----      1.00 1.02 99110-DO000         ',
)
CARROT_CAMERA = (
  b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.01 99211-DO000 230419',
  b'\xf1\x00MV  MFC  AT USA LHD 1.00 1.02 99211-DO000 230616',
  b'\xf1\x00MV  MFC  AT EUR LHD 1.00 1.02 99211-DO000 230616',
)
# KOVA kova_ev9fw_1216: janpoo EV9 KOR (EV9_Kova_fingerprint_20261216-1.txt), added as they are (janpoo 2026-12-16 18:47)
JANPOO_RADAR = (
  b'\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO000         ',
)
JANPOO_CAMERA = (
  b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.02 99211-DO100 241223',
)
# KOVA kova_ev9gt_1231: EV9 GT (janpoo 2026-12-31 15:24), the spaces those of the rows they copy (original bytes not known)
GT_RADAR = (
  b'\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO700         ',
)
GT_CAMERA = (
  b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.02 99211-DO700 241223',
)
# CarParams fields set from the platform name and specs only (EV9 3.1 m / 16.02 against IONIQ 9 3.13 m / 16.02)
SPEC_FIELDS = {"carFingerprint", "wheelbase", "steerRatio", "centerToFront", "rotationalInertiaPerMass",
               "tireStiffnessFrontPerMass", "tireStiffnessRearPerMass"}
ADAS_FW = CarParams.CarFw(ecu=Ecu.adas, address=0x730, subAddress=0, fwVersion=b'\xf1\x00ADAS', brand="hyundai")


def fw(radar=None, camera=None):
  car_fw = []
  if radar is not None:
    car_fw.append(CarParams.CarFw(ecu=Ecu.fwdRadar, address=0x7d0, subAddress=0, fwVersion=radar, brand="hyundai"))
  if camera is not None:
    car_fw.append(CarParams.CarFw(ecu=Ecu.fwdCamera, address=0x7c4, subAddress=0, fwVersion=camera, brand="hyundai"))
  return car_fw


def get_params(platform, fingerprint, car_fw=(), alpha_long=False, is_release=False):
  return CarInterface.get_params(str(platform), copy.deepcopy(fingerprint), list(car_fw), alpha_long, is_release, False)


def ioniq9_fingerprint():
  """The IONIQ 9 camera-SCC angle steering messages (as test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint)."""
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config in (CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE):
    for requirement in config.required_messages:
      fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  return fingerprint


def not_angle_variants():
  """The IONIQ 9 messages with one change the angle steering profile does not take."""
  base = ioniq9_fingerprint()
  CAN = CanBus(None, base)
  out = {}
  for name, address, dlc in (("lka_0x50", 0x50, 16), ("hda2_lkas_alt_0x110", 0x110, 32)):
    fp = copy.deepcopy(base)
    fp[CAN.CAM][address] = dlc
    out[name] = fp
  fp = copy.deepcopy(base)
  fp[CAN.CAM].pop(0xCB)
  out["no_0xcb"] = fp
  for requirement in CANFD_ANGLE_STEERING_PROFILE.required_messages:
    fp = copy.deepcopy(base)
    fp[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc + 8
    out[f"length_{requirement.address:#x}"] = fp
  return out


def differing_fields(CP, ref):
  a, b = CP.to_dict(), ref.to_dict()
  return {k for k in set(a) | set(b) if a.get(k) != b.get(k)} - SPEC_FIELDS


def safety(CP):
  return [(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs]


def other_canfd_platforms():
  return [p for p in CAR if p.config.flags & HyundaiFlags.CANFD and str(p) != EV9_NAME]


def run_blinkers(platform, values, frames=5):
  CP = get_params(platform, ioniq9_fingerprint(), [])
  CI = CarInterface(CP)
  packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
  CS = None
  for i in range(frames):
    msg = packer.make_can_msg("BLINKERS", CanBus(CP).ECAN, values)
    CS = CI.update([(i * STEP_NS, [CanData(*msg)])])
  return CS.leftBlinker, CS.rightBlinker


class TestKiaEV9Platform(unittest.TestCase):
  def test_platform_values(self):
    platform = CAR.KIA_EV9
    self.assertEqual(platform.config.flags & ~HyundaiFlags.CANFD, HyundaiFlags.EV)
    self.assertEqual((platform.config.specs.wheelbase, platform.config.specs.steerRatio), (3.1, 16.02))
    self.assertEqual([doc.name for doc in platform.config.car_docs], ["Kia EV9 2024"])
    self.assertEqual(get_torque_params()[EV9_NAME], get_torque_params()["HYUNDAI_IONIQ_9"])
    self.assertEqual(MIGRATION["KIA EV9 (MV)"], platform)
    self.assertIn(platform, non_tested_cars)

  def test_carrot_firmware_rows_only(self):
    fws = FW_VERSIONS[CAR.KIA_EV9]
    self.assertEqual(set(fws), {(Ecu.fwdRadar, 0x7d0, None), (Ecu.fwdCamera, 0x7c4, None)})
    # the carrot rows, then janpoo's 2026-12-16 rows (kova_ev9fw_1216)
    self.assertEqual(tuple(fws[(Ecu.fwdRadar, 0x7d0, None)]), CARROT_RADAR + JANPOO_RADAR + GT_RADAR)
    self.assertEqual(tuple(fws[(Ecu.fwdCamera, 0x7c4, None)]), CARROT_CAMERA + JANPOO_CAMERA + GT_CAMERA)

  def test_exact_fingerprint(self):
    for radar in CARROT_RADAR:
      for camera in CARROT_CAMERA:
        with self.subTest(radar=radar, camera=camera):
          self.assertEqual(match_fw_to_car(fw(radar, camera), "", allow_fuzzy=False, log=False), (True, {EV9_NAME}))
    # one ECU alone is no exact match (both are needed, as on every Hyundai)
    self.assertEqual(match_fw_to_car(fw(radar=CARROT_RADAR[0]), "", log=False), (True, set()))
    self.assertEqual(match_fw_to_car(fw(camera=CARROT_CAMERA[0]), "", log=False), (True, set()))

  def test_fuzzy_fingerprint_inside_the_carrot_codes_and_dates(self):
    # unknown software versions with the carrot platform code MV, part numbers and a camera date inside 2023-04-19..06-16
    for radar_part in (b'DO700', b'DO000'):
      for date in (b'230419', b'230501', b'230616'):
        radar = b'\xf1\x00MV__ RDR -----      1.00 1.05 99110-' + radar_part + b'         '
        camera = b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.05 99211-DO000 ' + date
        with self.subTest(radar=radar, camera=camera):
          self.assertEqual(match_fw_to_car(fw(radar, camera), "", log=False), (False, {EV9_NAME}))

  def test_fuzzy_rules_not_widened(self):
    # decision 2A: a camera date outside 2023-04-19..06-16 or another part number is not an EV9 (and no other car).
    # kova_ev9fw_1216 (2A changed, janpoo 2026-12-16 18:47): janpoo's camera row (DO100 241223) makes the range part DO000 or
    # DO100 and a date inside 2023-04-19..2024-12-23, so the first and the third camera are an EV9 now
    for camera, expected in ((b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.05 99211-DO000 240403', (False, {EV9_NAME})),  # date after the carrot rows, inside now
                             (b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.05 99211-DO000 230418', (True, set())),  # date before
                             (b'\xf1\x00MV  MFC  AT CAN LHD 1.00 1.00 99211-DO100 240403', (False, {EV9_NAME}))):  # sunnypilot ev9-new row, taken now
      for radar in (CARROT_RADAR[1], b'\xf1\x00MV__ RDR -----      1.00 1.03 99110-DO000         '):
        with self.subTest(radar=radar, camera=camera):
          self.assertEqual(match_fw_to_car(fw(radar, camera), "", log=False), expected)

  def test_janpoo_rows_and_the_new_range_end(self):
    # KOVA kova_ev9fw_1216: janpoo's EV9 KOR pair is an exact EV9; the wider range still ends at 2024-12-23 and takes no
    # other part number (and no other car)
    self.assertEqual(match_fw_to_car(fw(JANPOO_RADAR[0], JANPOO_CAMERA[0]), "", allow_fuzzy=False, log=False), (True, {EV9_NAME}))
    for camera in (b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.05 99211-DO100 241224',  # date after janpoo's row
                   b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.05 99211-DO200 240403'):  # another part number
      for radar in (JANPOO_RADAR[0], b'\xf1\x00MV__ RDR -----      1.00 1.05 99110-DO000         '):
        with self.subTest(radar=radar, camera=camera):
          self.assertEqual(match_fw_to_car(fw(radar, camera), "", log=False), (True, set()))


class TestKiaEV9CarParams(unittest.TestCase):
  def test_ioniq9_messages_give_the_ioniq9_car_params(self):
    # decision 1A: same messages, same CarParams as the IONIQ 9 apart from the name and the specs
    fp = ioniq9_fingerprint()
    for car_fw in (fw(CARROT_RADAR[0], CARROT_CAMERA[0]), fw(CARROT_RADAR[1], CARROT_CAMERA[2]) + [ADAS_FW]):
      for alpha_long in (False, True):
        for is_release in (False, True):
          with self.subTest(fw=len(car_fw), long=alpha_long, release=is_release):
            CP = get_params(CAR.KIA_EV9, fp, car_fw, alpha_long, is_release)
            ref = get_params(CAR.HYUNDAI_IONIQ_9, fp, car_fw, alpha_long, is_release)
            self.assertEqual(CP.carFingerprint, EV9_NAME)
            self.assertAlmostEqual(CP.wheelbase, 3.1, places=5)
            self.assertAlmostEqual(CP.steerRatio, 16.02, places=5)
            self.assertEqual(differing_fields(CP, ref), set())
            if is_release:  # release builds: angle steering cars stay dashcam, as the IONIQ 9
              self.assertTrue(CP.dashcamOnly)
              self.assertEqual(safety(CP), [(CarParams.SafetyModel.noOutput, 0)])
              continue
            self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
            self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE)
            self.assertEqual(CP.steerControlType, CarParams.SteerControlType.angle)
            self.assertFalse(CP.dashcamOnly)
            self.assertEqual(safety(CP), [(CarParams.SafetyModel.hyundaiCanfd, 1037 if alpha_long else 1033)])
            # stock cruise by default, alpha longitudinal only when switched on, no ECU disabled (as the IONIQ 9)
            self.assertTrue(CP.alphaLongitudinalAvailable)
            self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
            self.assertEqual(CP.pcmCruise, not alpha_long)

  def test_messages_the_angle_profile_does_not_take_are_dashcam_only(self):
    # decision 3A: dashcamOnly alone, everything else is what the shared code gives the IONIQ 9 for the same messages
    for name, fp in not_angle_variants().items():
      for car_fw in (fw(CARROT_RADAR[0], CARROT_CAMERA[0]), fw(CARROT_RADAR[0], CARROT_CAMERA[0]) + [ADAS_FW]):
        for alpha_long in (False, True):
          with self.subTest(case=name, adas=len(car_fw) == 3, long=alpha_long):
            CP = get_params(CAR.KIA_EV9, fp, car_fw, alpha_long)
            ref = get_params(CAR.HYUNDAI_IONIQ_9, fp, car_fw, alpha_long)
            self.assertFalse(CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
            self.assertTrue(CP.dashcamOnly)
            self.assertFalse(ref.dashcamOnly)
            self.assertEqual(differing_fields(CP, ref), {"dashcamOnly"})
            self.assertEqual(safety(CP), safety(ref))
            self.assertFalse(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING)

  def test_empty_fingerprint_is_dashcam(self):
    # no messages at all (docs, an unplugged harness): not the angle profile, so dashcam
    CP = get_params(CAR.KIA_EV9, gen_empty_fingerprint(), [])
    self.assertTrue(CP.dashcamOnly)

  def test_other_canfd_platforms_unchanged(self):
    # the EV9 condition is the platform name: the messages that make the EV9 dashcam do not change any other car (its
    # dashcam state stays the one it has without messages; the K8 keeps its own rule, test_hyundai_k8: a camera 0xCB
    # without the angle profile is dashcam)
    platforms = other_canfd_platforms()
    self.assertGreater(len(platforms), 10)
    for platform in platforms:
      static = get_params(platform, gen_empty_fingerprint(), []).dashcamOnly
      for name, fp in not_angle_variants().items():
        expected = static
        if platform == CAR.KIA_K8_HEV_1ST_GEN:
          expected = 0xCB in fp[CanBus(None, fp).CAM]
        with self.subTest(platform=platform, case=name):
          self.assertEqual(get_params(platform, fp, [ADAS_FW], True).dashcamOnly, expected)
    for name, fp in not_angle_variants().items():
      self.assertFalse(get_params(CAR.HYUNDAI_IONIQ_9, fp, []).dashcamOnly, name)


class TestKiaEV9Blinkers(unittest.TestCase):
  def test_ev9_reads_lamp_or_alt_lamp(self):
    # decision 5A: either lamp lights the turn signal, whatever USE_ALT_LAMP says
    for use_alt in (0, 1):
      for signal, expected in (("LEFT_LAMP", (True, False)), ("LEFT_LAMP_ALT", (True, False)),
                               ("RIGHT_LAMP", (False, True)), ("RIGHT_LAMP_ALT", (False, True))):
        with self.subTest(use_alt=use_alt, signal=signal):
          self.assertEqual(run_blinkers(CAR.KIA_EV9, {"USE_ALT_LAMP": use_alt, signal: 1}), expected)
      self.assertEqual(run_blinkers(CAR.KIA_EV9, {"USE_ALT_LAMP": use_alt}), (False, False))

  def test_other_platforms_read_the_lamps_as_before(self):
    # LAMP unless USE_ALT_LAMP is 1 (then LAMP or ALT); the KONA EV 2nd gen reads the ALT lamps
    for platform in other_canfd_platforms():
      alt_only = platform == CAR.HYUNDAI_KONA_EV_2ND_GEN
      with self.subTest(platform=platform):
        self.assertEqual(run_blinkers(platform, {"USE_ALT_LAMP": 0, "RIGHT_LAMP_ALT": 1}), (False, alt_only))
        self.assertEqual(run_blinkers(platform, {"USE_ALT_LAMP": 0, "LEFT_LAMP": 1}), (not alt_only, False))
        self.assertEqual(run_blinkers(platform, {"USE_ALT_LAMP": 1, "RIGHT_LAMP_ALT": 1}), (False, True))


if __name__ == "__main__":
  unittest.main()
