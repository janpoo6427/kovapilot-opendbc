"""KOVA kova_carrotcarsimpl_1207: carrot's Hyundai/Kia platforms with firmware rows that kova did not have (janpoo
2026-12-07 12:08 and 12:59 'add only the ones we do not have'): Azera 2023-24 (GN7), Ioniq 5 N 2024, Sonata 2024-25, Kona
Hybrid 2024, K5 Hybrid 2024 (carrot-wip abbe9fa5). Torque steering cars: once identified they take the shared CAN-FD path
(steering and longitudinal follow the messages, no platform name rule; decision 2A). The other platforms do not change.
No drive of these cars has been seen: the fingerprints here are synthetic.
KOVA: carrot에만 있던 현대·기아 5종(FW 있는 토크 조향 차). 알아보면 다른 CAN-FD 차와 같은 길(차 이름 규칙 0). 다른 차는 그대로.
주행 기록이 없어 지문은 합성.
"""
import copy
import itertools
import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.fingerprints import MIGRATION
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.interfaces import get_torque_params
from opendbc.car.structs import CarParams
from opendbc.car.tests.routes import non_tested_cars

Ecu = CarParams.Ecu
RADAR = (Ecu.fwdRadar, 0x7d0, None)
CAMERA = (Ecu.fwdCamera, 0x7c4, None)

# carrot abbe9fa5 opendbc_repo/opendbc/car/hyundai/fingerprints.py rows, written out here so the test pins them
# (the Azera's two b'\xf1\x8b' manufacturing date rows are left out)
NEW_FW = {
  "HYUNDAI_AZERA_7TH_GEN": {
    RADAR: (b'\xf1\x00GN7_ RDR -----      1.00 1.03 99110-N1000         ',),
    CAMERA: (b'\xf1\x00GN7 MFC  AT KOR LHD 1.00 1.03 99211-N1000 230322',),
  },
  "HYUNDAI_IONIQ_5_N": {
    RADAR: (b'\xf1\x00NE1N RDR -----      1.00 1.00 99110-NI000         ',),
    CAMERA: (b'\xf1\x00NE1NMFC  AT KOR LHD 1.00 1.04 99211-NI000 231219',
             b'\xf1\x00NE1NMFC  AT USA LHD 1.00 1.04 99211-NI000 231219'),
  },
  "HYUNDAI_SONATA_2024": {
    RADAR: (b'\xf1\x00DN8_ RDR -----      1.00 1.00 99110-L1800         ',),
    CAMERA: (b'\xf1\x00DN8 MFC  AT KOR LHD 1.00 1.01 99211-L1800 230512',
             b'\xf1\x00DN8 MFC  AT USA LHD 1.00 1.01 99211-L1800 230512'),
  },
  "HYUNDAI_KONA_HEV_2ND_GEN": {
    RADAR: (b'\xf1\x00SX2_ RDR -----      1.00 1.02 99110-BE500         ',),
    CAMERA: (b'\xf1\x00SX2HMFC  AT EUR RHD 1.00 1.04 99211-BE000 231010',),
  },
  "KIA_K5_DL3_24_HEV": {
    RADAR: (b'\xf1\x00DL3_ RDR -----      1.00 1.01 99110-L2500         ',),
    CAMERA: (b'\xf1\x00DL3HMFC  AT KOR LHD 1.00 1.02 99210-L2500 230911',),
  },
}
# name: (docs name, wheelbase, steer ratio, tire stiffness factor, static EV, torque params or substitute, carrot's old name)
NEW_CARS = {
  "HYUNDAI_AZERA_7TH_GEN": ("Hyundai Azera 2023-24", 2.895, 16.5, 1.0, False, [1.8, 1.8, 0.1], "HYUNDAI AZERA 7TH GEN"),
  "HYUNDAI_IONIQ_5_N": ("Hyundai Ioniq 5 N (with HDA II) 2024", 3.0, 12.54, 1.0, True, [3.17, 2.71, 0.097], None),
  "HYUNDAI_SONATA_2024": ("Hyundai Sonata 2024-25", 2.84, 12.81, 1.0, False, "HYUNDAI_SONATA", "HYUNDAI SONATA 2024"),
  "HYUNDAI_KONA_HEV_2ND_GEN": ("Hyundai Kona Hybrid 2024", 2.66, 13.6, 0.385, False, [2.5, 2.5, 0.1],
                               "HYUNDAI KONA HYBRID 2ND GEN"),
  "KIA_K5_DL3_24_HEV": ("Kia K5 Hybrid 2024", 2.85, 13.27, 0.5, False, [2.5, 2.5, 0.1], "KIA K5 HYBRID 2024 (DL3)"),
}
# a platform of the shared CAN-FD path with the same static flags (no name rule in interface.py / carstate.py)
REFERENCE = {False: "GENESIS_G80_2ND_GEN_FL", True: "HYUNDAI_IONIQ_5"}
# CarParams fields set from the platform name, specs and torque params only
NAME_FIELDS = {"carFingerprint", "wheelbase", "steerRatio", "centerToFront", "rotationalInertiaPerMass",
               "tireStiffnessFrontPerMass", "tireStiffnessRearPerMass", "tireStiffnessFactor", "lateralTuning",
               "maxLateralAccel"}
ADAS_FW = CarParams.CarFw(ecu=Ecu.adas, address=0x730, subAddress=0, fwVersion=b'\xf1\x00ADAS', brand="hyundai")


def car_fw(versions):
  return [CarParams.CarFw(ecu=ecu, address=addr, subAddress=0 if sub is None else sub, fwVersion=fw, brand="hyundai")
          for (ecu, addr, sub), fw in versions.items()]


def match(versions):
  exact, matches = match_fw_to_car(car_fw(versions), "", allow_exact=True, allow_fuzzy=True, log=False)
  return exact, {str(m) for m in matches}


def first_rows(fws):
  return {ecu: rows[0] for ecu, rows in fws.items() if rows}


def get_params(platform, fingerprint, fw=(), alpha_long=False, is_release=False):
  return CarInterface.get_params(str(platform), copy.deepcopy(fingerprint), list(fw), alpha_long, is_release, False)


def torque_fingerprints():
  """CAN-FD torque steering message sets: LFA (camera) or LKA (0x50 / 0x110), hybrid 0xFA, buttons 0x1CF, gears."""
  out = {}
  for lka, hybrid, buttons, gear in itertools.product((None, 0x50, 0x110), (False, True), (False, True), (0x130, 0x40, None)):
    fp = gen_empty_fingerprint()
    cam = CanBus(None, fp).CAM
    if lka is not None:
      fp[cam][lka] = 16 if lka == 0x50 else 32
    CAN = CanBus(None, fp, lka is not None)
    for addr, dlc in ((0x35, 32), (0xEA, 24), (0x175, 24), (0xA0, 24), (0x125, 16)):
      fp[CAN.ECAN][addr] = dlc
    if hybrid:
      fp[CAN.ECAN][0xFA] = 32
    if buttons:
      fp[CAN.ECAN][0x1CF] = 8
    if gear is not None:
      fp[CAN.ECAN][gear] = 32 if gear == 0x130 else 24
    fp[cam][0x1A0] = 32
    out[f"lka={lka} hybrid={hybrid} buttons={buttons} gear={gear}"] = (fp, CAN.ECAN)
  return out


def differing_fields(CP, ref):
  a, b = CP.to_dict(), ref.to_dict()
  return {k for k in set(a) | set(b) if a.get(k) != b.get(k)} - NAME_FIELDS


class TestCarrotCarsPlatforms(unittest.TestCase):
  def test_platform_values(self):
    for name, (docs, wheelbase, steer_ratio, tsf, ev, _, _) in NEW_CARS.items():
      with self.subTest(platform=name):
        platform = CAR[name]
        config = platform.config
        self.assertEqual([d.name for d in config.car_docs], [docs])
        self.assertEqual((config.specs.wheelbase, config.specs.steerRatio, config.specs.tireStiffnessFactor),
                         (wheelbase, steer_ratio, tsf))
        # CANFD from the config, EV only where carrot has it; no static HYBRID / CAMERA_SCC / angle flag
        self.assertEqual(int(config.flags), int(HyundaiFlags.CANFD | (HyundaiFlags.EV if ev else 0)))

  def test_torque_params_and_names(self):
    torque = get_torque_params()
    for name, (_, _, _, _, _, params, old_name) in NEW_CARS.items():
      with self.subTest(platform=name):
        if isinstance(params, str):
          self.assertEqual(torque[name], torque[params])
        else:
          self.assertEqual([torque[name][k] for k in ("LAT_ACCEL_FACTOR", "MAX_LAT_ACCEL_MEASURED", "FRICTION")], params)
        if old_name is not None:
          self.assertEqual(MIGRATION[old_name], name)
        self.assertIn(CAR[name], non_tested_cars)
    self.assertEqual(sorted(k for k, v in MIGRATION.items() if str(v) in NEW_CARS),
                     sorted(v[6] for v in NEW_CARS.values() if v[6] is not None))

  def test_fw_rows_as_carrot(self):
    for name, fws in NEW_FW.items():
      with self.subTest(platform=name):
        self.assertEqual({ecu: tuple(rows) for ecu, rows in FW_VERSIONS[CAR[name]].items()}, fws)

  def test_new_rows_are_not_rows_of_another_platform(self):
    new_rows = {fw for fws in NEW_FW.values() for rows in fws.values() for fw in rows}
    for platform, fws in FW_VERSIONS.items():
      if str(platform) in NEW_FW:
        continue
      with self.subTest(platform=platform):
        self.assertFalse(new_rows & {fw for rows in fws.values() for fw in rows})


class TestCarrotCarsFingerprinting(unittest.TestCase):
  def test_exact_match(self):
    # every radar x camera row pair of a new car: that car, exactly, and nothing else
    for name, fws in NEW_FW.items():
      for radar, camera in itertools.product(fws[RADAR], fws[CAMERA]):
        with self.subTest(platform=name, camera=camera):
          self.assertEqual(match({RADAR: radar, CAMERA: camera}), (True, {name}))

  def test_one_ecu_alone_is_no_match(self):
    for name, fws in NEW_FW.items():
      for ecu in (RADAR, CAMERA):
        with self.subTest(platform=name, ecu=ecu):
          self.assertEqual(match({ecu: fws[ecu][0]})[1], set())

  def test_fuzzy(self):
    # same platform code, part number and camera date, another software version: only the CAN-FD EV (Ioniq 5 N) takes the
    # fuzzy match; the CAN-FD ICE and hybrid cars are on the fuzzy blacklist (exact rows only), as every such car.
    # (match_fw_to_car gives (True, set()) when nothing matches)
    other_version = {}
    for name, fws in NEW_FW.items():
      radar = fws[RADAR][0].replace(b' 1.00 1.0', b' 1.00 1.9', 1)
      camera = fws[CAMERA][0].replace(b' 1.00 1.0', b' 1.00 1.9', 1)
      self.assertNotEqual((radar, camera), (fws[RADAR][0], fws[CAMERA][0]))
      other_version[name] = match({RADAR: radar, CAMERA: camera})
    self.assertEqual(other_version, {
      "HYUNDAI_AZERA_7TH_GEN": (True, set()),
      "HYUNDAI_IONIQ_5_N": (False, {"HYUNDAI_IONIQ_5_N"}),
      "HYUNDAI_SONATA_2024": (True, set()),
      "HYUNDAI_KONA_HEV_2ND_GEN": (True, set()),
      "KIA_K5_DL3_24_HEV": (True, set()),
    })
    # a camera date outside the rows' dates: no car
    fws = NEW_FW["HYUNDAI_IONIQ_5_N"]
    for date in (b'231218', b'231220'):
      camera = fws[CAMERA][0].replace(b' 1.00 1.04', b' 1.00 1.05', 1)[:-6] + date
      self.assertEqual(match({RADAR: fws[RADAR][0], CAMERA: camera}), (True, set()), date)

  def test_other_platforms_rows_never_give_a_new_car(self):
    # the rows of every other Hyundai/Kia/Genesis platform (each row with the first rows of the other ECUs): exact and
    # fuzzy results never hold a new car
    checked = 0
    for platform, fws in FW_VERSIONS.items():
      if str(platform) in NEW_FW:
        continue
      base = first_rows(fws)
      for ecu, rows in fws.items():
        for fw in rows:
          versions = dict(base)
          versions[ecu] = fw
          with self.subTest(platform=platform, fw=fw):
            self.assertFalse(match(versions)[1] & set(NEW_FW))
          checked += 1
    self.assertGreater(checked, 500)


class TestCarrotCarsSteering(unittest.TestCase):
  def test_shared_canfd_path(self):
    # decision 2A: an identified new car steers like any CAN-FD torque steering car with the same static flags: for the same
    # messages, firmware and switches every CarParams field but the name, specs and torque params is the reference's
    for name, (_, _, _, _, ev, _, _) in NEW_CARS.items():
      ref_name = REFERENCE[ev]
      fw = car_fw(first_rows(NEW_FW[name]))
      for case, (fp, ecan) in torque_fingerprints().items():
        for adas, alpha_long, is_release in itertools.product((False, True), repeat=3):
          with self.subTest(platform=name, case=case, adas=adas, long=alpha_long, release=is_release):
            car_fws = fw + ([ADAS_FW] if adas else [])
            CP = get_params(name, fp, car_fws, alpha_long, is_release)
            ref = get_params(ref_name, fp, car_fws, alpha_long, is_release)
            self.assertEqual(differing_fields(CP, ref), set())
            self.assertFalse(CP.dashcamOnly)
            self.assertEqual(CP.steerControlType, CarParams.SteerControlType.torque)
            self.assertEqual(CP.safetyConfigs[-1].safetyModel, CarParams.SafetyModel.hyundaiCanfd)
            self.assertEqual(bool(CP.flags & HyundaiFlags.HYBRID), 0xFA in fp[ecan])
            self.assertEqual(bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.EV_GAS),
                             ev and not CP.flags & HyundaiFlags.HYBRID)

  def test_torque_tune_from_the_new_values(self):
    torque = get_torque_params()
    for name in NEW_CARS:
      with self.subTest(platform=name):
        CP = get_params(name, gen_empty_fingerprint(), [])
        self.assertAlmostEqual(CP.lateralTuning.torque.friction, torque[name]["FRICTION"], places=5)
        self.assertAlmostEqual(CP.maxLateralAccel, torque[name]["MAX_LAT_ACCEL_MEASURED"], places=5)


if __name__ == "__main__":
  unittest.main()
