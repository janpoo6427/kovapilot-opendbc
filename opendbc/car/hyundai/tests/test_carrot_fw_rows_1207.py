"""KOVA kova_carrotcarsimpl_1207 (janpoo 2026-12-07 12:59 'enter the firmware each car lacks'): carrot's (carrot-wip
abbe9fa5) Korean firmware rows of two platforms kova already has: IONIQ 9 camera 99211-GO000 241007 (carrot
fingerprints.py:1113), NEXO camera 99211-M5100 220405 (:1197) and MDPS 56340-M5000 1.06 (:1201). Before, a car with one of
these rows was no car (no exact row, its camera date outside the fuzzy date range); now it is that platform. The rows kova
had stay as they were, and no other platform changes.
KOVA: carrot에만 있던 아이오닉 9·넥쏘 한국 차 FW 3줄. 전에는 그 FW 차가 아무 차로도 안 붙었고, 이제 그 차로 붙음. 있던 줄·다른 차 그대로.
"""
import itertools
import unittest

from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu
RADAR = (Ecu.fwdRadar, 0x7d0, None)
CAMERA = (Ecu.fwdCamera, 0x7c4, None)
EPS = (Ecu.eps, 0x7d4, None)
ABS = (Ecu.abs, 0x7d1, None)
ADAS = (Ecu.adas, 0x730, None)

# carrot abbe9fa5 opendbc_repo/opendbc/car/hyundai/fingerprints.py:1113, 1197, 1201, written out so the test pins them
IONIQ9_CAMERA_NEW = b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.00 99211-GO000 241007'
NEXO_CAMERA_NEW = b'\xf1\x00FE  MFC  AT KOR LHD 1.00 1.02 99211-M5100 220405'
NEXO_EPS_NEW = b'\xf1\x00FE  MDPS C 1.00 1.06 56340-M5000 1625'
# the rows kova had (unchanged, the new row comes after them)
IONIQ9 = {
  RADAR: [b'\xf1\x00MEev RDR -----      1.00 1.00 99110-GO000         '],
  CAMERA: [b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.01 99211-GO000 250103'],
  ADAS: [b'\xf1\x00ME  FBL5 1.00 1.01 250122'],
}
NEXO = {
  ABS: [b'\xf1\x00FE IEB \x01 312 \x11\x13 58520-M5000'],
  CAMERA: [b'\xf1\x00FE  MFC  AT KOR LHD 1.00 1.00 99211-M5100 201218'],
  EPS: [b'\xf1\x00FE  MDPS C 1.00 1.05 56340-M5000 9903'],
  RADAR: [b'\xf1\x00FE__ SCC FHCUP      1.00 1.05 99110-M5000         '],
}


def car_fw(versions):
  return [CarParams.CarFw(ecu=ecu, address=addr, subAddress=0 if sub is None else sub, fwVersion=fw, brand="hyundai")
          for (ecu, addr, sub), fw in versions.items()]


def match(versions):
  exact, matches = match_fw_to_car(car_fw(versions), "", allow_exact=True, allow_fuzzy=True, log=False)
  return exact, {str(m) for m in matches}


def first(rows):
  return {ecu: versions[0] for ecu, versions in rows.items()}


class TestCarrotFwRows(unittest.TestCase):
  def test_rows_added_after_the_old_ones(self):
    expected_ioniq9 = {**IONIQ9, CAMERA: IONIQ9[CAMERA] + [IONIQ9_CAMERA_NEW]}
    expected_nexo = {**NEXO, CAMERA: NEXO[CAMERA] + [NEXO_CAMERA_NEW], EPS: NEXO[EPS] + [NEXO_EPS_NEW]}
    self.assertEqual(FW_VERSIONS[CAR.HYUNDAI_IONIQ_9], expected_ioniq9)
    self.assertEqual(FW_VERSIONS[CAR.HYUNDAI_NEXO_1ST_GEN], expected_nexo)

  def test_new_rows_in_no_other_platform(self):
    new = {IONIQ9_CAMERA_NEW, NEXO_CAMERA_NEW, NEXO_EPS_NEW}
    for platform, fws in FW_VERSIONS.items():
      if platform in (CAR.HYUNDAI_IONIQ_9, CAR.HYUNDAI_NEXO_1ST_GEN):
        continue
      with self.subTest(platform=platform):
        self.assertFalse(new & {fw for rows in fws.values() for fw in rows})

  def test_exact_match(self):
    # the new camera with the IONIQ 9 radar (with or without the ADAS ECU): the IONIQ 9, exactly
    for adas in (False, True):
      versions = {RADAR: IONIQ9[RADAR][0], CAMERA: IONIQ9_CAMERA_NEW}
      if adas:
        versions[ADAS] = IONIQ9[ADAS][0]
      self.assertEqual(match(versions), (True, {"HYUNDAI_IONIQ_9"}), adas)
    # every NEXO camera x MDPS row pair, old or new: the NEXO, exactly
    for camera, eps in itertools.product(NEXO[CAMERA] + [NEXO_CAMERA_NEW], NEXO[EPS] + [NEXO_EPS_NEW]):
      with self.subTest(camera=camera, eps=eps):
        self.assertEqual(match({**first(NEXO), CAMERA: camera, EPS: eps}), (True, {"HYUNDAI_NEXO_1ST_GEN"}))

  def test_old_rows_match_as_before(self):
    self.assertEqual(match(first(IONIQ9)), (True, {"HYUNDAI_IONIQ_9"}))
    self.assertEqual(match(first(NEXO)), (True, {"HYUNDAI_NEXO_1ST_GEN"}))

  def test_fuzzy_camera_date_range(self):
    # the camera date range of each platform now runs from the old row's date to the new one's (match_fw_to_car_fuzzy):
    # a camera in between matches fuzzily, outside it nothing (match_fw_to_car gives (True, set()) for no match)
    for date, expected in ((b'241006', (True, set())), (b'241007', (False, {"HYUNDAI_IONIQ_9"})),
                           (b'241120', (False, {"HYUNDAI_IONIQ_9"})), (b'250103', (False, {"HYUNDAI_IONIQ_9"})),
                           (b'250104', (True, set()))):
      camera = b'\xf1\x00ME  MFC  AT KOR LHD 1.00 1.09 99211-GO000 ' + date
      with self.subTest(platform="IONIQ 9", date=date):
        self.assertEqual(match({RADAR: IONIQ9[RADAR][0], CAMERA: camera}), expected)
    for date, expected in ((b'201217', (True, set())), (b'210601', (False, {"HYUNDAI_NEXO_1ST_GEN"})),
                           (b'220405', (False, {"HYUNDAI_NEXO_1ST_GEN"})), (b'220406', (True, set()))):
      camera = b'\xf1\x00FE  MFC  AT KOR LHD 1.00 1.09 99211-M5100 ' + date
      with self.subTest(platform="NEXO", date=date):
        self.assertEqual(match({**first(NEXO), CAMERA: camera}), expected)


if __name__ == "__main__":
  unittest.main()
