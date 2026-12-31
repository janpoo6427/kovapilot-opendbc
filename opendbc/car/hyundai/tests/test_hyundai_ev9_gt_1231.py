"""KOVA kova_ev9gt_1231: the Kia EV9 GT firmware rows (janpoo 2026-12-31 15:24, message 1588080282752258100).

janpoo gave the GT values as text (fwdRadar 99110-DO700 1.00 1.04; fwdCamera 99211-DO700 241223 1.00 1.02 MV MFC AT KOR LHD).
Each row copies the bytes of a row in the same KIA_EV9 list and changes one value (radar 1.00 1.02 99110-DO700: 1.02 -> 1.04;
camera janpoo's 2026-12-16 KOR 99211-DO100 241223: DO100 -> DO700), so the spaces are those rows' spaces - the original bytes
are not known, and no EV9 GT drive has been seen. The fuzzy results below were measured on these rows (2026-12-31) and pinned.
KOVA: EV9 GT 펌웨어 두 줄(장푸님 12/31 15:24 글자) — 같은 칸 줄을 복사해 값 한 곳만 바꿈(공백은 그 줄 꼴, 원문 바이트 미확인).
카메라 끝에 공백이 붙으면 날짜를 못 읽어 아무 차 아님(잰 값). GT 차 기록 0 — 차에서 미확인.
"""
import unittest

from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu
EV9_NAME = "KIA_EV9"
RADAR = (Ecu.fwdRadar, 0x7d0, None)
CAMERA = (Ecu.fwdCamera, 0x7c4, None)
# the rows the GT rows copy (in the KIA_EV9 lists before kova_ev9gt_1231)
RADAR_102_DO700 = b'\xf1\x00MV__ RDR -----      1.00 1.02 99110-DO700         '
JANPOO_RADAR = b'\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO000         '
JANPOO_CAMERA = b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.02 99211-DO100 241223'
GT_RADAR = b'\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO700         '
GT_CAMERA = b'\xf1\x00MV  MFC  AT KOR LHD 1.00 1.02 99211-DO700 241223'
NO_CAR = (True, set())


def fw(radar=None, camera=None):
  car_fw = []
  if radar is not None:
    car_fw.append(CarParams.CarFw(ecu=Ecu.fwdRadar, address=0x7d0, subAddress=0, fwVersion=radar, brand="hyundai"))
  if camera is not None:
    car_fw.append(CarParams.CarFw(ecu=Ecu.fwdCamera, address=0x7c4, subAddress=0, fwVersion=camera, brand="hyundai"))
  return car_fw


def match(radar, camera, allow_fuzzy=True):
  return match_fw_to_car(fw(radar, camera), "", allow_fuzzy=allow_fuzzy, log=False)


class TestKiaEV9GT(unittest.TestCase):
  def test_rows_copy_a_row_of_the_list_with_one_value_changed(self):
    for gt, src, old, new in ((GT_RADAR, RADAR_102_DO700, b'1.02', b'1.04'), (GT_CAMERA, JANPOO_CAMERA, b'DO100', b'DO700')):
      with self.subTest(gt=gt):
        self.assertEqual(src.replace(old, new, 1), gt)
        self.assertEqual(len(gt), len(src))
        self.assertEqual(sum(a != b for a, b in zip(gt, src, strict=True)), 1)
    # last in each KIA_EV9 list, once, next to the rows they copy; no other car has them
    rows = FW_VERSIONS[CAR.KIA_EV9]
    self.assertEqual((rows[RADAR][-1], rows[CAMERA][-1]), (GT_RADAR, GT_CAMERA))
    self.assertEqual((rows[RADAR].count(GT_RADAR), rows[CAMERA].count(GT_CAMERA)), (1, 1))
    self.assertIn(RADAR_102_DO700, rows[RADAR])
    self.assertIn(JANPOO_CAMERA, rows[CAMERA])
    for car, fws in FW_VERSIONS.items():
      if car != CAR.KIA_EV9:
        for versions in fws.values():
          self.assertNotIn(GT_RADAR, versions, car)
          self.assertNotIn(GT_CAMERA, versions, car)

  def test_gt_pair_is_an_exact_ev9_only(self):
    self.assertEqual(match(GT_RADAR, GT_CAMERA, allow_fuzzy=False), (True, {EV9_NAME}))
    self.assertEqual(match(GT_RADAR, GT_CAMERA), (True, {EV9_NAME}))

  def test_janpoo_pair_is_still_an_exact_ev9(self):
    self.assertEqual(match(JANPOO_RADAR, JANPOO_CAMERA, allow_fuzzy=False), (True, {EV9_NAME}))
    self.assertEqual(match(JANPOO_RADAR, JANPOO_CAMERA), (True, {EV9_NAME}))

  def test_gt_pair_with_other_trailing_spaces(self):
    # radar with fewer or more trailing spaces: no exact match, the Hyundai fuzzy match (platform code MV, part DO700, camera
    # date 241223 inside 2023-04-19..2024-12-23) finds the EV9 (measured)
    for radar in (GT_RADAR.rstrip(), GT_RADAR[:-1], GT_RADAR + b' '):
      with self.subTest(radar=radar):
        self.assertEqual(match(radar, GT_CAMERA, allow_fuzzy=False), NO_CAR)
        self.assertEqual(match(radar, GT_CAMERA), (False, {EV9_NAME}))
    # camera with trailing spaces: the Hyundai date pattern wants the date at the end, so no date and no car (measured)
    for camera in (GT_CAMERA + b' ', GT_CAMERA + b'         '):
      for radar in (GT_RADAR, GT_RADAR.rstrip()):
        with self.subTest(radar=radar, camera=camera):
          self.assertEqual(match(radar, camera), NO_CAR)

  def test_camera_date_or_part_outside_the_rows_is_no_car(self):
    for camera in (GT_CAMERA.replace(b'241223', b'241224'),  # after the newest camera date
                   GT_CAMERA.replace(b'DO700', b'DO200')):  # a part number no EV9 row has
      for radar in (GT_RADAR, GT_RADAR.rstrip()):
        with self.subTest(radar=radar, camera=camera):
          self.assertEqual(match(radar, camera), NO_CAR)


if __name__ == "__main__":
  unittest.main()
