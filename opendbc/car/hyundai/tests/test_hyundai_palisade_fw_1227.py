"""KOVA kova_palifw_1227 (janpoo 2026-12-27 16:24:06 'master-jh에 추가해서 수정하고 반영해줘'): the Hyundai Palisade KOR camera row.

janpoo's Palisade (openpilot-log-2026-12-27.txt, its CarParamsPersistent carFw) answers the front camera
'LX2 MFC  AT KOR LHD 1.00 1.05 99211-S8100 190909' (after 0xf1 0x00). The radar and the steering answers were in the Palisade lists, this
camera answer was not, so the exact fingerprint failed and only the Hyundai fuzzy rule (platform code, part number, camera date)
gave HYUNDAI_PALISADE. The row is added at the end of the Palisade camera list as it is; the fuzzy rule is not changed.
- the row is in the Palisade camera list once (and in no other car's lists)
- the 10 recorded answers give the exact match HYUNDAI_PALISADE, also when fuzzy matching is allowed (exact matching goes first)
- the same answers with a made-up camera version (not a recorded answer: same part number and date) give no exact match and the
  fuzzy HYUNDAI_PALISADE, as before the row (the fuzzy rule as it was)
The record keeps ECU, address and answer, not the logging flag: it is set as the query code sets it (fw_versions: the request's
logging, or an extra ECU such as the cluster 0x7c6; values.FW_QUERY_CONFIG: the 0xf18b and 0xf110 requests log, 0xf100 does not),
and the cluster's 0xf100 answer is checked with both flags.
KOVA: 장푸님 팰리세이드 국내 전방 카메라 FW 한 줄 — 목록에 꼭 한 번 · 기록 답 10개로 정확 일치 PALISADE · 만든 값이면 정확 없음·대략은 그대로.
"""
import unittest

from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu
PALISADE = "HYUNDAI_PALISADE"
CAMERA = (Ecu.fwdCamera, 0x7c4, None)
# janpoo's Palisade camera answer, as recorded (two spaces after MFC)
JANPOO_CAMERA = b'\xf1\x00LX2 MFC  AT KOR LHD 1.00 1.05 99211-S8100 190909'
# made-up (not a recorded answer): another software version with the same part number and date, inside the fuzzy range
MADE_UP_CAMERA = b'\xf1\x00LX2 MFC  AT KOR LHD 1.00 1.06 99211-S8100 190909'

# CarParamsPersistent carFw of janpoo's Palisade (openpilot-log-2026-12-27.txt), in the recorded order: (ecu, address, answer)
JANPOO_FW = (
  ("combinationMeter", 0x7c6, b'\xf1\x00921'),
  ("fwdRadar", 0x7d0, b'\xf1\x00LX2_ SCC FHCUP      1.00 1.04 99110-S8100         '),
  ("fwdCamera", 0x7c4, b'\xf1\x00LX2 MFC  AT KOR LHD 1.00 1.05 99211-S8100 190909'),
  ("eps", 0x7d4, b'\xf1\x00LX2 MDPS R 1.00 1.02 56370-S8300 9318'),
  ("fwdRadar", 0x7d0, b'\xf1\x00LX2_ SCC FHCUP      1.00 1.04 99110-S8100         '),
  ("fwdCamera", 0x7c4, b'\xf1\x00LX2 MFC  AT KOR LHD 1.00 1.05 99211-S8100 190909'),
  ("fwdRadar", 0x7d0, b'\xf1\x8b  \x04\x01'),
  ("combinationMeter", 0x7c6, b'\xf1\x8b !\x04!'),
  ("eps", 0x7d4, b'\xf1\x8b\x00\x00\x00\x00'),
  ("fwdRadar", 0x7d0, b'\xf1\x10\x1f\xcf\x00\x00'),
)


def answer_logging(ecu, answer, cluster_logging):
  if answer[:2] in (b'\xf1\x8b', b'\xf1\x10'):  # manufacturing date and alt description requests: logging=True
    return True
  return cluster_logging if ecu == "combinationMeter" else False


def car_fw(camera=None, cluster_logging=True):
  out = []
  for ecu, address, answer in JANPOO_FW:
    if camera is not None and ecu == "fwdCamera":
      answer = camera
    out.append(CarParams.CarFw(ecu=getattr(Ecu, ecu), address=address, subAddress=0, fwVersion=answer, brand="hyundai",
                               logging=answer_logging(ecu, answer, cluster_logging)))
  return out


class TestPalisadeKorCamera(unittest.TestCase):
  def test_row_in_the_palisade_camera_list_once(self):
    self.assertEqual(FW_VERSIONS[CAR.HYUNDAI_PALISADE][CAMERA].count(JANPOO_CAMERA), 1)
    for platform, fws in FW_VERSIONS.items():
      if platform != CAR.HYUNDAI_PALISADE:
        for ecu, versions in fws.items():
          with self.subTest(platform=platform, ecu=ecu):
            self.assertNotIn(JANPOO_CAMERA, versions)

  def test_recorded_answers_exact_match(self):
    for cluster_logging in (True, False):
      with self.subTest(cluster_logging=cluster_logging):
        self.assertEqual(match_fw_to_car(car_fw(cluster_logging=cluster_logging), "", allow_fuzzy=False, log=False),
                         (True, {PALISADE}))

  def test_recorded_answers_exact_first_with_fuzzy_allowed(self):
    for cluster_logging in (True, False):
      with self.subTest(cluster_logging=cluster_logging):
        self.assertEqual(match_fw_to_car(car_fw(cluster_logging=cluster_logging), "", log=False), (True, {PALISADE}))

  def test_made_up_camera_version_stays_fuzzy(self):
    self.assertNotIn(MADE_UP_CAMERA, FW_VERSIONS[CAR.HYUNDAI_PALISADE][CAMERA])
    for cluster_logging in (True, False):
      fws = car_fw(camera=MADE_UP_CAMERA, cluster_logging=cluster_logging)
      with self.subTest(cluster_logging=cluster_logging):
        self.assertEqual(match_fw_to_car(fws, "", allow_fuzzy=False, log=False), (True, set()))
        self.assertEqual(match_fw_to_car(fws, "", log=False), (False, {PALISADE}))


if __name__ == "__main__":
  unittest.main()
