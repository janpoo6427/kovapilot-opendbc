"""KOVA kova_k8prep_1204: the Kia K8 hybrid (KIA_K8_HEV_1ST_GEN, the car carrot registers), janpoo 2026-12-04 19:54/19:57.

The K8 differs from the other CAN-FD cars only in its CAN; the feature computation stays the same, and no other car changes:
- hybrid powertrain from 0xFA or, on this platform only, 0x105 (panda then reads the gas pedal from 0x105, HYBRID_GAS)
- stock cruise only: openpilot longitudinal is not offered (it would disable the ADAS ECU 0x730 with the stock AEB/FCW)
- an angle steering K8 (camera LFA_ALT 0xCB) that the angle steering profile does not take is dashcam only

KOVA: K8 하이브리드(carrot 등록 차)는 CAN만 다르고 기능 연산은 같으며 다른 차는 안 바뀐다. 0xFA 또는(이 차에서만) 0x105면
하이브리드, 순정 크루즈만(콤마 종방향 없음), 카메라 버스 0xCB가 있는데 각도 프로필이 안 맞으면 대시캠.
The fingerprint fixture is the first 10 s of CAN of the public CI route 78ad5150de133637/2023-09-13--16-15-57 (routes.py).
"""
import copy
import json
import unittest
from pathlib import Path

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.structs import CarParams

FIXTURE = Path(__file__).with_name("k8_hev_ci_1204_fingerprint.json")
K8 = CAR.KIA_K8_HEV_1ST_GEN
LKA = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG
LKA_HYBRID = LKA | HyundaiSafetyFlags.HYBRID_GAS  # 18


def load_ci():
  data = json.loads(FIXTURE.read_text())
  fingerprint = gen_empty_fingerprint()
  for bus, msgs in data["fingerprint"].items():
    fingerprint[int(bus)] = {int(addr, 16): length for addr, length in msgs.items()}
  car_fw = [CarParams.CarFw(ecu=getattr(CarParams.Ecu, ecu), address=int(addr, 16), subAddress=sub, fwVersion=bytes.fromhex(version),
                            brand="hyundai") for ecu, addr, sub, version in data["carFw"]]
  return fingerprint, car_fw


def get_params(platform, fingerprint, car_fw, alpha_long=False, is_release=False):
  return CarInterface.get_params(str(platform), fingerprint, car_fw, alpha_long, is_release, False)


def safety(CP):
  return [(CP_cfg.safetyModel, CP_cfg.safetyParam) for CP_cfg in CP.safetyConfigs]


class TestHyundaiK8Hybrid(unittest.TestCase):
  def test_ci_fingerprint_is_lka_torque_hybrid_on_stock_cruise(self):
    fingerprint, car_fw = load_ci()
    assert CarParams.Ecu.adas in [fw.ecu for fw in car_fw]  # the ADAS ECU answers: longitudinal would disable it
    for alpha_long in (False, True):
      for is_release in (False, True):
        CP = get_params(K8, fingerprint, car_fw, alpha_long, is_release)
        assert CP.carFingerprint == K8
        for flag in (HyundaiFlags.CANFD, HyundaiFlags.CANFD_LKA_STEER_MSG, HyundaiFlags.HYBRID, HyundaiFlags.HAS_BSM):
          assert CP.flags & flag, flag
        assert not (CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING or CP.flags & (HyundaiFlags.EV | HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))
        assert CP.steerControlType == CarParams.SteerControlType.torque
        assert not CP.dashcamOnly
        assert safety(CP) == [(CarParams.SafetyModel.hyundaiCanfd, LKA_HYBRID)]
        assert not CP.alphaLongitudinalAvailable
        assert not CP.openpilotLongitudinalControl
        assert CP.pcmCruise

  def test_hybrid_from_0xfa_or_0x105(self):
    fingerprint, car_fw = load_ci()
    ecan = CanBus(None, fingerprint, True).ECAN
    assert 0xFA in fingerprint[ecan] and 0x105 in fingerprint[ecan]  # the CI car sends both
    for drop, hybrid in (((), True), ((0x105,), True), ((0xFA,), True), ((0xFA, 0x105), False)):
      fp = copy.deepcopy(fingerprint)
      for addr in drop:
        fp[ecan].pop(addr)
      CP = get_params(K8, fp, car_fw)
      assert bool(CP.flags & HyundaiFlags.HYBRID) == hybrid, drop
      assert safety(CP) == [(CarParams.SafetyModel.hyundaiCanfd, LKA_HYBRID if hybrid else LKA)], drop

  def test_angle_camera_frame_without_the_angle_profile_is_dashcam(self):
    fingerprint, car_fw = load_ci()
    for lka in (True, False):
      fp = copy.deepcopy(fingerprint)
      if not lka:
        for bus in (0, 2):
          fp[bus].pop(0x50)
      fp[CanBus(None, fp).CAM][0xCB] = 24
      for alpha_long in (False, True):
        CP = get_params(K8, fp, car_fw, alpha_long)
        assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
        assert CP.dashcamOnly, lka
        assert safety(CP) == [(CarParams.SafetyModel.noOutput, 0)], lka
        assert not CP.alphaLongitudinalAvailable and not CP.openpilotLongitudinalControl and CP.pcmCruise

  def test_lfa_alt_elsewhere_keeps_the_torque_path(self):
    # only the camera bus counts (a 0xCB frame on the E-CAN is not taken as the camera's angle command here)
    fingerprint, car_fw = load_ci()
    fp = copy.deepcopy(fingerprint)
    fp[CanBus(None, fp, True).ECAN][0xCB] = 24
    CP = get_params(K8, fp, car_fw)
    assert not CP.dashcamOnly
    assert safety(CP) == [(CarParams.SafetyModel.hyundaiCanfd, LKA_HYBRID)]

  def test_other_canfd_platforms_unchanged(self):
    fingerprint, car_fw = load_ci()
    ecan = CanBus(None, fingerprint, True).ECAN
    only_105 = copy.deepcopy(fingerprint)
    only_105[ecan].pop(0xFA)
    with_cb = copy.deepcopy(fingerprint)
    with_cb[CanBus(None, with_cb).CAM][0xCB] = 24
    adas_fw = [CarParams.CarFw(ecu=CarParams.Ecu.adas, address=0x730, subAddress=0, fwVersion=b"ADAS", brand="hyundai")]
    checked = 0
    for platform in CAR:
      if platform == K8 or not platform.config.flags & HyundaiFlags.CANFD:
        continue
      checked += 1
      # 0x105 alone stays not hybrid (only 0xFA counts)
      assert not get_params(platform, only_105, []).flags & HyundaiFlags.HYBRID, platform
      assert get_params(platform, fingerprint, []).flags & HyundaiFlags.HYBRID, platform
      # a camera LFA_ALT frame without the angle profile changes nothing
      for alpha_long in (False, True):
        assert get_params(platform, with_cb, adas_fw, alpha_long).to_bytes() == \
               get_params(platform, fingerprint, adas_fw, alpha_long).to_bytes(), platform
      # openpilot longitudinal stays offered as before on LKA steering cars with an ADAS ECU
      CP = get_params(platform, fingerprint, adas_fw, True)
      offered = not CP.flags & HyundaiFlags.CANFD_NO_RADAR_DISABLE
      assert CP.alphaLongitudinalAvailable == offered, platform
      assert CP.openpilotLongitudinalControl == offered, platform
      assert bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG) == offered, platform
    assert checked >= 10  # 19 other CAN-FD platforms on 2026-12-04


if __name__ == "__main__":
  unittest.main()
