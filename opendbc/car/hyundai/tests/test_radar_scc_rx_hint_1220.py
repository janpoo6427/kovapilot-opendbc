"""KOVA kova_seltos_buscache_1220 (janpoo 2026-12-20 17:22 '설정이나 vin 없이 각 버스를 읽어', 17:54 '확인되면 저장하고 다음
시동때도 써서 오류없이 시동되게 해야지. 만약 차량이 바꼈거나 재설치해서 CAN 오류가 난다면 다시 체크하면되고'): a Seltos's kept moved
result that cannot be bound to the start's vehicle (a VIN unknown) goes on as the receive path only (radar_scc_moved.py SccRxHint).

- kept_for_start: this vehicle's result as before; a clean moved result of the same car with a VIN unknown (at this start or
  at the measured one) = SccRxHint; two known VINs that differ, a stock result, an unclean window, another car = False as before.
- CarParams: with the hint only flags + CAMERA_SCC and panda param + 8 differ from the same start without it, the setting off
  or on (openpilot longitudinal rests, no LONG, alphaLongitudinalAvailable as without it); no FCA11 in the fingerprint, another
  car or another hint type: the same bytes as without it.
- sends and init: no radar disable, no SCC/FCA/radar/tester frames while comma is engaged and asks to brake; the cruise read on
  bus 2; panda with param 8 refuses an accel SCC12, forwards the stock SCC12/FCA11 to the car, blocks comma's LKAS11 copy only.
KOVA: VIN 모를 때 셀토스 개조 확인값 = 수신 경로만(카메라 SCC 비트·판다 param 8), 종방향·권한·보내는 것 그대로.
"""
import itertools
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import interface as hyundai_interface
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_scc_moved import (BOUND_CARS, RX_HINT_CARS, RadarSccKept, SccRxHint, apply_scc_rx_hint, kept_for_start,
                                                 radar_scc_longitudinal_rests)
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import FINGERPRINTS, params
from opendbc.car.hyundai.tests.test_radar_scc_seltos_1220 import (CAM, FCA_TX, FRT_RADAR11, LONG, SCC_TX, SELTOS, UDS, VIN_A, VIN_B,
                                                                  diff_fields, drive, frames, run_get_car)
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
from opendbc.car.vin import VIN_UNKNOWN
from opendbc.safety.tests.libsafety import libsafety_py

SafetyModel = structs.CarParams.SafetyModel
CLU11 = 0x4F1


def kept(vin=VIN_UNKNOWN, moved=True, rx_clean=True, car=SELTOS):
  return RadarSccKept(car, vin, moved, rx_clean=rx_clean)


def hint_cp(alpha_long, fp_name="fca_bus2", vin=VIN_UNKNOWN, value=None):
  """A Seltos start through get_car with a VIN unknown and the clean moved record kovapilot passes."""
  return run_get_car(SELTOS, vin, FINGERPRINTS[fp_name], alpha_long, kova_radar_scc_moved=kept() if value is None else value)


class TestKeptForStart(unittest.TestCase):
  def test_premise(self):
    self.assertEqual(RX_HINT_CARS, {SELTOS})
    self.assertEqual(BOUND_CARS, {SELTOS})
    # rx_clean is no part of the kept value (what card passes compares as before)
    self.assertEqual(kept(VIN_A), RadarSccKept(SELTOS, VIN_A, True))
    self.assertEqual(hash(kept(VIN_A)), hash(RadarSccKept(SELTOS, VIN_A, True)))
    self.assertFalse(RadarSccKept(SELTOS, VIN_UNKNOWN, True).rx_clean)

  def test_table(self):
    for kept_vin, start_vin, moved, rx_clean in itertools.product((VIN_A, VIN_UNKNOWN, ""), (VIN_A, VIN_B, VIN_UNKNOWN, "", None),
                                                                 (True, False), (True, False)):
      value = kept(kept_vin, moved, rx_clean)
      got = kept_for_start(value, SELTOS, start_vin)
      with self.subTest(kept_vin=kept_vin, start_vin=start_vin, moved=moved, rx_clean=rx_clean):
        # KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해'): the values are tables now: two equal known ones are this
        # vehicle (VIN_UNKNOWN too), every other clean moved one is the receive hint (no VIN condition).
        # was: only VIN_A/VIN_A this vehicle's, VIN_A/VIN_B False
        if kept_vin == start_vin and kept_vin:
          self.assertIs(got, value)  # this vehicle's result: as before
        elif moved and rx_clean:
          self.assertEqual(got, SccRxHint(SELTOS))  # not this vehicle's: the receive path only
        else:
          self.assertIs(got, False)  # as before: no check of this vehicle
    # another car's start, another car's record, the 12/07 values: as before
    for candidate in ("KIA_SORENTO", "HYUNDAI_SONATA", "MOCK"):
      self.assertIs(kept_for_start(kept(), candidate, VIN_UNKNOWN), False)
    self.assertIs(kept_for_start(kept(car="KIA_SORENTO"), "KIA_SORENTO", VIN_UNKNOWN), False)
    for value in (True, False, None):
      self.assertIs(kept_for_start(value, SELTOS, VIN_UNKNOWN), value)


class TestReceivePathOnly(unittest.TestCase):
  def test_only_the_camera_scc_bit_and_param_8(self):
    for alpha_long, vin in itertools.product((False, True), (VIN_UNKNOWN, VIN_A)):
      with self.subTest(alpha_long=alpha_long, vin=vin):
        none = run_get_car(SELTOS, vin, FINGERPRINTS["fca_bus2"], alpha_long)
        cp = hint_cp(alpha_long, vin=vin)
        self.assertEqual(diff_fields(none, cp), {"flags", "safetyConfigs"})
        self.assertEqual(cp.flags, none.flags | HyundaiFlags.CAMERA_SCC.value)
        self.assertFalse(none.flags & HyundaiFlags.CAMERA_SCC)
        self.assertEqual(len(cp.safetyConfigs), 1)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, SafetyModel.hyundai)
        self.assertEqual(cp.safetyConfigs[0].safetyParam, none.safetyConfigs[0].safetyParam | CAM)
        self.assertFalse(cp.safetyConfigs[0].safetyParam & LONG)
        self.assertFalse(cp.openpilotLongitudinalControl)
        self.assertTrue(cp.pcmCruise)
        self.assertEqual(cp.alphaLongitudinalAvailable, none.alphaLongitudinalAvailable)

  def test_no_hint_where_it_cannot_be_taken(self):
    for alpha_long in (False, True):
      # no FCA11 in the fingerprint (no camera SCC path for it): the same bytes as without
      self.assertEqual(hint_cp(alpha_long, "no_fca").to_bytes(), run_get_car(SELTOS, VIN_UNKNOWN, FINGERPRINTS["no_fca"], alpha_long).to_bytes())
      # KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해'): two known VINs that differ change nothing now (no VIN
      # condition): the receive path, as with a VIN unknown. was: the bytes without it (another vehicle)
      self.assertEqual(hint_cp(alpha_long, vin=VIN_B, value=kept(VIN_A)).to_bytes(),
                       hint_cp(alpha_long, vin=VIN_B).to_bytes())
      # an unclean window or a stock record: as before
      for value in (kept(rx_clean=False), kept(moved=False)):
        self.assertEqual(hint_cp(alpha_long, value=value).to_bytes(),
                         run_get_car(SELTOS, VIN_UNKNOWN, FINGERPRINTS["fca_bus2"], alpha_long).to_bytes())

  def test_a_hint_changes_no_other_car(self):
    for platform, fp_name, alpha_long in itertools.product(sorted(map(str, CAR)), ("fca_bus2", "canfd_angle"), (False, True)):
      if platform == SELTOS:
        continue
      with self.subTest(platform=platform, fp=fp_name, alpha_long=alpha_long):
        none = params(platform, FINGERPRINTS[fp_name], alpha_long, False)
        for value in (SccRxHint(SELTOS), SccRxHint(platform)):
          self.assertEqual(params(platform, FINGERPRINTS[fp_name], alpha_long, False, kova_radar_scc_moved=value).to_bytes(), none.to_bytes())

  def test_apply_takes_only_its_own_hint(self):
    def base():
      return params(CAR.KIA_SELTOS, FINGERPRINTS["fca_bus2"], False, False)
    flags = base().flags
    for value in (True, False, None, kept(), SccRxHint("KIA_SORENTO")):
      ret = base()
      self.assertFalse(apply_scc_rx_hint(ret, value))
      self.assertEqual(ret.flags, flags)
    ret = base()
    self.assertTrue(apply_scc_rx_hint(ret, SccRxHint(SELTOS)))
    self.assertEqual(ret.flags, flags | HyundaiFlags.CAMERA_SCC.value)
    self.assertTrue(radar_scc_longitudinal_rests(base(), SccRxHint(SELTOS)))
    sonata = params(CAR.HYUNDAI_SONATA, FINGERPRINTS["fca_bus2"], True, False)
    self.assertFalse(radar_scc_longitudinal_rests(sonata, SccRxHint(SELTOS)))  # another car's hint changes nothing


class TestHintSendsAndPanda(unittest.TestCase):
  def test_no_radar_disable_and_no_cruise_sends(self):
    for alpha_long in (False, True):
      CP = hint_cp(alpha_long)
      with self.subTest(alpha_long=alpha_long):
        with mock.patch.object(hyundai_interface, "disable_ecu") as disable:
          CarInterface.init(CP, lambda *a, **k: [], lambda msgs: None)
          CarInterface.deinit(CP, lambda *a, **k: [], lambda msgs: None)
        self.assertEqual(disable.call_count, 0)
        sent, _ = drive(CP, bus_scc=2)
        sent_addrs = {a for a, _, _ in sent}
        self.assertFalse(sent_addrs & (SCC_TX | FCA_TX | {FRT_RADAR11, UDS}), sent_addrs)
        self.assertTrue(all(b == 2 for a, _, b in sent if a == CLU11))  # button copies go where the moved SCC is
        # the stock cruise is read on bus 2 only (a radar on bus 0 is not read: the CAN error of a wrong hint)
        packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
        for bus, expected in ((2, True), (0, False)):
          CI = CarInterface(CP)
          cs = [CI.update([(i * 10_000_000, frames(packer, bus, i, accmode=1))]) for i in range(150)]
          self.assertEqual(cs[-1].cruiseState.enabled, expected, bus)

  def test_panda_param_8_refuses_accel_and_forwards_the_stock_radar(self):
    safety = libsafety_py.libsafety
    for alpha_long in (False, True):
      cfg = hint_cp(alpha_long).safetyConfigs[0]
      with self.subTest(alpha_long=alpha_long):
        self.assertEqual(safety.set_safety_hooks(SafetyModel.hyundai, cfg.safetyParam), 0)
        safety.init_tests()
        safety.set_controls_allowed(True)
        packer = CANPacker(DBC[CAR.KIA_SELTOS][Bus.pt])
        for bus in (0, 2):
          accel = packer.make_can_msg("SCC12", bus, {"aReqRaw": -1.5, "aReqValue": -1.5})
          self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(accel[0], accel[2], accel[1])))
        for addr in sorted(SCC_TX | FCA_TX | {FRT_RADAR11}):
          self.assertEqual(safety.safety_fwd_hook(2, addr), 0)
        self.assertEqual(safety.safety_fwd_hook(2, 0x340), -1)
        self.assertEqual(safety.safety_fwd_hook(0, 0x420), 2)


if __name__ == "__main__":
  unittest.main()
