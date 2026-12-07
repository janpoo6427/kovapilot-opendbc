"""KOVA kova_sorentolongimpl_1207 (janpoo 2026-12-07 12:59:21, 14:04:50 '1. A 2. A 3. A', 15:11:13 '나'): a radar rewired to the
camera side of the harness (radar_scc_moved.py). kovapilot passes the check result to get_car (kova_radar_scc_moved); only a
CAN car comma keeps from longitudinal (UNSUPPORTED_LONGITUDINAL, not LEGACY) with FCA11 (USE_FCA) changes, to comma's camera
SCC path (CAMERA_SCC, panda safety param 8, + LONG with openpilot longitudinal) with openpilot longitudinal offered. Every
other car, with or without the result, and every car without it, has the same CarParams bytes as before. With openpilot
longitudinal, SCC11 or FCA11 on bus 2 missing for more than 0.5 s is a cruise fault (accFaulted, decision 2 A).
KOVA: 레이더 개조 확인값을 받는 차는 범위 A + FCA11 차뿐(카메라 SCC 길·param 8·종방향 내놓음), 나머지·확인값 없음은 CarParams 바이트 같음.
옮긴 레이더 SCC11·FCA11이 0.5초 넘게 없으면 accFaulted.
"""
import copy
import itertools
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car import car_helpers
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_scc_moved import (RADAR_SIGNAL_LOST_NS, radar_scc_check_candidate, radar_scc_move_candidate,
                                                 radar_scc_moved)
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

SafetyModel = structs.CarParams.SafetyModel
CHANGED_FIELDS = {"flags", "safetyConfigs", "alphaLongitudinalAvailable", "openpilotLongitudinalControl", "pcmCruise"}
# the CAN cars comma keeps from longitudinal (values.py UNSUPPORTED_LONGITUDINAL, none LEGACY or CAN-FD)
RANGE_A = {str(p) for p in CAR if p.config.flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL and
           not p.config.flags & (HyundaiFlags.LEGACY | HyundaiFlags.CANFD)}
CAN_MSGS = (0x260, 0x371, 0x386, 0x394, 0x420, 0x421, 0x4F1, 0x50A, 0x58B, 0x391, 0x251, 0x340)


def can_fingerprint(fca_buses=(0,), joined=False):
  """A CAN Hyundai fingerprint: the radar frames on bus 0 (stock wiring) or on both buses (the joined buses of the
  fingerprint, elm327), FCA11 0x38D on fca_buses."""
  fp = gen_empty_fingerprint()
  for addr in CAN_MSGS:
    fp[0][addr] = 8
    if joined:
      fp[2][addr] = 8
  fp[2][0x340] = 8
  fp[2][0x485] = 4
  fp[1][0x500] = 8
  for bus in fca_buses:
    fp[bus][0x38D] = 8
  return fp


FINGERPRINTS = {
  "fca_bus0": can_fingerprint((0,)),
  "fca_bus2": can_fingerprint((2,)),
  "fca_joined": can_fingerprint((0, 2), joined=True),
  "no_fca": can_fingerprint(()),
  "empty": gen_empty_fingerprint(),
  "canfd_angle": angle_fingerprint(),
}


def params(platform, fp, alpha_long, is_release, **kw):
  return CarInterface.get_params(str(platform), copy.deepcopy(fp), [], alpha_long, is_release, False, **kw)


class TestRadarSccMovedCarParams(unittest.TestCase):
  def test_range_a_is_the_five_unsupported_can_cars(self):
    # the cars decision 1 A takes; none of them has CAMERA_SCC, LEGACY or CAN-FD statically
    self.assertEqual(RANGE_A, {"HYUNDAI_SONATA_LF", "KIA_NIRO_PHEV", "KIA_OPTIMA_G4_FL", "KIA_OPTIMA_H_G4_FL", "KIA_SORENTO"})

  def test_no_platform_is_camera_scc_and_unsupported_longitudinal(self):
    # so radar_scc_moved(flags) (carstate's watch, kovapilot's check) is the kova path only
    for platform in CAR:
      flags = int(platform.config.flags)
      with self.subTest(platform=str(platform)):
        self.assertFalse(flags & HyundaiFlags.CAMERA_SCC and flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL)
        self.assertFalse(radar_scc_moved(flags))

  def test_only_range_a_with_fca11_changes(self):
    changed = set()
    for platform, (fp_name, fp), alpha_long, is_release in itertools.product(sorted(CAR, key=str), FINGERPRINTS.items(),
                                                                             (False, True), (False, True)):
      with self.subTest(platform=str(platform), fp=fp_name, alpha_long=alpha_long, is_release=is_release):
        base = params(platform, fp, alpha_long, is_release)
        off = params(platform, fp, alpha_long, is_release, kova_radar_scc_moved=False)
        on = params(platform, fp, alpha_long, is_release, kova_radar_scc_moved=True)
        base_b = base.to_bytes()
        self.assertEqual(off.to_bytes(), base_b)
        self.assertFalse(radar_scc_moved(base.flags))
        expected = str(platform) in RANGE_A and bool(base.flags & HyundaiFlags.USE_FCA)
        self.assertEqual(radar_scc_move_candidate(base.flags), expected)
        if not expected:
          self.assertEqual(on.to_bytes(), base_b)
          continue
        changed.add((str(platform), fp_name))
        a, b = on.to_dict(), base.to_dict()
        self.assertLessEqual({k for k in set(a) | set(b) if a.get(k) != b.get(k)}, CHANGED_FIELDS)
        self.assertEqual(on.flags, base.flags | HyundaiFlags.CAMERA_SCC)
        self.assertTrue(radar_scc_moved(on.flags) and radar_scc_check_candidate(on.flags))
        long_flag = HyundaiSafetyFlags.LONG if alpha_long else 0
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in on.safetyConfigs],
                         [(SafetyModel.hyundai, base.safetyConfigs[0].safetyParam | HyundaiSafetyFlags.CAMERA_SCC | long_flag)])
        self.assertTrue(on.alphaLongitudinalAvailable)
        self.assertEqual(on.openpilotLongitudinalControl, alpha_long)
        self.assertEqual(on.pcmCruise, not alpha_long)
    # the five cars, each only with an FCA11 fingerprint
    self.assertEqual(changed, {(p, f) for p in RANGE_A for f in ("fca_bus0", "fca_bus2", "fca_joined")})

  def test_get_car_passes_it_only_where_taken(self):
    def run(candidate, fp, **kw):
      with mock.patch.object(car_helpers, "fingerprint",
                             return_value=(candidate, copy.deepcopy(fp), "", [], structs.CarParams.FingerprintSource.can, True)):
        return get_car(lambda *a, **k: [], lambda msgs: None, lambda obd: None, True, False, **kw).CP

    fp = FINGERPRINTS["fca_bus2"]
    self.assertTrue(run(str(CAR.KIA_SORENTO), fp, kova_radar_scc_moved=True).flags & HyundaiFlags.CAMERA_SCC)
    self.assertFalse(run(str(CAR.KIA_SORENTO), fp).flags & HyundaiFlags.CAMERA_SCC)
    self.assertEqual(run(str(CAR.KIA_SORENTO), fp, kova_radar_scc_moved=False).to_bytes(), run(str(CAR.KIA_SORENTO), fp).to_bytes())
    # another brand's interface is called as before (no keyword it does not take)
    for candidate in ("TOYOTA_COROLLA_TSS2", "HONDA_CIVIC", "MOCK"):
      with self.subTest(candidate=candidate):
        self.assertFalse(interfaces[candidate].KOVA_RADAR_SCC_MOVED)
        self.assertEqual(run(candidate, fp, kova_radar_scc_moved=True).to_bytes(), run(candidate, fp).to_bytes())


class TestRadarSccMovedSafety(unittest.TestCase):
  """The moved CarParams' panda mode (comma's camera SCC path, no panda change): bus 2 SCC11-14 blocked towards the car
  with openpilot longitudinal (replaced by ours), the stock FCA11 / FCA12 and FRT_RADAR11 forwarded; stock longitudinal
  forwards all of them."""

  def test_forwarding(self):
    safety = libsafety_py.libsafety
    for alpha_long in (False, True):
      CP = params(CAR.KIA_SORENTO, FINGERPRINTS["fca_bus2"], alpha_long, False, kova_radar_scc_moved=True)
      param = CP.safetyConfigs[0].safetyParam
      self.assertEqual(safety.set_safety_hooks(SafetyModel.hyundai, param), 0)
      for addr in (0x420, 0x421, 0x50A, 0x389):
        with self.subTest(alpha_long=alpha_long, addr=hex(addr)):
          self.assertEqual(safety.safety_fwd_hook(2, addr), -1 if alpha_long else 0)
      for addr in (0x38D, 0x483, 0x4A2):
        with self.subTest(alpha_long=alpha_long, addr=hex(addr)):
          self.assertEqual(safety.safety_fwd_hook(2, addr), 0)
      self.assertEqual(safety.safety_fwd_hook(2, 0x340), -1)  # our LKAS11, as on every car


class TestRadarSignalWatch(unittest.TestCase):
  """carstate (CAN): SCC11 or FCA11 on bus 2 missing for more than 0.5 s sets accFaulted (decision 2 A)."""

  def setUp(self):
    self.packer = CANPacker(DBC[CAR.KIA_SORENTO][Bus.pt])
    self.counter = 0

  def interface(self, moved=True, alpha_long=True):
    return CarInterface(params(CAR.KIA_SORENTO, FINGERPRINTS["fca_bus2"], alpha_long, False, kova_radar_scc_moved=moved))

  def frames(self, scc11=True, fca11=True):
    self.counter += 1
    out = []
    if scc11:
      out.append(self.packer.make_can_msg("SCC11", 2, {"AliveCounterACC": self.counter % 16, "MainMode_ACC": 1}))
    if fca11:
      out.append(self.packer.make_can_msg("FCA11", 2, {"CR_FCA_Alive": self.counter % 15}))
    return out

  def drive(self, CI, start_s, end_s, **kw):
    """10 ms steps (frames every other step = 50 Hz); [(t, accFaulted)]"""
    out = []
    for i in range(int(round(start_s * 100)), int(round(end_s * 100))):
      t = i * 10_000_000
      frames = self.frames(**kw) if i % 2 == 0 else []
      cs = CI.update([(t, frames)])
      out.append((t, cs.accFaulted))
    return out

  def test_signal_lost_over_half_a_second(self):
    for lost in ("scc11", "fca11"):
      with self.subTest(lost=lost):
        CI = self.interface()
        self.assertIsNotNone(CI.CS.radar_signal_watch)
        steady = self.drive(CI, 0.0, 3.0)
        self.assertFalse(any(f for t, f in steady[5:]))
        last = steady[-2][0] if steady[-1][0] % 20_000_000 else steady[-1][0]
        gone = self.drive(CI, 3.0, 4.5, scc11=lost != "scc11", fca11=lost != "fca11")
        for t, faulted in gone:
          self.assertEqual(faulted, t - last > RADAR_SIGNAL_LOST_NS, (lost, t, last))
        back = self.drive(CI, 4.5, 5.0)
        self.assertFalse(any(f for t, f in back[2:]))

  def test_never_seen_is_lost_after_half_a_second_from_the_start(self):
    CI = self.interface()
    seen = self.drive(CI, 0.0, 1.0, scc11=False, fca11=False)
    self.assertEqual([f for t, f in seen], [t > RADAR_SIGNAL_LOST_NS for t, f in seen])

  def test_no_watch_without_openpilot_longitudinal_or_the_move(self):
    for moved, alpha_long in ((True, False), (False, True), (False, False)):
      with self.subTest(moved=moved, alpha_long=alpha_long):
        CI = self.interface(moved=moved, alpha_long=alpha_long)
        self.assertIsNone(CI.CS.radar_signal_watch)
        seen = self.drive(CI, 0.0, 2.0, scc11=False, fca11=False)
        self.assertFalse(any(f for t, f in seen))


if __name__ == "__main__":
  unittest.main()
