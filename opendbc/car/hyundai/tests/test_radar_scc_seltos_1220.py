"""KOVA kova_seltos_engage_1220 (janpoo 2026-12-20 14:25 A, 14:41 A): the Korean Seltos rows, and the radar rewiring check
on the Kia Seltos (radar_scc_moved.py BOUND_CARS) with its result bound to the vehicle it was measured on.

- fingerprint: the three ECU answers of the 12/20 Korean Seltos match the Seltos alone (exactly), and no other car has them.
- unconfirmed (no result, the 12/07 True, another car's or vehicle's, an unknown VIN, a moved result this start cannot take):
  openpilot longitudinal rests whatever the setting (no LONG bit, so panda blocks accel commands; no radar disable at init;
  no accel/FCA/radar messages sent), alphaLongitudinalAvailable stays (the setting stays saved), the bytes are the same as
  with the setting off.
- this vehicle's stock result: as before (openpilot longitudinal with the setting, the radar disabled at init).
- this vehicle's moved result: the Sorento's camera SCC path (CAMERA_SCC, panda param 8 (+4), the cruise read on bus 2, the
  stock FCA11/FCA12 forwarded, no radar disable), the 0.5 s radar watch with openpilot longitudinal, brake and cancel end it.
- panda: the four params these give are the ones comma's panda tests check (test_hyundai.py classes run here on them).
- every other car (all brands) has the same CarParams with or without a Seltos result; the 12/07 cars are as before.
KOVA: 셀토스 국내 지문 3줄·배선 확인 차량 묶기·확인 전 종방향 쉼·순정/개조 확인 뒤 길·판다 param·다른 차 그대로.
"""
import copy
import itertools
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car import car_helpers
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.fw_versions import match_fw_to_car_exact
from opendbc.car.hyundai import interface as hyundai_interface
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_scc_moved import (BOUND_CARS, RADAR_SIGNAL_LOST_NS, RadarSccKept, kept_for_start, known_vin,
                                                 radar_scc_check_candidate, radar_scc_longitudinal_rests, radar_scc_move_candidate,
                                                 radar_scc_moved)
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import CHANGED_FIELDS, FINGERPRINTS, params
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.values import PLATFORMS
from opendbc.car.vin import VIN_UNKNOWN
from opendbc.safety.tests import test_hyundai as panda_tests
from opendbc.safety.tests.libsafety import libsafety_py

SafetyModel = structs.CarParams.SafetyModel
Ecu = structs.CarParams.Ecu
SELTOS = str(CAR.KIA_SELTOS)
VIN_A = "KNAZZZZZZZZ000001"  # made-up VINs (the VIN pattern, not a car)
VIN_B = "KNAZZZZZZZZ000002"
MOVED = RadarSccKept(SELTOS, VIN_A, True)
STOCK = RadarSccKept(SELTOS, VIN_A, False)
FCA_FPS = ("fca_bus0", "fca_bus2", "fca_joined")
# what a Seltos start can be given that is not this vehicle's decided check
UNCONFIRMED = {
  "none": {},
  "false": {"kova_radar_scc_moved": False},
  "true_1207": {"kova_radar_scc_moved": True},
  "sorento_moved": {"kova_radar_scc_moved": RadarSccKept("KIA_SORENTO", VIN_A, True)},
  "sorento_stock": {"kova_radar_scc_moved": RadarSccKept("KIA_SORENTO", VIN_A, False)},
}
KOREAN_SELTOS_FW = {
  0x7d0: b'\xf1\x00SP2_ SCC FHCUP      1.01 1.04 99110-Q5000         ',
  0x7d4: b'\xf1\x00SP2 MDPS C 1.01 1.05 56300Q5201          ',
  0x7c4: b'\xf1\x00SP2 MFC  AT KOR LHD 1.00 1.00 99210-Q5100 210209',
}
# the radar's messages and comma's longitudinal replacements of them (SCC11, SCC12, SCC13, SCC14, FCA11, FCA12, FRT_RADAR11)
SCC_TX = {0x420, 0x421, 0x50A, 0x389}
FCA_TX = {0x38D, 0x483}
FRT_RADAR11 = 0x4A2
UDS = 0x7D0
LONG = int(HyundaiSafetyFlags.LONG)
CAM = int(HyundaiSafetyFlags.CAMERA_SCC)


def seltos(fp_name="fca_bus2", alpha_long=True, is_release=False, **kw):
  return params(CAR.KIA_SELTOS, FINGERPRINTS[fp_name], alpha_long, is_release, **kw)


def run_get_car(candidate, vin, fp, alpha_long=True, **kw):
  with mock.patch.object(car_helpers, "fingerprint",
                         return_value=(candidate, copy.deepcopy(fp), vin, [], structs.CarParams.FingerprintSource.fw, True)):
    return get_car(lambda *a, **k: [], lambda msgs: None, lambda obd: None, alpha_long, False, **kw).CP


def diff_fields(a, b):
  a, b = a.to_dict(), b.to_dict()
  return {k for k in set(a) | set(b) if a.get(k) != b.get(k)}


def scenario_cp(name, alpha_long):
  """The CarParams a Seltos start gets: unconfirmed / this vehicle's stock check / its moved check (FCA11 on bus 2)."""
  return seltos(alpha_long=alpha_long, **({"kova_radar_scc_moved": {"stock": STOCK, "moved": MOVED}[name]} if name != "unconfirmed" else {}))


class TestKoreanSeltosFingerprint(unittest.TestCase):
  def test_the_three_answers_match_the_seltos_alone(self):
    live = {(addr, None): {fw} for addr, fw in KOREAN_SELTOS_FW.items()}
    self.assertEqual(match_fw_to_car_exact(live, log=False), {SELTOS})
    # with the Seltos ESC answer already in the table too
    live[(0x7d1, None)] = {FW_VERSIONS[CAR.KIA_SELTOS][(Ecu.abs, 0x7d1, None)][0]}
    self.assertEqual(match_fw_to_car_exact(live, log=False), {SELTOS})

  def test_no_other_car_has_them(self):
    for car, ecus in FW_VERSIONS.items():
      for (_, addr, _), versions in ecus.items():
        for new_addr, fw in KOREAN_SELTOS_FW.items():
          if fw in versions:
            self.assertEqual((car, addr), (CAR.KIA_SELTOS, new_addr))
    for new_addr, fw in KOREAN_SELTOS_FW.items():
      ecu = next(k for k in FW_VERSIONS[CAR.KIA_SELTOS] if k[1] == new_addr)
      self.assertEqual(FW_VERSIONS[CAR.KIA_SELTOS][ecu].count(fw), 1)


class TestSeltosCarParams(unittest.TestCase):
  def test_premise_and_the_1207_functions(self):
    flags = int(CAR.KIA_SELTOS.config.flags)
    self.assertFalse(flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.UNSUPPORTED_LONGITUDINAL | HyundaiFlags.LEGACY | HyundaiFlags.CANFD))
    self.assertEqual(BOUND_CARS, {SELTOS})
    for fp_name in FINGERPRINTS:
      base = seltos(fp_name, False)
      with self.subTest(fp=fp_name):
        # without the car the 12/07 functions do not take the Seltos (its 12/07 pins stay)
        self.assertFalse(radar_scc_move_candidate(base.flags) or radar_scc_moved(base.flags) or radar_scc_check_candidate(base.flags))
        self.assertEqual(radar_scc_move_candidate(base.flags, SELTOS), bool(base.flags & HyundaiFlags.USE_FCA))
        self.assertTrue(radar_scc_check_candidate(base.flags, SELTOS))  # checked at every CAN start (stock decided too)
        self.assertFalse(radar_scc_moved(base.flags, SELTOS))

  def test_unconfirmed_rests_openpilot_longitudinal_whatever_the_setting(self):
    for fp_name, is_release in itertools.product(FINGERPRINTS, (False, True)):
      off = seltos(fp_name, False, is_release)
      for (name, kw), alpha_long in itertools.product(UNCONFIRMED.items(), (False, True)):
        with self.subTest(fp=fp_name, kept=name, alpha_long=alpha_long, is_release=is_release):
          CP = seltos(fp_name, alpha_long, is_release, **kw)
          self.assertFalse(CP.openpilotLongitudinalControl)
          self.assertTrue(CP.pcmCruise)
          self.assertTrue(CP.alphaLongitudinalAvailable)  # offered as before, so selfdrived keeps the saved setting
          self.assertFalse(CP.flags & HyundaiFlags.CAMERA_SCC)
          self.assertEqual([(c.safetyModel, c.safetyParam & (LONG | CAM)) for c in CP.safetyConfigs], [(SafetyModel.hyundai, 0)])
          self.assertTrue(radar_scc_longitudinal_rests(CP, kw.get("kova_radar_scc_moved", False)))
          self.assertEqual(CP.to_bytes(), off.to_bytes())  # the setting changes nothing until this vehicle's check decided

  def test_this_vehicles_stock_check_is_as_before(self):
    for fp_name, alpha_long, is_release in itertools.product(FINGERPRINTS, (False, True), (False, True)):
      with self.subTest(fp=fp_name, alpha_long=alpha_long, is_release=is_release):
        CP = seltos(fp_name, alpha_long, is_release, kova_radar_scc_moved=STOCK)
        off = seltos(fp_name, False, is_release)
        self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
        self.assertEqual(CP.pcmCruise, not alpha_long)
        self.assertFalse(CP.flags & HyundaiFlags.CAMERA_SCC)
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs],
                         [(SafetyModel.hyundai, off.safetyConfigs[0].safetyParam | (LONG if alpha_long else 0))])
        self.assertLessEqual(diff_fields(CP, off), {"openpilotLongitudinalControl", "pcmCruise", "safetyConfigs"})
        self.assertFalse(radar_scc_longitudinal_rests(CP, STOCK))

  def test_this_vehicles_moved_check_takes_the_camera_scc_path(self):
    for fp_name, alpha_long, is_release in itertools.product(FINGERPRINTS, (False, True), (False, True)):
      with self.subTest(fp=fp_name, alpha_long=alpha_long, is_release=is_release):
        CP = seltos(fp_name, alpha_long, is_release, kova_radar_scc_moved=MOVED)
        stock = seltos(fp_name, alpha_long, is_release, kova_radar_scc_moved=STOCK)
        if not stock.flags & HyundaiFlags.USE_FCA:
          # no FCA11 in this start: no camera SCC path, and a moved result it cannot take is no decision for it: rests
          self.assertFalse(CP.flags & HyundaiFlags.CAMERA_SCC)
          self.assertFalse(CP.openpilotLongitudinalControl)
          self.assertEqual(CP.to_bytes(), seltos(fp_name, False, is_release).to_bytes())
          continue
        self.assertIn(fp_name, FCA_FPS)
        self.assertEqual(CP.flags, stock.flags | HyundaiFlags.CAMERA_SCC)
        self.assertLessEqual(diff_fields(CP, stock), {"flags", "safetyConfigs"})
        self.assertLessEqual(diff_fields(CP, seltos(fp_name, alpha_long, is_release)), CHANGED_FIELDS)
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs],
                         [(SafetyModel.hyundai, stock.safetyConfigs[0].safetyParam | CAM)])
        self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
        self.assertEqual(CP.pcmCruise, not alpha_long)
        self.assertTrue(radar_scc_moved(CP.flags, SELTOS) and radar_scc_check_candidate(CP.flags, SELTOS))
        self.assertFalse(radar_scc_moved(CP.flags))  # the 12/07 meaning (UNSUPPORTED_LONGITUDINAL cars) is as it was

  def test_camera_scc_only_from_this_vehicles_moved_check(self):
    kept_values = [kw.get("kova_radar_scc_moved", False) for kw in UNCONFIRMED.values()] + [STOCK]
    for fp_name, alpha_long, is_release, kept in itertools.product(FINGERPRINTS, (False, True), (False, True), kept_values):
      with self.subTest(fp=fp_name, alpha_long=alpha_long, kept=kept):
        self.assertFalse(seltos(fp_name, alpha_long, is_release, kova_radar_scc_moved=kept).flags & HyundaiFlags.CAMERA_SCC)


class TestVehicleBinding(unittest.TestCase):
  def test_of_vehicle(self):
    self.assertTrue(MOVED.of_vehicle(SELTOS, VIN_A) and STOCK.of_vehicle(CAR.KIA_SELTOS, VIN_A))
    for candidate, vin in ((SELTOS, VIN_B), (SELTOS, VIN_UNKNOWN), (SELTOS, ""), (SELTOS, "KNAZZZZZZZZ00000I"), (SELTOS, None),
                           ("KIA_SORENTO", VIN_A), ("MOCK", VIN_A)):
      with self.subTest(candidate=candidate, vin=vin):
        self.assertFalse(MOVED.of_vehicle(candidate, vin))
    self.assertFalse(RadarSccKept(SELTOS, "", True).of_vehicle(SELTOS, ""))
    # KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해'): the second value is this start's ECU answer table now; two equal
    # values are the same vehicle (no 'unknown VIN' here any more; no answers is None / empty). was: assertFalse
    self.assertTrue(RadarSccKept(SELTOS, VIN_UNKNOWN, True).of_vehicle(SELTOS, VIN_UNKNOWN))
    self.assertFalse(RadarSccKept("KIA_SORENTO", VIN_A, True).of_vehicle("KIA_SORENTO", VIN_A))  # only the bound cars
    self.assertFalse(known_vin(VIN_UNKNOWN) or known_vin("") or known_vin(None) or known_vin("KNAZZZZZZZZ00000I"))
    # kept_for_start: the 12/07 values go on as they were
    for value in (False, True):
      self.assertIs(kept_for_start(value, "KIA_SORENTO", VIN_A), value)
    self.assertIs(kept_for_start(MOVED, SELTOS, VIN_A), MOVED)
    self.assertIs(kept_for_start(MOVED, SELTOS, VIN_B), False)

  def test_get_car_takes_it_only_at_a_start_of_that_vehicle(self):
    fp = FINGERPRINTS["fca_bus2"]
    for alpha_long in (False, True):
      plain = run_get_car(SELTOS, VIN_A, fp, alpha_long)
      self.assertFalse(plain.openpilotLongitudinalControl or plain.flags & HyundaiFlags.CAMERA_SCC)
      moved = run_get_car(SELTOS, VIN_A, fp, alpha_long, kova_radar_scc_moved=MOVED)
      stock = run_get_car(SELTOS, VIN_A, fp, alpha_long, kova_radar_scc_moved=STOCK)
      # KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해'): the same VIN is no longer the same vehicle; these starts have no
      # ECU answers (run_get_car: carFw []), an unknown table: both rest (the moved one without rx_clean, so no receive hint).
      # was: CAMERA_SCC / CAM|LONG / LONG / (alpha_long, alpha_long)
      self.assertFalse(moved.flags & HyundaiFlags.CAMERA_SCC)
      self.assertEqual([c.safetyParam & (LONG | CAM) for c in moved.safetyConfigs], [0])
      self.assertEqual([c.safetyParam & (LONG | CAM) for c in stock.safetyConfigs], [0])
      self.assertEqual((moved.openpilotLongitudinalControl, stock.openpilotLongitudinalControl), (False, False))
      for vin in (VIN_B, VIN_UNKNOWN):
        for kept in (MOVED, STOCK, True, RadarSccKept(SELTOS, "", True), RadarSccKept("KIA_SORENTO", vin, True)):
          with self.subTest(alpha_long=alpha_long, vin=vin, kept=kept):
            self.assertEqual(run_get_car(SELTOS, vin, fp, alpha_long, kova_radar_scc_moved=kept).to_bytes(),
                             run_get_car(SELTOS, vin, fp, alpha_long).to_bytes())

  def test_a_seltos_result_changes_no_other_car(self):
    # every platform of every brand: a Seltos result (moved or stock, of this start's VIN) is as no result at all
    hyundai = set(map(str, CAR))
    for platform, alpha_long in itertools.product(sorted(map(str, PLATFORMS)), (False, True)):
      if platform == SELTOS:
        continue
      fp = FINGERPRINTS["fca_bus2"] if platform in hyundai else gen_empty_fingerprint()
      with self.subTest(platform=platform, alpha_long=alpha_long):
        base = CarInterface.get_params if platform in hyundai else interfaces[platform].get_params
        none = base(platform, copy.deepcopy(fp), [], alpha_long, False, False).to_bytes()
        for kept in (MOVED, STOCK):
          self.assertEqual(base(platform, copy.deepcopy(fp), [], alpha_long, False, False, kova_radar_scc_moved=kept).to_bytes(), none)
        if platform in hyundai:
          self.assertEqual(run_get_car(platform, VIN_A, fp, alpha_long, kova_radar_scc_moved=MOVED).to_bytes(),
                           run_get_car(platform, VIN_A, fp, alpha_long).to_bytes())


def frames(packer, bus_scc, i, accmode=0, brake=False, cancel=False):
  """One 10 ms step of a running Seltos (the cruise messages on bus_scc, 50 Hz; FCA11 with them)."""
  out = [packer.make_can_msg("TCS13", 0, {"DriverOverride": 2 if brake else 0, "ACCEnable": 0}),
         packer.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwState": 4 if cancel else 0, "CF_Clu_AliveCnt1": i % 16}),
         packer.make_can_msg("WHL_SPD11", 0, {"WHL_SPD_FL": 50.0, "WHL_SPD_FR": 50.0, "WHL_SPD_RL": 50.0, "WHL_SPD_RR": 50.0})]
  if i % 2 == 0:
    out += [packer.make_can_msg("SCC11", bus_scc, {"MainMode_ACC": 1, "AliveCounterACC": (i // 2) % 16}),
            packer.make_can_msg("SCC12", bus_scc, {"ACCMode": accmode, "CR_VSM_Alive": (i // 2) % 15}),
            packer.make_can_msg("FCA11", bus_scc, {"CR_FCA_Alive": (i // 2) % 15})]
  return out


def drive(CP, steps=300, bus_scc=0):
  """CarInterface steps with openpilot engaged and asking -1.5 m/s^2: [(addr, bus)] sent, the last carState."""
  CI = CarInterface(CP)
  packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
  sent = []
  CS = None
  for i in range(steps):
    t = i * 10_000_000
    CS = CI.update([(t, frames(packer, bus_scc, i))])
    CC = structs.CarControl.new_message()
    CC.enabled = True
    CC.latActive = True
    CC.longActive = bool(CP.openpilotLongitudinalControl)
    CC.actuators.accel = -1.5
    _, can = CI.apply(CC.as_reader(), t)
    sent += can
  return sent, CS


class TestSeltosSendsAndInit(unittest.TestCase):
  """From the first start (unconfirmed) and with this vehicle's stock / moved check, the setting off and on: what comma sends,
  the radar disable at init, and the panda taking every frame comma sends with these params (controls allowed)."""

  def check(self, name, alpha_long):
    CP = scenario_cp(name, alpha_long)
    long = name != "unconfirmed" and alpha_long
    with mock.patch.object(hyundai_interface, "disable_ecu") as disable:
      CarInterface.init(CP, lambda *a, **k: [], lambda msgs: None)
      CarInterface.deinit(CP, lambda *a, **k: [], lambda msgs: None)
    # the radar disable (and its undo) only with openpilot longitudinal on this vehicle's stock check
    self.assertEqual(disable.call_count, 2 if long and name == "stock" else 0)
    if disable.call_count:
      self.assertEqual({(c.kwargs["bus"], c.kwargs["addr"]) for c in disable.call_args_list}, {(0, 0x7d0)})
    sent, _ = drive(CP, bus_scc=2 if name == "moved" else 0)
    addrs = {(a, b) for a, _, b in sent}
    sent_addrs = {a for a, _ in addrs}
    if not long:
      self.assertFalse(sent_addrs & (SCC_TX | FCA_TX | {FRT_RADAR11, UDS}), sent_addrs)
    elif name == "stock":
      self.assertLessEqual({(a, 0) for a in SCC_TX | FCA_TX | {FRT_RADAR11, UDS}}, addrs)
    else:
      self.assertLessEqual({(a, 0) for a in SCC_TX | {FRT_RADAR11}}, addrs)
      self.assertFalse(sent_addrs & FCA_TX)  # the stock FCA11 / FCA12 go to the car (panda forwards them)
    # panda with these params: every frame comma sent is allowed, but the tester present of the camera SCC path (no ECU to keep
    # disabled there; comma's camera SCC panda mode does not take it, as on the Sorento)
    safety = libsafety_py.libsafety
    cfg = CP.safetyConfigs[0]
    self.assertEqual(cfg.safetyModel, SafetyModel.hyundai)
    self.assertEqual(safety.set_safety_hooks(SafetyModel.hyundai, cfg.safetyParam), 0)
    safety.init_tests()
    safety.set_controls_allowed(True)
    refused = set()
    for addr, dat, bus in sent:
      if not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        refused.add(addr)
    self.assertEqual(refused, {UDS} if long and name == "moved" else set())
    # and an accel command is refused by panda itself where comma longitudinal rests or is off
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    accel = packer.make_can_msg("SCC12", 0, {"aReqRaw": -1.5, "aReqValue": -1.5})
    self.assertEqual(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(accel[0], accel[2], accel[1]))), long)

  def test_unconfirmed(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        self.check("unconfirmed", alpha_long)

  def test_stock(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        self.check("stock", alpha_long)

  def test_moved(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        self.check("moved", alpha_long)

  def test_panda_forwarding(self):
    safety = libsafety_py.libsafety
    for name, alpha_long in itertools.product(("unconfirmed", "stock", "moved"), (False, True)):
      cfg = scenario_cp(name, alpha_long).safetyConfigs[0]
      long = name != "unconfirmed" and alpha_long
      with self.subTest(name=name, alpha_long=alpha_long):
        self.assertEqual(cfg.safetyModel, SafetyModel.hyundai)
        self.assertEqual(safety.set_safety_hooks(SafetyModel.hyundai, cfg.safetyParam), 0)
        for addr in sorted(SCC_TX):
          # bus 2 radar SCC to the car: blocked only where comma's own replace them (comma longitudinal)
          self.assertEqual(safety.safety_fwd_hook(2, addr), -1 if long else 0)
        for addr in sorted(FCA_TX | {FRT_RADAR11}):
          self.assertEqual(safety.safety_fwd_hook(2, addr), 0)  # the stock FCA11 / FCA12 / FRT_RADAR11 forwarded
        self.assertEqual(safety.safety_fwd_hook(2, 0x340), -1)  # our LKAS11, as on every car
        self.assertEqual(safety.safety_fwd_hook(0, 0x420), 2)


class TestSeltosCarState(unittest.TestCase):
  def test_cruise_bus_brake_and_cancel(self):
    for name, alpha_long in itertools.product(("unconfirmed", "stock", "moved"), (False, True)):
      CP = scenario_cp(name, alpha_long)
      bus_scc = 2 if name == "moved" else 0
      with self.subTest(name=name, alpha_long=alpha_long):
        packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
        if CP.pcmCruise:
          # the stock cruise is read where the radar is (bus 0, or bus 2 on the moved path) and not from the other bus
          for bus, expected in ((bus_scc, True), (2 - bus_scc, False)):
            CI = CarInterface(CP)
            cs = [CI.update([(i * 10_000_000, frames(packer, bus, i, accmode=1))]) for i in range(150)]
            self.assertEqual(cs[-1].cruiseState.enabled, expected, bus)
        CI = CarInterface(CP)
        cs = [CI.update([(i * 10_000_000, frames(packer, bus_scc, i, accmode=1))]) for i in range(150)]
        brake = CI.update([(150 * 10_000_000, frames(packer, bus_scc, 150, accmode=1, brake=True))])
        self.assertTrue(brake.brakePressed)
        CI.update([(151 * 10_000_000, frames(packer, bus_scc, 151, accmode=1))])
        cancel = CI.update([(152 * 10_000_000, frames(packer, bus_scc, 152, accmode=1, cancel=True))])
        self.assertIn(structs.CarState.ButtonEvent.Type.cancel, [b.type for b in cancel.buttonEvents])

  def test_radar_watch_on_the_moved_path_with_openpilot_longitudinal_only(self):
    for name, alpha_long in itertools.product(("unconfirmed", "stock", "moved"), (False, True)):
      CP = scenario_cp(name, alpha_long)
      CI = CarInterface(CP)
      with self.subTest(name=name, alpha_long=alpha_long):
        self.assertEqual(CI.CS.radar_signal_watch is not None, name == "moved" and alpha_long)
    CP = scenario_cp("moved", True)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    for lost in ("SCC11", "FCA11"):
      CI = CarInterface(CP)
      faulted = []
      for i in range(400):
        f = frames(packer, 2, i)
        if i >= 200:
          f = [m for m in f if not (m[0] == {"SCC11": 0x420, "FCA11": 0x38D}[lost] and m[2] == 2)]
        faulted.append((i, CI.update([(i * 10_000_000, f)]).accFaulted))
      with self.subTest(lost=lost):
        last_seen = 198
        self.assertFalse(any(f for i, f in faulted[5:200]))
        for i, f in faulted[200:]:
          self.assertEqual(f, (i - last_seen) * 10_000_000 > RADAR_SIGNAL_LOST_NS, (lost, i))


# ***** panda: comma's Hyundai panda tests on the four params the Seltos starts give *****

def panda_param(name, alpha_long):
  cfg = scenario_cp(name, alpha_long).safetyConfigs[0]
  assert cfg.safetyModel == SafetyModel.hyundai, cfg
  return cfg.safetyParam


class TestSeltosPandaParams(unittest.TestCase):
  def test_the_params_are_the_tested_ones(self):
    self.assertEqual({panda_param("unconfirmed", a) for a in (False, True)} | {panda_param("stock", False)},
                     {panda_tests.TestHyundaiSafety.SAFETY_PARAM})
    self.assertEqual(panda_param("stock", True), panda_tests.TestHyundaiLongitudinalSafety.SAFETY_PARAM)
    self.assertEqual(panda_param("moved", False), panda_tests.TestHyundaiSafetyCameraSCC.SAFETY_PARAM)
    self.assertEqual(panda_param("moved", True), panda_tests.TestHyundaiLongitudinalSafetyCameraSCC.SAFETY_PARAM)


class SameModeAsComma:
  """comma's cross-mode check sends every other panda test class's messages in this mode; the comma class with this same mode
  and param (the one inherited here) is one of them, so it only holds once per mode: comma's class runs it."""

  def test_tx_hook_on_wrong_safety_mode(self):
    raise unittest.SkipTest("same mode and param as the comma class it inherits; that class runs the cross-mode check")


class TestSeltosUnconfirmedPanda(SameModeAsComma, panda_tests.TestHyundaiSafety):
  SAFETY_PARAM = panda_param("unconfirmed", True)


class TestSeltosStockLongPanda(SameModeAsComma, panda_tests.TestHyundaiLongitudinalSafety):
  SAFETY_PARAM = panda_param("stock", True)


class TestSeltosMovedPanda(SameModeAsComma, panda_tests.TestHyundaiSafetyCameraSCC):
  SAFETY_PARAM = panda_param("moved", False)


class TestSeltosMovedLongPanda(SameModeAsComma, panda_tests.TestHyundaiLongitudinalSafetyCameraSCC):
  SAFETY_PARAM = panda_param("moved", True)


if __name__ == "__main__":
  unittest.main()
