import pathlib
import re
import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_safety_CP
from opendbc.car.tesla.carstate import VehicleBusParser
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import (CANBUS, CAR, DI_SPEED_SNA_KPH, GEN2_DOOR_LATCHES, GEN2_REQUIRED_MSGS, TeslaFlags,
                                      TeslaSafetyFlags)
from opendbc.car.tesla.values import TeslaKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags

Ecu = CarParams.Ecu
SafetyModel = CarParams.SafetyModel
SAFETY_HEADER = pathlib.Path(__file__).parents[3] / "safety" / "modes" / "tesla.h"
REGULAR_PLATFORMS = (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_X)
VEHICLE_BUS_MSGS = ("VCLEFT_doorStatus", "VCRIGHT_doorStatus", "ID3F5VCFRONT_lighting")
CLOSED_DOORS = {"VCLEFT_doorStatus": {"VCLEFT_frontLatchStatus": 2, "VCLEFT_rearLatchStatus": 2},
                "VCRIGHT_doorStatus": {"VCRIGHT_frontLatchStatus": 2, "VCRIGHT_rearLatchStatus": 2, "VCRIGHT_trunkLatchStatus": 2}}


def gen2_fingerprint():
  fingerprint = gen_empty_fingerprint()
  for bus, addrs in GEN2_REQUIRED_MSGS.items():
    for addr in addrs:
      fingerprint[bus][addr] = 8
  fingerprint[CANBUS.autopilot_party][0x489] = 8  # 3-bit DAS_steeringControlType firmware
  return fingerprint


def gen1_fingerprint():
  # existing layout: UI_warning (0x311) on the party bus, DAS_status (0x39b) and DAS_settings (0x293) on the autopilot party bus
  fingerprint = gen_empty_fingerprint()
  for addr in (0x118, 0x145, 0x155, 0x257, 0x286, 0x370):
    fingerprint[CANBUS.party][addr] = 8
  fingerprint[CANBUS.party][0x311] = 7
  for addr in (0x129, 0x293, 0x2B9, 0x39B, 0x489):
    fingerprint[CANBUS.autopilot_party][addr] = 8
  fingerprint[CANBUS.autopilot_party][0x488] = 4
  return fingerprint


def get_params(candidate, fingerprint, alpha_long=False):
  return CarInterface.get_params(candidate, fingerprint, [], alpha_long, False, False)


def merge(*dicts):
  ret: dict[str, dict] = {}
  for d in dicts:
    for msg, sigs in d.items():
      ret.setdefault(msg, {}).update(sigs)
  return ret


class TestTeslaGen2Layout(unittest.TestCase):
  def test_flag_values_are_unique(self):
    # Keep the existing KOVA values; new Gen2 flags must not reuse any of them
    self.assertEqual(TeslaKovaFlags.PASSIVE_ONLY, 1)
    self.assertEqual(TeslaFlags.MISSING_DAS_SETTINGS, 4)
    values = [flag.value for flag in TeslaFlags]
    self.assertEqual(len(values), len(set(values)))
    for flag in TeslaFlags:
      self.assertEqual(flag.value & (flag.value - 1), 0, flag)
    safety_values = [flag.value for flag in TeslaSafetyFlags]
    self.assertEqual(len(safety_values), len(set(safety_values)))

  def test_safety_flag_matches_panda(self):
    header = SAFETY_HEADER.read_text()
    match = re.search(r"TESLA_FLAG_GEN2_LAYOUT = (\d+);", header)
    assert match is not None
    self.assertEqual(int(match.group(1)), TeslaSafetyFlags.GEN2_LAYOUT)
    match = re.search(r"TESLA_FLAG_LONGITUDINAL_CONTROL = (\d+);", header)
    assert match is not None
    self.assertEqual(int(match.group(1)), TeslaSafetyFlags.LONG_CONTROL)

  def test_complete_gen2_layout_configures_steering_safety_and_stays_dashcam(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)
        self.assertTrue(CP.kovaFlags & TeslaKovaFlags.PASSIVE_ONLY)
        self.assertTrue(CP.kovaFlags & TeslaKovaFlags.GEN2_LAYOUT)
        self.assertTrue(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS)
        # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): pinned dashcamOnly True -> False
        # KOVA kova_teslasteer_1210: 대시캠 풀림(참 → 거짓)
        self.assertFalse(CP.dashcamOnly)
        self.assertTrue(CP.radarUnavailable)
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): pinned False -> True (종방향 칸 보임)
        self.assertTrue(CP.alphaLongitudinalAvailable)
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): pinned False -> alpha_long (설정 켬 = 콤마 종방향)
        self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
        self.assertTrue(CP.pcmCruise)
        self.assertEqual(CP.steerControlType, CarParams.SteerControlType.angle)
        self.assertEqual(len(CP.safetyConfigs), 1)
        self.assertEqual(CP.safetyConfigs[0].safetyModel, SafetyModel.tesla)
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): pinned GEN2_LAYOUT -> + LONG_CONTROL with alpha_long (켬 = 4+1)
        # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A'): pinned + GEN2_STEER_PAUSE, always on this path (4+8 / 4+8+1)
        # KOVA kova_teslasoftovimpl_1211: 기대값 + GEN2_STEER_PAUSE(이 길에 늘 켬, 12/13)
        self.assertEqual(CP.safetyConfigs[0].safetyParam,
                         TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE | (TeslaSafetyFlags.LONG_CONTROL if alpha_long else 0))

  def test_incomplete_gen2_layout_stays_no_output(self):
    cases = []
    for bus, addrs in GEN2_REQUIRED_MSGS.items():
      for addr in addrs:
        cases.append((f"missing {bus}:{hex(addr)}", bus, addr, False))
    cases.append(("missing 3-bit firmware marker", CANBUS.autopilot_party, 0x489, False))
    cases.append(("UI_warning present", CANBUS.party, 0x311, True))
    for name, bus, addr, add in cases:
      with self.subTest(name):
        fingerprint = gen2_fingerprint()
        if add:
          fingerprint[bus][addr] = 7
        else:
          del fingerprint[bus][addr]
        CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
        self.assertTrue(CP.dashcamOnly)
        self.assertFalse(CP.alphaLongitudinalAvailable)
        self.assertEqual([c.safetyModel for c in CP.safetyConfigs], [SafetyModel.noOutput])
        gen2_layout = not add and (bus, addr) != (CANBUS.autopilot_party, 0x399)
        self.assertEqual(bool(CP.kovaFlags & TeslaKovaFlags.GEN2_LAYOUT), gen2_layout)
        self.assertEqual(bool(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS), gen2_layout and (bus, addr) != (CANBUS.vehicle, 0x3F5))

  def test_doors_are_required_from_vehicle_bus(self):
    # doors are read from the latch messages on vehicle CAN, VehicleStatus (0x1E5) is not used
    assert 0x102 in GEN2_REQUIRED_MSGS[CANBUS.vehicle]
    assert 0x103 in GEN2_REQUIRED_MSGS[CANBUS.vehicle]
    self.assertNotIn(0x1E5, GEN2_REQUIRED_MSGS[CANBUS.party])

  def test_gen2_layout_on_regular_platform_is_read_only(self):
    # Other Tesla platforms never get the Gen2 flags or panda param, even with the same CAN, bus 1 included
    for platform in REGULAR_PLATFORMS:
      for alpha_long in (False, True):
        with self.subTest(platform=platform, alpha_long=alpha_long):
          CP = get_params(platform, gen2_fingerprint(), alpha_long)
          self.assertTrue(CP.dashcamOnly)
          self.assertFalse(CP.kovaFlags & (TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS))
          self.assertEqual(CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.GEN2_LAYOUT, 0)
          self.assertNotIn(Bus.adas, CarInterface.CarState.get_can_parsers(CP))

    # Existing layout with UI_warning is unchanged
    fingerprint = gen2_fingerprint()
    fingerprint[CANBUS.party][0x311] = 7
    CP = get_params(CAR.TESLA_MODEL_Y, fingerprint)
    self.assertFalse(CP.dashcamOnly)
    self.assertEqual(CP.safetyConfigs[0].safetyParam, 0)

  def test_gen2_only_on_hw45_among_passive_platforms(self):
    # A passive platform other than TESLA_MODEL_Y_HW45 keeps the plain receive-only configuration
    ret = CarInterface.get_std_params(CAR.TESLA_MODEL_Y)
    ret.kovaFlags = int(TeslaKovaFlags.PASSIVE_ONLY)
    CP = CarInterface._get_params(ret, CAR.TESLA_MODEL_Y, gen2_fingerprint(), [], False, False, False)
    self.assertTrue(CP.dashcamOnly)
    self.assertEqual(CP.kovaFlags, TeslaKovaFlags.PASSIVE_ONLY)
    self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.noOutput, 0)])

  def test_regular_platform_params_unchanged(self):
    # Pinned to the values before the Gen2 layout was added (opendbc f3faa2b3) for the existing layout
    expected = {
      CAR.TESLA_MODEL_3: (False, 2.875),
      CAR.TESLA_MODEL_Y: (False, 2.890),
      CAR.TESLA_MODEL_X: (True, 2.960),  # dashcam only, pending find invalidLkasSetting signal
    }
    for platform, (dashcam, wheelbase) in expected.items():
      for alpha_long in (False, True):
        with self.subTest(platform=platform, alpha_long=alpha_long):
          CP = get_params(platform, gen1_fingerprint(), alpha_long)
          self.assertEqual(CP.dashcamOnly, dashcam)
          self.assertEqual(CP.flags, 0)
          self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.tesla, int(alpha_long))])
          self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
          self.assertTrue(CP.alphaLongitudinalAvailable)
          self.assertTrue(CP.radarUnavailable)
          self.assertAlmostEqual(CP.steerLimitTimer, 0.4, places=5)
          self.assertAlmostEqual(CP.steerActuatorDelay, 0.1, places=5)
          self.assertTrue(CP.steerAtStandstill)
          self.assertAlmostEqual(CP.wheelbase, wheelbase, places=3)
          self.assertEqual(CP.steerRatio, 12.0)
          self.assertNotIn(Bus.adas, CarInterface.CarState.get_can_parsers(CP))

  def test_model_y_and_model_y_l_are_separate(self):
    # HW45 uses the regular Model Y specs and the lateral limits that panda enforces
    self.assertEqual(CAR.TESLA_MODEL_Y_HW45.config.specs.wheelbase, CAR.TESLA_MODEL_Y.config.specs.wheelbase)
    self.assertAlmostEqual(get_safety_CP().wheelbase, 2.89, places=5)
    assert "wheelbase = 2.89f" in SAFETY_HEADER.read_text()
    # Exact firmware seen on the Model Y L must identify only the receive-only platform.
    fw = [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla",
                          fwVersion=b"TeMYG4_Main_0.0.0 (92),Y4OC.E80.003.11.2")]
    self.assertEqual(match_fw_to_car(fw, "", log=False), (True, {CAR.TESLA_MODEL_Y_L}))
    # Other reported firmware variants remain unregistered.
    for version in (b"TeMYG4_Main_0.0.0 (78),Y4OC.E80.003.07.0",
                    b"\x01\x0113\x04\x00\x01\x00\x00\x01\x01\x00\x00\x00\x00\x00\x00\xff\xff"):
      with self.subTest(version=version):
        fw = [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=version)]
        exact, matches = match_fw_to_car(fw, "", log=False)
        self.assertEqual(matches, set())

  def test_model_y_l_keeps_no_output_with_gen2_can(self):
    for fingerprint in (gen1_fingerprint(), gen2_fingerprint()):
      for alpha_long in (False, True):
        with self.subTest(fingerprint=fingerprint, alpha_long=alpha_long):
          CP = get_params(CAR.TESLA_MODEL_Y_L, fingerprint, alpha_long)
          # KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 'YL 도 활성해줘'·05:50:10 'B'): pinned 3.040 m, dashcam and noOutput with every
          # fingerprint -> the complete Gen2 layout with vehicle CAN (gen2_fingerprint) is the control path: not dashcam, panda tesla 4 + 8;
          # the Gen1 fingerprint stays as before. The longitudinal lines below stay. KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12·07:25:42
          # 'B'): the control path drives with the Model Y L's own 3.040 m again (2.890 m in kova_modelyl_1218), the pinned value before.
          # KOVA kova_modelyl_1218: 기대값 — Gen2 지문(버스 1 포함)이면 제어 길(대시캠 아님·tesla 12), Gen1 은 그대로. 종방향 두 줄 그대로
          # KOVA kova_modelyl_1218_b: 축거는 두 지문 모두 3.040(앞 일 2.890 → 바탕 기대값으로)
          # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391 'Y에서 되는 기능은 모두 동일하게 허용'): pinned no openpilot
          # longitudinal on the control path -> the HW4.5's (the setting offered, + 1 with it on); the Gen1 fingerprint stays receive only.
          # KOVA kova_modelyl_1218_b: 기대값 제어 길 종방향 못 함 → HW4.5 와 같음(설정 칸·켬이면 콤마 종방향·판다 +1), Gen1 은 그대로
          control = 0x399 in fingerprint[CANBUS.autopilot_party]
          self.assertAlmostEqual(CP.wheelbase, 3.040, places=3)
          self.assertEqual(CP.dashcamOnly, not control)
          self.assertEqual(CP.alphaLongitudinalAvailable, control)
          self.assertEqual(CP.openpilotLongitudinalControl, control and alpha_long)
          self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs],
                           [(SafetyModel.tesla, TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE |
                             (TeslaSafetyFlags.LONG_CONTROL if alpha_long else 0))] if control else
                           [(SafetyModel.noOutput, 0)])
          parsers = CarInterface.CarState.get_can_parsers(CP)
          self.assertEqual(Bus.adas in parsers, 0x399 in fingerprint[CANBUS.autopilot_party])


class CanHarness:
  """Feeds packed frames for every message CarState reads through CarInterface.update, 50 Hz."""

  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.parsers = self.CI.can_parsers
    self.CI.update([])  # registers the messages CarState reads
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.dbcs = {key: DBCFile(parser.dbc_name) for key, parser in self.parsers.items()}
    self.frame = 0
    self.t = 0

  def step(self, values=None, skip=()) -> structs.CarState:
    values = values or {}
    frames = []
    for key, parser in self.parsers.items():
      for state in parser.message_states.values():
        if state.name in skip:
          continue
        msg_values = dict(values.get(state.name, {}))
        for sig in self.dbcs[key].name_to_msg[state.name].sigs.values():
          if sig.name.endswith("Counter"):
            msg_values[sig.name] = self.frame % (1 << sig.size)
        frames.append(CanData(*self.packers[key].make_can_msg(state.name, parser.bus, msg_values)))
    self.frame += 1
    self.t += 20_000_000  # 50 Hz
    return self.CI.update([(self.t, frames)])

  def run(self, n, values=None, skip=()) -> structs.CarState:
    ret = None
    for _ in range(n):
      ret = self.step(values, skip)
    assert ret is not None
    return ret


class TestTeslaGen2CarState(unittest.TestCase):
  def setUp(self):
    self.CP = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint())
    self.h = CanHarness(self.CP)
    self.parsers = self.h.parsers

  def vehicle_parser(self) -> VehicleBusParser:
    parser = self.parsers[Bus.adas]
    assert isinstance(parser, VehicleBusParser)
    return parser

  def test_reads_gen2_messages(self):
    assert Bus.adas in self.parsers
    self.assertIsInstance(self.parsers[Bus.adas], VehicleBusParser)
    self.assertEqual(self.parsers[Bus.adas].bus, CANBUS.vehicle)
    values = merge(CLOSED_DOORS,
                   {"DAS_statusGen2": {"DAS_blindSpotRearLeft": 1},
                    "ID3F5VCFRONT_lighting": {"VCFRONT_indicatorLeftRequest": 2},
                    "DAS_settings": {"DAS_autosteerEnabled": 0},
                    "DI_systemStatus": {"DI_gear": 4}})
    ret = self.h.run(150, values)
    self.assertTrue(ret.canValid)
    self.assertFalse(ret.canTimeout)
    self.assertNotIn(0x311, self.parsers[Bus.party].addresses)   # UI_warning
    self.assertNotIn(0x1E5, self.parsers[Bus.party].addresses)   # VehicleStatus bit 18 is not a door signal
    self.assertNotIn(0x39B, self.parsers[Bus.ap_party].addresses)  # DAS_status
    self.assertNotIn(0x293, self.parsers[Bus.ap_party].addresses)  # DAS_settings is read on the party bus
    assert 0x293 in self.parsers[Bus.party].addresses
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): + 0x3A1 driver buckle (운전석 버클 더함)
    # KOVA kova_tesladm_1210 (janpoo 12/10 20:25:16 'A'): + 0x3C2 right scroll wheel press, no timeout check (오른쪽 휠 누름 더함)
    self.assertEqual(self.parsers[Bus.adas].addresses, {0x102, 0x103, 0x3F5, 0x3A1, 0x3C2})
    self.assertFalse(ret.doorOpen)
    self.assertTrue(ret.leftBlindspot)
    self.assertFalse(ret.rightBlindspot)
    self.assertTrue(ret.leftBlinker)
    self.assertFalse(ret.rightBlinker)
    self.assertFalse(ret.invalidLkasSetting)
    self.assertEqual(ret.gearShifter, structs.CarState.GearShifter.drive)
    # KOVA kova_teslasteer_1210: the 0x3A1 page 0 driver buckle is 0 (unbuckled) in these frames (이 장들의 버클은 0 = 풀림)
    self.assertTrue(ret.seatbeltUnlatched)

    values["DAS_settings"] = {"DAS_autosteerEnabled": 1}
    ret = self.h.step(values)
    self.assertTrue(ret.invalidLkasSetting)

  def test_any_latch_not_closed_is_open(self):
    self.assertEqual(len(GEN2_DOOR_LATCHES), 5)  # front left, rear left, front right, rear right, trunk
    ret = self.h.run(150, CLOSED_DOORS)
    self.assertTrue(ret.canValid)
    self.assertFalse(ret.doorOpen)
    for msg, sig in GEN2_DOOR_LATCHES:
      for latch in (0, 1, 3, 4, 5, 6, 7, 8):  # SNA, OPENED, CLOSING, OPENING, AJAR, TIMEOUT, DEFAULT, FAULT
        with self.subTest(sig=sig, latch=latch):
          ret = self.h.step(merge(CLOSED_DOORS, {msg: {sig: latch}}))
          self.assertTrue(ret.doorOpen)
          self.assertTrue(ret.canValid)
          ret = self.h.step(CLOSED_DOORS)
          self.assertFalse(ret.doorOpen)

  def test_vehicle_bus_gap_keeps_can_valid(self):
    values = merge(CLOSED_DOORS, {"ID3F5VCFRONT_lighting": {"VCFRONT_indicatorRightRequest": 1}})
    ret = self.h.run(150, values)
    self.assertTrue(ret.canValid)
    self.assertFalse(ret.doorOpen)
    self.assertTrue(ret.rightBlinker)
    # the whole bus or any single body message stops: doors read open, no turn signal, the rest stays valid
    for skip in (VEHICLE_BUS_MSGS,) + tuple((name,) for name in VEHICLE_BUS_MSGS):
      with self.subTest(skip=skip):
        ret = self.h.run(150, values, skip=skip)
        self.assertFalse(self.vehicle_parser().body_valid)
        self.assertTrue(ret.canValid)
        self.assertFalse(ret.canTimeout)
        self.assertTrue(ret.doorOpen)
        self.assertFalse(ret.leftBlinker)
        self.assertFalse(ret.rightBlinker)
        # recovers as soon as the messages are back
        ret = self.h.run(3, values)
        self.assertTrue(self.vehicle_parser().body_valid)
        self.assertFalse(ret.doorOpen)
        self.assertTrue(ret.rightBlinker)

  def test_stale_party_inputs_invalidate_can(self):
    for name, key in (("DAS_settings", Bus.party), ("DI_speed", Bus.party), ("DAS_statusGen2", Bus.ap_party),
                      ("DAS_steeringControl", Bus.ap_party)):
      with self.subTest(name=name):
        self.setUp()
        ret = self.h.run(150, CLOSED_DOORS)
        self.assertTrue(ret.canValid)
        ret = self.h.run(150, CLOSED_DOORS, skip=(name,))
        self.assertFalse(self.parsers[key].can_valid)
        self.assertFalse(ret.canValid)

  def test_without_vehicle_bus_doors_read_open(self):
    fingerprint = gen2_fingerprint()
    for addr in GEN2_REQUIRED_MSGS[CANBUS.vehicle]:
      del fingerprint[CANBUS.vehicle][addr]
    CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
    self.assertTrue(CP.kovaFlags & TeslaKovaFlags.GEN2_LAYOUT)
    self.assertFalse(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS)
    h = CanHarness(CP)
    self.assertNotIn(Bus.adas, h.parsers)
    ret = h.run(150)
    self.assertTrue(ret.canValid)
    self.assertTrue(ret.doorOpen)
    self.assertFalse(ret.leftBlinker)
    self.assertFalse(ret.rightBlinker)

  def test_di_speed_sna_keeps_last_valid_speed(self):
    self.assertAlmostEqual(DI_SPEED_SNA_KPH, 287.6, places=6)
    ret = self.h.run(100, merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": 36.0}}))
    self.assertAlmostEqual(ret.vEgoRaw, 10.0, places=2)
    for _ in range(10):
      ret = self.h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": DI_SPEED_SNA_KPH}}))
      self.assertAlmostEqual(ret.vEgoRaw, 10.0, places=2)
      self.assertLess(ret.vEgo, 11.0)
    ret = self.h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": 18.0}}))
    self.assertAlmostEqual(ret.vEgoRaw, 5.0, places=2)
    # the highest valid value just below SNA is still read
    ret = self.h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": DI_SPEED_SNA_KPH - 0.08}}))
    self.assertAlmostEqual(ret.vEgoRaw, (DI_SPEED_SNA_KPH - 0.08) / 3.6, places=2)

  def test_regular_platform_speed_unchanged(self):
    # existing platforms keep reading the raw DI_vehicleSpeed, SNA included
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    ret = h.run(100, {"DI_speed": {"DI_vehicleSpeed": 36.0}})
    self.assertAlmostEqual(ret.vEgoRaw, 10.0, places=2)
    ret = h.step({"DI_speed": {"DI_vehicleSpeed": DI_SPEED_SNA_KPH}})
    self.assertAlmostEqual(ret.vEgoRaw, DI_SPEED_SNA_KPH / 3.6, places=2)


if __name__ == "__main__":
  unittest.main()
