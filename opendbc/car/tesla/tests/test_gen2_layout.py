import pathlib
import re
import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_safety_CP
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR, DBC, GEN2_REQUIRED_MSGS, TeslaFlags, TeslaSafetyFlags

Ecu = CarParams.Ecu
SAFETY_HEADER = pathlib.Path(__file__).parents[3] / "safety" / "modes" / "tesla.h"


def gen2_fingerprint():
  fingerprint = gen_empty_fingerprint()
  for bus, addrs in GEN2_REQUIRED_MSGS.items():
    for addr in addrs:
      fingerprint[bus][addr] = 8
  fingerprint[CANBUS.autopilot_party][0x489] = 8  # 3-bit DAS_steeringControlType firmware
  return fingerprint


def get_params(candidate, fingerprint, alpha_long=False):
  return CarInterface.get_params(candidate, fingerprint, [], alpha_long, False, False)


class TestTeslaGen2Layout(unittest.TestCase):
  def test_flag_values_are_unique(self):
    # Keep the existing KOVA values; new Gen2 flags must not reuse any of them
    self.assertEqual(TeslaFlags.PASSIVE_ONLY, 8)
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
        self.assertTrue(CP.flags & TeslaFlags.PASSIVE_ONLY)
        self.assertTrue(CP.flags & TeslaFlags.GEN2_LAYOUT)
        self.assertTrue(CP.flags & TeslaFlags.GEN2_VEHICLE_BUS)
        self.assertTrue(CP.dashcamOnly)
        self.assertTrue(CP.radarUnavailable)
        self.assertFalse(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertTrue(CP.pcmCruise)
        self.assertEqual(CP.steerControlType, CarParams.SteerControlType.angle)
        self.assertEqual(len(CP.safetyConfigs), 1)
        self.assertEqual(CP.safetyConfigs[0].safetyModel, CarParams.SafetyModel.tesla)
        self.assertEqual(CP.safetyConfigs[0].safetyParam, TeslaSafetyFlags.GEN2_LAYOUT)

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
        self.assertEqual([c.safetyModel for c in CP.safetyConfigs], [CarParams.SafetyModel.noOutput])
        gen2_layout = not add and (bus, addr) != (CANBUS.autopilot_party, 0x399)
        self.assertEqual(bool(CP.flags & TeslaFlags.GEN2_LAYOUT), gen2_layout)
        self.assertEqual(bool(CP.flags & TeslaFlags.GEN2_VEHICLE_BUS), gen2_layout and (bus, addr) != (CANBUS.vehicle, 0x3F5))

  def test_gen2_layout_on_regular_platform_is_read_only(self):
    CP = get_params(CAR.TESLA_MODEL_Y, gen2_fingerprint())
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.flags & TeslaFlags.GEN2_LAYOUT)
    self.assertEqual(CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.GEN2_LAYOUT, 0)

    # Existing layout with UI_warning is unchanged
    fingerprint = gen2_fingerprint()
    fingerprint[CANBUS.party][0x311] = 7
    CP = get_params(CAR.TESLA_MODEL_Y, fingerprint)
    self.assertFalse(CP.dashcamOnly)
    self.assertEqual(CP.safetyConfigs[0].safetyParam, 0)

  def test_model_y_and_model_y_l_are_separate(self):
    # HW45 uses the regular Model Y specs and the lateral limits that panda enforces
    self.assertEqual(CAR.TESLA_MODEL_Y_HW45.config.specs.wheelbase, CAR.TESLA_MODEL_Y.config.specs.wheelbase)
    self.assertAlmostEqual(get_safety_CP().wheelbase, 2.89, places=5)
    assert "wheelbase = 2.89f" in SAFETY_HEADER.read_text()
    # Model Y L (wheelbase 3.040 m) responses reported by an external fork are not identified as any platform
    for version in (b"TeMYG4_Main_0.0.0 (78),Y4OC.E80.003.07.0",
                    b"\x01\x0113\x04\x00\x01\x00\x00\x01\x01\x00\x00\x00\x00\x00\x00\xff\xff"):
      with self.subTest(version=version):
        fw = [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=version)]
        exact, matches = match_fw_to_car(fw, "", log=False)
        self.assertEqual(matches, set())


class TestTeslaGen2CarState(unittest.TestCase):
  def setUp(self):
    self.CP = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint())
    self.CS = CarState(self.CP)
    self.parsers = CarState.get_can_parsers(self.CP)
    self.CS.update(self.parsers)  # registers the messages the parser reads
    self.packers = {Bus.party: CANPacker(DBC[self.CP.carFingerprint][Bus.party]),
                    Bus.ap_party: CANPacker(DBC[self.CP.carFingerprint][Bus.party]),
                    Bus.adas: CANPacker(DBC[self.CP.carFingerprint][Bus.adas])}
    self.dbcs = {Bus.party: DBCFile(DBC[self.CP.carFingerprint][Bus.party]),
                 Bus.ap_party: DBCFile(DBC[self.CP.carFingerprint][Bus.party]),
                 Bus.adas: DBCFile(DBC[self.CP.carFingerprint][Bus.adas])}
    self.frame = 0
    self.t = 0
    self.can_valid = {}

  def _step(self, values, skip=()):
    for key, parser in self.parsers.items():
      frames = []
      for state in parser.message_states.values():
        if state.name in skip:
          continue
        msg_values = dict(values.get(state.name, {}))
        for sig in self.dbcs[key].name_to_msg[state.name].sigs.values():
          if sig.name.endswith("Counter"):
            msg_values[sig.name] = self.frame % (1 << sig.size)
        frames.append(self.packers[key].make_can_msg(state.name, parser.bus, msg_values))
      parser.update([(self.t, frames)])
      self.can_valid[key] = parser.can_valid  # evaluated every frame, as the car interface does
    self.frame += 1
    self.t += 20_000_000  # 50 Hz
    return self.CS.update(self.parsers)

  def test_reads_gen2_messages(self):
    assert Bus.adas in self.parsers
    self.assertEqual(self.parsers[Bus.adas].bus, CANBUS.vehicle)
    values = {"VehicleStatus": {"allDoorsClosed": 1},
              "DAS_statusGen2": {"DAS_blindSpotRearLeft": 1},
              "ID3F5VCFRONT_lighting": {"VCFRONT_indicatorLeftRequest": 2},
              "DAS_settings": {"DAS_autosteerEnabled": 0},
              "DI_systemStatus": {"DI_gear": 4}}
    for _ in range(150):
      ret = self._step(values)
    self.assertEqual(set(self.can_valid), set(self.parsers))
    self.assertTrue(all(self.can_valid.values()))
    self.assertNotIn(0x311, self.parsers[Bus.party].addresses)   # UI_warning
    self.assertNotIn(0x39B, self.parsers[Bus.ap_party].addresses)  # DAS_status
    self.assertNotIn(0x293, self.parsers[Bus.ap_party].addresses)  # DAS_settings is read on the party bus
    assert 0x293 in self.parsers[Bus.party].addresses
    self.assertFalse(ret.doorOpen)
    self.assertTrue(ret.leftBlindspot)
    self.assertFalse(ret.rightBlindspot)
    self.assertTrue(ret.leftBlinker)
    self.assertFalse(ret.rightBlinker)
    self.assertFalse(ret.invalidLkasSetting)
    # No per-seat buckle source is validated: never reported as latched
    self.assertTrue(ret.seatbeltUnlatched)

    values["VehicleStatus"] = {"allDoorsClosed": 0}
    values["DAS_settings"] = {"DAS_autosteerEnabled": 1}
    ret = self._step(values)
    self.assertTrue(ret.doorOpen)
    self.assertTrue(ret.invalidLkasSetting)

  def test_stale_inputs_invalidate_can(self):
    for name, key in (("VehicleStatus", Bus.party), ("DAS_settings", Bus.party),
                      ("DAS_statusGen2", Bus.ap_party), ("ID3F5VCFRONT_lighting", Bus.adas)):
      with self.subTest(name=name):
        self.setUp()
        for _ in range(150):
          self._step({})
        self.assertTrue(all(self.can_valid.values()))
        for _ in range(150):
          self._step({}, skip=(name,))
        self.assertFalse(self.can_valid[key])
        # the other buses are unaffected
        self.assertTrue(all(v for k, v in self.can_valid.items() if k != key))


if __name__ == "__main__":
  unittest.main()
