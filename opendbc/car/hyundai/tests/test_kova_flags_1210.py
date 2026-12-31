"""KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20 '그렇게 해줘'): CarParams.kovaFlags.

The car flags KOVA added (Hyundai CANFD_ANGLE_STEERING, CANFD_LONGITUDINAL_CANDIDATE, CANFD_RADAR_GROUP3, CANFD_SIDE_CELLS,
CarParams.kovaSpasBlinker; Tesla PASSIVE_ONLY, GEN2_LAYOUT, GEN2_VEHICLE_BUS; CarParams.kovaAlwaysOnLateralLfaOnly) moved from
CarParams.flags and the two KOVA Bool fields into the KOVA field CarParams.kovaFlags. The stock flag classes are as in
commaai/opendbc 5cb4ca34, the flags are set under the same conditions as before, the panda safety param is the same, and the
car code reads only the new field.
KOVA kova_adrvonly2_1210: 우리가 더한 차 표시를 kovaFlags 칸으로 옮김 — 순정 표시 묶음은 순정과 같고, 표시는 전과 같은 조건에서
서고, 판다 값은 같고, 차 코드는 새 칸만 읽는지 본다."""
import os
import re
import unittest
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.fingerprints import FW_VERSIONS
from opendbc.car.hyundai import hyundaicanfd, spas_blinker, stock_auto_cruise, stock_hda_road, stock_hda_sync
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.radar_interface import GROUP3_MSG_COUNT, GROUP3_MSG_LEN, GROUP3_START_ADDR, RadarInterface
from opendbc.car.hyundai.values import (CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR as HCAR, HyundaiFlags,
                                       HyundaiKovaFlags, HyundaiSafetyFlags)
from opendbc.car.kova_flags import KovaFlags, kova_flags
from opendbc.car.tesla.interface import CarInterface as TeslaInterface
from opendbc.car.tesla.values import CANBUS as TCAN, CAR as TCAR, GEN2_REQUIRED_MSGS, KOVA_PLATFORM_FLAGS, TeslaFlags, TeslaKovaFlags

# commaai/opendbc 5cb4ca34 (kovapilot af90646a4 opendbc_repo): the stock members, name -> value
STOCK_HYUNDAI_FLAGS = {
  'CANFD_LKA_STEER_MSG': 1, 'CANFD_ALT_BUTTONS': 2, 'CANFD_ALT_GEARS': 4, 'CANFD_CAMERA_SCC': 8, 'ALT_LIMITS': 16,
  'CANFD_ENABLE_BLINKERS': 32, 'CANFD_ALT_GEARS_2': 64, 'SEND_LFA': 128, 'USE_FCA': 256, 'CANFD_LKA_STEER_MSG_ALT': 512,
  'HYBRID': 1024, 'EV': 2048, 'MANDO_RADAR': 4096, 'CANFD': 8192, 'CANFD_RADAR_SCC': 16384, 'CAMERA_SCC': 32768,
  'CHECKSUM_CRC8': 65536, 'CHECKSUM_6B': 131072, 'LEGACY': 262144, 'UNSUPPORTED_LONGITUDINAL': 524288,
  'CANFD_NO_RADAR_DISABLE': 1048576, 'CLUSTER_GEARS': 2097152, 'TCU_GEARS': 4194304, 'MIN_STEER_32_MPH': 8388608,
  'HAS_LDA_BUTTON': 16777216, 'FCEV': 33554432, 'ALT_LIMITS_2': 67108864, 'HAS_BSM': 134217728,
}
STOCK_TESLA_FLAGS = {'LONG_CONTROL': 1, 'MISSING_DAS_SETTINGS': 4, 'DAS_STEERING_3_BIT_DEPRECATED': 2}
MOVED_NAMES = ("CANFD_ANGLE_STEERING", "CANFD_LONGITUDINAL_CANDIDATE", "CANFD_RADAR_GROUP3", "CANFD_SIDE_CELLS")
TESLA_MOVED_NAMES = ("PASSIVE_ONLY", "GEN2_LAYOUT", "GEN2_VEHICLE_BUS")
ODB = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def members(cls):
  return {m.name: int(m.value) for m in cls.__members__.values()}


def ioniq9_fingerprint(angle=True, long=True, group3=True, cells=True, spas=True):
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config, on in ((CANFD_ANGLE_STEERING_PROFILE, angle), (CANFD_ANGLE_LONGITUDINAL_PROFILE, long)):
    if on:
      for requirement in config.required_messages:
        fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  if group3:
    for addr in range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT):
      fingerprint[CAN.ACAN][addr] = GROUP3_MSG_LEN
  if cells:
    fingerprint[CAN.CAM][0x162] = 32
  if spas:
    fingerprint[CAN.ECAN].update({0x165: 24, 0x16A: 32, 0x3C1: 8})
  return fingerprint


def ioniq9_fw():
  return [structs.CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0])
          for (ecu, address, _), versions in FW_VERSIONS[HCAR.HYUNDAI_IONIQ_9].items()]


def ioniq9(alpha_long=False, **kw):
  return HyundaiInterface.get_params(HCAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(**kw), ioniq9_fw(), alpha_long, False, False)


def tesla_gen2_fingerprint(vehicle_bus=True):
  fingerprint = gen_empty_fingerprint()
  for bus, addrs in GEN2_REQUIRED_MSGS.items():
    for addr in addrs:
      fingerprint[bus][addr] = 8
  fingerprint[TCAN.autopilot_party][0x399] = 8
  fingerprint[TCAN.autopilot_party][0x489] = 8
  if not vehicle_bus:
    fingerprint[TCAN.vehicle].pop(0x3F5)
  return fingerprint


class TestKovaFlagsField(unittest.TestCase):
  def test_field(self):
    fields = structs.CarParams.schema.fields
    self.assertEqual(80, fields["kovaFlags"].proto.ordinal.explicit)
    self.assertEqual("uint32", str(fields["kovaFlags"].proto.slot.type.which()))
    # the two earlier KOVA fields keep their numbers, renamed the stock way and no longer set
    self.assertEqual(78, fields["kovaSpasBlinkerDEPRECATED"].proto.ordinal.explicit)
    self.assertEqual(79, fields["kovaAlwaysOnLateralLfaOnlyDEPRECATED"].proto.ordinal.explicit)
    self.assertNotIn("kovaSpasBlinker", fields)
    self.assertNotIn("kovaAlwaysOnLateralLfaOnly", fields)
    self.assertEqual(80, max(f.proto.ordinal.explicit for f in fields.values() if f.proto.ordinal.which() == "explicit"))

  def test_stock_flag_classes_as_upstream(self):
    self.assertEqual(STOCK_HYUNDAI_FLAGS, members(HyundaiFlags))
    self.assertEqual(STOCK_TESLA_FLAGS, members(TeslaFlags))
    for name in MOVED_NAMES:
      self.assertFalse(hasattr(HyundaiFlags, name), name)
    for name in TESLA_MOVED_NAMES:
      self.assertFalse(hasattr(TeslaFlags, name), name)

  def test_kova_flag_values(self):
    self.assertEqual({"CANFD_ANGLE_STEERING": 1, "CANFD_LONGITUDINAL_CANDIDATE": 2, "CANFD_RADAR_GROUP3": 4, "CANFD_SIDE_CELLS": 8,
                      "SPAS_BLINKER": 16,
                      # KOVA kova_latdelay_1219: + the steering torque limit bits (kova_steer_limit.py)
                      "STEER_TORQUE_LIMIT_288": 64, "STEER_TORQUE_LIMIT_320": 128, "STEER_TORQUE_LIMIT_352": 256,
                      "STEER_TORQUE_LIMIT_384": 512,
                      # KOVA kova_sorfixb_1230: + the Denso front radar tracks (radar_interface.py, set from the fingerprint)
                      "DENSO_RADAR": 1024,
                      # KOVA kova_longsm4_1231: + the CAN-FD SCC stop form (canfd_stop_form.py, card's bit once per start)
                      "CANFD_STOP_FORM": 2048},
                     {k: v for k, v in members(HyundaiKovaFlags).items() if k != "CANFD_ADRV_HOLD_FP"})
    self.assertEqual({"PASSIVE_ONLY": 1, "GEN2_LAYOUT": 2, "GEN2_VEHICLE_BUS": 4}, members(TeslaKovaFlags))
    self.assertEqual({"ALWAYS_ON_LATERAL_LFA_ONLY": 2 ** 31}, members(KovaFlags))
    # brand flags from the lowest bit up, brand-independent ones from the highest bit down: they never meet
    brand_top = max(max(members(HyundaiKovaFlags).values()), max(members(TeslaKovaFlags).values()))
    self.assertLess(brand_top, min(members(KovaFlags).values()))

  def test_kova_flags_reader(self):
    self.assertEqual(0, kova_flags(SimpleNamespace()))
    self.assertEqual(5, kova_flags(SimpleNamespace(kovaFlags=5)))
    CP = structs.CarParams.new_message()
    self.assertEqual(0, kova_flags(CP))
    CP.kovaFlags = 2 ** 31 | 1
    self.assertEqual(2 ** 31 | 1, kova_flags(CP.as_reader()))


class TestHyundaiMoved(unittest.TestCase):
  def test_set_under_the_old_conditions(self):
    full = ioniq9()
    self.assertEqual(int(HyundaiKovaFlags.CANFD_ANGLE_STEERING | HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE |
                         HyundaiKovaFlags.CANFD_RADAR_GROUP3 | HyundaiKovaFlags.CANFD_SIDE_CELLS | HyundaiKovaFlags.SPAS_BLINKER),
                     full.kovaFlags)
    self.assertEqual(0, full.flags & ~sum(STOCK_HYUNDAI_FLAGS.values()), "no bit above the stock ones in CarParams.flags")
    self.assertFalse(full.kovaSpasBlinkerDEPRECATED)
    for kw, bit in (({"angle": False}, HyundaiKovaFlags.CANFD_ANGLE_STEERING), ({"long": False}, HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE),
                    ({"group3": False}, HyundaiKovaFlags.CANFD_RADAR_GROUP3), ({"cells": False}, HyundaiKovaFlags.CANFD_SIDE_CELLS),
                    ({"spas": False}, HyundaiKovaFlags.SPAS_BLINKER)):
      with self.subTest(**kw):
        CP = ioniq9(**kw)
        self.assertFalse(CP.kovaFlags & bit)
        if bit != HyundaiKovaFlags.CANFD_ANGLE_STEERING:
          self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING)

  def test_panda_param(self):
    # the panda safety param keeps its own bits: 1024 for angle steering, from the new field
    for alpha_long in (False, True):
      for angle in (False, True):
        with self.subTest(alpha_long=alpha_long, angle=angle):
          CP = ioniq9(alpha_long=alpha_long, angle=angle, long=angle)
          param = CP.safetyConfigs[-1].safetyParam
          self.assertEqual(angle, bool(param & HyundaiSafetyFlags.CANFD_ANGLE_STEERING))
          self.assertEqual(angle, CP.steerControlType == structs.CarParams.SteerControlType.angle)
          self.assertEqual(0, param & (HyundaiSafetyFlags.CANFD_SPAS_BLINKER | HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD))

  def test_readers_take_the_new_field_only(self):
    full = ioniq9(alpha_long=True)
    full.alternativeExperience = 0
    full.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
    # the same CarParams with the KOVA bits in the old places of CarParams.flags instead
    old = full.as_reader().as_builder()
    old.flags = int(old.flags) | (2 ** 28) | (2 ** 29) | (2 ** 30) | (2 ** 31)
    old.kovaFlags = 0
    old.kovaSpasBlinkerDEPRECATED = True
    for name, f in (("stock_lfa_green_supported", hyundaicanfd.stock_lfa_green_supported),
                    ("lane_departure_haptic_supported", hyundaicanfd.lane_departure_haptic_supported),
                    ("stock_hands_off_clear_supported", stock_hda_road.stock_hands_off_clear_supported),
                    ("stock_hda_sync_supported", stock_hda_sync.stock_hda_sync_supported),
                    ("spas_blinker_enabled", spas_blinker.spas_blinker_enabled)):
      with self.subTest(name):
        self.assertTrue(f(full), name)
        self.assertFalse(f(old), name)
    stock = ioniq9()
    self.assertTrue(stock_auto_cruise.stock_auto_cruise_supported(stock))
    old_stock = stock.as_reader().as_builder()
    old_stock.flags = int(old_stock.flags) | (2 ** 28)
    old_stock.kovaFlags = 0
    self.assertFalse(stock_auto_cruise.stock_auto_cruise_supported(old_stock))
    self.assertTrue(RadarInterface(full).group3)
    self.assertFalse(RadarInterface(old).group3)

  def test_controller_and_state_cache_follow_the_new_field(self):
    CP = ioniq9()
    CI = HyundaiInterface(CP)
    self.assertTrue(CI.CC.flag_angle_steering and CI.CS.flag_angle_steering and CI.CS.flag_side_cells)
    CP.kovaFlags = 0
    CI.CC.read_flags()
    CI.CS.read_flags()
    self.assertFalse(CI.CC.flag_angle_steering or CI.CS.flag_angle_steering or CI.CS.flag_side_cells)


class TestTeslaMoved(unittest.TestCase):
  def test_hw45_flags(self):
    self.assertEqual({TCAR.TESLA_MODEL_Y_HW45: TeslaKovaFlags.PASSIVE_ONLY}, KOVA_PLATFORM_FLAGS)
    for vehicle_bus, kova in ((True, 7), (False, 3)):
      with self.subTest(vehicle_bus=vehicle_bus):
        CP = TeslaInterface.get_params(TCAR.TESLA_MODEL_Y_HW45, tesla_gen2_fingerprint(vehicle_bus), [], False, False, False)
        self.assertEqual(kova, CP.kovaFlags)
        self.assertEqual(0, CP.flags & (8 | 16 | 32))
        self.assertEqual(not vehicle_bus, CP.dashcamOnly)
    other = TeslaInterface.get_params(TCAR.TESLA_MODEL_Y, tesla_gen2_fingerprint(), [], False, False, False)
    self.assertEqual(0, other.kovaFlags)

  def test_gen2_readers(self):
    CP = TeslaInterface.get_params(TCAR.TESLA_MODEL_Y_HW45, tesla_gen2_fingerprint(), [], False, False, False)
    CI = TeslaInterface(CP)
    self.assertTrue(CI.CC.gen2_layout)
    CP2 = CP.as_reader().as_builder()
    CP2.kovaFlags = 0
    CP2.flags = int(CP2.flags) | 8 | 16 | 32
    self.assertFalse(TeslaInterface(CP2).CC.gen2_layout)


class TestNoOldReads(unittest.TestCase):
  def test_car_code_reads_the_new_field(self):
    pattern = re.compile(r"HyundaiFlags\.(" + "|".join(MOVED_NAMES) + r")\b|TeslaFlags\.(" + "|".join(TESLA_MOVED_NAMES) +
                         r")\b|\bkovaSpasBlinker\b(?!DEPRECATED)|\bkovaAlwaysOnLateralLfaOnly\b(?!DEPRECATED)")
    found = []
    for root, _, names in os.walk(os.path.join(ODB, "opendbc", "car")):
      if os.sep + "tests" in root:
        continue
      for name in names:
        if not name.endswith(".py"):
          continue
        path = os.path.join(root, name)
        for no, line in enumerate(open(path, encoding="utf-8"), 1):
          code = line.split("#", 1)[0]
          if pattern.search(code) and '"""' not in line:
            found.append(f"{os.path.relpath(path, ODB)}:{no}")
    self.assertEqual([], found)


if __name__ == "__main__":
  unittest.main()
