"""KOVA stock HDA road class copy (NAV_0x4A3) and stock hands-off warning clear (LFA 0x12A), see stock_hda_road.py."""
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import stock_hda_road as hr
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_stock_hda_sync import ioniq9_cp
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter
ROAD = ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD
HANDS_OFF = ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR


def _decode(name, bus, dat, addr):
  cp = CANParser(DBC[CAR.HYUNDAI_IONIQ_9][Bus.pt], [(name, float("nan"))], bus)
  cp.message_states[addr].ignore_counter = True
  cp.update([(1_000_000, [(addr, bytes(dat), bus)])])
  return dict(cp.vl[name]), cp.ts_nanos[name]


class TestStockHdaRoadMessages(unittest.TestCase):
  def setUp(self):
    self.CP = ioniq9_cp(alt_exp=ROAD | HANDS_OFF)
    self.CAN = CanBus(self.CP)
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])

  def test_nav_copy_changes_only_road_class(self):
    logged = [bytes([0x40 | lc, sl, 0x9A, 0x41, 0x26, tun, 0x01, 0x00]) for lc in (0, 1, 2, 5) for sl in (0, 50, 80, 100) for tun in (0, 1)]
    logged.append(bytes([0xFF] * 8))
    for dat in logged:
      nav, _ = _decode("NAV_0x4A3", self.CAN.ECAN, dat, 0x4A3)
      addr, out, bus = hr.create_nav_road_highway(self.packer, self.CAN, nav)
      self.assertEqual((addr, bus), (0x4A3, self.CAN.CAM))
      expected = dat if dat[0] & 0x7 == 7 else bytes([(dat[0] & 0xF8) | 1]) + dat[1:]
      self.assertEqual(bytes(out), expected, dat.hex())

  def test_lfa_copy_clears_only_hands_off(self):
    base = {"COUNTER": 0x5C, "LKA_OptUsmSta": 2, "LKA_RcgSta": 3, "LKA_SysIndReq": 2, "StrTqReqVal": -1024, "LKA_UsmMod": 1,
            "Damping_Gain": 100, "FCA_LO_WrnSta": 1, "ELK_SymbDisp": 3}
    for sound, warning, expected_wrn in ((0, 0, 0), (1, 4, 0), (1, 5, 0), (0, 6, 0), (1, 9, 9), (0, 2, 2)):
      _, stock, _ = self.packer.make_can_msg("LFA", self.CAN.CAM, {**base, "LKA_HndsoffSnd": sound, "LKA_SysWrn": warning})
      lfa, _ = _decode("LFA", self.CAN.CAM, stock, 0x12A)
      addr, out, bus = hr.create_lfa_hands_off_cleared(self.packer, self.CAN, lfa)
      self.assertEqual((addr, bus), (0x12A, self.CAN.ECAN))
      got, ts = _decode("LFA", self.CAN.ECAN, out, 0x12A)
      self.assertGreater(ts["COUNTER"], 0)  # checksum valid
      self.assertEqual((got["LKA_HndsoffSnd"], got["LKA_SysWrn"]), (0, expected_wrn))
      for name, value in lfa.items():
        if name not in ("CHECKSUM", "LKA_HndsoffSnd", "LKA_SysWrn"):
          self.assertEqual(got[name], value, name)
      diff = bytes(a ^ b for a, b in zip(stock, out, strict=True))
      self.assertEqual(diff[2:4] + diff[5:7] + diff[8:], bytes(len(diff[2:4] + diff[5:7] + diff[8:])))
      self.assertEqual(diff[4] & 0xF3, 0)
      self.assertEqual(diff[7] & 0x0F, 0)

  def test_gates(self):
    self.assertTrue(hr.stock_hda_road_enabled(ioniq9_cp(alt_exp=ROAD)))
    self.assertFalse(hr.stock_hda_road_enabled(ioniq9_cp(alt_exp=0)))
    self.assertFalse(hr.stock_hda_road_enabled(ioniq9_cp(alt_exp=HANDS_OFF | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)))
    self.assertFalse(hr.stock_hda_road_enabled(ioniq9_cp(long=False, alt_exp=ROAD)))  # stock longitudinal: never
    self.assertTrue(hr.stock_hands_off_clear_enabled(ioniq9_cp(alt_exp=HANDS_OFF)))
    self.assertTrue(hr.stock_hands_off_clear_enabled(ioniq9_cp(long=False, alt_exp=HANDS_OFF)))
    self.assertFalse(hr.stock_hands_off_clear_enabled(ioniq9_cp(alt_exp=ROAD)))
    for platform in CAR:
      CP = CarInterface.get_params(platform, {i: {} for i in range(8)}, [], True, False, False)
      CP.alternativeExperience = ROAD | HANDS_OFF
      if platform != CAR.HYUNDAI_IONIQ_9:
        self.assertFalse(hr.stock_hda_road_enabled(CP) or hr.stock_hands_off_clear_enabled(CP), platform)

  def test_new_frame(self):
    self.assertTrue(hr.new_frame(100, 0, 100))
    self.assertTrue(hr.new_frame(100, 0, 100 + hr.COPY_MAX_AGE_NS))
    self.assertFalse(hr.new_frame(100, 0, 101 + hr.COPY_MAX_AGE_NS))
    self.assertFalse(hr.new_frame(100, 100, 100))
    self.assertFalse(hr.new_frame(0, 5, 10))  # the car never sent the frame
    self.assertFalse(hr.new_frame(100, 0, None))


class TestStockHdaRoadCarController(unittest.TestCase):
  def _drive(self, alt_exp, lat_active=True, long=True, nav=True, frames=100, lfa_frames=0):
    from opendbc.car.hyundai.carcontroller import CarController
    from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                                 long, False, False)
    controller = CarController(DBC[CP.carFingerprint], CP)
    CP.alternativeExperience = alt_exp  # card sets the flags after the controller exists
    CS = SimpleNamespace(
      out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, standstill=False, gearShifter=GearShifter.drive,
                          cruiseState=SimpleNamespace(available=False)),
      lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
      cruise_info={"COUNTER": 0x20, "MainMode_ACC": 0}, ccnc_161={"LFA_ICON": 0}, ccnc_161_nanos=0,
      cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6,
      lfa_stock={"COUNTER": 3, "LKA_HndsoffSnd": 1, "LKA_SysWrn": 4, "StrTqReqVal": -1024}, lfa_stock_nanos=0,
      nav_road={"LINK_CLASS": 0, "BYTE0_REST": 8, **{f"BYTE{i}": 0 for i in range(1, 8)}}, nav_road_nanos=0)
    if lfa_frames:
      CS.lfa_stock_frames = [{**CS.lfa_stock, "COUNTER": 3 + i} for i in range(lfa_frames)]
    hud_control = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0, leadVisible=False, navigationActive=False)
    CC = SimpleNamespace(enabled=lat_active, latActive=lat_active, cruiseControl=SimpleNamespace(override=False))
    sent = {0x12A: [], 0x4A3: []}
    for frame in range(frames):
      controller.frame = frame
      now = (frame + 1) * 10_000_000
      CS.lfa_stock_nanos = now - 1_000_000  # a new stock LFA frame every controller frame (100 Hz)
      if nav and frame % 20 == 0:
        CS.nav_road_nanos = now - 2_000_000  # a new road info frame every 200 ms (5 Hz)
      for address, dat, bus in controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC, now):
        if address in sent:
          sent[address].append((frame, bus, bytes(dat)))
    return controller, sent

  def test_copies_only_with_flags(self):
    controller, sent = self._drive(ROAD | HANDS_OFF)
    self.assertEqual(len(sent[0x12A]), 100)
    self.assertEqual({bus for _, bus, _ in sent[0x12A]}, {controller.CAN.ECAN})
    self.assertEqual([frame for frame, _, _ in sent[0x4A3]], list(range(0, 100, 20)))
    self.assertEqual({(bus, dat[0] & 0x7) for _, bus, dat in sent[0x4A3]}, {(controller.CAN.CAM, 1)})
    _, sent = self._drive(ROAD)
    self.assertEqual((len(sent[0x12A]), len(sent[0x4A3])), (0, 5))
    _, sent = self._drive(HANDS_OFF)
    self.assertEqual((len(sent[0x12A]), len(sent[0x4A3])), (100, 0))
    _, sent = self._drive(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(sent, {0x12A: [], 0x4A3: []})

  def test_lfa_frames_every_frame_in_order(self):
    packer = CANPacker(DBC[CAR.HYUNDAI_IONIQ_9][Bus.pt])
    cp = CANParser(DBC[CAR.HYUNDAI_IONIQ_9][Bus.pt], [("LFA", float("nan"))], 2)
    frames = [packer.make_can_msg("LFA", 2, {"COUNTER": c, "LKA_HndsoffSnd": c % 2, "LKA_SysWrn": 4}) for c in (7, 8)]
    cp.update([(1_000_000, [(addr, bytes(dat), bus) for addr, dat, bus in frames])])
    out = hr.lfa_frames(cp.vl_all["LFA"], cp.vl["LFA"])
    self.assertEqual([(f["COUNTER"], f["LKA_HndsoffSnd"]) for f in out], [(7, 1), (8, 0)])
    self.assertEqual(out[-1], dict(cp.vl["LFA"]))
    cp.update([(2_000_000, [])])
    self.assertEqual(hr.lfa_frames(cp.vl_all["LFA"], cp.vl["LFA"]), [dict(cp.vl["LFA"])])

  def test_hands_off_copy_for_every_frame(self):
    from opendbc.car.hyundai.carcontroller import CarController
    controller, _ = self._drive(ROAD | HANDS_OFF, frames=1)
    assert isinstance(controller, CarController)
    _, sent = self._drive(ROAD | HANDS_OFF, frames=10, lfa_frames=2)
    counters = [_decode("LFA", 0, dat, 0x12A)[0]["COUNTER"] for _, _, dat in sent[0x12A]]
    self.assertEqual(counters, [3, 4] * 10)

  def test_hands_off_copy_only_while_steering(self):
    _, sent = self._drive(ROAD | HANDS_OFF, lat_active=False)
    self.assertEqual((len(sent[0x12A]), len(sent[0x4A3])), (0, 5))  # the road class copy needs no control

  def test_no_road_copy_without_frames_or_longitudinal(self):
    _, sent = self._drive(ROAD | HANDS_OFF, nav=False)
    self.assertEqual(sent[0x4A3], [])
    _, sent = self._drive(ROAD | HANDS_OFF, long=False)
    self.assertEqual(sent[0x4A3], [])


if __name__ == "__main__":
  unittest.main()
