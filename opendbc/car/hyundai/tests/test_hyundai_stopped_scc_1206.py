"""KOVA kova_stopaeb2_1206 (janpoo 2026-12-05 23:49:19 '그래 그렇게 하자'): A and E1, the opendbc part.

A: the stock camera SCC object (SCC_CONTROL on the camera bus: ACC_ObjDist, ACC_ObjRelSpd read with 12 bits) is one more group 3
radar point with the fixed trackId SCC_TRACK_ID, on cars whose SCC_CONTROL kovapilot builds from that frame
(CANFD_LONGITUDINAL_CANDIDATE): only 0 < ACC_ObjDist < 150 m, the first cycle of a jump of more than 3 m or 1 m/s is left out
(carrot _update_scc), no frame since the last cycle gives no point. ObjValid and OBJ_STATUS are not used.
E1: with CarControl.kovaStoppedLeadBrake the copied SCC_CONTROL goes down 0.2 m/s^2 a frame (jerk 10) with JerkLowerLimit 10;
without it every byte is as before. Panda takes those frames as the others (it checks the request values only, see
safety/tests/test_hyundai_canfd_stopped_lead_1206.py).

KOVA: 순정 SCC 물체를 고정 trackId 레이더 점으로(0~150 m, 3 m·1 m/s 넘게 튄 첫 주기 버림), E1 때만 감속 내림 0.2/프레임·JerkLowerLimit 10."""
import itertools
import types
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.hyundaicanfd import STOPPED_LEAD_JERK, CanBus, create_acc_control_from_stock
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import SCC_MAX_DIST, SCC_TRACK_ID, RadarInterface
from opendbc.car.hyundai.standstill_hold import HoldFrame
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_radar_group3 import Group3Feed, ioniq9_fingerprint, ioniq9_params, obj
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car import gen_empty_fingerprint

DBC_PT = "hyundai_canfd_generated"


class SccFeed(Group3Feed):
  """Group3Feed with the camera SCC_CONTROL frame at 50 Hz (every other card loop) on the camera bus."""
  def __init__(self, CP):
    super().__init__(CP)
    self.scc_packer = CANPacker(DBC_PT)
    self.cam = CanBus(CP).CAM
    self.scc = None  # (ACC_ObjDist, ACC_ObjRelSpd) or None for no frame
    self.loop = 0

  def step(self, msgs):
    self.loop += 1
    if self.scc is not None and self.loop % 2 == 0:
      d, v = self.scc
      msgs = list(msgs) + [CanData(*self.scc_packer.make_can_msg("SCC_CONTROL", self.cam, {"ACC_ObjDist": d, "ACC_ObjRelSpd": v}))]
    return super().step(msgs)

  def cycle(self, objects, skip=()):
    """One radar cycle with the SCC frames of this cycle before the group 3 frames (the last card loop has them)."""
    outs = [self.step([]) for _ in range(4)]
    outs.append(self.step(self.cycle_msgs(objects, skip)))
    return [o for o in outs if o is not None]

  def scc_points(self, objects=()):
    outs = self.cycle(list(objects))
    assert len(outs) == 1, len(outs)
    return [p for p in outs[0].points if p.trackId == SCC_TRACK_ID], [p for p in outs[0].points if p.trackId != SCC_TRACK_ID]


class TestSccRadarPoint(unittest.TestCase):
  def setUp(self):
    self.CP = ioniq9_params(ioniq9_fingerprint())
    self.assertTrue(self.CP.kovaFlags & HyundaiKovaFlags.CANFD_RADAR_GROUP3)
    self.assertTrue(self.CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE)
    self.feed = SccFeed(self.CP)
    self.feed.warm_up()

  def test_standing_car_point_after_the_first_cycle(self):
    # 7df 20:23:35.65: 77.5 m, -17.5 m/s (12 bits; the 9 bit read gave +33.7)
    self.feed.scc = (77.5, -17.5)
    scc, _ = self.feed.scc_points()
    self.assertEqual(scc, [])  # appeared from nothing: a jump from the last cycle (0, 0)
    for k in range(5):
      d = 77.5 - 0.9 * (k + 1)
      self.feed.scc = (d, -17.5)
      scc, _ = self.feed.scc_points()
      self.assertEqual(len(scc), 1)
      self.assertAlmostEqual(scc[0].dRel, d, places=4)
      self.assertAlmostEqual(scc[0].vRel, -17.5, places=4)
      self.assertEqual(scc[0].yRel, 0.0)

  def test_fast_closing_reads_12_bits(self):
    for v in (-17.5, -30.0, -16.5, -5.0, 0.0, 3.2):
      self.feed.scc = (60.0, v)
      self.feed.scc_points()
      scc, _ = self.feed.scc_points()
      self.assertEqual(len(scc), 1, v)
      self.assertAlmostEqual(scc[0].vRel, v, places=4)

  def test_distance_range(self):
    for d, kept in ((0.0, False), (0.05, True), (100.0, True), (149.9, True), (SCC_MAX_DIST, False), (204.7, False)):
      self.feed.scc = (d, -1.0)
      self.feed.scc_points()
      scc, _ = self.feed.scc_points()
      self.assertEqual(len(scc), int(kept), d)

  def test_jump_drops_only_its_first_cycle(self):
    self.feed.scc = (50.0, -5.0)
    self.feed.scc_points()
    self.assertEqual(len(self.feed.scc_points()[0]), 1)
    for jump in ((53.2, -5.0), (50.0, -6.2), (40.0, -5.0)):
      self.feed.scc = jump
      self.assertEqual(self.feed.scc_points()[0], [], jump)
      self.assertEqual(len(self.feed.scc_points()[0]), 1, jump)
      self.feed.scc = (50.0, -5.0)
      self.feed.scc_points()
      self.feed.scc_points()
    # within 3 m and 1 m/s: kept every cycle
    for d, v in ((52.9, -5.0), (50.1, -5.9), (49.0, -5.5)):
      self.feed.scc = (d, v)
      self.assertEqual(len(self.feed.scc_points()[0]), 1, (d, v))

  def test_no_frame_no_point(self):
    self.feed.scc = (40.0, -2.0)
    self.feed.scc_points()
    self.assertEqual(len(self.feed.scc_points()[0]), 1)
    self.feed.scc = None
    self.assertEqual(self.feed.scc_points()[0], [])

  def test_group3_points_unchanged(self):
    objects = [obj(5, 30.0, 0.5, -2.0), obj(9, 60.0, -3.5, 1.0)]
    ref = SccFeed(self.CP)
    ref.warm_up()
    self.feed.scc = (31.0, -2.0)
    for _ in range(3):
      _, others = self.feed.scc_points(objects)
      _, ref_points = ref.scc_points(objects)
      self.assertEqual([(p.trackId, p.dRel, p.yRel, p.vRel) for p in others], [(p.trackId, p.dRel, p.yRel, p.vRel) for p in ref_points])

  def test_only_with_the_camera_frame_cars(self):
    # group 3 without the longitudinal candidate (EV6 test fingerprint): no SCC parser, group 3 as before
    fingerprint = gen_empty_fingerprint()
    for addr in range(0x400, 0x400 + 30):
      fingerprint[1][addr] = 24
    CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], False, False, False)
    self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_RADAR_GROUP3)
    self.assertFalse(CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE)
    RI = RadarInterface(CP)
    self.assertIsNone(RI.scc)
    self.assertIsNone(RI.rcp_scc)
    # no group 3: no SCC point either
    RI = RadarInterface(ioniq9_params(ioniq9_fingerprint(group3=False)))
    self.assertIsNone(RI.scc)

  def test_track_id_far_from_group3_ids(self):
    self.assertGreater(SCC_TRACK_ID, 10 ** 9)
    self.assertLess(SCC_TRACK_ID, 2 ** 31)  # radarState radarTrackId is Int32


def hud(bars=2):
  return SimpleNamespace(leadDistanceBars=bars)


class TestStoppedLeadJerk(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_PT)
    self.CAN = types.SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    self.dbc_msg = self.packer.dbc.name_to_msg["SCC_CONTROL"]
    self.stock = {"COUNTER": 0x10, "ACCMode": 1, "MainMode_ACC": 1, "ACC_ObjDist": 60.0, "ACC_ObjRelSpd": -17.0, "SET_ME_3": 2,
                  "ObjValid": 0, "OBJ_STATUS": 0, "SET_ME_TMP_64": 100}

  def sig(self, dat, name):
    s = self.dbc_msg.sigs[name]
    return s.get_raw_value(dat) * s.factor + s.offset

  def test_without_the_flag_bytes_as_before(self):
    for en, al, a, st, go in itertools.product((False, True), (-3.5, -1.0, 0.0, 1.0), (-3.5, -1.2, 0.0, 0.4, 2.0), (False, True),
                                               (False, True)):
      for hold in (None, HoldFrame(accel_raw=-0.5, accel=-0.4, stop_req=True)):
        before = create_acc_control_from_stock(self.packer, self.CAN, en, al, a, st, go, 70, hud(), self.stock, 0x11, hold=hold)
        flag_off = create_acc_control_from_stock(self.packer, self.CAN, en, al, a, st, go, 70, hud(), self.stock, 0x11, hold=hold,
                                                 emergency=False)
        self.assertEqual(before, flag_off)

  def test_down_at_jerk_10(self):
    self.assertEqual(STOPPED_LEAD_JERK, 10.0)
    for al, a, normal, e1 in ((0.0, -3.5, -0.1, -0.2), (-1.0, -3.5, -1.1, -1.2), (-3.4, -3.5, -3.5, -3.5), (-2.0, -2.15, -2.1, -2.15)):
      _, dat5, _ = create_acc_control_from_stock(self.packer, self.CAN, True, al, a, False, False, 70, hud(), self.stock, 0x11)
      _, dat10, _ = create_acc_control_from_stock(self.packer, self.CAN, True, al, a, False, False, 70, hud(), self.stock, 0x11,
                                                  emergency=True)
      self.assertAlmostEqual(self.sig(dat5, "aReqValue"), normal, places=2)
      self.assertAlmostEqual(self.sig(dat10, "aReqValue"), e1, places=2)
      self.assertAlmostEqual(self.sig(dat10, "aReqRaw"), a, places=2)
      self.assertAlmostEqual(self.sig(dat5, "JerkLowerLimit"), 5.0, places=3)
      self.assertAlmostEqual(self.sig(dat10, "JerkLowerLimit"), 10.0, places=3)
      self.assertAlmostEqual(self.sig(dat10, "JerkUpperLimit"), self.sig(dat5, "JerkUpperLimit"), places=3)
      # every other field the same
      for name, s in self.dbc_msg.sigs.items():
        if name not in ("aReqValue", "JerkLowerLimit", "CHECKSUM"):
          self.assertEqual(s.get_raw_value(dat5), s.get_raw_value(dat10), name)

  def test_up_off_and_override_as_before(self):
    # going up: 0.1 a frame as before; not enabled: JerkLowerLimit 1, no request; accelerator: no request
    _, up, _ = create_acc_control_from_stock(self.packer, self.CAN, True, -1.0, 0.0, False, False, 70, hud(), self.stock, 0x11,
                                             emergency=True)
    self.assertAlmostEqual(self.sig(up, "aReqValue"), -0.9, places=2)
    _, off, _ = create_acc_control_from_stock(self.packer, self.CAN, False, 0.0, -3.5, False, False, 70, hud(), self.stock, 0x11,
                                              emergency=True)
    self.assertAlmostEqual(self.sig(off, "JerkLowerLimit"), 1.0, places=3)
    self.assertAlmostEqual(self.sig(off, "aReqValue"), 0.0, places=2)
    _, gas, _ = create_acc_control_from_stock(self.packer, self.CAN, True, 0.0, -3.5, False, True, 70, hud(), self.stock, 0x11,
                                              emergency=True)
    self.assertAlmostEqual(self.sig(gas, "aReqValue"), 0.0, places=2)
    self.assertAlmostEqual(self.sig(gas, "aReqRaw"), 0.0, places=2)

  def test_hold_frame_keeps_its_jerk(self):
    hold = HoldFrame(accel_raw=-0.5, accel=-0.4, stop_req=True)
    a = create_acc_control_from_stock(self.packer, self.CAN, True, 0.0, -3.5, True, False, 0, hud(), self.stock, 0x11, hold=hold)
    b = create_acc_control_from_stock(self.packer, self.CAN, True, 0.0, -3.5, True, False, 0, hud(), self.stock, 0x11, hold=hold,
                                      emergency=True)
    self.assertEqual(a, b)

  def test_other_canfd_frame_unchanged(self):
    # create_acc_control (no camera SCC frame) takes no flag
    _, dat, _ = hyundaicanfd.create_acc_control(self.packer, self.CAN, True, 0.0, -3.5, False, False, 70, hud())
    self.assertAlmostEqual(self.sig(dat, "JerkLowerLimit"), 5.0, places=3)
    self.assertAlmostEqual(self.sig(dat, "aReqValue"), -0.1, places=2)


class TestCarControllerStoppedLead(unittest.TestCase):
  def _msgs(self, flag, accel=-3.5):
    TH = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TH._ioniq9_fingerprint(), TH._ioniq9_fw(), True, False, False)
    self.assertTrue(CP.openpilotLongitudinalControl)
    controller = CarController(DBC[CP.carFingerprint], CP)
    CS = SimpleNamespace(out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0), lfa_alt={},
                         mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0}, cruise_info={"COUNTER": 0x20})
    CC = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
    if flag is not None:
      CC.kovaStoppedLeadBrake = flag
    controller.frame = 0
    msgs = controller.create_canfd_msgs(True, 0, 80, accel, False, hud(), CS, CC)
    return next(dat for address, dat, _ in msgs if address == 0x1A0)

  def test_flag_sets_jerk_10(self):
    msg = CANPacker(DBC_PT).dbc.name_to_msg["SCC_CONTROL"]

    def sig(dat, name):
      s = msg.sigs[name]
      return s.get_raw_value(dat) * s.factor + s.offset

    on, off, missing = self._msgs(True), self._msgs(False), self._msgs(None)
    self.assertEqual(off, missing)  # no flag (older CarControl) = flag off
    self.assertAlmostEqual(sig(on, "JerkLowerLimit"), 10.0, places=3)
    self.assertAlmostEqual(sig(off, "JerkLowerLimit"), 5.0, places=3)
    self.assertAlmostEqual(sig(on, "aReqValue"), -0.2, places=2)
    self.assertAlmostEqual(sig(off, "aReqValue"), -0.1, places=2)


if __name__ == "__main__":
  unittest.main()
