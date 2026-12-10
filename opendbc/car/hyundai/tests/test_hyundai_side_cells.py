"""KOVA: the stock camera's surrounding-vehicle cells (CAN-FD CCNC_0x162) and HDA_ICON in carState.sideCells.

Read only. The flag CANFD_SIDE_CELLS follows the fingerprint (CCNC_0x162 with 32 bytes on the camera bus), not the
car name (janpoo 2026-11-28 23:35 "3. 응"); cars without it keep sideCells empty and unchanged behavior.

KOVA: 순정 주변 차 칸(0x162)과 HDA_ICON 읽기. 지문에 카메라 버스 0x162 32바이트가 있을 때만 켜지고(차종 이름 아님),
없으면 sideCells는 비고 동작은 그대로."""
import copy
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.carstate import SIDE_CELLS_FRESH_NS, SIDE_CELLS_NAV_FRESH_NS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface, side_cells_present
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.tests import test_hyundai

STEP_NS = 10_000_000  # 100 Hz card loop


def ioniq9_fingerprint(cells=True, bus=None, length=32):
  fingerprint = test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint()
  if cells:
    bus = CanBus(None, fingerprint).CAM if bus is None else bus
    fingerprint[bus][0x162] = length
  return fingerprint


def ioniq9(cells=True, **kw):
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(cells, **kw),
                               test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)
  return CP, CarInterface(CP), CANPacker(DBC[CP.carFingerprint][Bus.pt])


class TestSideCellsFlag(unittest.TestCase):
  def test_flag_from_fingerprint(self):
    CP, _, _ = ioniq9()
    self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_SIDE_CELLS)

  def test_no_flag_without_cells(self):
    for kw in ({"cells": False}, {"length": 8}, {"bus": 0}, {"bus": 1}):
      with self.subTest(**kw):
        CP, _, _ = ioniq9(**kw)
        self.assertFalse(CP.kovaFlags & HyundaiKovaFlags.CANFD_SIDE_CELLS)

  def test_flag_changes_nothing_else(self):
    with_cells, _, _ = ioniq9()
    without, _, _ = ioniq9(cells=False)
    self.assertEqual((with_cells.flags, with_cells.kovaFlags & ~HyundaiKovaFlags.CANFD_SIDE_CELLS.value), (without.flags, without.kovaFlags))
    a = copy.copy(with_cells.to_dict())
    b = copy.copy(without.to_dict())
    a.pop("flags")
    b.pop("flags")
    a.pop("kovaFlags")  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
    b.pop("kovaFlags")
    self.assertEqual(a, b)

  def test_present_helper(self):
    self.assertTrue(side_cells_present({0x162: 32}))
    self.assertFalse(side_cells_present({0x162: 24}))
    self.assertFalse(side_cells_present({}))
    self.assertFalse(side_cells_present([0x162]))  # some tests pass address lists

  def test_can_car_never(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[2][0x162] = 32
    CP = CarInterface.get_params(CAR.KIA_SELTOS, fingerprint, [], False, False, False)
    self.assertFalse(CP.kovaFlags & HyundaiKovaFlags.CANFD_SIDE_CELLS)


class TestSideCellsCarState(unittest.TestCase):
  def frames(self, packer, cam, hda_icon=2, cells=None, counter=0):
    cells = cells or {}
    msgs = [packer.make_can_msg("CCNC_0x161", cam, {"HDA_ICON": hda_icon, "COUNTER": counter % 256})]
    msgs.append(packer.make_can_msg("CCNC_0x162", cam, {**cells, "COUNTER": counter % 256}))
    return [CanData(*m) for m in msgs]

  def test_without_flag_empty(self):
    CP, CI, packer = ioniq9(cells=False)
    cam = CanBus(CP).CAM
    CS = CI.update([(STEP_NS, self.frames(packer, cam, cells={"LEAD_LEFT_REAR_STATUS": 1}))])
    self.assertFalse(CS.sideCells.available)
    self.assertFalse(CS.sideCells.fresh)
    self.assertFalse(CS.sideCells.leftRear.detected)

  def test_cells_decoded(self):
    CP, CI, packer = ioniq9()
    cam = CanBus(CP).CAM
    cells = {"LEAD_LEFT_REAR_STATUS": 1, "LEAD_LEFT_REAR_DISTANCE": 2.5, "LEAD_RIGHT_REAR_STATUS": 0,
             "LEAD_RIGHT_REAR_DISTANCE": 25.0, "LEAD_LEFT": 1, "LEAD_LEFT_DISTANCE": 4.0, "LEAD_RIGHT": 30}
    CS = None
    for i in range(5):
      CS = CI.update([((i + 1) * 5 * STEP_NS, self.frames(packer, cam, cells=cells, counter=i))])
    c = CS.sideCells
    self.assertTrue(c.available)
    self.assertTrue(c.fresh)
    self.assertEqual(c.hdaIcon, 2)
    self.assertTrue(c.leftRear.detected)
    self.assertAlmostEqual(c.leftRear.distance, 2.5, places=3)
    self.assertFalse(c.rightRear.detected)
    self.assertAlmostEqual(c.rightRear.distance, 25.0, places=3)
    self.assertTrue(c.leftFront.detected)
    self.assertAlmostEqual(c.leftFront.distance, 4.0, places=3)
    self.assertEqual(c.rightFront.status, 30)
    self.assertFalse(c.rightFront.detected)  # only status 1 is a vehicle

  def test_stale(self):
    CP, CI, packer = ioniq9()
    cam = CanBus(CP).CAM
    t = 5 * STEP_NS
    CS = CI.update([(t, self.frames(packer, cam, cells={"LEAD_LEFT_REAR_STATUS": 1}))])
    self.assertTrue(CS.sideCells.fresh)
    # only CCNC_0x161 keeps coming: the cells are stale after SIDE_CELLS_FRESH_NS
    for i in range(1, 10):
      t2 = t + i * 5 * STEP_NS
      CS = CI.update([(t2, [CanData(*packer.make_can_msg("CCNC_0x161", cam, {"HDA_ICON": 2, "COUNTER": i}))])])
      self.assertEqual(CS.sideCells.fresh, t2 - t <= SIDE_CELLS_FRESH_NS)
    self.assertFalse(CS.sideCells.fresh)

  def test_no_frames_not_fresh(self):
    CP, CI, packer = ioniq9()
    CS = CI.update([(STEP_NS, [])])
    self.assertTrue(CS.sideCells.available)
    self.assertFalse(CS.sideCells.fresh)

  def test_counter_gap_keeps_can_valid(self):
    CP, CI, packer = ioniq9()
    cam = CanBus(CP).CAM
    parser = CI.can_parsers[Bus.cam]
    for i in range(20):
      CI.update([((i + 1) * 5 * STEP_NS, self.frames(packer, cam, counter=i * 7))])  # counters jump every frame
    self.assertLess(parser.message_states[0x162].counter_fail, 1)
    self.assertLess(parser.message_states[0x161].counter_fail, 1)


class TestSideCellsNavRoad(unittest.TestCase):
  """KOVA 2026-11-29: the car's own road class (NAV_0x4A3 LINK_CLASS on the car bus) next to the cells, so that the
  host can tell a stock highway (cells filled by the camera itself) from a highway copy on other roads."""
  def nav(self, packer, CP, link):
    return CanData(*packer.make_can_msg("NAV_0x4A3", CanBus(CP).ECAN, {"LINK_CLASS": link}))

  def test_link_class_decoded(self):
    for link in (0, 1, 2, 5, 7):
      with self.subTest(link=link):
        CP, CI, packer = ioniq9()
        CS = CI.update([(STEP_NS, [self.nav(packer, CP, link)])])
        self.assertTrue(CS.sideCells.navValid)
        self.assertEqual(CS.sideCells.navLinkClass, link)

  def test_never_received_not_valid(self):
    CP, CI, packer = ioniq9()
    CS = CI.update([(STEP_NS, [])])
    self.assertFalse(CS.sideCells.navValid)
    self.assertEqual(CS.sideCells.navLinkClass, 0)

  def test_stale_after_one_second(self):
    CP, CI, packer = ioniq9()
    t = STEP_NS
    CI.update([(t, [self.nav(packer, CP, 1)])])
    for i in range(1, 30):
      t2 = t + i * 5 * STEP_NS
      CS = CI.update([(t2, [])])
      fresh = t2 - t <= SIDE_CELLS_NAV_FRESH_NS
      self.assertEqual(CS.sideCells.navValid, fresh)
      self.assertEqual(CS.sideCells.navLinkClass, 1 if fresh else 0)

  def test_camera_bus_frame_is_not_the_car_road(self):
    # a NAV_0x4A3 on the camera bus (the copy towards the camera) never sets the car road class
    CP, CI, packer = ioniq9()
    CS = CI.update([(STEP_NS, [CanData(*packer.make_can_msg("NAV_0x4A3", CanBus(CP).CAM, {"LINK_CLASS": 1}))])])
    self.assertFalse(CS.sideCells.navValid)

  def test_without_cells_flag_empty(self):
    CP, CI, packer = ioniq9(cells=False)
    CS = CI.update([(STEP_NS, [self.nav(packer, CP, 1)])])
    self.assertFalse(CS.sideCells.navValid)


if __name__ == "__main__":
  unittest.main()
