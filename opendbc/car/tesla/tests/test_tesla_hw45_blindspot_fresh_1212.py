#!/usr/bin/env python3
"""KOVA kova_teslasettingsimpl_1212 2부 (janpoo 12/12 14:17:39 '승인할께 진행해', 글 1581178197377159190; 정할 것 2 A 12:28:02, 글
1581150613675442277; plan 글 1581152935012733114): the Tesla Model Y HW4.5 (Gen2) blind-spot signal alive, carState.blindspotFresh. A
0x399 DAS_statusGen2 frame within GEN2_BLINDSPOT_FRESH_NS (1.2 s; the frame comes every 0.5 s, the largest gap in the 12/10 and 12/11 logs
0.512 s: one lost frame still reads fresh, two do not) and neither side SNA (3). The warning levels 1 and 2 are a car there and fresh. A
frame that fails its checksum does not refresh it. Other Teslas (Gen1) never set it. The blind-spot values are as before (any value but 0).
KOVA kova_teslasettingsimpl_1212 2부: 테슬라 HW4.5 사각지대 신호 살아 있음 — 0x399 가 1.2 s 안에 옴 ∧ 왼·오 SNA(3) 아님 · 경고 1·2 = 살아
있음·차 있음 · 체크섬 틀린 장은 안 셈 · 한 장 빠져도(1.0 s) 살아 있음, 두 장(1.5 s)이면 끊김 · 다른 테슬라 늘 거짓 · 사각지대 값 그대로."""
import unittest

from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.carstate import GEN2_BLINDSPOT_FRESH_NS
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import STEP_NS, Gen2Harness
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import hw45_CP
from opendbc.car.tesla.values import CANBUS, CAR

BS = "DAS_statusGen2"
PERIOD = 500_000_000 // STEP_NS  # harness steps between 0x399 frames on the car (every 0.5 s)


def bs(left=0, right=0):
  return {BS: {"DAS_blindSpotRearLeft": left, "DAS_blindSpotRearRight": right}}


class TestHW45BlindspotFresh(unittest.TestCase):
  def setUp(self):
    self.h = Gen2Harness(hw45_CP())
    self.counter = 0

  def run_steps(self, n, values=None, skip=()):
    ret = None
    for _ in range(n):
      ret = self.h.belt(1, 1, merge(CLOSED_DOORS, values or {}), skip)
    assert ret is not None
    return ret

  def step_bs(self, send, left=0, right=0, bad_checksum=False):
    """one harness step with our own 0x399 (its counter steps per frame sent, as on the car) or none"""
    page = self.h.frame % 2
    frames = [self.h.status(page, 1 if page == 0 else 0)]
    if send:
      self.counter = (self.counter + 1) % 16
      addr, dat, bus = self.h.packers[Bus.ap_party].make_can_msg(BS, CANBUS.autopilot_party, {
        "DAS_blindSpotRearLeft": left, "DAS_blindSpotRearRight": right, "DAS_statusGen2Counter": self.counter})
      if bad_checksum:
        dat = bytes(dat[:7]) + bytes([dat[7] ^ 0xFF])
      frames.append(CanData(addr, bytes(dat), bus))
    return self.h.step(merge(CLOSED_DOORS, {}), skip=(BS,), status=frames)

  def test_threshold(self):
    self.assertEqual(GEN2_BLINDSPOT_FRESH_NS, 1_200_000_000)
    self.assertEqual(STEP_NS, 20_000_000)

  def test_fresh_while_the_frame_comes_and_the_values_as_before(self):
    for left, right in ((0, 0), (1, 0), (0, 1), (2, 0), (0, 2), (1, 2)):
      with self.subTest(left=left, right=right):
        cs = self.run_steps(5, bs(left, right))
        self.assertTrue(cs.blindspotFresh)
        self.assertEqual((cs.leftBlindspot, cs.rightBlindspot), (left != 0, right != 0))

  def test_stale_once_the_frame_stops_past_the_threshold(self):
    self.run_steps(5, bs(1, 0))
    last = self.h.t
    n = 0
    while self.h.t + STEP_NS - last <= GEN2_BLINDSPOT_FRESH_NS:
      cs = self.run_steps(1, skip=(BS,))
      n += 1
      self.assertTrue(cs.blindspotFresh, n)
      self.assertTrue(cs.leftBlindspot)  # the last value stays, as before
    self.assertEqual(n, GEN2_BLINDSPOT_FRESH_NS // STEP_NS)  # 1.2 s
    cs = self.run_steps(1, skip=(BS,))
    self.assertGreater(self.h.t - last, GEN2_BLINDSPOT_FRESH_NS)
    self.assertFalse(cs.blindspotFresh)
    self.assertTrue(cs.leftBlindspot)
    cs = self.run_steps(1, bs(0, 0))  # the frame comes back: fresh at once
    self.assertTrue(cs.blindspotFresh)
    self.assertFalse(cs.leftBlindspot)

  def test_every_half_second_one_lost_frame_fresh_two_stale(self):
    fresh = []
    for i in range(10 * PERIOD):
      lost = i // PERIOD in (3, 6, 7)  # one frame of the car lost (a 1.0 s gap), then two (a 1.5 s gap)
      fresh.append(self.step_bs(i % PERIOD == 0 and not lost).blindspotFresh)
    self.assertTrue(all(fresh[:5 * PERIOD + GEN2_BLINDSPOT_FRESH_NS // STEP_NS + 1]))  # through the 1.0 s gap, 1.2 s into the 1.5 s one
    gap2 = fresh[6 * PERIOD:9 * PERIOD]
    self.assertEqual(gap2.count(False), (3 * PERIOD * STEP_NS - GEN2_BLINDSPOT_FRESH_NS) // STEP_NS - 1)  # 14 steps
    self.assertTrue(all(fresh[9 * PERIOD:]))

  def test_sna_reads_stale(self):
    for left, right in ((3, 0), (0, 3), (3, 3), (3, 1)):
      with self.subTest(left=left, right=right):
        cs = self.run_steps(3, bs(left, right))
        self.assertFalse(cs.blindspotFresh)
        self.assertEqual((cs.leftBlindspot, cs.rightBlindspot), (left != 0, right != 0))  # as before
        self.assertTrue(self.run_steps(1, bs(0, 0)).blindspotFresh)

  def test_a_frame_failing_its_checksum_does_not_refresh(self):
    self.assertTrue(self.step_bs(True).blindspotFresh)
    last = self.h.t
    bad = []
    while self.h.t - last <= GEN2_BLINDSPOT_FRESH_NS + 2 * STEP_NS:
      bad.append(self.step_bs(True, bad_checksum=True).blindspotFresh)
    self.assertTrue(bad[0])
    self.assertFalse(bad[-1])
    self.assertTrue(self.step_bs(True).blindspotFresh)

  def test_other_teslas_never_set_it(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      with self.subTest(candidate=candidate):
        CP = get_params(candidate, gen1_fingerprint())
        h = CanHarness(CP)
        cs = h.run(20, {"DAS_status": {"DAS_blindSpotRearLeft": 1}})
        self.assertTrue(cs.leftBlindspot)  # as before
        self.assertFalse(cs.blindspotFresh)


if __name__ == "__main__":
  unittest.main()
