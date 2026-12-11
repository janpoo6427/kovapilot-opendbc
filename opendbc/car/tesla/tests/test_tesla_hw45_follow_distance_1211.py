"""KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A', 글 1580931313647484973; 물음 18:07:28 글 1580873646535086131, 보고 21:48
글 1580929185067827251): TESLA_MODEL_Y_HW45 Gen2 carstate with vehicle CAN (bus 1). The follow distance setting of the steering
wheel button is 0x3F8 (1016) byte 5 bits 5-7 (DBC ID3F8UI_driverAssistControl.UI_followDistanceSetting, start 45, 3 bits, Intel),
raw 0-6 = steps 1-7, reported as CarState.pcmCruiseGap; 0 before the first frame and for raw 7. It is read in its own bus 1 parser
without a timeout check (FollowDistanceParser), so missing or late frames change neither canValid, canTimeout nor the bus 1 body
signals, the Bus.adas parser keeps its five messages, and every other carState field is the same with or without 0x3F8. Other Teslas
(Gen1, Gen2 without bus 1, regular platforms) have no such parser and keep pcmCruiseGap 0. The real frames of route 21 segment 0
(12/11, the driver stepped 2 -> 7 -> 2) give the steps at the logged times.
KOVA kova_teslagapimpl_1211: 테슬라 모델 Y HW4.5 Gen2(버스 1) — 0x3F8 바이트 5 비트 5~7(값 0~6 = 1~7단) → pcmCruiseGap, 첫 장 전·값 7 = 0,
따로 파서·시간 검사 없음(없거나 늦어도 canValid·canTimeout·버스 1 유효 그대로, Bus.adas 장 다섯 그대로), 다른 칸 그대로, 다른 테슬라 0,
경로21 조각0 실제 장으로 2→7→2 시각."""
import pathlib
import re
import unittest

from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.carstate import FollowDistanceParser, VehicleBusParser
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import STEP_NS, Gen2Harness, gen2_CP
from opendbc.car.tesla.values import CANBUS, CAR, DBC, TeslaKovaFlags

MSG = "ID3F8UI_driverAssistControl"
SIG = "UI_followDistanceSetting"
ADDR = 0x3F8
CAR_DIR = pathlib.Path(__file__).parents[2]
BUS1_MESSAGES = {0x102, 0x103, 0x3F5, 0x3A1, 0x3C2}  # the Bus.adas parser as before (test_gen2_layout test_reads_gen2_messages)

# route 00000021--1279d89a68 segment 0 (12/11 21:09:54 KST, f466c317): every 0x3F8 frame, ms after the first CAN event of the segment
# KOVA kova_teslagapimpl_1211: 경로21 조각0 의 0x3F8 장 전부(조각 첫 can 뒤 ms, 8 바이트) — 1초마다 + 바뀔 때 곧바로
ROUTE21_S0 = """
10 83088800193d9420 1009 83088800193d9420 3009 83088800193d9420 4008 83088800193d9420 5008 83088800193d9420
6004 83088800193d9420 7005 83088800193d9420 8005 83088800193d9420 9004 83088800193d9420 10005 83088800193d9420
11004 83088800193d9420 12007 83088800193d9420 13008 83088800193d9420 14007 83088800193d9420 15004 83088800193d9420
16007 83088800193d9420 17007 83088800193d9420 18006 83088800193d9420 19007 83088800193d9420 20007 83088800193d9420
21005 83088800193d9420 22005 83088800193d9420 23006 83088800193d9420 24007 83088800193d9420 24417 83088800195d9420
25006 83088800195d9420 26007 83088800195d9420 27007 83088800195d9420 27117 83088800197d9420 28007 83088800197d9420
29006 83088800197d9420 30004 83088800197d9420 30116 83088800199d9420 31007 83088800199d9420 32006 83088800199d9420
33006 83088800199d9420 33596 8308880019bd9420 34008 8308880019bd9420 35007 8308880019bd9420 36007 8308880019bd9420
36537 8308880019dd9420 37007 8308880019dd9420 38006 8308880019dd9420 39006 8308880019dd9420 40006 8308880019dd9420
41005 8308880019dd9420 42007 8308880019dd9420 43006 8308880019dd9420 44005 8308880019dd9420 45007 8308880019dd9420
45596 8308880019bd9420 46007 8308880019bd9420 47007 8308880019bd9420 48006 8308880019bd9420 48966 83088800199d9420
49006 83088800199d9420 50006 83088800199d9420 51006 83088800199d9420 52006 83088800199d9420 52385 83088800197d9420
53007 83088800197d9420 54007 83088800197d9420 55007 83088800197d9420 55738 83088800195d9420 56006 83088800195d9420
57006 83088800195d9420 58007 83088800195d9420 58567 83088800193d9420 59007 83088800193d9420 60006 83088800193d9420
61007 83088800193d9420
"""
# the steps of those frames where they change: (ms, step) — 2 -> 7 -> 2 (janpoo 12/11 21:12:58 '2→7, 10초 쉼, 7→2')
ROUTE21_S0_STEPS = [(10, 2), (24417, 3), (27117, 4), (30116, 5), (33596, 6), (36537, 7), (45596, 6), (48966, 5), (52385, 4),
                    (55738, 3), (58567, 2)]


def route21_frames() -> list[tuple[int, bytes]]:
  words = ROUTE21_S0.split()
  return [(int(words[i]), bytes.fromhex(words[i + 1])) for i in range(0, len(words), 2)]


class Gap:
  """Gen2Harness (every message CarState reads, 50 Hz, the 0x3A1 driver buckle) with the 0x3F8 frames built by the test."""

  def __init__(self, CP=None):
    self.h = Gen2Harness(CP or gen2_CP())

  def frame(self, raw: int) -> CanData:
    return CanData(*self.h.packers[Bus.alt].make_can_msg(MSG, CANBUS.vehicle, {SIG: raw}))

  def step(self, frames=(), values=None) -> structs.CarState:
    buckle = self.h.status(self.h.frame % 2, 1)
    return self.h.step(merge(CLOSED_DOORS, values or {}), skip=(MSG,), status=[buckle, *frames])

  def run(self, n: int, raw: int | None = None, values=None) -> list[structs.CarState]:
    """n updates, one 0x3F8 frame each (raw None = no 0x3F8 frame)"""
    return [self.step([] if raw is None else [self.frame(raw)], values) for _ in range(n)]


class TestHW45FollowDistanceDbc(unittest.TestCase):
  def test_one_message_one_signal(self):
    self.assertEqual(DBC[CAR.TESLA_MODEL_Y_HW45][Bus.adas], "tesla_model3_vehicle")
    dbc = DBCFile("tesla_model3_vehicle")
    msg = dbc.addr_to_msg[ADDR]
    self.assertEqual((msg.name, msg.size, list(msg.sigs)), (MSG, 8, [SIG]))
    sig = msg.sigs[SIG]
    self.assertEqual((sig.start_bit, sig.size, sig.is_little_endian, sig.is_signed, sig.factor, sig.offset, sig.lsb, sig.msb),
                     (45, 3, True, False, 1.0, 0.0, 45, 47))
    self.assertIsNone(sig.calc_checksum)
    # byte 5 bits 5-7 of the logged frames: 0x3d -> 1 (step 2), 0xdd -> 6 (step 7)
    for byte5, raw in ((0x3D, 1), (0x5D, 2), (0x7D, 3), (0x9D, 4), (0xBD, 5), (0xDD, 6)):
      dat = bytes([0x83, 0x08, 0x88, 0x00, 0x19, byte5, 0x94, 0x20])
      self.assertEqual(sig.get_raw_value(dat), raw)

  def test_only_in_the_vehicle_dbc(self):
    text = (CAR_DIR.parent / "dbc" / "tesla_model3_vehicle.dbc").read_text()
    self.assertEqual(len(re.findall(r"^BO_ 1016 ", text, re.M)), 1)
    self.assertEqual(len(re.findall(r'^CM_ BO_ 1016 "KOVA kova_teslagapimpl_1211 ', text, re.M)), 1)
    for name in ("tesla_model3_party", "tesla_can", "tesla_powertrain"):
      with self.subTest(dbc=name):
        self.assertNotIn(ADDR, DBCFile(name).addr_to_msg)


class TestHW45FollowDistance(unittest.TestCase):
  def setUp(self):
    self.g = Gap()
    self.g.run(25)

  def test_parsers(self):
    parsers = self.g.h.parsers
    parser = parsers[Bus.alt]
    self.assertIsInstance(parser, FollowDistanceParser)
    self.assertEqual((parser.bus, parser.dbc_name, parser.addresses), (CANBUS.vehicle, "tesla_model3_vehicle", {ADDR}))
    self.assertTrue(parser.message_states[ADDR].ignore_alive)
    self.assertNotIsInstance(parsers[Bus.adas], FollowDistanceParser)
    self.assertIsInstance(parsers[Bus.adas], VehicleBusParser)
    self.assertEqual(parsers[Bus.adas].addresses, BUS1_MESSAGES)
    self.assertNotIn(ADDR, parsers[Bus.body].addresses)

  def test_steps_1_to_7(self):
    for raw in (0, 1, 2, 3, 4, 5, 6, 5, 4, 3, 2, 1, 0, 6, 0):
      with self.subTest(raw=raw):
        ret = self.g.run(1, raw)[0]
        self.assertEqual(ret.pcmCruiseGap, raw + 1)
        self.assertTrue(ret.canValid)

  def test_raw_7_is_not_a_step(self):
    self.assertEqual(self.g.run(1, 3)[0].pcmCruiseGap, 4)
    self.assertEqual([r.pcmCruiseGap for r in self.g.run(3, 7)], [0, 0, 0])
    self.assertEqual(self.g.run(1, 2)[0].pcmCruiseGap, 3)

  def test_missing_from_the_start(self):
    g = Gap()
    rets = g.run(150)
    self.assertEqual({r.pcmCruiseGap for r in rets}, {0})
    self.assertTrue(all(r.canValid and not r.canTimeout for r in rets[10:]))
    self.assertTrue(g.h.parsers[Bus.adas].body_valid)
    self.assertFalse(rets[-1].doorOpen)
    self.assertFalse(rets[-1].seatbeltUnlatched)
    # the first frame comes late: read at once
    self.assertEqual(g.run(1, 1)[0].pcmCruiseGap, 2)

  def test_stops_keeps_the_last_step_and_validity(self):
    rets = self.g.run(50, 4)
    self.assertEqual(rets[-1].pcmCruiseGap, 5)
    blink = {"ID3F5VCFRONT_lighting": {"VCFRONT_indicatorLeftRequest": 2}}
    rets = self.g.run(int(10e9 // STEP_NS), None, blink)  # 10 s without 0x3F8
    self.assertEqual({r.pcmCruiseGap for r in rets}, {5})
    self.assertTrue(all(r.canValid and not r.canTimeout for r in rets))
    self.assertTrue(self.g.h.parsers[Bus.adas].body_valid)
    self.assertTrue(all(r.leftBlinker and not r.doorOpen and not r.seatbeltUnlatched for r in rets))
    self.assertEqual(self.g.run(1, 1)[0].pcmCruiseGap, 2)  # back: the new step at once

  def test_late_and_irregular_frames(self):
    # one frame every 2 s, then every 0.5 s, then a burst: canValid never moves, each frame is read in its update
    seen = []
    for period, n, raw in ((100, 5, 2), (25, 8, 3), (1, 20, 4)):
      for i in range(period * n):
        ret = self.g.step([self.g.frame(raw)] if i % period == 0 else [])
        self.assertTrue(ret.canValid and not ret.canTimeout)
        seen.append(ret.pcmCruiseGap)
    self.assertEqual(seen[0], 3)
    self.assertEqual(seen[500], 4)
    self.assertEqual(seen[-1], 5)

  def test_two_frames_in_one_update_last_wins(self):
    self.assertEqual(self.g.step([self.g.frame(1), self.g.frame(5)]).pcmCruiseGap, 6)
    self.assertEqual(self.g.step([self.g.frame(5), self.g.frame(1)]).pcmCruiseGap, 2)

  def test_other_fields_unchanged(self):
    plain, gap = Gap(), Gap()
    script = [None] * 30 + [1] * 10 + [3] * 5 + [None] * 60 + [6] * 3 + [7] * 3 + [0] * 4 + [None] * 10 + [5] * 5
    for i, raw in enumerate(script):
      values = {"ID3F5VCFRONT_lighting": {"VCFRONT_indicatorRightRequest": int(i % 40 > 20)}, "DI_systemStatus": {"DI_gear": 4}}
      a = plain.step([], values)
      b = gap.step([] if raw is None else [gap.frame(raw)], values)
      self.assertEqual(a.pcmCruiseGap, 0)
      da, db = a.to_dict(), b.to_dict()
      da.pop("pcmCruiseGap", None)
      db.pop("pcmCruiseGap", None)
      self.assertEqual(da, db)
    self.assertEqual(b.pcmCruiseGap, 6)

  def test_route21_segment0_steps(self):
    """the real frames at their logged times: 2 -> 7 -> 2 at the logged times (KOVA: 경로21 조각0 실제 장 → 단 시각 표)"""
    g = Gap()
    frames = route21_frames()
    self.assertEqual(len(frames), 71)
    changes, prev, fi = [], None, 0
    for k in range(61_100 // (STEP_NS // 1_000_000)):
      t_ms = (k + 1) * (STEP_NS // 1_000_000)
      batch = []
      while fi < len(frames) and frames[fi][0] <= t_ms:
        batch.append(CanData(ADDR, frames[fi][1], CANBUS.vehicle))
        fi += 1
      ret = g.step(batch)
      self.assertTrue(ret.canValid or k < 10)
      if ret.pcmCruiseGap != prev:
        changes.append((t_ms, ret.pcmCruiseGap))
        prev = ret.pcmCruiseGap
    self.assertEqual(fi, len(frames))
    self.assertEqual(changes[0], (20, 2))  # the first update with a frame
    self.assertEqual([s for _, s in changes], [s for _, s in ROUTE21_S0_STEPS])
    for (t_ms, step), (t_log, step_log) in zip(changes, ROUTE21_S0_STEPS, strict=True):
      self.assertEqual(step, step_log)
      self.assertTrue(0 <= t_ms - t_log < STEP_NS // 1_000_000, (t_ms, t_log))


class TestOtherTeslaUnchanged(unittest.TestCase):
  def assert_no_gap(self, CP):
    h = CanHarness(CP)
    self.assertNotIn(Bus.alt, h.parsers)
    self.assertNotIn(Bus.alt, CarInterface.CarState.get_can_parsers(CP))
    frame = CanData(ADDR, bytes.fromhex("83088800199d9420"), CANBUS.vehicle)
    for _ in range(60):
      ret = h.CI.update([(h.t + 1, [frame])])
      self.assertEqual(ret.pcmCruiseGap, 0)
      ret = h.step()
      self.assertEqual(ret.pcmCruiseGap, 0)

  def test_gen1(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      with self.subTest(candidate=candidate):
        CP = get_params(candidate, gen1_fingerprint())
        self.assertEqual(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS, 0)
        self.assert_no_gap(CP)

  def test_gen2_without_vehicle_bus(self):
    fingerprint = gen2_fingerprint()
    del fingerprint[CANBUS.vehicle][0x3F5]
    CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
    self.assertTrue(CP.kovaFlags & TeslaKovaFlags.GEN2_LAYOUT)
    self.assertEqual(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS, 0)
    self.assert_no_gap(CP)

  def test_regular_platforms_with_the_gen2_fingerprint(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_X):
      with self.subTest(candidate=candidate):
        CP = get_params(candidate, gen2_fingerprint())
        self.assertEqual(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS, 0)
        self.assertNotIn(Bus.alt, CarInterface.CarState.get_can_parsers(CP))


class TestOnlyTeslaCarStateSetsIt(unittest.TestCase):
  def test_writers_and_readers(self):
    writers, readers = [], []
    for path in sorted(CAR_DIR.rglob("*.py")):
      if "tests" in path.parts:
        continue
      text = path.read_text()
      rel = path.relative_to(CAR_DIR).as_posix()
      if re.search(r"\.pcmCruiseGap\s*=(?!=)", text):
        writers.append(rel)
      if MSG in text or "FollowDistanceParser" in text:
        readers.append(rel)
    self.assertEqual(writers, ["hyundai/carstate.py", "tesla/carstate.py"])
    self.assertEqual(readers, ["tesla/carstate.py"])


if __name__ == "__main__":
  unittest.main()
