"""KOVA kova_fcabeep_1230 (janpoo 12/30 18:08:22 글 1587759242549403780 '18:06 쯤에는 계기판에 전방 추돌 경보는 뜬것 같은데 경고음이 없었어 이것도
같이 봐줘', 21:24:43 글 1587808656353796249 'A' — 계획 ③): on the IONIQ 9 only, carState.stockFcw is the stock front camera's collision warning
- CCNC_0x161 ALERTS_1 1 (WARNING_ONLY_CAR_CENTER) on the camera bus, the cluster frame the camera sends every 50 ms that the IONIQ 9 parser already
reads (never part of CAN validity), fresh within STOCK_FCA_FRESH_NS. Other values (the left/right warnings, EMERGENCY_BRAKING_*, steering,
DRIVE_CAREFULLY) and stale or missing frames give False; stockAeb is not filled. Other CAN-FD cars with the same frames and the Hyundai CAN path
(FCA11 / SCC12) are as before; no parser gains a message.

KOVA kova_fcabeep_1230: 아이오닉 9 만 — 카메라 버스 CCNC_0x161 ALERTS_1 1('경고만·앞 차')이 0.2 s 안 새것이면 stockFcw 참. 다른 값·낡음·없음은 거짓,
stockAeb 안 채움. 다른 CAN-FD 차·현대 CAN 길은 그대로, 파서에 새 장 0."""
import dataclasses
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.carstate import STOCK_FCA_FRESH_NS, STOCK_FCA_WARNING_ONLY_CAR_CENTER, CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiKovaFlags
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.kova_flags import kova_flags

STEP_NS = 10_000_000  # 100 Hz card loop
CCNC_EVERY = 5        # the camera sends CCNC_0x161 every 50 ms (IONIQ 9 rlogs 2026-12-30: median 50.0 ms, max 61 ms)
# every ALERTS_1 value of the DBC table but 1 (and 0): none of them is this warning
OTHER_ALERTS_1 = (2, 3, 4, 5, 11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26, 33)


def ioniq9_cp(kova_clear=0):
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint(),
                               test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)
  if kova_clear:
    CP.kovaFlags = int(CP.kovaFlags) & ~int(kova_clear)
  return CP


def canfd_cp(candidate):
  return CarInterface.get_params(candidate, gen_empty_fingerprint(), [], False, False, False)


class Drive:
  """CarInterface.update every 10 ms with CCNC_0x161 every 50 ms on the camera bus (counter +1 each frame, unless told)."""

  def __init__(self, CP):
    self.CP = CP
    self.CI = CarInterface(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self.cam = CanBus(CP).CAM
    self.t = 0
    self.counter = 0

  def ccnc(self, values):
    msg = self.packer.make_can_msg("CCNC_0x161", self.cam, {"COUNTER": self.counter % 256, **values})
    self.counter += 1
    return CanData(*msg)

  def step(self, values=None, send=True):
    self.t += STEP_NS
    frames = [self.ccnc(values or {})] if send else []
    return self.CI.update([(self.t, frames)])

  def run(self, values, seconds):
    out = []
    for i in range(int(round(seconds / (STEP_NS * 1e-9)))):
      out.append(self.step(values, send=i % CCNC_EVERY == 0))
    return out


def fields_but_stock_fcw(cs):
  d = cs.to_dict() if hasattr(cs, "to_dict") else dataclasses.asdict(cs)
  d.pop("stockFcw", None)
  return d


def parser_shape(CI):
  # the parsers add a message the first time the car state reads it (VLDict), so shapes are compared after the same steps
  return {bus: sorted((a, s.ignore_alive, s.ignore_counter) for a, s in p.message_states.items()) for bus, p in CI.can_parsers.items()}


class TestIoniq9StockFca(unittest.TestCase):
  def test_the_ioniq9_parser_already_reads_the_frame(self):
    CP = ioniq9_cp()
    self.assertTrue(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    state = CarInterface(CP).can_parsers[Bus.cam].message_states[0x161]
    self.assertTrue(state.ignore_alive)  # math.nan: never part of CAN validity
    self.assertTrue(state.ignore_counter)
    self.assertEqual(STOCK_FCA_WARNING_ONLY_CAR_CENTER, 1)
    self.assertEqual(STOCK_FCA_FRESH_NS, 4 * CCNC_EVERY * STEP_NS)

  def test_warning_only_car_center_is_stock_fcw(self):
    d = Drive(ioniq9_cp())
    css = d.run({"ALERTS_1": 1, "SOUNDS_1": 3, "FCA_ICON": 2}, 1.0)
    self.assertTrue(all(cs.stockFcw for cs in css))  # from the first frame, also between the 50 ms frames
    self.assertFalse(any(cs.stockAeb for cs in css))

  def test_one_second_warning_on_and_off(self):
    d = Drive(ioniq9_cp())
    before = d.run({}, 0.5)
    during = d.run({"ALERTS_1": 1}, 1.0)
    after = d.run({}, 1.0)
    self.assertFalse(any(cs.stockFcw for cs in before))
    self.assertTrue(all(cs.stockFcw for cs in during))
    self.assertFalse(any(cs.stockFcw for cs in after))  # off at the first frame with 0
    self.assertEqual(sum(cs.stockFcw for cs in before + during + after), 100)

  def test_other_values_are_not_it(self):
    for value in OTHER_ALERTS_1:
      with self.subTest(ALERTS_1=value):
        d = Drive(ioniq9_cp())
        css = d.run({"ALERTS_1": value, "SOUNDS_1": 3, "FCA_ICON": 2}, 0.3)
        self.assertFalse(any(cs.stockFcw for cs in css))
        self.assertFalse(any(cs.stockAeb for cs in css))

  def test_sound_or_icon_alone_is_not_it(self):
    for values in ({"SOUNDS_1": 3}, {"FCA_ICON": 2}, {"SOUNDS_1": 3, "FCA_ICON": 2, "FCA_IMAGE": 2}):
      with self.subTest(**values):
        d = Drive(ioniq9_cp())
        self.assertFalse(any(cs.stockFcw for cs in d.run(values, 0.3)))

  def test_stale_frame_is_not_it(self):
    d = Drive(ioniq9_cp())
    d.step({"ALERTS_1": 1})
    start = d.t
    seen = []
    for _ in range(40):  # the camera frame stops, the card loop goes on
      cs = d.step(send=False)
      seen.append((d.t - start, cs.stockFcw))
    for age, fcw in seen:
      self.assertEqual(fcw, age <= STOCK_FCA_FRESH_NS, age)
    self.assertFalse(seen[-1][1])

  def test_no_frame_no_warning(self):
    d = Drive(ioniq9_cp())
    self.assertFalse(any(d.step(send=False).stockFcw for _ in range(30)))

  def test_counter_gaps_keep_it(self):
    d = Drive(ioniq9_cp())
    css = []
    for i in range(50):
      d.counter = i * 7  # counters jump every frame
      css.append(d.step({"ALERTS_1": 1}))
    self.assertTrue(all(cs.stockFcw for cs in css))

  def test_bad_checksum_frame_is_dropped(self):
    d = Drive(ioniq9_cp())
    d.t += STEP_NS
    addr, dat, bus = d.ccnc({"ALERTS_1": 1})
    bad = bytes([dat[0] ^ 0xff]) + bytes(dat[1:])
    cs = d.CI.update([(d.t, [CanData(addr, bad, bus)])])
    self.assertFalse(cs.stockFcw)

  def test_parser_and_can_valid_as_with_no_warning(self):
    on, off = Drive(ioniq9_cp()), Drive(ioniq9_cp())
    a = on.run({"ALERTS_1": 1}, 1.0)
    b = off.run({"ALERTS_1": 0}, 1.0)
    self.assertEqual([cs.canValid for cs in a], [cs.canValid for cs in b])
    self.assertEqual([cs.canTimeout for cs in a], [cs.canTimeout for cs in b])
    self.assertEqual(parser_shape(on.CI), parser_shape(off.CI))  # reading the warning adds no message
    self.assertTrue(on.CI.can_parsers[Bus.cam].message_states[0x161].ignore_alive)
    # every field but stockFcw is the same
    for x, y in zip(a, b, strict=True):
      self.assertEqual(fields_but_stock_fcw(x), fields_but_stock_fcw(y))

  def test_ioniq9_without_the_frame_in_its_parser(self):
    # an IONIQ 9 whose angle steering and side cells were not found reads no CCNC_0x161: no warning, and it is not added
    CP = ioniq9_cp(kova_clear=HyundaiKovaFlags.CANFD_ANGLE_STEERING | HyundaiKovaFlags.CANFD_SIDE_CELLS)
    d = Drive(CP)
    self.assertNotIn(0x161, d.CI.can_parsers[Bus.cam].message_states)
    self.assertFalse(any(cs.stockFcw for cs in d.run({"ALERTS_1": 1}, 0.5)))
    self.assertNotIn(0x161, d.CI.can_parsers[Bus.cam].message_states)  # not added by reading it

  def test_the_check_is_the_ioniq9_alone(self):
    self.assertTrue(CarState(ioniq9_cp()).stock_fca_warning_car)


class TestOtherCarsAsBefore(unittest.TestCase):
  OTHER_CANFD = (CAR.HYUNDAI_IONIQ_5, CAR.HYUNDAI_IONIQ_6, CAR.KIA_EV6, CAR.KIA_EV9, CAR.HYUNDAI_TUCSON_4TH_GEN, CAR.KIA_SORENTO_4TH_GEN,
                 CAR.GENESIS_GV70_1ST_GEN, CAR.GENESIS_GV60_EV_1ST_GEN, CAR.HYUNDAI_KONA_EV_2ND_GEN)

  def test_other_canfd_cars_with_the_same_frames(self):
    for candidate in self.OTHER_CANFD:
      with self.subTest(car=candidate):
        CP = canfd_cp(candidate)
        self.assertTrue(CP.flags & HyundaiFlags.CANFD)
        d, off = Drive(CP), Drive(CP)
        self.assertFalse(CarState(CP).stock_fca_warning_car)
        self.assertFalse(any(cs.stockFcw or cs.stockAeb for cs in d.run({"ALERTS_1": 1, "SOUNDS_1": 3, "FCA_ICON": 2}, 0.3)))
        off.run({}, 0.3)
        self.assertEqual(parser_shape(d.CI), parser_shape(off.CI))

  def test_other_canfd_car_with_side_cells_reading_the_frame(self):
    # an IONIQ 5 with the side cells frame reads CCNC_0x161 too: still no stockFcw from it
    fingerprint = gen_empty_fingerprint()
    fingerprint[CanBus(None, fingerprint).CAM][0x162] = 32
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_5, fingerprint, [], False, False, False)
    self.assertTrue(kova_flags(CP) & HyundaiKovaFlags.CANFD_SIDE_CELLS)
    d = Drive(CP)
    self.assertIn(0x161, d.CI.can_parsers[Bus.cam].message_states)
    self.assertFalse(any(cs.stockFcw for cs in d.run({"ALERTS_1": 1}, 0.3)))

  def test_hyundai_can_path_as_before(self):
    # a CAN car with the stock longitudinal and FCA11 (USE_FCA): stockFcw / stockAeb from CF_VSM_Warn as in update() (lines not changed)
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x38d] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_SONATA, fingerprint, [], False, False, False)
    self.assertFalse(CP.flags & HyundaiFlags.CANFD)
    self.assertTrue(CP.flags & HyundaiFlags.USE_FCA)
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertFalse(CarState(CP).stock_fca_warning_car)
    CI = CarInterface(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    t = 0
    for values, fcw, aeb in (({"CF_VSM_Warn": 0}, False, False), ({"CF_VSM_Warn": 1}, True, False), ({"CF_VSM_Warn": 2}, True, False),
                             ({"CF_VSM_Warn": 2, "CF_VSM_DecCmdAct": 1}, False, True), ({"CF_VSM_Warn": 0}, False, False)):
      with self.subTest(**values):
        t += STEP_NS
        cs = CI.update([(t, [CanData(*packer.make_can_msg("FCA11", 0, values))])])
        self.assertEqual((cs.stockFcw, cs.stockAeb), (fcw, aeb))


if __name__ == "__main__":
  unittest.main()
