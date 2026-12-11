"""KOVA kova_tesladm_1210 (janpoo 12/10 20:04 '이 테슬라 차량에는 캔슬 버튼이 없는데 dm을 어떻게 꺼야할까?', 20:25 'A로 해줘'):
TESLA_MODEL_Y_HW45 Gen2 carstate with vehicle CAN (bus 1). The right scroll wheel press (0x3C2 page 1 VCLEFT_swcRightPressed,
2 = pressed) is reported as cancel button press and release events only in Park at standstill, for the existing parked three-cancel
driver monitoring gesture. Outside Park (D, R, N, unknown gear, or not at standstill) neither press nor release; a press held into
Drive is not released there; a press held when Park starts counts only after a release in Park. Pages 0 and 2 change nothing, SNA and
FAULT read not pressed, no page 1 frame keeps the last value and none for GEN2_SWC_PAGE1_TIMEOUT_NS reads not pressed. 0x3C2 is
read without a timeout check: missing, it changes neither canValid nor the bus 1 body signals. The other carState fields are the
same with or without wheel presses. Other Teslas (Gen1, Gen2 without bus 1) send no button events as before.
KOVA kova_tesladm_1210: 테슬라 모델 Y HW4.5 Gen2(버스 1) — P·정지에서만 오른쪽 휠 누름(0x3C2 page 1) = cancel 누름·뗌, P 밖 0, P 에서 누른 채
D 로 가도 뗌 0, P 로 들어올 때 누른 채면 뗀 뒤 새 누름부터, page 0·2 바뀜 0, SNA·FAULT = 안 누름, 0.5 s 끊김 = 안 누름, canValid·다른 칸
바뀜 0, 다른 테슬라 그대로."""
import unittest

from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.carstate import VehicleBusParser
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import STEP_NS, Gen2Harness, gen2_CP
from opendbc.car.tesla.values import CANBUS, CAR, GEN2_SWC_PAGE1_TIMEOUT_NS, TeslaKovaFlags

SWITCH = "VCLEFT_switchStatus"
P, R, N, D, INVALID, SNA_GEAR = 1, 2, 3, 4, 0, 7  # DI_gear
PRESSED, RELEASED, SNA, FAULT = 2, 1, 0, 3  # VCLEFT_swcRightPressed
PRESS = [("cancel", True)]
RELEASE = [("cancel", False)]


def car_values(gear: int, standstill: bool = True) -> dict:
  return merge(CLOSED_DOORS, {"DI_systemStatus": {"DI_gear": gear}, "ESP_B": {"ESP_vehicleStandstillSts": int(standstill)},
                              "DI_speed": {"DI_vehicleSpeed": 0.0}})


def events(ret: structs.CarState) -> list[tuple[str, bool]]:
  return [(str(be.type), bool(be.pressed)) for be in ret.buttonEvents]


def all_events(rets: list[structs.CarState]) -> list[tuple[str, bool]]:
  return [e for ret in rets for e in events(ret)]


class Wheel:
  """Gen2Harness (every message CarState reads, 50 Hz, the 0x3A1 driver buckle) with the 0x3C2 frames built by the test."""

  def __init__(self, CP=None):
    self.h = Gen2Harness(CP or gen2_CP())

  def frame(self, page: int, right: int) -> CanData:
    values = {"VCLEFT_switchStatusIndex": page, "VCLEFT_swcRightPressed": right}
    return CanData(*self.h.packers[Bus.adas].make_can_msg(SWITCH, CANBUS.vehicle, values))

  def step(self, gear: int = P, frames=(), standstill: bool = True) -> structs.CarState:
    buckle = self.h.status(self.h.frame % 2, 1)
    return self.h.step(car_values(gear, standstill), skip=(SWITCH,), status=[buckle, *frames])

  def run(self, n: int, gear: int = P, right: int = RELEASED, page: int = 1, standstill: bool = True) -> list[structs.CarState]:
    """n updates, one 0x3C2 frame of that page each"""
    return [self.step(gear, [self.frame(page, right)], standstill) for _ in range(n)]

  def press(self, gear: int = P, n_pressed: int = 5, n_released: int = 5) -> list[structs.CarState]:
    return self.run(n_pressed, gear, PRESSED) + self.run(n_released, gear, RELEASED)


class TestHW45DmWheelButton(unittest.TestCase):
  def setUp(self):
    self.w = Wheel()
    self.w.run(25, P, RELEASED)

  def test_reads_0x3c2_untimed(self):
    parser = self.w.h.parsers[Bus.adas]
    self.assertIsInstance(parser, VehicleBusParser)
    self.assertIn(0x3C2, parser.addresses)
    self.assertTrue(parser.message_states[0x3C2].ignore_alive)
    self.assertEqual(GEN2_SWC_PAGE1_TIMEOUT_NS, 500_000_000)

  def test_press_in_park_is_cancel_press_and_release(self):
    rets = self.w.run(5, P, PRESSED)
    self.assertEqual(events(rets[0]), PRESS)
    self.assertEqual(all_events(rets[1:]), [])
    rets = self.w.run(5, P, RELEASED)
    self.assertEqual(events(rets[0]), RELEASE)
    self.assertEqual(all_events(rets[1:]), [])
    # three presses: three press and release pairs, in order
    rets = self.w.press() + self.w.press() + self.w.press()
    self.assertEqual(all_events(rets), (PRESS + RELEASE) * 3)

  def test_outside_park_no_events(self):
    for gear in (D, R, N, INVALID, SNA_GEAR):
      with self.subTest(gear=gear):
        w = Wheel()
        rets = w.run(25, gear, RELEASED) + w.press(gear) + w.press(gear)
        self.assertEqual(all_events(rets), [])
    with self.subTest(gear="P, not at standstill"):
      w = Wheel()
      rets = w.run(25, P, RELEASED, standstill=False) + w.run(5, P, PRESSED, standstill=False) + w.run(5, P, RELEASED, standstill=False)
      self.assertEqual(all_events(rets), [])

  def test_held_from_park_into_drive_not_released(self):
    self.assertEqual(all_events(self.w.run(5, P, PRESSED)), PRESS)
    self.assertEqual(all_events(self.w.run(5, D, PRESSED) + self.w.run(5, D, RELEASED) + self.w.press(D)), [])
    # back in Park: no release for the press of before, the next press counts
    self.assertEqual(all_events(self.w.run(5, P, RELEASED)), [])
    self.assertEqual(all_events(self.w.press()), PRESS + RELEASE)

  def test_held_when_park_starts_counts_after_release(self):
    w = Wheel()
    w.run(25, D, RELEASED)
    self.assertEqual(all_events(w.run(5, D, PRESSED) + w.run(10, P, PRESSED)), [])
    self.assertEqual(all_events(w.run(5, P, RELEASED)), [])  # its release is not reported either
    self.assertEqual(all_events(w.press()), PRESS + RELEASE)
    # the same at standstill coming on with the gear already in P
    w = Wheel()
    w.run(25, P, RELEASED, standstill=False)
    self.assertEqual(all_events(w.run(5, P, PRESSED, standstill=False) + w.run(5, P, PRESSED) + w.run(5, P, RELEASED)), [])
    self.assertEqual(all_events(w.press()), PRESS + RELEASE)

  def test_pages_0_and_2_change_nothing(self):
    for page in (0, 2):
      with self.subTest(page=page):
        frame = self.w.frame(page, PRESSED)
        self.assertEqual((frame.dat[1] >> 4) & 0x3, PRESSED)  # the same bits 12|2 as the page 1 press
        self.assertEqual(all_events([self.w.step(P, [frame]) for _ in range(10)]), [])
        # held through page 0 and 2 frames that carry 1 in those bits: no release until page 1 says so
        self.assertEqual(all_events(self.w.run(2, P, PRESSED)), PRESS)
        self.assertEqual(all_events(self.w.run(10, P, RELEASED, page=page)), [])
        self.assertEqual(all_events(self.w.run(2, P, RELEASED)), RELEASE)

  def test_sna_and_fault_read_not_pressed(self):
    for value in (SNA, FAULT):
      with self.subTest(value=value):
        self.assertEqual(all_events(self.w.run(5, P, value)), [])
        self.assertEqual(all_events(self.w.run(2, P, PRESSED)), PRESS)
        self.assertEqual(all_events(self.w.run(2, P, value)), RELEASE)
        self.assertEqual(all_events(self.w.run(2, P, PRESSED)), PRESS)
        self.assertEqual(all_events(self.w.run(2, P, RELEASED)), RELEASE)

  def test_no_page1_frame_keeps_the_last_value(self):
    self.assertEqual(all_events(self.w.run(1, P, PRESSED)), PRESS)
    kept = GEN2_SWC_PAGE1_TIMEOUT_NS // STEP_NS
    self.assertEqual(all_events([self.w.step(P) for _ in range(kept)]), [])  # held for 0.5 s without page 1
    self.assertEqual(all_events(self.w.run(1, P, RELEASED)), RELEASE)
    # a frame every fifth update (0.1 s) gives one pair per press
    rets = []
    for right in (PRESSED, RELEASED, PRESSED, RELEASED):
      rets += [self.w.step(P, [self.w.frame(1, right)])] + [self.w.step(P) for _ in range(4)]
    self.assertEqual(all_events(rets), PRESS + RELEASE + PRESS + RELEASE)

  def test_frames_of_one_update_in_order(self):
    ret = self.w.step(P, [self.w.frame(1, PRESSED), self.w.frame(0, RELEASED), self.w.frame(1, RELEASED)])
    self.assertEqual(events(ret), PRESS + RELEASE)
    ret = self.w.step(P, [self.w.frame(1, PRESSED), self.w.frame(1, RELEASED), self.w.frame(1, PRESSED)])
    self.assertEqual(events(ret), PRESS + RELEASE + PRESS)
    self.assertEqual(events(self.w.step(P, [self.w.frame(1, RELEASED)])), RELEASE)

  def test_gap_reads_not_pressed_and_keeps_can_valid(self):
    self.assertEqual(all_events(self.w.run(2, P, PRESSED)), PRESS)
    kept = GEN2_SWC_PAGE1_TIMEOUT_NS // STEP_NS
    rets = [self.w.step(P) for _ in range(kept + 5)]  # 0x3C2 stops
    self.assertEqual([i for i, ret in enumerate(rets) if ret.buttonEvents], [kept])  # one release after 0.5 s, no sooner
    self.assertEqual(events(rets[kept]), RELEASE)
    parser = self.w.h.parsers[Bus.adas]
    self.assertTrue(all(ret.canValid and not ret.canTimeout for ret in rets))
    self.assertTrue(parser.body_valid)
    self.assertTrue(all(not ret.doorOpen and not ret.seatbeltUnlatched for ret in rets))
    # 0x3C2 back with the wheel still held: not a new press; released then pressed: a press
    self.assertEqual(all_events(self.w.run(5, P, PRESSED)), [])
    self.assertEqual(all_events(self.w.run(2, P, RELEASED)), [])
    self.assertEqual(all_events(self.w.press()), PRESS + RELEASE)

  def test_missing_from_the_start(self):
    w = Wheel()
    rets = [w.step(P) for _ in range(100)]
    self.assertEqual(all_events(rets), [])
    self.assertTrue(all(ret.canValid and not ret.canTimeout for ret in rets[10:]))
    self.assertTrue(w.h.parsers[Bus.adas].body_valid)
    self.assertFalse(rets[-1].doorOpen)
    # the first frames already pressed (held from before): counts only after a release
    self.assertEqual(all_events(w.run(5, P, PRESSED) + w.run(2, P, RELEASED)), [])
    self.assertEqual(all_events(w.press()), PRESS + RELEASE)

  def test_other_fields_unchanged(self):
    plain, pressed = Wheel(), Wheel()
    script = [(P, RELEASED, 1)] * 25 + [(P, PRESSED, 1)] * 5 + [(P, RELEASED, 1)] * 5 + [(P, PRESSED, 0)] * 3 + \
             [(P, SNA, 1)] * 3 + [(P, PRESSED, 1)] * 4 + [(D, PRESSED, 1)] * 5 + [(D, RELEASED, 1)] * 5 + [(R, PRESSED, 2)] * 3 + \
             [(N, PRESSED, 1)] * 3 + [(P, FAULT, 1)] * 3 + [(P, PRESSED, 1)] * 3 + [(P, None, 1)] * 40 + [(P, RELEASED, 1)] * 5
    n_events = 0
    for gear, right, page in script:
      a = plain.step(gear, [plain.frame(1, RELEASED)])
      b = pressed.step(gear, [] if right is None else [pressed.frame(page, right)])
      n_events += len(b.buttonEvents)
      self.assertEqual(len(a.buttonEvents), 0)
      da, db = a.to_dict(), b.to_dict()
      da.pop("buttonEvents", None)
      db.pop("buttonEvents", None)
      self.assertEqual(da, db)
    self.assertGreater(n_events, 0)


class TestOtherTeslaUnchanged(unittest.TestCase):
  def test_gen1(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      with self.subTest(candidate=candidate):
        CP = get_params(candidate, gen1_fingerprint())
        self.assertEqual(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS, 0)
        h = CanHarness(CP)
        self.assertNotIn(Bus.adas, h.parsers)
        rets = [h.step(merge({"DI_systemStatus": {"DI_gear": P}, "ESP_B": {"ESP_vehicleStandstillSts": 1}})) for _ in range(50)]
        self.assertTrue(all(len(ret.buttonEvents) == 0 for ret in rets))

  def test_gen2_without_vehicle_bus(self):
    fingerprint = gen2_fingerprint()
    del fingerprint[CANBUS.vehicle][0x3F5]
    CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
    self.assertTrue(CP.kovaFlags & TeslaKovaFlags.GEN2_LAYOUT)
    self.assertEqual(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS, 0)
    h = CanHarness(CP)
    self.assertNotIn(Bus.adas, h.parsers)
    rets = [h.step(merge({"DI_systemStatus": {"DI_gear": P}, "ESP_B": {"ESP_vehicleStandstillSts": 1}})) for _ in range(50)]
    self.assertTrue(all(len(ret.buttonEvents) == 0 for ret in rets))


if __name__ == "__main__":
  unittest.main()
