"""KOVA kova_teslaacfix_1212 (janpoo 12/12 16:00:41 'A' 1581204129076875398 = the A of 15:54:24 1581202545001365606, 16:10:21
1581206561693372478): the TESLA_MODEL_Y_HW45 automatic cruise controller in the card order. card makes the CarInterface and its controller
first and sets CarParams.alternativeExperience after it (selfdrive/car/card.py get_car, then alternativeExperience = 0, then
apply_stock_auto_cruise), so without the flag at __init__ the controller reads STOCK_AUTO_CRUISE once at its first use
(carcontroller auto_cruise_controller, from the interface update before observe and from the controller update).
1 card order with the flag: the first press like step 1 (one PRESS_FRAME on bus 1 within 0.4 s of the accelerator press, in an idle
  frame update, none while held), and every frame the controller sends is the same as in the order before (the flag first)
2 from the first update: the controller exists after it and has seen that update's real idle frame
3 the order before (the flag first): made in __init__ as now, a flag change after that changes nothing
4 no flag (the setting off, other flags only): no controller, no 0x3C2, the same frames as the order before
5 read once at the first use: the flag set or cleared after it changes nothing for this start; card's switches still stop the press
6 stock TACC and openpilot longitudinal alike
7 other Teslas (Gen1, the HW4.5 without vehicle CAN, a passive car's noOutput) never
8 carcontroller and panda fed the same CAN in the card order: every press goes through panda (alternative experience = the card CP)
KOVA kova_teslaacfix_1212: 테슬라 HW4.5 자동 크루즈 컨트롤러 card 차례 시험 — card 는 CarInterface(컨트롤러)를 먼저 만들고 비트를 뒤에 넣음 →
__init__ 에 비트가 없으면 처음 쓸 때 한 번 읽음. 1 card 차례 첫 누름 = 1단계(바이트·버스 1·0.4 s·한 번) + 보내는 장 전부 옛 차례와 같음
2 첫 갱신부터(그 갱신 진짜 쉼 장을 봄) 3 옛 차례 = __init__ 에서 만듦 그대로 4 비트 없음 0 5 처음 한 번만 읽음·card 끔·진입 막힘 그대로
6 종방향 끔·켬 7 다른 테슬라 0 8 판다 막힘 0."""
import unittest
from unittest import mock

from opendbc.car import get_safety_config, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR, TeslaAutoCruise
from opendbc.car.tesla.tests import test_tesla_hw45_lateral_1210 as lateral_1210
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, gen2_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import AUTO, ENABLED, STEP_NS, Car, CP_with, presses
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

# standby, the accelerator, TACC on, the brake: presses in standby only (the 1211 panda test scene plus a brake press)
SCENE = ({}, {"gas": True}, {}, {"gas": True}, {"cruise": ENABLED}, {"gas": True}, {}, {"gas": True, "brake": True}, {}, {"gas": True})


def card_order(alt_exp, passive=False):
  """CarInterface made the card way (selfdrive/car/card.py): get_car makes it with its controller, then CP.alternativeExperience = 0,
  a passive car gets noOutput, then the flags (apply_stock_auto_cruise: |= STOCK_AUTO_CRUISE when the setting is on)"""
  def make(CP):
    CI = CarInterface(CP)
    CI.CP.alternativeExperience = 0
    if passive:
      CI.CP.passive = True
      CI.CP.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
    CI.CP.alternativeExperience |= alt_exp
    return CI
  return make


class Sends(Car):
  """the 1211 Car harness (100 Hz, the test puts the idle frames) made in the card order (card_flags given: CP without the flag, the flags
  after the CarInterface and before its first update) or in the order before (card_flags None: the flags already in CP); keeps every
  frame the car controller sends"""

  def __init__(self, CP, card_flags=None, passive=False):
    if card_flags is None:
      super().__init__(CP)
    else:
      with mock.patch.object(lateral_1210, "CarInterface", card_order(card_flags, passive)):
        super().__init__(CP)
    self.frames: list[list[tuple[int, bytes, int]]] = []
    apply = self.CI.apply

    def keep(cc, t, apply=apply):
      actuators, sends = apply(cc, t)
      self.frames.append([(addr, bytes(dat), bus) for addr, dat, bus in sends])
      return actuators, sends
    self.CI.apply = keep


def drive(car, scene=SCENE, seconds=1.6):
  rows = []
  for kw in scene:
    rows += car.run(seconds, **kw)
  return rows


def sent_3c2(car) -> int:
  return sum(addr == SWC_ADDR for frames in car.frames for addr, _, _ in frames)


class TestCardOrder(unittest.TestCase):
  def test_first_press_like_step_1(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        car = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=AUTO)
        self.assertTrue(car.CI.CP.alternativeExperience & AUTO)
        car.run(1.5)  # standby, menu off, 40 km/h, no accelerator
        rows = car.run(0.5, gas=True)
        self.assertEqual(1, presses(rows))
        first = next(i for i, (_, ours) in enumerate(rows) if ours)
        self.assertLessEqual(first, 40)  # within 0.4 s
        self.assertEqual([(PRESS_FRAME, CANBUS.vehicle)], [(bytes(s[1]), s[2]) for s in rows[first][1]])
        self.assertEqual(0, (car.frame - len(rows) + first) % 10)  # in the update of a real idle frame
        self.assertEqual(0, presses(car.run(3.0, gas=True)))  # held: no second press, also after 1.5 s

  def test_every_frame_as_in_the_order_before(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        before = Sends(CP_with(alt_exp=AUTO, alpha_long=alpha_long))
        card = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=AUTO)
        rows_before, rows_card = drive(before), drive(card)
        self.assertGreaterEqual(presses(rows_card), 3)
        self.assertEqual(presses(rows_before), presses(rows_card))
        self.assertEqual(before.sent, card.sent)
        self.assertEqual(len(before.frames), len(card.frames))
        self.assertEqual(before.frames, card.frames)

  def test_from_the_first_update(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        first = [(STEP_NS, [CanData(SWC_ADDR, IDLE_FRAME, CANBUS.vehicle)])]
        CI = card_order(AUTO)(CP_with(alt_exp=0, alpha_long=alpha_long))
        self.assertIsNone(CI.CC.auto_cruise)  # made before the flag: not yet
        CI.update(first)
        self.assertIsInstance(CI.CC.auto_cruise, TeslaAutoCruise)
        self.assertEqual(IDLE_FRAME, CI.CC.auto_cruise.page1_frame)  # observe saw the first update's real idle frame
        before = CarInterface(CP_with(alpha_long=alpha_long))
        before.update(first)
        self.assertEqual(IDLE_FRAME, before.CC.auto_cruise.page1_frame)

  def test_the_order_before_is_made_in_init(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        car = Sends(CP_with(alpha_long=alpha_long))
        made = car.CI.CC.auto_cruise
        self.assertIsInstance(made, TeslaAutoCruise)
        car.CI.CP.alternativeExperience &= ~AUTO  # read at __init__: a change after it changes nothing (as before)
        car.run(1.5)
        self.assertEqual(1, presses(car.run(0.5, gas=True)))
        self.assertIs(made, car.CI.CC.auto_cruise)
        CC = CarInterface(CP_with(alpha_long=alpha_long)).CC
        self.assertIsInstance(CC.auto_cruise, TeslaAutoCruise)  # right after the CarInterface, before any update

  def test_no_flag(self):
    for alpha_long in (False, True):
      for flags in (0, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC):
        with self.subTest(alpha_long=alpha_long, flags=flags):
          before = Sends(CP_with(alt_exp=flags, alpha_long=alpha_long))
          card = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=flags)
          drive(before)
          self.assertEqual(0, presses(drive(card)))
          self.assertIsNone(card.CI.CC.auto_cruise)
          self.assertEqual(0, sent_3c2(card))
          self.assertEqual(before.frames, card.frames)

  def test_read_once_at_the_first_use(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long, case="cleared after the first use"):
        car = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=AUTO)  # first use: the harness's first update
        made = car.CI.CC.auto_cruise
        self.assertIsInstance(made, TeslaAutoCruise)
        car.CI.CP.alternativeExperience &= ~AUTO
        car.run(1.5)
        self.assertEqual(1, presses(car.run(0.5, gas=True)))
        self.assertIs(made, car.CI.CC.auto_cruise)
      with self.subTest(alpha_long=alpha_long, case="set after the first use"):
        car = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=0)
        car.CI.CP.alternativeExperience |= AUTO
        car.run(1.5)
        self.assertEqual(0, presses(car.run(0.5, gas=True)))
        self.assertIsNone(car.CI.CC.auto_cruise)
        self.assertEqual(0, sent_3c2(car))

  def test_card_switches_still_stop_the_press(self):
    # card clears stock_auto_cruise_allowed when the setting is turned off and sets auto_cruise_entry_blocked (untouched paths)
    for kw in ({"allowed": False}, {"entry_blocked": True}):
      with self.subTest(**kw):
        car = Sends(CP_with(alt_exp=0), card_flags=AUTO)
        car.run(1.5, **kw)
        self.assertEqual(0, presses(car.run(0.5, gas=True, **kw)))
        car.run(0.5)
        self.assertEqual(1, presses(car.run(0.5, gas=True)))


class TestOtherTeslas(unittest.TestCase):
  def test_never(self):
    no_vehicle_bus = gen2_fingerprint()
    del no_vehicle_bus[CANBUS.vehicle][0x3F5]
    for name, CP in (("model_y", get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint())), ("model_3", get_params(CAR.TESLA_MODEL_3, gen1_fingerprint())),
                     ("hw45_without_vehicle_bus", get_params(CAR.TESLA_MODEL_Y_HW45, no_vehicle_bus))):
      with self.subTest(car=name):
        CI = card_order(AUTO)(CP)
        CI.update([])
        self.assertIsNone(CI.CC.auto_cruise)

  def test_passive_hw45_never(self):
    car = Sends(CP_with(alt_exp=0), card_flags=AUTO, passive=True)
    self.assertTrue(car.CI.CP.alternativeExperience & AUTO)
    car.run(1.5)
    self.assertEqual(0, presses(car.run(0.5, gas=True)))
    self.assertIsNone(car.CI.CC.auto_cruise)
    self.assertEqual(0, sent_3c2(car))


class TestCardOrderPanda(unittest.TestCase):
  def test_no_blocked_press(self):
    from opendbc.car.structs import CarParams
    from opendbc.safety.tests.libsafety import libsafety_py
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        car = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=AUTO)
        CP = car.CI.CP  # what card writes to the CarParams param after the flags (pandad sets panda safety from it)
        safety = libsafety_py.libsafety
        safety.set_safety_hooks(CarParams.SafetyModel.tesla, CP.safetyConfigs[0].safetyParam)
        safety.init_tests()
        safety.set_alternative_experience(int(CP.alternativeExperience))
        orig_update = car.CI.update

        def update(can_packets, orig_update=orig_update, safety=safety):
          for t, frames in can_packets:
            safety.set_timer((t // 1000) % (1 << 32))
            for addr, dat, bus in frames:
              safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
          return orig_update(can_packets)
        car.CI.update = update
        results: list[bool] = []
        orig_apply = car.CI.apply

        def apply(cc, t, orig_apply=orig_apply, safety=safety, results=results):
          # each press to panda in the update it is sent (the panda time of that update)
          actuators, sends = orig_apply(cc, t)
          for addr, dat, bus in sends:
            if addr == SWC_ADDR:
              results.append(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))))
          return actuators, sends
        car.CI.apply = apply
        rows = drive(car)
        sent, blocked = len(results), results.count(False)
        self.assertEqual(presses(rows), sent)
        self.assertGreaterEqual(sent, 3)
        self.assertEqual(0, blocked)


if __name__ == "__main__":
  unittest.main()
