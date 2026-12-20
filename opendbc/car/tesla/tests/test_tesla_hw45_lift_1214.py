"""KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '1. A / 2. A', 1582014010700726313 = the two choices of 21:21 1582009695814811860,
analysis 1582009646959427715): TESLA_MODEL_Y_HW45 after the 12/14 evening log (route 26: our 13 was one frame at the press, TACC went off,
then the car turned TACC on again at the release of the same press - 15 of 15 enables there came at a release).
1 A the wheel, openpilot longitudinal: the stock order - 4 while the wheel is held, 13 from the release of that press (a press that started
  while TACC was engaged, OVERRIDE included, not at standstill) for 0.35 s (WHEEL_RELEASE_CANCEL_NS, also when TACC goes off first), none
  when TACC is already off at the release; kovaWheelCancel = TACC off within 0.6 s of the release. Off, other Teslas, a press from STANDBY:
  unchanged (stock TACC keeps the wheel cancel from the press).
2 A the automatic cruise: the press is at the accelerator release (within 0.4 s after it, once per release, none while held), so the car
  sets the speed of the release; 25 km/h and the other conditions are read at the release. Card order and the order before alike.
Every frame the car controller sends goes through panda.
KOVA kova_teslaliftfix_1214: 1 A 휠(콤마 종방향) — 누르는 동안 4 · 뗀 장부터 13 0.35 s(TACC 가 먼저 꺼져도) · 뗄 때 이미 꺼짐 0 · 휠로 끔 = 뗀 뒤
0.6 s 안 꺼짐 · 종방향 끔·다른 테슬라·대기 누름 그대로 / 2 A 자동 크루즈 — 뗀 뒤 0.4 s 안 한 장 · 밟는 동안 0 · 25 km/h·조건은 뗄 때 ·
card 차례 같음 / 판다 막힘 0."""
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR, WHEEL_CANCEL_NS, WHEEL_RELEASE_CANCEL_NS, TeslaAutoCruise
from opendbc.car.tesla.tests.test_gen2_layout import CanHarness, gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import AUTO, Car, CP_with, fake_cs, presses, tap
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_card_order_1212 import Sends
from opendbc.car.tesla.tests.test_tesla_hw45_long_wheel_cancel_1212 import (ACC_CANCEL, ACC_ON, ENABLED, OVERRIDE, STANDBY, LongCar, long_car,
                                                                          release_step)
from opendbc.car.tesla.values import CANBUS, CAR

RELEASE_STEPS = WHEEL_RELEASE_CANCEL_NS // 10_000_000  # 35 updates of 10 ms
CANCEL_STEPS = WHEEL_CANCEL_NS // 10_000_000          # 60


def cancels(car, p):
  return [after for after, s in car.states_from(p) if s == ACC_CANCEL]


class TestWheelRelease(unittest.TestCase):
  def test_held_is_4_then_13_from_the_release(self):
    car = long_car()
    p = car.press(cruise=ENABLED)
    car.drive(0.3, swc=PRESS_FRAME, cruise=ENABLED)  # held 0.3 s more (the car sends page 1 every 0.1 s)
    rel = release_step(car, car.steps - 1) - p
    car.drive(1.0, cruise=ENABLED)  # TACC stays on (the car did not follow)
    self.assertEqual({ACC_ON}, {s for after, s in car.states_from(p) if after < rel})
    c = cancels(car, p)
    self.assertEqual(9, len(c))
    self.assertLessEqual(rel, c[0])
    self.assertLessEqual(c[0] - rel, 3)
    self.assertLessEqual(c[-1], rel + RELEASE_STEPS)
    self.assertEqual(list(range(c[0], c[-1] + 1, 4)), c)  # every DAS_control in it
    self.assertEqual({ACC_ON}, {s for after, s in car.states_from(p) if after > rel + RELEASE_STEPS})

  def test_tacc_off_first_still_fills_it(self):
    car = long_car()
    p = car.press(cruise=ENABLED)
    rel = release_step(car, p)
    car.drive((rel - car.steps + 3) / 100, cruise=ENABLED)  # the car follows the first 13
    off = car.steps
    car.drive(1.0, cruise=STANDBY)
    c = cancels(car, p)
    self.assertEqual(9, len(c))
    self.assertTrue(all(rel - p <= after <= rel - p + RELEASE_STEPS for after in c))
    self.assertGreaterEqual(sum(after >= off - p for after in c), 7)

  def test_already_off_at_the_release_is_none(self):
    car = long_car(alt_exp=AUTO)
    p = car.press(cruise=ENABLED)
    rows = car.drive(0.04, cruise=ENABLED) + car.drive(1.0, cruise=STANDBY, brake=True)  # the brake while held
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(p)})
    self.assertFalse(any(cs.kovaWheelCancel for cs, _, _ in rows))
    # KOVA kova_teslabrakeresume_1220: the press is at that brake release while moving now (the tap then within 1.5 s): one, no lock
    # KOVA kova_teslabrakeresume_1220: 이제 달리며 브레이크를 뗀 그때 누름(악셀은 1.5 s 안) — 한 번, 잠금 없음
    released = car.drive(0.5)
    self.assertEqual([PRESS_FRAME], [o for _, _, ours in released + car.drive(0.5, gas=True) + car.drive(0.5) for o in ours])  # no lock

  def test_override_press_the_same(self):
    car = LongCar(CP_with(alt_exp=0, alpha_long=True))
    car.drive(1.0)
    car.drive(1.0, cruise=OVERRIDE, gas=True)
    p = car.press(cruise=OVERRIDE, gas=True)
    rel = release_step(car, p) - p
    car.drive(1.0, cruise=OVERRIDE, gas=True)
    c = cancels(car, p)
    self.assertEqual(9, len(c))
    self.assertLessEqual(rel, c[0])
    self.assertLessEqual(c[0] - rel, 3)

  def test_long_press_1_s(self):
    car = long_car()
    p = car.press(cruise=ENABLED)
    car.drive(1.0, swc=PRESS_FRAME, cruise=ENABLED)
    rel = release_step(car, car.steps - 1) - p
    car.drive(1.0, cruise=ENABLED)
    self.assertEqual({ACC_ON}, {s for after, s in car.states_from(p) if after < rel})
    c = cancels(car, p)
    self.assertEqual(9, len(c))
    self.assertTrue(all(rel <= after <= rel + RELEASE_STEPS for after in c))

  def test_wheel_cancel_counts_from_the_release(self):
    # held 0.4 s: TACC off 0.55 s after the release (0.95 s after the press) is the wheel cancel, 0.65 s after it is not
    for off_after, expected in ((55, 1), (CANCEL_STEPS + 5, 0)):
      with self.subTest(off_after=off_after):
        car = long_car(alt_exp=AUTO)
        car.press(cruise=ENABLED)
        car.drive(0.4, swc=PRESS_FRAME, cruise=ENABLED)
        n = release_step(car, car.steps - 1) - car.steps + off_after
        rows = car.drive(n / 100, cruise=ENABLED) + car.drive(0.5)
        self.assertEqual(expected, sum(cs.kovaWheelCancel for cs, _, _ in rows))
        if expected:
          self.assertTrue(rows[n][0].kovaWheelCancel)  # the update TACC went off
          car.drive(1.0)
          self.assertEqual([], [o for _, _, ours in car.drive(0.5, gas=True) + car.drive(0.5) for o in ours])  # locked until Park

  def test_standby_press_unchanged(self):
    car = LongCar(CP_with(alt_exp=0, alpha_long=True))
    car.drive(1.0)
    p = car.press()
    rows = car.drive((release_step(car, p) - car.steps + 1) / 100) + car.drive(1.0, cruise=ENABLED)  # the car turns it on at the release
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(p)})
    self.assertFalse(any(cs.kovaWheelCancel for cs, _, _ in rows))

  def test_openpilot_longitudinal_off_unchanged(self):
    # stock TACC: no DAS_control, the wheel cancel still from the press (the stock DAS ends TACC 0.29 s after it, still held)
    car = LongCar(CP_with(alt_exp=0, alpha_long=False))
    car.drive(1.0)
    car.drive(1.0, cruise=ENABLED)
    car.press(cruise=ENABLED)
    rows = car.drive(0.28, swc=PRESS_FRAME, cruise=ENABLED) + car.drive(0.5)
    self.assertEqual([28], [i for i, (cs, _, _) in enumerate(rows) if cs.kovaWheelCancel])
    car.drive(1.0, cruise=ENABLED)
    car.press(cruise=ENABLED)
    car.drive(0.3, swc=PRESS_FRAME, cruise=ENABLED)  # held 0.3 s (here TACC stays on)
    n = release_step(car, car.steps - 1) - car.steps + 40
    rows = car.drive(n / 100, cruise=ENABLED) + car.drive(0.5)  # off 0.4 s after the release, about 0.7 s after the press
    self.assertFalse(any(cs.kovaWheelCancel for cs, _, _ in rows))
    self.assertEqual([], car.das)

  def test_other_teslas_never(self):
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint(), True))
    for cruise in (ENABLED, STANDBY):
      for _ in range(40):
        cs = h.step({"DI_state": {"DI_cruiseState": cruise}})
        self.assertFalse(cs.kovaWheelCancel)
        self.assertFalse(h.CI.CS.gen2_wheel_cancel_request)

  def test_panda_passes_every_13(self):
    for follow in (3, None):  # the car follows the first 13 (off 0.03 s after the release) / does not
      with self.subTest(follow=follow):
        car = long_car(panda=True)
        self.assertTrue(car.safety.get_controls_allowed())
        p = car.press(cruise=ENABLED)
        if follow is not None:
          car.drive((release_step(car, p) - car.steps + follow) / 100, cruise=ENABLED)
          car.drive(1.0)
        else:
          car.drive(1.0, cruise=ENABLED)
        self.assertEqual(9, len(cancels(car, p)))
        self.assertGreater(car.tx, 100)
        self.assertEqual(0, car.tx_blocked)


class TestReleasePress(unittest.TestCase):
  def test_none_while_held_one_after_the_release(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        car = Car(CP_with(alpha_long=alpha_long))
        car.run(1.5)
        self.assertEqual(0, presses(car.run(3.0, gas=True)))  # held 3 s: grey, no press
        rows = car.run(0.5)
        self.assertEqual(1, presses(rows))
        first = next(i for i, (_, ours) in enumerate(rows) if ours)
        self.assertLessEqual(first, 40)  # within 0.4 s of the release
        self.assertEqual(0, (car.frame - len(rows) + first) % 10)  # in the update of a real idle frame
        self.assertEqual([(PRESS_FRAME, CANBUS.vehicle)], [(bytes(s[1]), s[2]) for s in rows[first][1]])
        self.assertEqual(0, presses(car.run(3.0)))  # one per release

  def test_conditions_at_the_release(self):
    # pressed at 40 km/h with every condition, released with one failing (the speed one also while held: the speed filter)
    cases = {"kph_24.9": dict(kph=24.9), "kph_10": dict(kph=10.0), "brake": dict(brake=True), "menu_on": dict(menu=1),
             "engaged": dict(cruise=ENABLED), "override": dict(cruise=OVERRIDE)}
    for name, kw in cases.items():
      with self.subTest(case=name):
        held = {"kph": kw["kph"]} if "kph" in kw else {}
        car = Car(CP_with())
        car.run(1.5)
        car.run(0.5, gas=True)
        car.run(0.5, gas=True, **held)
        self.assertEqual(0, presses(car.run(0.5, **kw)))
    car = Car(CP_with(alt_exp=0))  # the flag off
    car.run(1.5)
    self.assertEqual(0, presses(tap(car)))

  def test_locked_after_the_wheel_cancel(self):
    car = Car(CP_with())
    car.run(1.0)
    car.run(1.0, cruise=ENABLED)
    car.tick(PRESS_FRAME, cruise=ENABLED)
    rows = car.run(0.28, cruise=ENABLED) + car.run(0.5)
    self.assertEqual(1, sum(cs.kovaWheelCancel for cs, _ in rows))
    car.run(1.0)
    self.assertEqual(0, presses(tap(car)))

  def test_below_25_pressed_above_25_released(self):
    car = Car(CP_with())
    car.run(1.5, kph=20.0)
    car.run(0.5, gas=True, kph=20.0)
    car.run(0.5, gas=True, kph=30.0)
    self.assertEqual(1, presses(car.run(0.5, kph=30.0)))
    car = Car(CP_with())
    car.run(1.5)
    car.run(0.5, gas=True)
    car.run(0.5, gas=True, kph=24.0)
    self.assertEqual(0, presses(car.run(0.5, kph=24.0)))  # pressed above, released below 25 km/h

  def test_pressed_again_before_the_idle_frame(self):
    ac = TeslaAutoCruise()
    cs = fake_cs()
    cs.out.gasPressed = True
    ac.update(0, cs, True, False)
    cs.out.gasPressed = False
    self.assertIsNone(ac.update(1, cs, True, False))  # released, no idle frame in this update
    cs.out.gasPressed = True
    out = []
    for frame in range(2, 60):
      ac.page1_frame = IDLE_FRAME
      out.append(ac.update(frame, cs, True, False))
    self.assertEqual([None] * 58, out)  # held again: none
    cs.out.gasPressed = False
    ac.page1_frame = IDLE_FRAME
    self.assertEqual(PRESS_FRAME, ac.update(60, cs, True, False))
    for frame in range(61, 200):
      ac.page1_frame = IDLE_FRAME
      self.assertIsNone(ac.update(frame, cs, True, False))

  def test_card_order_the_same(self):
    scene = ({}, {"gas": True}, {}, {"gas": True, "kph": 30.0}, {"kph": 30.0}, {"gas": True}, {"cruise": ENABLED}, {"gas": True}, {})
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        before = Sends(CP_with(alt_exp=AUTO, alpha_long=alpha_long))
        card = Sends(CP_with(alt_exp=0, alpha_long=alpha_long), card_flags=AUTO)
        rows_before = [row for kw in scene for row in before.run(1.6, **kw)]
        rows_card = [row for kw in scene for row in card.run(1.6, **kw)]
        self.assertEqual(3, presses(rows_card))
        self.assertEqual(presses(rows_before), presses(rows_card))
        self.assertEqual(before.frames, card.frames)

  def test_panda_passes(self):
    from opendbc.safety.tests.libsafety import libsafety_py
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP = CP_with(alpha_long=alpha_long)
        safety = libsafety_py.libsafety
        safety.set_safety_hooks(CarParams.SafetyModel.tesla, CP.safetyConfigs[0].safetyParam)
        safety.init_tests()
        safety.set_alternative_experience(AUTO)
        car = Car(CP)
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
          actuators, sends = orig_apply(cc, t)  # each press to panda in the update it is sent (its panda time)
          results.extend(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends if addr == SWC_ADDR)
          return actuators, sends
        car.CI.apply = apply
        sent = 0
        for kw in ({}, {"gas": True}, {}, {"gas": True}, {"kph": 30.0}, {"gas": True, "kph": 50.0}, {"kph": 50.0}):
          sent += presses(car.run(1.6, **kw))
        self.assertEqual(3, sent)
        self.assertEqual([True] * 3, results)


if __name__ == "__main__":
  unittest.main()
