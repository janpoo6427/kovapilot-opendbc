"""KOVA kova_teslabrakeresume_1220 (janpoo 12/20 21:57:38 글 1584193061741924464 'A', 22:02:37 글 1584194316480552971 '진행해' = plan
1584194139782651925): TESLA_MODEL_Y_HW45 automatic cruise - the brake released while moving opens the accelerator release window
(opendbc car/tesla/stock_auto_cruise.py), and panda lets that press through (tesla.h).
- one press within 0.4 s of a brake release while moving (the press form, in the update of a real idle frame), none while the brake
  is held, none for a release at standstill (ESP_B ESP_vehicleStandstillSts 1), none after the 0.4 s window, after the wheel cancel
  (until Park), with the car's Autosteer menu on, a turn signal, the steering angle, below the setting with no lead (with a lead: one),
  not STANDBY, Park, an entry block, the automatic cruise off or not allowed; the accelerator in the window ends it (its release
  presses, as before); one press per window and 1.5 s after ours (as before); openpilot longitudinal the same.
- seeded random steps: the same state without the brake window (3f27af508) decides the same at every step but the new presses inside
  0.4 s of a brake release while moving.
- carcontroller and panda fed the same CAN: every press sent at a brake release goes through panda.
KOVA kova_teslabrakeresume_1220: 달리다 브레이크 뗌 → 0.4 s 안 누름 한 번 / 밟는 중·서서 뗌·0.4 s 넘음·휠로 끈 뒤·오토스티어·깜빡이·핸들·설정
속도 밑 앞차 없음·STANDBY 아님·P·진입 막힘·자동 크루즈 끔·허락 끔 → 0 / 창 안 악셀 = 그 창 끝(뗄 때 지금처럼) / 무작위 걸음 옛↔새 /
carcontroller ↔ 판다 막힘 0."""
import copy
import random
import unittest

from opendbc.car import structs
from opendbc.car.tesla import stock_auto_cruise as tsac
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import (AUTO, ENABLED, OFF, OVERRIDE, P, STANDBY, Car, CP_with, fake_cs,
                                                                       presses)
from opendbc.car.tesla.values import CANBUS


class BrakeCar(Car):
  """Car with the car's standstill bit (ESP_B ESP_vehicleStandstillSts, carstate standstill / panda vehicle_moving) per update"""

  def values(self, standstill=0, **kw):
    values = super().values(**kw)
    values["ESP_B"] = {"ESP_vehicleStandstillSts": standstill, "ESP_wheelSpeedsQF": 1}
    return values


def set_lead(car, lead: bool):
  cc = structs.CarControl()
  cc.hudControl.leadVisible = lead
  car.cc = cc.as_reader()


def brake_release(car, held: float = 0.5, after: float = 1.0, **kw):
  """held seconds with the brake pressed, then after seconds released (kw in both); the rows of the release part"""
  car.run(held, brake=True, **kw)
  return car.run(after, **kw)


class TestBrakeRelease(unittest.TestCase):
  def setUp(self):
    self.car = BrakeCar(CP_with())
    self.car.run(1.5)  # standby, menu off, 40 km/h, moving, no pedal

  def test_one_press_within_0_4_s_of_a_moving_release(self):
    self.assertEqual(0, presses(self.car.run(0.5, brake=True)))  # none while held
    rows = self.car.run(0.5)
    self.assertEqual(1, presses(rows))
    first = next(i for i, (_, ours) in enumerate(rows) if ours)
    self.assertLessEqual(first, 40)  # within 0.4 s
    self.assertEqual([(PRESS_FRAME, CANBUS.vehicle)], [(bytes(s[1]), s[2]) for s in rows[first][1]])
    self.assertEqual(0, (self.car.frame - len(rows) + first) % 10)  # in the update of a real idle frame
    self.assertEqual(0, presses(self.car.run(3.0)))  # one per release

  def test_held_brake_is_none(self):
    self.assertEqual(0, presses(self.car.run(3.0, brake=True)))

  def test_release_at_standstill_is_none(self):
    self.car.CI.CC.auto_cruise_no_lead_min_kph = 0  # the setting 0: any speed, so only the standstill bit decides
    self.car.run(0.5, brake=True, kph=0.0, standstill=1)
    # released standing, moving off 0.1 s later: no window
    self.assertEqual(0, presses(self.car.run(0.1, kph=0.0, standstill=1) + self.car.run(1.0, kph=5.0)))
    # the same slow release while moving: one
    self.car.run(1.0, kph=5.0)
    self.assertEqual(1, presses(brake_release(self.car, kph=5.0)))

  def test_the_window_is_0_4_s(self):
    # released while the steering angle blocks; it clears after 0.41 s: none, after 0.3 s: one
    self.car.run(0.5, brake=True)
    self.assertEqual(0, presses(self.car.run(0.41, angle=75.0) + self.car.run(1.0)))
    self.car.run(1.0)
    self.car.run(0.5, brake=True)
    self.assertEqual(1, presses(self.car.run(0.3, angle=75.0) + self.car.run(1.0)))

  def test_after_the_wheel_cancel_until_park(self):
    self.car.run(1.0, cruise=ENABLED)
    self.car.tick(PRESS_FRAME, cruise=ENABLED)
    rows = self.car.run(0.28, cruise=ENABLED) + self.car.run(0.5, cruise=STANDBY)
    self.assertEqual(1, sum(cs.kovaWheelCancel for cs, _ in rows))
    self.car.run(1.0)
    self.assertEqual(0, presses(brake_release(self.car)))  # locked
    self.car.run(0.5, gear=P, kph=0.0)  # Park unlocks
    self.car.run(1.0)
    self.assertEqual(1, presses(brake_release(self.car)))

  def test_each_condition_blocks(self):
    cases = {"menu_on": dict(menu=1), "left": dict(left=1), "right": dict(right=1), "angle_70": dict(angle=70.0),
             "angle_-71": dict(angle=-71.0), "off": dict(cruise=OFF), "enabled": dict(cruise=ENABLED), "override": dict(cruise=OVERRIDE),
             "park": dict(gear=P), "slow_no_lead": dict(kph=20.0), "entry_blocked": dict(entry_blocked=True),
             "not_allowed": dict(allowed=False)}
    for name, kw in cases.items():
      with self.subTest(case=name):
        car = BrakeCar(CP_with())
        car.run(1.5, **kw)
        self.assertEqual(0, presses(brake_release(car, **kw)))
        # the same car presses at the next release while moving once the condition is gone
        car.run(1.0)
        self.assertEqual(1, presses(brake_release(car)), name)

  def test_slow_with_a_lead_presses(self):
    set_lead(self.car, True)
    self.assertEqual(1, presses(brake_release(self.car, kph=15.0)))
    set_lead(self.car, False)
    self.car.run(2.0, kph=15.0)
    self.assertEqual(0, presses(brake_release(self.car, kph=15.0)))

  def test_accelerator_in_the_window_ends_it(self):
    self.car.run(0.5, brake=True)
    # released with no real idle frame for 0.2 s (no press moment), then the accelerator held through the rest of the window with idle
    # frames: no press while held; its release presses (the accelerator rule, as before)
    rows = self.car.run(0.2, idle_every=1000) + self.car.run(0.5, gas=True)
    self.assertEqual(0, presses(rows))
    self.assertEqual(1, presses(self.car.run(0.5)))

  def test_one_press_per_window_and_1_5_s_after_ours(self):
    self.assertEqual(1, presses(brake_release(self.car, after=0.5)))
    self.assertEqual(0, presses(brake_release(self.car, held=0.2, after=0.5)))  # within 1.5 s of ours (VERIFY_S as before)
    self.car.run(1.0)
    self.assertEqual(1, presses(brake_release(self.car, held=0.2, after=0.5)))

  def test_automatic_cruise_off_never(self):
    car = BrakeCar(CP_with(alt_exp=0))
    self.assertIsNone(car.CI.CC.auto_cruise)
    car.run(1.0)
    self.assertEqual(0, presses(brake_release(car)))

  def test_openpilot_longitudinal_the_same(self):
    car = BrakeCar(CP_with(alpha_long=True))
    car.run(1.5)
    self.assertEqual(1, presses(brake_release(car)))
    car.run(2.0)
    self.assertEqual(0, presses(brake_release(car, kph=0.0, standstill=1)))


class TestRandomWalk(unittest.TestCase):
  """2,000 seeded steps (three seeds). At every step the old decision (3f27af508: no brake window) is taken on a copy of the same state
  with the brake window taken out, the new one on the object itself: every step whose press differs is a new press within 0.4 s of a
  brake release while moving with no accelerator since, no other step differs.
  KOVA kova_teslabrakeresume_1220: 걸음마다 같은 상태 사본에서 브레이크 창을 뺀 옛 판 ↔ 새 판 — 다른 걸음은 모두 달리며 뗀 뒤 0.4 s 안 새 누름."""

  STEPS = 2000

  def test_tesla(self):
    window = int(round(tsac.GAS_PRESS_S / 0.01))
    idle = [(0, [(SWC_ADDR, IDLE_FRAME, CANBUS.vehicle)])]
    for seed in (1220, 2012, 7):
      with self.subTest(seed=seed):
        rng = random.Random(seed)
        ac = tsac.TeslaAutoCruise()
        kph, gas, brake = 40.0, False, False
        brake_prev, release = None, None
        differ, same_press = [], 0
        for frame in range(self.STEPS):
          kph = min(60.0, max(0.0, kph + rng.uniform(-2.0, 2.0)))
          if rng.random() < 0.02:
            gas = not gas
          if rng.random() < 0.05:
            brake = not brake
          standstill = kph < 0.5
          cs = fake_cs()
          cs.out.vEgo = kph / 3.6
          cs.out.gasPressed = gas
          cs.out.brakePressed = brake
          cs.out.standstill = standstill
          cs.out.leftBlinker = rng.random() < 0.03
          cs.out.steeringAngleDeg = rng.choice((0.0, 0.0, 0.0, 0.0, 75.0))
          cs.gen2_cruise_state = STANDBY if rng.random() < 0.9 else ENABLED
          lead = rng.random() < 0.5
          ac.observe(idle if frame % 10 == 0 else [])
          # the test's own view of the brake window (the rule): moving release opens, the accelerator or the brake ends it
          if brake_prev and not brake and not standstill:
            release = frame
          if gas or brake:
            release = None
          brake_prev = brake
          twin = copy.deepcopy(ac)
          twin.brake_frame = None
          twin.brake_prev = brake  # no release seen this step: the old class had no brake window
          old = twin.update(frame, copy.deepcopy(cs), True, False, lead, 25)
          new = ac.update(frame, cs, True, False, lead, 25)
          if (old is None) != (new is None):
            differ.append(dict(frame=frame, old=old is not None, new=new is not None, release=release, kph=kph))
          elif old is not None:
            same_press += 1
            self.assertEqual(old, new)
          if new is not None:
            release = None  # one press per window
        self.assertGreater(len(differ), 0)
        self.assertGreater(same_press, 0)
        for row in differ:
          self.assertTrue(row["new"] and not row["old"], row)
          self.assertIsNotNone(row["release"], row)
          self.assertLessEqual(row["frame"] - row["release"], window, row)


class TestCarControllerAndPanda(unittest.TestCase):
  def test_no_blocked_press_at_brake_releases(self):
    from opendbc.car.structs import CarParams
    from opendbc.safety.tests.libsafety import libsafety_py
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP = CP_with(alpha_long=alpha_long)
        safety = libsafety_py.libsafety
        safety.set_safety_hooks(CarParams.SafetyModel.tesla, CP.safetyConfigs[0].safetyParam)
        safety.init_tests()
        safety.set_alternative_experience(AUTO)
        car = BrakeCar(CP)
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
          actuators, sends = orig_apply(cc, t)
          results.extend(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends if addr == SWC_ADDR)
          return actuators, sends
        car.CI.apply = apply
        sent = 0
        # standby, brake, release (press), TACC on, brake ends it, release (press), stop with the brake, release standing (none)
        for kw in ({}, {"brake": True}, {}, {"cruise": ENABLED}, {"cruise": ENABLED, "brake": True}, {}, {"brake": True},
                   {"brake": True, "kph": 0.0, "standstill": 1}, {"kph": 0.0, "standstill": 1}, {"brake": True}, {}):
          for _cs, ours in car.run(1.6, **kw):
            sent += len(ours)
        self.assertEqual(sent, len(results))
        self.assertEqual(3, sent)
        self.assertEqual(0, results.count(False))
        # a press right after a release standing is blocked by panda as well (no window there)
        car.run(1.6, brake=True, kph=0.0, standstill=1)
        car.run(0.05, kph=0.0, standstill=1)
        self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(SWC_ADDR, CANBUS.vehicle, PRESS_FRAME)))


if __name__ == "__main__":
  unittest.main()
