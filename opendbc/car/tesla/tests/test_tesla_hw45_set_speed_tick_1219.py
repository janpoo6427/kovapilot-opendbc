"""KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A' 글 1583760594555904041, 17:27:18 '추천대로 진행해봐' 글 1583762639761444874 = plan
1583761776565293089 'up only'): TESLA_MODEL_Y_HW45 with openpilot longitudinal and the accelerator sync wheel tick flag (TICK_FLAG). New tests
only. A mock car moves the TACC number (DI_digitalSpeed) 0.29 s after each tick by +1, +5 or not at all; every frame the car controller
sends goes through panda tx.
- the cars: the HW4.5 with openpilot longitudinal only (stock TACC, Gen1, dashcam, the Model Y L: none); no controller without the flag
- target 60 -> 75: +1 a tick 15 ticks to 75, +5 a tick 3 ticks to 75 (73 -> 75, up to +4), no change: the tick, one more 1.0 s later,
  given up (release_count), MAX_FAILS targets in a row turn it off; ticks TICK_GAP_S apart and only after the TACC number moved
- the stop conditions one by one (brake, TACC standby, openpilot off, not Drive, the setting off, autopark, a real non idle page 1 frame
  for 1.05 s, a target at or below the TACC number), OVERRIDE ticks, never a tick down, only in an update with a real idle frame
- the automatic cruise press: no tick within 1.0 s after a press, no press within 1.0 s after a tick (the press waits in its window)
- flag on without a target sends the same frames as flag off (2,000 random updates, seed fixed); panda blocks none of ours
KOVA kova_teslatick_1219: 테슬라 HW4.5 악셀 동기화 휠 올림 — 모의 차(0.29 s 뒤 +1/+5/안 바뀜) 60→75 · 멈춤 조건 · 누름과 부딪힘 0 · 목표 없으면
비트 끔과 같은 장 · 판다 막힘 0."""
import random
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR
from opendbc.car.tesla.stock_set_speed_tick import (DRIVER_HOLDOFF_S, MAX_FAILS, TICK_FLAG, TICK_GAP_S, UP_FRAME, WAIT_S,
                                                    tesla_set_speed_tick_enabled, tesla_set_speed_tick_supported)
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import AUTO, CP_with, STEP_NS, SWITCH
from opendbc.car.tesla.tests.test_tesla_hw45_long_wheel_cancel_1212 import ENABLED, OVERRIDE, STANDBY, LongCar
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ALWAYS_ON = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
N, D = 3, 4  # DI_gear
RESPONSE_S = 0.29  # the median driver tick -> TACC number delay of the 12/10 table


class TickCar(LongCar):
  """LongCar with the TACC number (DI_digitalSpeed) and the target (hudControl.setSpeed, km/h) of every update, and a mock car:
  0.29 s after each of our ticks the TACC number moves by `response` (0 = it never follows)."""

  def __init__(self, alt_exp=TICK_FLAG | ALWAYS_ON, response=1, panda=True, alpha_long=True):
    super().__init__(CP_with(alt_exp=alt_exp, alpha_long=alpha_long), panda=panda)
    self.tacc = 60.0
    self.target = 60.0
    self.response = response
    self.pending: list[int] = []  # steps at which the TACC number moves
    self.ticks: list[int] = []    # controller steps of our ticks
    self.presses: list[int] = []
    self.enabled = None           # None: openpilot engaged while TACC is (LongCar), else forced
    self.buses: set[int] = set()  # buses of our 0x3C2 frames
    self.last_sends: list = []

  def values(self, **kw):
    return merge(super().values(**kw), {"DI_state": {"DI_digitalSpeed": self.tacc}})

  def step(self, swc=None, swc_src=CANBUS.vehicle, allowed=True, **kw):
    while self.pending and self.pending[0] <= self.steps:
      self.pending.pop(0)
      self.tacc += self.response
    frames = [self.status(self.frame % 2, 1)]
    if swc is not None:
      frames.append(CanData(SWC_ADDR, swc, swc_src))
    values = merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, self.values(**kw))
    if self.safety is not None:
      values = merge(values, {"ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": kw.get("kph", 40.0)}})
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    if self.safety is not None:
      self.safety.set_timer((self.t // 1000) % (1 << 32))
      for addr, dat, bus in all_frames:
        if bus < 128:
          self.safety.safety_rx_hook(self.lib.make_CANPacket(addr, bus, dat))
    cs = self.CI.update([(self.t, all_frames)])
    if hasattr(self.CI.CC, "stock_set_speed_tick_allowed"):
      self.CI.CC.stock_set_speed_tick_allowed = allowed
    CC = structs.CarControl()
    CC.enabled = bool(cs.cruiseState.enabled) if self.enabled is None else self.enabled
    CC.longActive = CC.enabled and not cs.gasPressed
    CC.actuators.accel = 0.0
    CC.hudControl.setSpeed = self.target / 3.6
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    self.last_sends = [(addr, bytes(dat), bus) for addr, dat, bus in sends]
    ours = [bytes(dat) for addr, dat, bus in sends if addr == SWC_ADDR]
    for addr, dat, bus in sends:
      if addr == SWC_ADDR:
        self.buses.add(bus)
        if bytes(dat) == UP_FRAME:
          self.ticks.append(self.steps)
          self.pending.append(self.steps + round(RESPONSE_S * 100))
        elif bytes(dat) == PRESS_FRAME:
          self.presses.append(self.steps)
    self.steps += 1
    if self.safety is not None:
      for addr, dat, bus in sends:
        self.tx += 1
        self.tx_blocked += not self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat))
    return cs, ours

  def drive(self, seconds, idle_every=10, swc=None, **kw):
    return [self.step((swc or IDLE_FRAME) if self.frame % idle_every == 0 else None, **kw) for _ in range(int(round(seconds * 100)))]

  def engaged(self):
    self.drive(1.0)  # standby, 40 km/h
    self.drive(1.0, cruise=ENABLED)
    return self


def tick_car(**kw):
  return TickCar(**kw).engaged()


class TestSupport(unittest.TestCase):
  def test_the_cars(self):
    self.assertTrue(tesla_set_speed_tick_supported(CP_with(alpha_long=True)))
    self.assertFalse(tesla_set_speed_tick_supported(CP_with(alpha_long=False)))  # stock TACC keeps its own set speed
    self.assertTrue(tesla_set_speed_tick_enabled(CP_with(alt_exp=TICK_FLAG, alpha_long=True)))
    self.assertFalse(tesla_set_speed_tick_enabled(CP_with(alt_exp=AUTO | ALWAYS_ON, alpha_long=True)))
    no_vehicle_bus = gen2_fingerprint()
    del no_vehicle_bus[CANBUS.vehicle][0x3F5]
    self.assertFalse(tesla_set_speed_tick_supported(CP_with(alpha_long=True, fingerprint=no_vehicle_bus)))  # dashcam only
    for car, fingerprint in ((CAR.TESLA_MODEL_Y, gen1_fingerprint()), (CAR.TESLA_MODEL_3, gen1_fingerprint())):
      CP = get_params(car, fingerprint, True)
      CP.alternativeExperience = TICK_FLAG
      self.assertFalse(tesla_set_speed_tick_enabled(CP))
    if hasattr(CAR, "TESLA_MODEL_Y_L"):  # the tick form was not measured there
      CP = get_params(CAR.TESLA_MODEL_Y_L, gen2_fingerprint(), True)
      CP.alternativeExperience = TICK_FLAG
      self.assertFalse(tesla_set_speed_tick_enabled(CP))

  def test_no_controller_without_the_flag(self):
    car = tick_car(alt_exp=AUTO | ALWAYS_ON)
    car.target = 75.0
    car.drive(5.0, cruise=ENABLED)
    self.assertIsNone(car.CI.CC.set_speed_tick_controller())
    self.assertEqual([], car.ticks)
    car = tick_car()
    self.assertIsNotNone(car.CI.CC.set_speed_tick_controller())


class TestUp(unittest.TestCase):
  def _run(self, response, target, seconds=20.0, **kw):
    car = tick_car(response=response, **kw)
    car.target = target
    car.drive(seconds, cruise=ENABLED)
    return car

  def test_plus_1_reaches_75(self):
    car = self._run(1, 75.0)
    self.assertEqual(75.0, car.tacc)
    self.assertEqual(15, len(car.ticks))
    self.assertEqual({CANBUS.vehicle}, car.buses)
    gaps = [b - a for a, b in zip(car.ticks, car.ticks[1:], strict=False)]
    self.assertGreaterEqual(min(gaps), round(TICK_GAP_S * 100))
    self.assertLessEqual(max(gaps), round(TICK_GAP_S * 100) + 10)  # the next real idle frame after the gap
    self.assertEqual(0, car.tx_blocked)
    self.assertLess(car.ticks[-1] - car.ticks[0], 10 * 100)  # about 0.6-0.7 s a step

  def test_plus_5_reaches_75_and_may_go_above(self):
    car = self._run(5, 75.0)
    self.assertEqual((75.0, 3), (car.tacc, len(car.ticks)))
    car = self._run(5, 73.0)
    self.assertEqual((75.0, 3), (car.tacc, len(car.ticks)))  # up to 4 above (up only: no tick down)
    self.assertEqual(0, car.tx_blocked)

  def test_no_change_one_more_then_given_up(self):
    car = tick_car(response=0)
    tick = car.CI.CC.set_speed_tick_controller()
    car.target = 75.0
    car.drive(3.0, cruise=ENABLED)
    self.assertEqual(2, len(car.ticks))
    self.assertGreaterEqual(car.ticks[1] - car.ticks[0], round(WAIT_S * 100))
    self.assertEqual(1, tick.release_count)
    car.drive(3.0, cruise=ENABLED)
    self.assertEqual(2, len(car.ticks))  # the same target: given up
    for i in range(2, MAX_FAILS + 1):
      car.target = 75.0 + i  # a new target (kovapilot dropped and took another)
      car.drive(3.0, cruise=ENABLED)
      self.assertEqual(2 * i, len(car.ticks))
    self.assertTrue(tick.disabled)
    car.target = 90.0
    car.drive(5.0, cruise=ENABLED)
    self.assertEqual(2 * MAX_FAILS, len(car.ticks))  # off for this start
    self.assertEqual(0, car.tx_blocked)

  def test_a_step_resets_the_fails(self):
    car = tick_car(response=0)
    tick = car.CI.CC.set_speed_tick_controller()
    for i in range(MAX_FAILS - 1):
      car.target = 70.0 + i
      car.drive(3.0, cruise=ENABLED)
    self.assertEqual(MAX_FAILS - 1, tick.fails)
    car.response = 1
    car.target = 80.0
    car.drive(3.0, cruise=ENABLED)
    self.assertEqual(0, tick.fails)
    self.assertFalse(tick.disabled)

  def test_override_ticks(self):
    car = tick_car()
    car.target = 70.0
    car.drive(10.0, cruise=OVERRIDE, gas=True)
    self.assertEqual(70.0, car.tacc)
    self.assertEqual(0, car.tx_blocked)

  def test_never_down_and_not_at_the_target(self):
    for target in (40.0, 59.0, 60.0, 60.4):
      with self.subTest(target=target):
        car = tick_car()
        car.target = target
        car.drive(5.0, cruise=ENABLED)
        self.assertEqual([], car.ticks)
        self.assertEqual(60.0, car.tacc)

  def test_only_in_an_update_with_a_real_idle_frame(self):
    car = tick_car()
    car.target = 75.0
    rows = car.drive(3.0, cruise=ENABLED)
    for step in car.ticks:
      self.assertEqual(0, (step + car.frame - car.steps) % 10)  # the updates drive puts the real idle frame in
    self.assertTrue(rows)

  def test_no_tick_without_page_1_frames(self):
    car = tick_car()
    car.target = 75.0
    car.drive(3.0, idle_every=10**9, cruise=ENABLED)
    self.assertEqual([], car.ticks)


class TestStops(unittest.TestCase):
  def _check(self, expect_ticks: bool, **kw):
    car = tick_car()
    car.target = 75.0
    car.drive(3.0, **kw)
    self.assertEqual(expect_ticks, bool(car.ticks), kw)
    self.assertEqual(0, car.tx_blocked)
    return car

  def test_each_condition(self):
    self._check(True, cruise=ENABLED)
    self._check(False, cruise=ENABLED, brake=True)
    self._check(False, cruise=STANDBY)
    self._check(False, cruise=ENABLED, gear=N)
    self._check(False, cruise=ENABLED, allowed=False)
    for state in (3, 5, 6, 7):  # STANDSTILL, FAULT, PRE_FAULT, PRE_CANCEL
      self._check(False, cruise=state)

  def test_openpilot_off(self):
    car = tick_car()
    car.enabled = False
    car.target = 75.0
    car.drive(3.0, cruise=ENABLED)
    self.assertEqual([], car.ticks)

  def test_a_real_driver_frame_stops_it_for_1_05_s(self):
    for frame in (bytes.fromhex("2955000100002100"), bytes.fromhex("2955003f00002100"), PRESS_FRAME, bytes.fromhex("2956000000003100"),
                  bytes.fromhex("2955000000003900")):
      with self.subTest(frame=frame.hex()):
        car = tick_car()
        tick = car.CI.CC.set_speed_tick_controller()
        car.target = 75.0
        car.drive(0.05, cruise=ENABLED)
        while not car.ticks:
          car.drive(0.01, cruise=ENABLED)
        count = tick.release_count
        car.step(frame, cruise=ENABLED)  # the driver's wheel
        d = car.steps - 1
        self.assertEqual(count + 1, tick.release_count)
        car.drive(3.0, cruise=ENABLED)
        later = [s for s in car.ticks if s > d]
        self.assertTrue(later)
        self.assertGreaterEqual(later[0] - d, round(DRIVER_HOLDOFF_S * 100))
        self.assertEqual(0, car.tx_blocked)

  def test_the_setting_off_at_once(self):
    car = tick_car()
    car.target = 75.0
    car.drive(1.0, cruise=ENABLED)
    n = len(car.ticks)
    self.assertGreater(n, 0)
    car.drive(5.0, cruise=ENABLED, allowed=False)
    self.assertEqual(n, len(car.ticks))


class TestWithThePress(unittest.TestCase):
  def test_no_tick_within_1_s_after_a_press(self):
    car = TickCar(alt_exp=TICK_FLAG | AUTO | ALWAYS_ON)
    car.drive(1.0)  # standby, 40 km/h
    car.drive(0.5, gas=True)
    car.target = 75.0
    car.drive(0.5)  # the release: the automatic cruise press
    self.assertEqual(1, len(car.presses))
    car.drive(3.0, cruise=ENABLED)  # the car turned TACC on
    self.assertTrue(car.ticks)
    self.assertGreaterEqual(car.ticks[0] - car.presses[0], 100)
    self.assertEqual(0, car.tx_blocked)

  def test_no_press_within_1_s_after_a_tick(self):
    car = TickCar(alt_exp=TICK_FLAG | AUTO | ALWAYS_ON, response=0)
    car.engaged()
    car.target = 75.0
    while not car.ticks:
      car.drive(0.01, cruise=ENABLED)
    t = car.ticks[-1]
    car.drive(0.3, cruise=STANDBY, gas=True)  # TACC off right after the tick, the accelerator pressed
    car.drive(1.5, cruise=STANDBY)            # and released: a press only 1.0 s after the tick
    self.assertTrue(all(p - t >= 100 for p in car.presses), (t, car.presses))
    self.assertEqual(0, car.tx_blocked)


class TestSameFramesWithoutATarget(unittest.TestCase):
  def test_random_updates(self):
    def run(alt_exp):
      rnd = random.Random(1219)
      car = TickCar(alt_exp=alt_exp, panda=False)
      out = []
      for _ in range(2000):
        car.tacc = float(rnd.choice((30, 45, 60, 75, 90)))
        car.target = car.tacc  # no target: hudControl.setSpeed = the TACC number
        kw = {"cruise": rnd.choice((STANDBY, ENABLED, OVERRIDE)), "gas": rnd.random() < 0.2, "brake": rnd.random() < 0.05,
              "kph": rnd.uniform(20, 100)}
        swc = rnd.choice((IDLE_FRAME, IDLE_FRAME, None, None, None, PRESS_FRAME, bytes.fromhex("2955000100002100")))
        car.step(swc, **kw)
        out.append(car.last_sends)
      return out
    self.assertEqual(run(ALWAYS_ON), run(ALWAYS_ON | TICK_FLAG))


if __name__ == "__main__":
  unittest.main()
