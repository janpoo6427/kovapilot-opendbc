"""KOVA kova_lowspeedlead_1220 (janpoo 2026-12-20 16:48:27 글 1584115250754617357 'B로 하고 이부분은 현대기아에도 동일하게 적용해줘',
17:00:02 글 1584118165875458091 '시속 몇 이상부터 켤지는 사용자 설정으로 빼자 테슬라도 원래는 0 이상은 다 켤수 있는거잖아?', 17:16:39 'B',
17:26:50 글 1584124912447127553 '승인'): the one rule '앞차 없이 켜는 속도' (opendbc/car/kova_auto_cruise_speed.py) on the Tesla HW4.5
automatic cruise (the wheel press at the accelerator release) and the Hyundai/Kia stock longitudinal automatic cruise (SET/MAIN at the
accelerator press and release, CAN FD StockAutoCruise and CAN CanStockAutoCruise): settings 0/25/40 x speeds x lead, odd values = 25,
the car controllers pass the comma lead and the setting, the other conditions still block with a lead, the automatic cruise off and
other brands unchanged, and a seeded random walk old (the speed condition of a3f6ed762) against new (default 25): every step that differs
is a moment below 25 km/h explained by the lead.
KOVA kova_lowspeedlead_1220: 앞차 없이 켜는 속도 한 규칙 — 테슬라·현대 순정 종방향(CAN FD·CAN) 새 시험.
"""
import copy
import math
import random
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car import kova_auto_cruise_speed as kacs
from opendbc.car.hyundai import stock_auto_cruise as hsac
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_hyundai_can_main_steer_1209 import MAIN_STEER, CanCar
from opendbc.car.hyundai.tests.test_stock_auto_cruise import Car as HyundaiCar
from opendbc.car.hyundai.values import Buttons
from opendbc.car.tesla import stock_auto_cruise as tsac
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import CP_with, Car as TeslaCar, fake_cs, presses, tap
from opendbc.car.tesla.values import CANBUS
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

GearShifter = structs.CarState.GearShifter
SETTINGS = (0, 25, 40)
SPEEDS = (0, 5, 15, 24, 25, 30)


def expected(kph, lead, setting):
  # the rule as written in the task (승인 17:26:50): setting 0, a lead, or at or above the setting
  return setting == 0 or lead or kph >= setting


def tesla_release_press(kph, lead, setting, **out):
  """TeslaAutoCruise alone: the accelerator held one update, released the next (the real idle frame in both); the press or None."""
  ac = tsac.TeslaAutoCruise()
  cs = fake_cs()
  cs.out.vEgo = kph / 3.6
  for k, v in out.items():
    setattr(cs.out, k, v)
  idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
  cs.out.gasPressed = True
  ac.observe(idle)
  ac.update(0, cs, True, False, lead, setting)
  cs.out.gasPressed = False
  ac.observe(idle)
  return ac.update(1, cs, True, False, lead, setting)


def hyundai_gas_starts(kph, lead, setting, car=None):
  car = car or HyundaiCar(v_ego=kph / 3.6)
  car.lead = lead
  car.sac.no_lead_min_kph = setting
  car.step(5)
  car.gas = True
  car.step(5)
  car.gas = False
  car.step(30)
  return car.starts()


def can_gas_starts(kph, lead, setting):
  car = CanCar(MAIN_STEER | AE.STOCK_AUTO_CRUISE, main_on=True, gear=GearShifter.drive, v_ego=kph / 3.6)
  car.step(hsac._frames(hsac.DRIVE_START_WAIT_S))
  car.lead = lead
  car.sac.no_lead_min_kph = setting
  car.gas = True
  car.step(5)
  car.gas = False
  car.step(30)
  return car.starts()


class TestRule(unittest.TestCase):
  def test_grid(self):
    for setting in SETTINGS:
      for kph in SPEEDS:
        for lead in (False, True):
          with self.subTest(setting=setting, kph=kph, lead=lead):
            self.assertEqual(kacs.no_lead_start_allowed(kph, lead, setting), expected(kph, lead, setting))

  def test_default_and_choices(self):
    self.assertEqual(kacs.DEFAULT_KPH, 25.0)
    self.assertEqual(kacs.CHOICES_KPH, (0, 5, 10, 15, 20, 25, 30, 35, 40))
    for value in kacs.CHOICES_KPH:
      self.assertEqual(kacs.no_lead_min_kph(value), float(value))
      self.assertEqual(kacs.no_lead_min_kph(float(value)), float(value))

  def test_odd_values_run_25(self):
    for value in (None, -5, 45, "abc", "25", 12, 2.5, True, False, math.nan, math.inf, -math.inf, [], {}):
      with self.subTest(value=value):
        self.assertEqual(kacs.no_lead_min_kph(value), 25.0)
        self.assertFalse(kacs.no_lead_start_allowed(24.9, False, value))
        self.assertTrue(kacs.no_lead_start_allowed(25.0, False, value))
        self.assertTrue(kacs.no_lead_start_allowed(0.0, True, value))

  def test_zero_any_speed(self):
    for kph in (-1.0, 0.0, 0.1, 3.0, 100.0):
      self.assertTrue(kacs.no_lead_start_allowed(kph, False, 0))


class TestTesla(unittest.TestCase):
  def test_grid_press_at_the_release(self):
    for setting in SETTINGS:
      for kph in SPEEDS:
        for lead in (False, True):
          with self.subTest(setting=setting, kph=kph, lead=lead):
            press = tesla_release_press(kph, lead, setting)
            want = expected((kph / 3.6) * 3.6, lead, setting)
            self.assertEqual(press == tsac.PRESS_FRAME, want)
            self.assertTrue(press is None or press == tsac.PRESS_FRAME)
    # the cases of the plan, written out (the speed of the release)
    self.assertEqual(tesla_release_press(0, True, 25), tsac.PRESS_FRAME)    # standing still behind a comma lead
    self.assertEqual(tesla_release_press(5, True, 25), tsac.PRESS_FRAME)    # no 10 km/h floor
    self.assertIsNone(tesla_release_press(15, False, 25))
    self.assertEqual(tesla_release_press(30, False, 25), tsac.PRESS_FRAME)
    self.assertEqual(tesla_release_press(15, False, 0), tsac.PRESS_FRAME)
    self.assertIsNone(tesla_release_press(30, False, 40))

  def test_without_the_new_arguments_default_25_no_lead(self):
    ac = tsac.TeslaAutoCruise()
    cs = fake_cs()
    idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
    for kph, want in ((24.9, None), (26.0, tsac.PRESS_FRAME)):
      ac = tsac.TeslaAutoCruise()
      cs.out.vEgo = kph / 3.6
      cs.out.gasPressed = True
      ac.observe(idle)
      ac.update(0, cs, True, False)
      cs.out.gasPressed = False
      ac.observe(idle)
      self.assertEqual(ac.update(1, cs, True, False), want, kph)

  def test_other_conditions_still_block_with_a_lead(self):
    blocks = {"brake": dict(brakePressed=True), "left": dict(leftBlinker=True), "right": dict(rightBlinker=True),
              "angle": dict(steeringAngleDeg=70.0), "park": dict(gearShifter=GearShifter.park), "can": dict(canValid=False)}
    for name, out in blocks.items():
      with self.subTest(case=name):
        self.assertIsNone(tesla_release_press(15, True, 25, **out))
        self.assertIsNone(tesla_release_press(30, True, 0, **out))
    # not STANDBY, the Autosteer menu, autopark, locked, not allowed, entry blocked: with a lead and setting 0 too
    for name, change in (("enabled", lambda cs: setattr(cs, "gen2_cruise_state", 2)), ("menu", lambda cs: setattr(cs, "gen2_autosteer_menu", True)),
                         ("menu_unread", lambda cs: setattr(cs, "gen2_autosteer_menu", None)), ("autopark", lambda cs: setattr(cs, "autopark", True)),
                         ("driver_press", lambda cs: setattr(cs, "gen2_swc_driver_age", 10))):
      with self.subTest(case=name):
        ac = tsac.TeslaAutoCruise()
        cs = fake_cs()
        cs.out.vEgo = 10 / 3.6
        change(cs)
        idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
        cs.out.gasPressed = True
        ac.observe(idle)
        ac.update(0, cs, True, False, True, 0)
        cs.out.gasPressed = False
        ac.observe(idle)
        self.assertIsNone(ac.update(1, cs, True, False, True, 0))
    for allowed, blocked, locked in ((False, False, False), (True, True, False), (True, False, True)):
      ac = tsac.TeslaAutoCruise()
      ac.locked = locked
      cs = fake_cs()
      cs.out.vEgo = 10 / 3.6
      idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
      cs.out.gasPressed = True
      ac.observe(idle)
      ac.update(0, cs, allowed, blocked, True, 0)
      cs.out.gasPressed = False
      ac.observe(idle)
      self.assertIsNone(ac.update(1, cs, allowed, blocked, True, 0), (allowed, blocked, locked))

  def test_not_followed_no_second_press_in_that_release(self):
    # a press the car did not follow ends that release: one press, none again until the next release (as before)
    car = TeslaCar(CP_with())
    car.run(1.5, kph=15.0)
    cc = structs.CarControl()
    cc.hudControl.leadVisible = True
    car.cc = cc.as_reader()
    self.assertEqual(1, presses(tap(car, kph=15.0)))
    self.assertEqual(0, presses(car.run(3.0, kph=15.0)))
    self.assertEqual(1, presses(tap(car, kph=15.0)))

  def test_car_controller_passes_the_lead_and_the_setting(self):
    for setting, lead, kph, want in ((25, False, 15.0, 0), (25, True, 15.0, 1), (0, False, 15.0, 1), (40, False, 30.0, 0),
                                     (25, False, 30.0, 1), (40, True, 5.0, 1)):
      with self.subTest(setting=setting, lead=lead, kph=kph):
        car = TeslaCar(CP_with())
        self.assertEqual(car.CI.CC.auto_cruise_no_lead_min_kph, 25.0)  # the default before card sets it
        car.CI.CC.auto_cruise_no_lead_min_kph = setting
        cc = structs.CarControl()
        cc.hudControl.leadVisible = lead
        car.cc = cc.as_reader()
        car.run(1.5, kph=kph)
        self.assertEqual(want, presses(tap(car, kph=kph)))

  def test_automatic_cruise_off_and_other_teslas_unchanged(self):
    car = TeslaCar(CP_with(alt_exp=0))
    car.CI.CC.auto_cruise_no_lead_min_kph = 0
    cc = structs.CarControl()
    cc.hudControl.leadVisible = True
    car.cc = cc.as_reader()
    car.run(1.5, kph=15.0)
    self.assertEqual(0, presses(tap(car, kph=15.0)))
    car = TeslaCar(CP_with())
    car.CI.CC.auto_cruise_no_lead_min_kph = 0
    car.run(1.5, kph=15.0, allowed=False)
    self.assertEqual(0, presses(tap(car, kph=15.0, allowed=False)))  # the setting turned off (card clears allowed)


class TestHyundai(unittest.TestCase):
  def test_grid_canfd(self):
    for setting in SETTINGS:
      for kph in SPEEDS:
        for lead in (False, True):
          with self.subTest(setting=setting, kph=kph, lead=lead):
            want = [hs.SET] if expected((kph / 3.6) * 3.6, lead, setting) else []
            self.assertEqual(hyundai_gas_starts(kph, lead, setting), want)

  def test_grid_can(self):
    for setting in SETTINGS:
      for kph in SPEEDS:
        for lead in (False, True):
          with self.subTest(setting=setting, kph=kph, lead=lead):
            want = []  # KOVA kova_seltosready_1224 2 B: no SET on CAN (was [hs.SET] if expected(...) else [])
            self.assertEqual(can_gas_starts(kph, lead, setting), want)

  def test_waits_for_speed_or_lead_while_pressed_default_25(self):
    # the same meaning as test_stock_auto_cruise test_waits_for_speed_or_lead_while_pressed with the new default: 11 km/h waits,
    # 26 km/h sets; with the setting 10 it sets at 11 km/h (the old threshold was above 10)
    car = HyundaiCar(v_ego=0.0)
    car.gas = True
    car.step(100)
    car.v_ego = 11.0 / 3.6
    car.step(5)
    self.assertEqual(car.starts(), [])
    car.v_ego = 26.0 / 3.6
    car.step(5)
    self.assertEqual(car.starts(), [hs.SET])
    car = HyundaiCar(v_ego=0.0)
    car.sac.no_lead_min_kph = 10
    car.gas = True
    car.step(100)
    self.assertEqual(car.starts(), [])
    car.v_ego = 11.0 / 3.6
    car.step(5)
    self.assertEqual(car.starts(), [hs.SET])
    car = HyundaiCar(v_ego=0.0)
    car.lead = True
    car.gas = True
    car.step(5)
    self.assertEqual(car.starts(), [hs.SET])  # standing behind a lead, as before

  def test_main_first_below_the_setting_with_a_lead(self):
    car = HyundaiCar(main_on=False, v_ego=10 / 3.6)
    car.lead = True
    car.gas = True
    car.step(300)
    self.assertEqual(car.starts(), [hs.MAIN, hs.SET])
    car = HyundaiCar(main_on=False, v_ego=10 / 3.6)
    car.gas = True
    car.step(300)
    self.assertEqual(car.starts(), [])

  def test_other_conditions_still_block_with_a_lead(self):
    blocks = {"blinker": lambda c: setattr(c, "blinker", True), "angle": lambda c: setattr(c, "angle", 75.0),
              "brake": lambda c: setattr(c, "brake", True), "hold": lambda c: setattr(c, "hold", True),
              "park": lambda c: setattr(c, "gear", GearShifter.park), "reverse": lambda c: setattr(c, "gear", GearShifter.reverse)}
    for name, change in blocks.items():
      for setting in (0, 25):
        with self.subTest(case=name, setting=setting):
          car = HyundaiCar(v_ego=10 / 3.6)
          car.lead = True
          car.sac.no_lead_min_kph = setting
          change(car)
          car.gas = True
          car.step(100)
          self.assertNotIn(hs.SET, car.starts())
    # the 20 s in Drive, with a lead and setting 0
    car = HyundaiCar(v_ego=10 / 3.6)
    car.gear = GearShifter.neutral
    car.step(5)
    car.gear = GearShifter.drive
    car.lead = True
    car.sac.no_lead_min_kph = 0
    car.gas = True
    car.step(100)
    car.gas = False
    car.step(5)
    self.assertEqual(car.starts(), [])
    # locked by the driver CANCEL, with a lead and setting 0
    car = HyundaiCar(v_ego=10 / 3.6)
    car.lead = True
    car.sac.no_lead_min_kph = 0
    car.button = Buttons.CANCEL
    car.step(3)
    car.button = 0
    car.step(150)
    car.gas = True
    car.step(100)
    self.assertEqual(car.starts(), [])
    # not allowed (the setting off)
    car = HyundaiCar(v_ego=10 / 3.6)
    car.lead = True
    car.sac.no_lead_min_kph = 0
    car.sac.allowed = False
    car.gas = True
    car.step(100)
    self.assertEqual(car.starts(), [])

  def test_standby_presses_in_park_unchanged(self):
    # the MAIN and LFA standby in Park do not look at the speed rule (no lead, the setting 40)
    car = HyundaiCar(main_on=False, v_ego=0.0)
    car.gear = GearShifter.park
    car.sac.no_lead_min_kph = 40
    car.step(300)
    self.assertEqual(car.starts(), [hs.MAIN, hs.LFA])

  def test_car_controller_passes_the_setting(self):
    from opendbc.car.hyundai.carcontroller import CarController
    from opendbc.car.hyundai.tests.test_hyundai_can_main_steer_1209 import sorento
    from opendbc.car.hyundai.tests.test_stock_auto_cruise import ioniq9_cp
    from opendbc.car.hyundai.values import DBC
    for CP in (ioniq9_cp(), sorento(MAIN_STEER | AE.STOCK_AUTO_CRUISE)):
      controller = CarController(DBC[CP.carFingerprint], CP)
      self.assertEqual(controller.auto_cruise_no_lead_min_kph, 25.0)
    # the CAN FD path: the copy into the StockAutoCruise each frame (test_stock_auto_cruise TestStockAutoCruiseCarController form)
    for setting, kph, lead, want in ((25, 15.0, False, 0), (25, 15.0, True, 3), (0, 15.0, False, 3), (40, 30.0, False, 0), (25, 30.0, False, 3)):
      with self.subTest(setting=setting, kph=kph, lead=lead):
        sent = _canfd_drive(setting, kph, lead)
        self.assertEqual(len(sent), want)


def _canfd_drive(setting, kph, lead, frames=60):
  """The CAN FD Ioniq 9 car controller (create_canfd_msgs) with the setting and the lead, as test_carcontroller_sets_only_with_flag."""
  from opendbc.car.hyundai.carcontroller import CarController
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
  from opendbc.car.hyundai.values import CAR, DBC
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                               False, False, False)
  controller = CarController(DBC[CP.carFingerprint], CP)
  CP.alternativeExperience = AE.STOCK_AUTO_CRUISE
  controller.auto_cruise_no_lead_min_kph = setting
  CS = SimpleNamespace(
    out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, standstill=False, gearShifter=GearShifter.drive,
                        gasPressed=False, brakePressed=False, brakeHoldActive=False, parkingBrake=False, canValid=True,
                        cruiseState=SimpleNamespace(enabled=False, available=True), vEgo=kph / 3.6, leftBlinker=False,
                        rightBlinker=False),
    lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
    cruise_info={"COUNTER": 0x20, "MainMode_ACC": 1}, ccnc_161={"LFA_ICON": 0}, ccnc_161_nanos=5_000_000_000,
    cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6)
  hud_control = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0, leadVisible=lead, navigationActive=False,
                                leftLaneLineSeen=False, rightLaneLineSeen=False, leftLaneChangeAvailable=False,
                                rightLaneChangeAvailable=False)
  CC = SimpleNamespace(enabled=False, latActive=False, cruiseControl=SimpleNamespace(override=False), hudControl=hud_control)
  sent = []
  wait = hsac._frames(hsac.DRIVE_START_WAIT_S)
  for frame in range(wait + frames):
    controller.frame = frame
    CS.out.gasPressed = frame - wait >= 20
    for address, dat, bus in controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC, CS.ccnc_161_nanos):
      if address == 0x1CF:
        sent.append((frame - wait, bus, bytes(dat)))
  return sent


class TestRandomWalk(unittest.TestCase):
  """2,000 seeded steps per path. At every step the old decision is taken on a copy of the same state (the speed condition of
  a3f6ed762 put back in place of the rule - the only line of the class that changed) and the new one on the object itself (default
  25, the lead given): every step whose press differs is below 25 km/h and explained by the lead, no other step differs.
  KOVA: 걸음마다 같은 상태 사본으로 옛 속도 조건 ↔ 새 규칙(기본 25), 다른 걸음은 모두 25 밑·앞차로 설명됨."""

  STEPS = 2000

  def _inputs(self, seed):
    rng = random.Random(seed)
    kph = 20.0
    rows = []
    gas = False
    for _ in range(self.STEPS):
      kph = min(60.0, max(0.0, kph + rng.uniform(-3.0, 3.0)))
      if rng.random() < 0.15:
        gas = not gas
      rows.append(dict(kph=kph, gas=gas, lead=rng.random() < 0.5, brake=rng.random() < 0.05, blinker=rng.random() < 0.05,
                       angle=rng.choice((0.0, 0.0, 0.0, 75.0))))
    return rows

  @staticmethod
  def _with_rule(module, rule, call):
    saved = module.no_lead_start_allowed
    module.no_lead_start_allowed = rule
    try:
      return call()
    finally:
      module.no_lead_start_allowed = saved

  def test_tesla(self):
    def old_rule(kph, lead, setting):
      return kph / 3.6 > tsac.MIN_SPEED  # a3f6ed762: 'out.vEgo <= MIN_SPEED' -> none
    idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
    ac = tsac.TeslaAutoCruise()
    differ, same_press, presses_new = [], 0, 0
    for frame, r in enumerate(self._inputs(1220)):
      cs = fake_cs()
      cs.out.vEgo = r["kph"] / 3.6
      cs.out.gasPressed = r["gas"]
      cs.out.brakePressed = r["brake"]
      cs.out.leftBlinker = r["blinker"]
      cs.out.steeringAngleDeg = r["angle"]
      ac.observe(idle)
      twin = copy.deepcopy(ac)
      old = self._with_rule(tsac, old_rule, lambda twin=twin, frame=frame, cs=cs, lead=r["lead"]:
                            twin.update(frame, copy.deepcopy(cs), True, False, lead, 25))
      new = ac.update(frame, cs, True, False, r["lead"], 25)
      presses_new += new is not None
      if (old is None) != (new is None):
        differ.append({**r, "old": old is not None, "new": new is not None})
      elif old is not None:
        same_press += 1
        self.assertEqual(old, new)
    self.assertGreater(len(differ), 0)
    self.assertGreater(same_press, 0)
    for row in differ:
      self.assertLess(row["kph"], 25.0, row)
      self.assertTrue(row["lead"], row)
      self.assertTrue(row["new"] and not row["old"], row)

  def test_hyundai(self):
    def old_rule(kph, lead, setting):
      return kph > hsac.MIN_SPEED_KPH or bool(lead)  # a3f6ed762: 'moving = out.vEgo * 3.6 > MIN_SPEED_KPH or leadVisible'
    car = HyundaiCar()
    differ, same_press = [], 0
    for r in self._inputs(2012):
      car.v_ego = r["kph"] / 3.6
      car.gas = r["gas"]
      car.lead = r["lead"]
      car.brake = r["brake"]
      car.blinker = r["blinker"]
      car.angle = r["angle"]
      twin = copy.deepcopy(car)
      n_old = len(twin.sac.presses)
      self._with_rule(hsac, old_rule, twin.step)
      n_new = len(car.sac.presses)
      car.step()
      old, new = twin.sac.presses[n_old:], car.sac.presses[n_new:]
      if old != new:
        differ.append({**r, "old": old, "new": new})
      elif old:
        same_press += 1
    self.assertGreater(len(differ), 0)
    self.assertGreater(same_press, 0)
    for row in differ:
      self.assertLess(row["kph"], 25.0, row)
      self.assertGreater(row["kph"], 10.0, row)  # at or below 10 the old needed the lead too: the same
      self.assertFalse(row["lead"], row)
      self.assertTrue(row["old"] and not row["new"], row)


if __name__ == "__main__":
  unittest.main()
