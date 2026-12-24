"""KOVA kova_seltosready_1224 (janpoo 12/24 21:07:15 글 1585629933978525719 '추천대로 진행' — 정할 것 2 B; 21:18:10 글 1585632679833903337
'A' — 정할 것 4 A): the Hyundai/Kia CAN stock longitudinal automatic cruise (can_main_steer.py CanStockAutoCruise) never presses SET
(2 B); the MAIN the radar did not follow: 5 of them at most, after the first one a MAIN only at or above 25 km/h, no MAIN while the
last one is checked (4 A); every other MAIN press as before.

Each test runs the CAN stand-in car of test_hyundai_can_main_steer_1209 (CanCar: the radar MAIN follows a MAIN press, the cruise a SET
press with the MAIN on; react=False: the radar never follows) with the new class, and where it says so against the old class
(OldCanStockAutoCruise below = the CanStockAutoCruise of b05462f5d, kova_canmain_1209: SET once the MAIN is on, 2 unfollowed MAIN,
any speed, a MAIN while the last one is checked): 2 B - Drive with the MAIN off presses MAIN at the accelerator as before, Drive with
the MAIN on presses nothing at any accelerator press or release (no lock, no press copy, nothing pending), the Park standby MAIN as
before, the CAN FD StockAutoCruise still presses SET, the car controller CAN path sends no SET copy (the old class there does), a
seeded random walk old against new where every differing step is an old SET; 4 A - the first MAIN as before, after an unfollowed one
24 km/h no MAIN and 25 km/h a MAIN, the fifth pressed and no sixth, no MAIN while checked (the old class lost counts there), the
Park standby no more after an unfollowed one, a followed MAIN never counts.
KOVA kova_seltosready_1224: CAN 순정 가감속 자동 크루즈 새 시험 — 2 B SET 안 누름(MAIN 그대로·P 대기·CAN FD SET 그대로·제어기·무작위 걸음),
4 A 안 따른 MAIN(첫 누름 그대로·24 km/h 0·25 km/h 누름·5번 상한·확인 중 0·P 대기 0·따른 MAIN 안 셈).
"""
import copy
import random
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.hyundai import can_main_steer as cms
from opendbc.car.hyundai import carcontroller as hcc
from opendbc.car.hyundai import stock_auto_cruise as sac
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_hyundai_can_main_steer_1209 import MAIN_STEER, CanCar, sorento
from opendbc.car.hyundai.tests.test_stock_auto_cruise import Car as CanfdCar
from opendbc.car.hyundai.values import DBC, Buttons
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

GearShifter = structs.CarState.GearShifter
AUTO = MAIN_STEER | AE.STOCK_AUTO_CRUISE
WAIT = sac._frames(sac.DRIVE_START_WAIT_S)
OLD_MAIN_UNFOLLOWED_LIMIT = 2  # b05462f5d (kova_canmain_1209)


class OldCanStockAutoCruise(cms.CanStockAutoCruise):
  """CanStockAutoCruise of b05462f5d (kova_canmain_1209), before kova_seltosready_1224: SET pressed like MAIN, no more MAIN after 2
  unfollowed ones at any speed, a MAIN also while the last one is checked (its check replaced)."""

  def _start_press(self, frame, button):
    if button == cms.MAIN:
      if self.main_unfollowed >= OLD_MAIN_UNFOLLOWED_LIMIT:
        return None
      self.main_check_frame = frame
    return sac.StockAutoCruise._start_press(self, frame, button)

  def update(self, frame, CC, CS):
    if self.main_check_frame is not None:
      if self._camera_main(CS):
        self.main_check_frame = None
      elif frame - self.main_check_frame > cms.VERIFY_FRAMES:
        self.main_unfollowed += 1
        self.main_check_frame = None
    drive = self.set_enabled and self.drive_allowed
    self.allowed = (self.standby_always or drive) if CS.out.gearShifter == GearShifter.park else drive
    return sac.StockAutoCruise.update(self, frame, CC, CS)


def old_car(*args, **kwargs):
  car = CanCar(*args, **kwargs)
  car.sac.__class__ = OldCanStockAutoCruise
  return car


def drive_car(main_on, make=CanCar, alt=AUTO, v_ego=20.0, **kwargs):
  car = make(alt, main_on=main_on, gear=GearShifter.drive, v_ego=v_ego, **kwargs)
  car.step(WAIT)
  return car


def gas_cycles(car, n, press=30, release=150):
  for _ in range(n):
    car.gas = True
    car.step(press)
    car.gas = False
    car.step(release)


def main_frames(car):
  return [frame for frame, button in car.sac.presses if button == hs.MAIN]


class TestDriveMain(unittest.TestCase):
  def test_main_off_main_at_the_accelerator_as_before(self):
    new, old = drive_car(False), drive_car(False, make=old_car)
    for car in (new, old):
      car.gas = True
      car.step(30)
    # the MAIN press at the same frame with the same 3 copies, the radar MAIN on in both
    self.assertEqual(new.sac.presses, old.sac.presses)
    self.assertEqual([b for _, b in new.sac.presses], [hs.MAIN])
    self.assertEqual(new.copies, old.copies)
    self.assertTrue(new.main_on and old.main_on)
    # the old then pressed SET (PRESS_GAP_S after the MAIN), the new does not
    for car in (new, old):
      car.step(200)
    self.assertEqual(old.starts(), [hs.MAIN, hs.SET])
    self.assertEqual(new.starts(), [hs.MAIN])
    self.assertTrue(old.cruise_on)
    self.assertFalse(new.cruise_on)

  def test_main_off_at_every_start_when_it_went_off(self):
    car = drive_car(False)
    gas_cycles(car, 1)
    self.assertEqual(car.starts(), [hs.MAIN])
    car.main_on = False  # the MAIN went off by itself (no driver press): the next accelerator press presses MAIN again
    gas_cycles(car, 1)
    self.assertEqual(car.starts(), [hs.MAIN, hs.MAIN])
    self.assertFalse(car.cruise_on)
    self.assertEqual(car.sac.main_unfollowed, 0)

  def test_main_on_no_set_at_any_accelerator_press_or_release(self):
    for press, release in ((5, 200), (30, 30), (200, 5), (1, 1), (120, 120)):
      with self.subTest(press=press, release=release):
        car = drive_car(True)
        gas_cycles(car, 6, press, release)
        self.assertEqual(car.starts(), [])
        self.assertEqual(car.copies, [])
        self.assertFalse(car.cruise_on)
        self.assertFalse(car.sac.locked)  # no lock: a SET or RES of the driver turns it on as before
        self.assertFalse(car.sac.pending)
        self.assertIsNone(car.sac.set_frame)
        # the old class presses SET at the first accelerator press or release in the same car
        old = drive_car(True, make=old_car)
        gas_cycles(old, 6, press, release)
        self.assertEqual(old.starts()[:1], [hs.SET])

  def test_main_on_with_a_lead_and_setting_zero_still_no_set(self):
    for setting in (0, 25, 40):
      for lead in (False, True):
        with self.subTest(setting=setting, lead=lead):
          car = drive_car(True)
          car.sac.no_lead_min_kph = setting
          car.lead = lead
          gas_cycles(car, 3)
          self.assertEqual(car.starts(), [])

  def test_driver_cancel_lock_and_set_unlock_as_before(self):
    # the stand-in turns the cruise on only from our presses, so here the class state: the driver CANCEL locks, the driver SET
    # unlocks as before, and the next accelerator presses still press nothing
    car = drive_car(True)
    car.button = Buttons.CANCEL
    car.step(3)
    car.button = 0
    car.step(150)
    self.assertTrue(car.sac.locked)
    car.button = Buttons.SET_DECEL
    car.step(3)
    car.button = 0
    self.assertFalse(car.sac.locked)
    car.step(150)
    gas_cycles(car, 2)
    self.assertEqual(car.starts(), [])

  def test_without_the_automatic_cruise_no_drive_press_as_before(self):
    for main_on in (False, True):
      car = drive_car(main_on, alt=MAIN_STEER | AE.ALWAYS_ON_LATERAL)
      old = drive_car(main_on, make=old_car, alt=MAIN_STEER | AE.ALWAYS_ON_LATERAL)
      gas_cycles(car, 3)
      gas_cycles(old, 3)
      self.assertEqual(car.starts(), [])
      self.assertEqual(old.starts(), [])


class TestPark(unittest.TestCase):
  def test_park_standby_main_as_before(self):
    for alt in (MAIN_STEER | AE.ALWAYS_ON_LATERAL, AUTO, AUTO | AE.ALWAYS_ON_LATERAL):
      with self.subTest(alt=alt):
        new, old = CanCar(alt), old_car(alt)
        new.step(300)
        old.step(300)
        self.assertEqual(new.sac.presses, old.sac.presses)
        self.assertEqual(new.copies, old.copies)
        self.assertEqual(new.copies, [(0, hs.MAIN), (2, hs.MAIN), (4, hs.MAIN)])


class TestUnfollowedMain(unittest.TestCase):
  """4 A (janpoo 12/24 21:18:10): the MAIN the radar did not follow (react=False)."""

  def test_the_first_main_as_before(self):
    for gear in (GearShifter.park, GearShifter.drive):
      with self.subTest(gear=gear):
        kw = {"react": False, "gear": gear, "v_ego": 0.0 if gear == GearShifter.park else 3.0}  # 10.8 km/h: below 25
        new, old = CanCar(AUTO, **kw), old_car(AUTO, **kw)
        for car in (new, old):
          car.step(WAIT)
          car.lead = True  # Drive at 10.8 km/h starts with a lead ('앞차 없이 켜는 속도' 25)
          gas_cycles(car, 1, 30, 300)
        self.assertEqual(new.sac.presses[:1], old.sac.presses[:1])
        self.assertEqual(len(new.sac.presses), 1)
        self.assertEqual(new.copies[:3], old.copies[:3])
        self.assertEqual(new.sac.main_unfollowed, 1)

  def test_after_an_unfollowed_main_only_at_or_above_25_kph(self):
    for setting, lead in ((25, True), (0, False), (0, True)):
      with self.subTest(setting=setting, lead=lead):
        car = drive_car(False, react=False, v_ego=30 / 3.6)
        car.sac.no_lead_min_kph = setting
        car.lead = lead
        gas_cycles(car, 1, 30, 300)  # the first: pressed, not followed
        self.assertEqual((len(car.sac.presses), car.sac.main_unfollowed), (1, 1))
        for kph in (24.0, 24.9, 10.0, 0.5):
          car.v_ego = kph / 3.6
          gas_cycles(car, 2, 30, 300)
          self.assertEqual(len(car.sac.presses), 1, kph)  # the Drive start is made (a lead or setting 0), only the speed blocks it
        car.v_ego = 25.0 / 3.6
        gas_cycles(car, 1, 30, 300)
        self.assertEqual(len(car.sac.presses), 2)
        self.assertEqual(car.sac.main_unfollowed, 2)
        # the old class presses at 24 km/h there (its limit 2 not reached after one)
        old = drive_car(False, make=old_car, react=False, v_ego=30 / 3.6)
        old.sac.no_lead_min_kph = setting
        old.lead = lead
        gas_cycles(old, 1, 30, 300)
        old.v_ego = 24.0 / 3.6
        gas_cycles(old, 1, 30, 300)
        self.assertEqual(len(old.sac.presses), 2)

  def test_the_fifth_pressed_no_sixth(self):
    car = drive_car(False, react=False, v_ego=40 / 3.6)
    for n in range(1, cms.MAIN_UNFOLLOWED_LIMIT + 1):
      gas_cycles(car, 1, 30, 300)
      self.assertEqual((len(car.sac.presses), car.sac.main_unfollowed), (n, n))  # after 4 unfollowed: the 5th pressed
    gas_cycles(car, 4, 30, 300)
    self.assertEqual(len(car.sac.presses), cms.MAIN_UNFOLLOWED_LIMIT)
    self.assertEqual(cms.MAIN_UNFOLLOWED_LIMIT, 5)
    # the old class stopped after 2
    old = drive_car(False, make=old_car, react=False, v_ego=40 / 3.6)
    gas_cycles(old, 8, 30, 300)
    self.assertEqual(len(old.sac.presses), OLD_MAIN_UNFOLLOWED_LIMIT)

  def test_no_main_while_the_last_one_is_checked(self):
    # accelerator press and release 1.1 s apart (each a new start after PRESS_GAP_S 1.05 s, inside VERIFY_S 1.5 s)
    def run(car):
      for _ in range(8):
        car.gas = not car.gas
        car.step(110)
      car.gas = False
      car.step(400)
    new, old = drive_car(False, react=False, v_ego=40 / 3.6), drive_car(False, make=old_car, react=False, v_ego=40 / 3.6)
    run(new)
    run(old)
    # the old: a MAIN at every start, its checks replaced - fewer counted than pressed (the overlap is real in that code)
    self.assertGreater(len(main_frames(old)), old.sac.main_unfollowed)
    # the new: every MAIN is checked to its end before the next - every one counted, never two within the check
    frames = main_frames(new)
    self.assertEqual(len(frames), new.sac.main_unfollowed)
    self.assertGreater(len(frames), 1)
    self.assertTrue(all(b - a > cms.VERIFY_FRAMES for a, b in zip(frames, frames[1:], strict=False)))

  def test_park_standby_no_more_after_an_unfollowed_one(self):
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL, react=False)
    for _ in range(4):
      car.step(300)
      car.gear = GearShifter.drive
      car.step(10)
      car.gear = GearShifter.park
    self.assertEqual(car.starts(), [hs.MAIN])
    self.assertEqual(car.sac.main_unfollowed, 1)
    old = old_car(MAIN_STEER | AE.ALWAYS_ON_LATERAL, react=False)
    for _ in range(4):
      old.step(300)
      old.gear = GearShifter.drive
      old.step(10)
      old.gear = GearShifter.park
    self.assertEqual(old.starts(), [hs.MAIN] * OLD_MAIN_UNFOLLOWED_LIMIT)

  def test_a_followed_main_never_counts(self):
    # followed MAIN (react): no count, the next MAIN at any speed as before (10.8 km/h with a lead)
    car = drive_car(False, v_ego=3.0)
    car.lead = True
    for _ in range(3):
      gas_cycles(car, 1, 30, 300)
      car.main_on = False  # off by itself again
    self.assertEqual(car.starts(), [hs.MAIN] * 3)
    self.assertEqual(car.sac.main_unfollowed, 0)


class TestCanfdUnchanged(unittest.TestCase):
  def test_canfd_still_sets(self):
    car = CanfdCar()
    car.gas = True
    car.step(5)
    self.assertEqual(car.starts(), [hs.SET])
    car = CanfdCar(main_on=False)
    car.gas = True
    car.step(300)
    self.assertEqual(car.starts()[:2], [hs.MAIN, hs.SET])

  def test_canfd_class_untouched(self):
    # the SET skip and the unfollowed MAIN rules are CanStockAutoCruise's own; the CAN FD class keeps its press start
    self.assertIs(cms.CanStockAutoCruise.__mro__[1], sac.StockAutoCruise)
    self.assertIn("_start_press", vars(cms.CanStockAutoCruise))
    self.assertIsNot(cms.CanStockAutoCruise._start_press, sac.StockAutoCruise._start_press)
    ac = sac.StockAutoCruise()
    self.assertEqual(ac._start_press(7, hs.SET), hs.SET)
    self.assertEqual(ac.presses, [(7, hs.SET)])
    self.assertEqual(sac.VERIFY_S, 1.5)


def controller_drive(CP, *, main_on, cls=None, frames=None):
  """The CAN path of the car controller (create_can_msgs) in Drive after the 20 s, accelerator presses and releases; the CLU11 copies
  (0x4F1) it sends: (frame, CF_Clu_CruiseSwState, CF_Clu_CruiseSwMain). Like test_hyundai_can_main_steer_1209 TestCarController._run,
  the accelerator added."""
  saved = hcc.CanStockAutoCruise
  if cls is not None:
    hcc.CanStockAutoCruise = cls
  try:
    controller = hcc.CarController(DBC[CP.carFingerprint], CP)
    controller.can_main_steer = cms.can_main_steer_enabled(CP)
    clu11 = {"CF_Clu_CruiseSwState": 0, "CF_Clu_CruiseSwMain": 0, "CF_Clu_SldMainSW": 0, "CF_Clu_ParityBit1": 0,
             "CF_Clu_VanzDecimal": 0, "CF_Clu_Vanz": 0, "CF_Clu_SPEED_UNIT": 0, "CF_Clu_DetentOut": 0, "CF_Clu_RheostatLevel": 0,
             "CF_Clu_CluInfo": 0, "CF_Clu_AmpInfo": 0, "CF_Clu_AliveCnt1": 0}
    lkas11 = {name: 0 for name in ("CF_Lkas_LdwsActivemode", "CF_Lkas_LdwsSysState", "CF_Lkas_SysWarning", "CF_Lkas_LdwsLHWarning",
                                    "CF_Lkas_LdwsRHWarning", "CF_Lkas_HbaLamp", "CF_Lkas_FcwBasReq", "CF_Lkas_HbaSysState",
                                    "CF_Lkas_FcwOpt", "CF_Lkas_HbaOpt", "CF_Lkas_FcwSysState", "CF_Lkas_FcwCollisionWarning",
                                    "CF_Lkas_FusionState", "CF_Lkas_FcwOpt_USM", "CF_Lkas_LdwsOpt_USM")}
    CS = SimpleNamespace(
      out=SimpleNamespace(gearShifter=GearShifter.drive, gasPressed=False, brakePressed=False, brakeHoldActive=False, parkingBrake=False,
                          canValid=True, cruiseState=SimpleNamespace(enabled=False, available=main_on), vEgo=20.0,
                          steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=False),
      clu11=clu11, lkas11=lkas11, cruise_buttons=[0], main_buttons=[0], lda_button=0)
    hud = SimpleNamespace(leftLaneVisible=False, rightLaneVisible=False, leftLaneDepart=False, rightLaneDepart=False,
                          visualAlert=structs.CarControl.HUDControl.VisualAlert.none, leadVisible=False)
    CC = SimpleNamespace(enabled=False, latActive=False, hudControl=hud, cruiseControl=SimpleNamespace(cancel=False, resume=False))
    sent = []
    for frame in range(frames or WAIT + 800):
      controller.frame = frame
      t = frame - WAIT
      CS.out.gasPressed = t >= 0 and (t % 200) < 40
      for addr, dat, _bus in controller.create_can_msgs(False, 0, False, 0, 0.0, False, hud, None, CS, CC):
        if addr == 0x4F1:
          sent.append((frame, dat[0] & 0x7, (dat[0] >> 3) & 1))
    return sent
  finally:
    hcc.CanStockAutoCruise = saved


class TestCarController(unittest.TestCase):
  def test_no_set_copy_on_the_can_path(self):
    CP = sorento(AUTO)
    new = controller_drive(CP, main_on=True)
    old = controller_drive(CP, main_on=True, cls=OldCanStockAutoCruise)
    self.assertEqual(new, [])
    self.assertTrue(old)  # the harness sees the old SET copies
    self.assertTrue(all(state == Buttons.SET_DECEL and main == 0 for _, state, main in old))

  def test_main_copies_on_the_can_path(self):
    # the MAIN off and the radar never following here: the old MAIN copies (2, its limit) are the first of the new (4 in 8 s at
    # 72 km/h, one per accelerator press once the last check ended - 4 A)
    CP = sorento(AUTO)
    new_off = controller_drive(CP, main_on=False)
    old_off = controller_drive(CP, main_on=False, cls=OldCanStockAutoCruise)
    self.assertTrue(all(state == Buttons.NONE and main == 1 for _, state, main in new_off))
    self.assertEqual(len(old_off), 3 * OLD_MAIN_UNFOLLOWED_LIMIT)
    self.assertEqual(new_off[:len(old_off)], old_off)
    self.assertEqual(len(new_off), 3 * 4)
    self.assertEqual(sorted({frame - WAIT for frame, _, _ in new_off[::3]}), [0, 200, 400, 600])


class TestRandomWalk(unittest.TestCase):
  """2,000 seeded steps (0.01 s) x 2 in Drive after the 20 s, the radar following every MAIN (no unfollowed MAIN: 4 A not reached): at
  every step the old decision on a copy of the same state (OldCanStockAutoCruise) and the new one on the object itself: every step
  whose press differs is an old SET with no new press; the MAIN presses are the same.
  KOVA: 걸음마다 같은 상태 사본으로 옛(SET 누름) ↔ 새(SET 안 누름), 다른 걸음은 모두 옛 SET 뿐, MAIN 은 같음."""

  STEPS = 2000

  def test_walk(self):
    total_main = 0
    for seed in (1224, 2107):
      with self.subTest(seed=seed):
        rng = random.Random(seed)
        car = drive_car(rng.random() < 0.5)
        differ, same_main = [], 0
        for _ in range(self.STEPS):
          if rng.random() < 0.05:
            car.gas = not car.gas
          car.v_ego = min(30.0, max(0.0, car.v_ego + rng.uniform(-0.5, 0.5)))
          car.lead = rng.random() < 0.3
          car.brake = rng.random() < 0.02
          if rng.random() < 0.003 and car.pending is None and car.sac.main_check_frame is None:
            car.main_on = False  # the MAIN off by itself (not during our press or its check)
          twin = copy.deepcopy(car)
          twin.sac.__class__ = OldCanStockAutoCruise
          n_old, n_new = len(twin.sac.presses), len(car.sac.presses)
          twin.step()
          car.step()
          old, new = twin.sac.presses[n_old:], car.sac.presses[n_new:]
          if old != new:
            differ.append((old, new))
          elif old:
            same_main += 1
        self.assertGreater(len(differ), 0)
        for old, new in differ:
          self.assertEqual([b for _, b in old], [hs.SET])
          self.assertEqual(new, [])
        self.assertTrue(all(b == hs.MAIN for _, b in car.sac.presses))
        self.assertEqual(car.sac.main_unfollowed, 0)
        total_main += same_main
    self.assertGreater(total_main, 0)  # the walk had MAIN presses too, the same in old and new


if __name__ == "__main__":
  unittest.main()
