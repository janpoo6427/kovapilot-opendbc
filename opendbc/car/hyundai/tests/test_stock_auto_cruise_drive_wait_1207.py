"""KOVA kova_drive20s_1207: automatic cruise with stock longitudinal waits the first 20 s in Drive (janpoo 12/07 19:33 3 = A).

Like carrot autoCruiseControl_cancel_timer and kovapilot engagement/pedal_resume.py DRIVE_AUTO_START_WAIT_NS: no SET (or
MAIN) for a start in the first 20 s in Drive, every shift P/R/N to D waits again, the end of the wait is no start moment.
KOVA: D 넣고 20초 동안 자동 SET 안 누름 시험.
"""
import unittest

from opendbc.car import structs
from opendbc.car.hyundai import stock_auto_cruise as sac
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_stock_auto_cruise import Car

GearShifter = structs.CarState.GearShifter
WAIT = sac._frames(sac.DRIVE_START_WAIT_S)


def into_drive(**kw):
  """A car standing in Park (after its standby), then shifted into Drive at the returned frame."""
  car = Car(**kw)
  car.gear = GearShifter.park
  car.step(400)
  car.gear = GearShifter.drive
  return car, car.frame


class TestDriveStartWait(unittest.TestCase):
  def test_wait_is_twenty_seconds_like_carrot(self):
    self.assertEqual(sac.DRIVE_START_WAIT_S, 20.0)
    self.assertEqual(WAIT, 20 * 100)  # carrot autoCruiseControl_cancel_timer = 20 * 100 frames

  def test_no_set_in_the_wait_at_press_or_release(self):
    car, _ = into_drive()
    starts0 = len(car.starts())
    for _ in range(3):
      car.gas = True
      car.step(100)
      car.gas = False
      car.step(100)
    car.step(WAIT - 600 - 10)  # up to 19.9 s in Drive
    self.assertEqual(car.starts()[starts0:], [])
    self.assertFalse(car.cruise_on)

  def test_press_just_before_the_end_does_not_set_press_after_sets(self):
    car, t0 = into_drive()
    starts0 = len(car.starts())
    car.step(WAIT - 10)        # 19.9 s in Drive
    car.gas = True
    car.step(5)
    car.gas = False
    car.step(5)                # the end of the wait, released
    car.step(int(sac.GAS_RELEASE_S * 100) + 5)
    self.assertEqual(car.starts()[starts0:], [])
    car.step(10)               # 20.1 s and later: the next press starts
    press = car.frame
    car.gas = True
    car.step(30)
    self.assertEqual(car.sac.presses[starts0:], [(press, hs.SET)])
    self.assertGreaterEqual(press - t0, WAIT)
    self.assertTrue(car.cruise_on)

  def test_end_of_the_wait_is_no_start_moment_held_pedal_sets_at_release(self):
    car, t0 = into_drive()
    starts0 = len(car.starts())
    car.step(WAIT - 100)
    car.gas = True
    car.step(300)              # held over the end (21 s)
    self.assertEqual(car.starts()[starts0:], [])
    release = car.frame
    car.gas = False
    car.step(10)
    self.assertEqual(car.sac.presses[starts0:], [(release, hs.SET)])

  def test_reverse_or_neutral_waits_again(self):
    for gear in (GearShifter.reverse, GearShifter.neutral):
      car, _ = into_drive()
      car.step(WAIT + 100)
      car.gear = gear
      car.step(1)              # one frame out of Drive fills the wait again
      car.gear = GearShifter.drive
      starts0 = len(car.starts())
      car.step(100)
      car.gas = True
      car.step(100)
      self.assertEqual(car.starts()[starts0:], [], gear)
      car.gas = False
      car.step(WAIT)
      car.gas = True
      car.step(30)
      self.assertEqual(car.starts()[starts0:], [hs.SET], gear)

  def test_staying_in_drive_is_not_affected(self):
    # a stop and start in Drive (traffic light): no wait, the press starts at once (the Car stood 20 s in Drive)
    car = Car()
    car.step(10)
    car.gas = True
    car.step(30)
    self.assertEqual(car.sac.presses, [(10, hs.SET)])

  def test_standby_in_park_is_not_held_back(self):
    car = Car(main_on=False, v_ego=0.0)
    car.gear = GearShifter.park
    car.step(400)
    gap = int(round(sac.PRESS_GAP_S * 100))
    self.assertEqual(car.sac.presses, [(0, hs.MAIN), (gap, hs.LFA)])

  def test_driver_set_in_the_wait_is_the_drivers(self):
    # the driver SET is the driver's own press (forwarded), nothing of ours is pressed and the lock is not touched
    car, _ = into_drive()
    starts0 = len(car.starts())
    car.step(100)
    car.button = hs_set_button()
    car.step(3)
    car.button = 0
    car.step(50)
    self.assertEqual(car.starts()[starts0:], [])
    self.assertFalse(car.sac.locked)

  def test_ignition_in_drive_waits_too(self):
    # carrot fills the timer at the start: a fresh controller counts the 20 s from its first frame in Drive
    s = sac.StockAutoCruise()
    car = Car()
    car.sac = s
    car.gas = True
    car.step(WAIT - 1)
    self.assertEqual(car.starts(), [])
    car.step(51)               # held over the end: no start
    self.assertEqual(car.starts(), [])
    car.gas = False
    car.step(10)
    self.assertEqual(car.starts(), [hs.SET])  # the release after the wait


def hs_set_button():
  from opendbc.car.hyundai.values import Buttons
  return Buttons.SET_DECEL


if __name__ == "__main__":
  unittest.main()
