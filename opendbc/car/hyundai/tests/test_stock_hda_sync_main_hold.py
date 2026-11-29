"""KOVA stock HDA sync: a brake ending the engagement does not press the camera MAIN off when openpilot engages again
within MAIN_OFF_HOLD_S (11/29 drive, 7a5: a light brake pressed MAIN off, pedal resume pressed it on, three presses in
6 s, the camera followed 8 of 33 presses). A longer disengagement still turns MAIN off (janpoo 11/29 01:45).

브레이크로 잠깐 꺼졌다가 페달 재개로 다시 켜지면 카메라 MAIN을 끄고 켜지 않는다. 오래 꺼지면 지금처럼 끔."""
import unittest

from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive


class TestMainHold(unittest.TestCase):
  def engaged(self):
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertTrue(d.camera.state[hs.MAIN] and d.camera.state[hs.LFA])
    d.ours.clear()
    return d

  def test_drive_1129_light_brakes_with_pedal_resume_need_no_press(self):
    d = self.engaged()
    for _ in range(3):  # 12:55:43 .. 12:55:49: brake, release, pedal resume engages about 1 s later
      d.enabled = False
      d.brake = True
      d.run(0.6)
      d.brake = False
      d.run(1.0)
      d.enabled = True
      d.run(1.5)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_engaging_again_within_the_hold_needs_no_press(self):
    d = self.engaged()
    d.enabled = False
    d.run(hs.MAIN_OFF_HOLD_S - 0.5)
    d.enabled = True
    d.run(3)
    self.assertEqual(d.ours, [])

  def test_driver_cancel_ends_the_hold(self):
    d = self.engaged()
    d.enabled = False
    d.driver_press("set", lambda: None)  # any driver cruise button frame (CANCEL is a cruise button too)
    d.run(hs.MAIN_OFF_HOLD_S)
    self.assertTrue(hs.MAIN in d.names(), d.names())

  def test_short_engagements_are_not_held(self):
    d = Drive()
    d.enabled = True
    d.run(hs.TARGET_STABLE_S - 0.2)
    d.enabled = False
    d.run(10)
    self.assertEqual(d.ours, [])

  def test_disengaged_longer_than_the_hold_turns_main_off(self):
    d = self.engaged()
    d.enabled = False
    d.brake = True
    d.run(0.5)
    d.brake = False
    d.run(hs.MAIN_OFF_HOLD_S + 3)
    self.assertEqual(d.names(), [hs.MAIN])
    self.assertFalse(d.camera.state[hs.MAIN])
    self.assertTrue(d.camera.state[hs.LFA])  # always-on lateral keeps steering

  def test_park_ends_the_hold(self):
    d = self.engaged()
    d.enabled = False
    d.brake = d.standstill = True
    d.gear = hs.GearShifter.park
    d.run(5)
    self.assertTrue(hs.MAIN in d.names(), d.names())


if __name__ == "__main__":
  unittest.main()
