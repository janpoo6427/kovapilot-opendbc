"""KOVA stock HDA sync: a disengagement does not press the camera MAIN off while the openpilot cruise MAIN is on.

11/29 drive 7a5: a light brake pressed MAIN off and pedal resume pressed it on, three presses in 6 s, the camera followed 8
of 33 presses; this was first held for 3 s (MAIN_OFF_HOLD_S, janpoo 11/29 01:45). 11/29 drive 000007b0 (janpoo 20:48
"계기판 표시가 아예 안 맞아", "set을 누르면 한 박자 늦게"): the held MAIN still went off after longer stops and after a driver
MAIN on, and the next engagement waited for a MAIN on press that the camera ignored at low speed. Like carrot the camera MAIN
now stays as it is until the openpilot MAIN goes off (cruiseState.available, the driver MAIN off).

브레이크·짧거나 긴 해제·P·운전자 취소 모두 카메라 MAIN을 끄지 않는다. 콤마 MAIN(cruiseState.available)이 꺼질 때만 끈다."""
import unittest

from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive


# KOVA kova_clustate_1129 step 2: these tests pin the sync with the camera MAIN and LFA following the openpilot engagement and
# with SET presses (KEEP_CAMERA_HDA False, PRESS_SET True), the branch the code keeps for that. The kept camera (janpoo 11/29
# 22:17) is tested in test_stock_hda_sync_keep_1129.py.
_LEGACY_PATCHES = []


def setUpModule():
  from unittest import mock as _mock
  from opendbc.car.hyundai import stock_hda_sync as _hs
  for name, value in (("KEEP_CAMERA_HDA", False), ("PRESS_SET", True)):
    p = _mock.patch.object(_hs, name, value)
    p.start()
    _LEGACY_PATCHES.append(p)


def tearDownModule():
  while _LEGACY_PATCHES:
    _LEGACY_PATCHES.pop().stop()


class TestMainKept(unittest.TestCase):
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

  def test_engaging_again_later_needs_no_press(self):
    d = self.engaged()
    d.enabled = False
    d.run(60)
    d.enabled = True
    d.run(3)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_driver_cancel_keeps_main(self):
    d = self.engaged()
    d.enabled = False
    d.driver_press("set", lambda: None)  # any driver cruise button frame (CANCEL is a cruise button too)
    d.run(10)
    self.assertNotIn(hs.MAIN, d.names())
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_short_engagements_need_no_press(self):
    d = Drive()
    d.enabled = True
    d.run(hs.TARGET_STABLE_S - 0.2)
    d.enabled = False
    d.run(10)
    self.assertEqual(d.ours, [])

  def test_long_disengagement_keeps_main(self):
    d = self.engaged()
    d.enabled = False
    d.brake = True
    d.run(0.5)
    d.brake = False
    d.run(30)
    self.assertEqual(d.ours, [])
    self.assertTrue(d.camera.state[hs.MAIN])
    self.assertTrue(d.camera.state[hs.LFA])  # always-on lateral keeps steering

  def test_park_keeps_main(self):
    d = self.engaged()
    d.enabled = False
    d.brake = d.standstill = True
    d.gear = hs.GearShifter.park
    d.run(5)
    self.assertNotIn(hs.MAIN, d.names())
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_openpilot_main_off_turns_it_off(self):
    d = self.engaged()
    d.enabled = False
    d.available = False
    d.run(5)
    self.assertEqual(d.names(), [hs.MAIN])
    self.assertFalse(d.camera.state[hs.MAIN])


if __name__ == "__main__":
  unittest.main()
