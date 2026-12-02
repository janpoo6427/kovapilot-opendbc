"""KOVA kova_hdaset_1202 (janpoo 12/02 10:16, 10:21, 10:27 "B로 가자", plan 1A): with the kept camera, SET towards the camera
every CAMERA_SET_GAP_S while openpilot cruise is engaged and the camera MAIN is on with its cruise off or in standby, above
TURN_ON_MIN_SPEED, the brake released, in D, no driver cruise button within DRIVER_HOLDOFF_S; the first SET of each openpilot
engagement at once (only the panda press gap). The camera MAIN only while openpilot cruise is engaged; the driver MAIN off stays.

KOVA: 콤마 크루즈가 켜진 동안 카메라 크루즈가 꺼짐·대기면 2초마다 SET(콤마가 다시 켜질 때는 바로), 시속 11km 넘고 브레이크 안 밟고
D이고 운전자 버튼 뒤 1초 쉼. 카메라 MAIN은 콤마 크루즈가 켜졌을 때만 누름. 운전자가 끈 MAIN은 다시 안 켬."""
import unittest
from unittest import mock

from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive, FakeCamera, GearShifter, StandbyCamera, StandbyDrive

GAP = int(hs.CAMERA_SET_GAP_S * 100)
FIRST_GAP = int(round(hs.CAMERA_SET_FIRST_GAP_S * 100))


class Base(unittest.TestCase):
  def setUp(self):
    p = mock.patch.object(hs, "KEEP_CAMERA_HDA", True)
    p.start()
    self.addCleanup(p.stop)

  def drive(self, acc_mode=4, reacts_to_set=False, main=True):
    d = StandbyDrive(always_on_lateral=True, camera=StandbyCamera(acc_mode=acc_mode, reacts_to_set=reacts_to_set))
    d.camera.state[hs.MAIN] = main
    if not main:
      d.camera.acc_mode = 0
    return d

  @staticmethod
  def sets(d):
    return [f for f, b in d.ours if b == hs.SET]

  def engage(self, d):
    d.enabled = d.lat_active = True
    return d.frame + 1  # the first frame of the engagement


class TestDefaults(Base):
  def test_switches(self):
    self.assertTrue(hs.CAMERA_SET_KEEP)
    self.assertTrue(hs.MAIN_ONLY_ENGAGED)
    self.assertFalse(hs.STANDBY_SET)
    self.assertEqual((hs.CAMERA_SET_GAP_S, hs.CAMERA_SET_FIRST_GAP_S, hs.CAMERA_SET_MODES), (2.0, 1.05, (0, 4)))


class TestCameraSet(Base):
  def test_first_set_at_once_then_every_two_seconds(self):
    d = self.drive()
    d.run(5)
    self.assertEqual(self.sets(d), [])  # openpilot cruise not engaged
    start = self.engage(d)
    d.run(10)
    frames = self.sets(d)
    self.assertEqual(frames[0], start)  # no TARGET_STABLE_S or gap wait
    self.assertEqual([b - a for a, b in zip(frames, frames[1:], strict=False)], [GAP] * (len(frames) - 1))
    self.assertEqual(len(frames), 5)  # a camera that never follows: 0, 2, 4, 6, 8 s

  def test_camera_follows_no_more_set(self):
    d = self.drive(reacts_to_set=True)
    start = self.engage(d)
    d.run(10)
    self.assertEqual(self.sets(d), [start])
    self.assertEqual(d.camera.acc_mode, 1)

  def test_camera_cruise_off_with_main_on_gets_set(self):
    d = self.drive(acc_mode=0)
    start = self.engage(d)
    d.run(0.1)
    self.assertEqual(self.sets(d), [start])

  def test_no_set_when_camera_engaged_or_overridden(self):
    for acc_mode in (1, 2):
      d = self.drive(acc_mode=acc_mode)
      self.engage(d)
      d.run(10)
      self.assertEqual(self.sets(d), [], acc_mode)

  def test_no_set_without_openpilot_cruise(self):
    d = self.drive()
    d.lat_active = True  # always-on steering alone
    d.run(20)
    self.assertEqual(self.sets(d), [])

  def test_no_set_while_braking(self):
    d = self.drive()
    d.brake = True
    self.engage(d)
    d.run(10)
    self.assertEqual(self.sets(d), [])
    d.brake = False
    d.run(0.02)
    self.assertEqual(len(self.sets(d)), 1)  # the first of this engagement at once after the brake

  def test_no_set_at_or_below_turn_on_speed(self):
    d = self.drive()
    d.v_ego = hs.TURN_ON_MIN_SPEED
    self.engage(d)
    d.run(10)
    self.assertEqual(self.sets(d), [])
    d.v_ego = hs.TURN_ON_MIN_SPEED + 0.1
    first = d.frame + 1
    d.run(0.05)
    self.assertEqual(self.sets(d), [first])

  def test_no_set_outside_drive(self):
    for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
      d = self.drive()
      d.gear = gear
      self.engage(d)
      d.run(10)
      self.assertEqual(self.sets(d), [], gear)

  def test_no_set_while_driver_presses_and_holdoff(self):
    d = self.drive()
    start = self.engage(d)
    d.run(0.01)
    self.assertEqual(self.sets(d), [start])
    d.run(1)
    # a driver cruise button (here the GAP/SET group, CRUISE_BUTTONS) 1.5 s after our SET: nothing during it and 1 s after
    d.driver = (d.frame + 50, d.frame + 60, "set")
    d.run(0.49)
    d.run(0.1 + hs.DRIVER_HOLDOFF_S - 0.01)
    self.assertEqual(self.sets(d), [start])
    release = d.driver[1]
    d.run(0.5)
    frames = self.sets(d)
    self.assertEqual(len(frames), 2)
    self.assertGreaterEqual(frames[1] - (release - 1), int(hs.DRIVER_HOLDOFF_S * 100))

  def test_reengage_after_brake_at_once(self):
    d = self.drive(reacts_to_set=True)
    start = self.engage(d)
    d.run(5)
    self.assertEqual(self.sets(d), [start])
    # brake: openpilot cruise off, the camera cruise to standby
    d.brake = True
    d.enabled = False
    d.camera.acc_mode = 4
    d.run(3)
    self.assertEqual(len(self.sets(d)), 1)
    d.brake = False
    d.run(1)  # brake released, openpilot cruise still off: no SET
    self.assertEqual(len(self.sets(d)), 1)
    again = self.engage(d)  # pedal resume
    d.run(0.5)
    self.assertEqual(self.sets(d)[1:], [again])
    self.assertEqual(d.camera.acc_mode, 1)

  def test_first_set_waits_for_the_panda_press_gap(self):
    # a MAIN press 0.5 s before the engagement: the first SET waits CAMERA_SET_FIRST_GAP_S after it, not CAMERA_SET_GAP_S
    d = self.drive()
    d.camera.state[hs.MAIN] = False
    d.camera.acc_mode = 0
    d.enabled = d.lat_active = True
    d.run(3)
    main = [f for f, b in d.ours if b == hs.MAIN]
    self.assertEqual(len(main), 1)
    d.run(1)
    # MAIN followed (FakeCamera toggles it 0.1 s later), the camera cruise stays off (ACCMode 0): this engagement had no SET
    # yet, so the first one waits only the panda gap after the MAIN press, not CAMERA_SET_GAP_S
    frames = self.sets(d)
    self.assertEqual(frames[0] - main[0], FIRST_GAP)

  def test_set_presses_like_driver_frames(self):
    d = self.drive()
    start = self.engage(d)
    d.run(0.01)
    copies = []
    for _ in range(12):
      d.frame += 1
      copies.append(d.sync.press_copy(d.frame, d.cs()))
    n = hs.PRESS_COPIES * hs.PRESS_INTERVAL_FRAMES
    self.assertEqual(copies, [hs.SET] * (n - 1) + [hs.IDLE] * hs.RELEASE_FRAMES + [None] * (12 - n + 1 - hs.RELEASE_FRAMES))
    self.assertEqual(self.sets(d), [start])

  def test_off_switch(self):
    with mock.patch.object(hs, "CAMERA_SET_KEEP", False):
      d = self.drive()
      self.engage(d)
      d.run(10)
      self.assertEqual(self.sets(d), [])


class TestMainOnlyEngaged(Base):
  def test_no_main_while_openpilot_off(self):
    d = Drive(always_on_lateral=True, camera=FakeCamera())
    d.lat_active = True
    d.run(60)
    self.assertEqual([b for _, b in d.ours if b == hs.MAIN], [])
    self.assertFalse(d.camera.state[hs.MAIN])
    d.enabled = True
    d.run(5)
    self.assertEqual([b for _, b in d.ours if b == hs.MAIN], [hs.MAIN])
    self.assertTrue(d.camera.state[hs.MAIN])

  def test_driver_main_off_not_pressed_back(self):
    d = Drive(always_on_lateral=True, camera=FakeCamera(main=True))
    d.enabled = d.lat_active = True
    d.run(3)
    # the driver turns MAIN off: openpilot cruise off (CarState.driver_main_off), the camera MAIN off
    d.driver_press(hs.MAIN, lambda: (setattr(d, "driver_main_off", True), setattr(d, "enabled", False),
                                     setattr(d, "available", False)))
    d.run(60)
    self.assertFalse(d.camera.state[hs.MAIN])
    self.assertEqual([b for _, b in d.ours if b in (hs.MAIN, hs.SET)], [])


if __name__ == "__main__":
  unittest.main()
