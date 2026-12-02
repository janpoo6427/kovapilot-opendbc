"""KOVA kova_hdasync_1201 (janpoo 12/01 20:53): presses inside the driver frames (the button every frame for the press time, then
idle frames, panda puts it into the driver frames), SET in the camera standby (STANDBY_SET), a
reached target re-arms its press budget, LFA waits for a due standby SET, and the carrot 0x4B9 wake up frames.

KOVA: 누름은 운전자 프레임 안에(판다가 넣음), 카메라 대기면 SET(STANDBY_SET 스위치), 맞춰진 뒤 다시 꺼지면 다시 누름, 카메라 HDA 꺼짐이면 0x4B9."""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car import structs
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive, StandbyCamera, StandbyDrive
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter


class KeepBase(unittest.TestCase):
  # kova_hdaset_1202: these pin the STANDBY_SET branch and the MAIN kept without engagement with CAMERA_SET_KEEP and
  # MAIN_ONLY_ENGAGED off; the default (SET every 2 s with openpilot cruise engaged, MAIN only then) is pinned in
  # test_stock_hda_sync_hdaset_1202.py
  def setUp(self):
    for name, value in (("KEEP_CAMERA_HDA", True), ("PRESS_SET", False), ("CAMERA_SET_KEEP", False), ("MAIN_ONLY_ENGAGED", False)):
      p = mock.patch.object(hs, name, value)
      p.start()
      self.addCleanup(p.stop)

  def standby(self, standby_set=True, **camera):
    p = mock.patch.object(hs, "STANDBY_SET", standby_set)
    p.start()
    d = StandbyDrive(always_on_lateral=True, camera=StandbyCamera(**camera))
    p.stop()
    d.enabled = d.lat_active = True
    return d


class TestStandbySet(KeepBase):
  def test_switch_off(self):
    # kova_txfix_1202 (janpoo 12/02 05:16, plan 2B): no SET towards the camera standby by default any more; the tests below
    # turn the switch on to pin what it does (panda now refuses SET and RES unless the camera cruise is engaged)
    self.assertFalse(hs.STANDBY_SET)

  def test_no_set_in_standby_by_default(self):
    d = StandbyDrive(always_on_lateral=True, camera=StandbyCamera())
    d.enabled = d.lat_active = True
    d.camera.state[hs.LFA] = False
    d.run(60)
    self.assertNotIn(hs.SET, d.names())
    self.assertEqual(d.camera.acc_mode, 4)
    self.assertEqual(d.names(), [hs.LFA])  # LFA does not wait for a SET

  def test_set_pressed_in_standby_with_flag(self):
    d = self.standby().run(10)
    self.assertEqual(d.names(), [hs.SET])
    self.assertEqual(d.camera.acc_mode, 1)

  def test_no_set_without_flag(self):
    d = self.standby(standby_set=False).run(30)
    self.assertEqual(d.ours, [])
    self.assertEqual(d.camera.acc_mode, 4)

  def test_no_set_while_openpilot_cruise_off_braking_or_not_in_drive(self):
    d = self.standby()
    d.enabled = False  # always-on lateral alone: the camera standby is right
    d.run(30)
    self.assertEqual(d.ours, [])
    for attr, value in (("brake", True), ("gear", GearShifter.neutral), ("v_ego", 2.0)):
      d = self.standby()
      setattr(d, attr, value)
      d.run(30)
      self.assertEqual(d.ours, [], attr)

  def test_set_every_keep_gap_until_budget(self):
    d = self.standby(reacts_to_set=False).run(120)
    self.assertEqual(d.names(), [hs.SET] * (hs.MAX_TRIES * hs.MAX_ROUNDS))
    frames = [f for f, _ in d.ours]
    self.assertTrue(all(b - a >= int(hs.KEEP_PRESS_GAP_S * 100) for a, b in zip(frames, frames[1:], strict=False)))

  def test_lfa_waits_for_standby_set(self):
    d = self.standby()
    d.camera.state[hs.LFA] = False
    d.run(10)
    self.assertEqual(d.names(), [hs.SET, hs.LFA])  # out of standby first, then LFA KEEP_PRESS_GAP_S later
    self.assertEqual(d.ours[1][0] - d.ours[0][0], int(hs.KEEP_PRESS_GAP_S * 100))
    # without the flag LFA does not wait
    d = self.standby(standby_set=False)
    d.camera.state[hs.LFA] = False
    d.run(10)
    self.assertEqual(d.names(), [hs.LFA])
    # a camera that never leaves standby: LFA after the SET budget
    d = self.standby(reacts_to_set=False)
    d.camera.state[hs.LFA] = False
    d.run(60)
    self.assertGreater(d.names().count(hs.LFA), 0)
    self.assertEqual(d.names()[:hs.MAX_TRIES], [hs.SET] * hs.MAX_TRIES)


class TestReachedTargetRearms(KeepBase):
  def test_camera_dropping_lfa_again_and_again_is_pressed_on_each_time(self):
    # before: MAX_TRIES presses per round whatever the camera did, so the 7th drop in a drive stayed off
    d = Drive(always_on_lateral=True)
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])
    for k in range(10):
      d.camera.state[hs.LFA] = False  # the camera turns its LFA off by itself
      d.run(5)
      self.assertTrue(d.camera.state[hs.LFA], k)
    self.assertEqual(d.names(), [hs.MAIN] + [hs.LFA] * 11)

  def test_camera_that_never_follows_stays_bounded(self):
    d = Drive(always_on_lateral=True)
    d.camera.reacts = False
    d.enabled = d.lat_active = True
    d.run(300)
    self.assertLessEqual(len(d.ours), 2 * hs.MAX_TRIES * hs.MAX_ROUNDS)


class TestPressFrames(unittest.TestCase):
  def test_every_frame_then_idle(self):
    for button, copies in ((hs.LFA, hs.LFA_PRESS_COPIES), (hs.MAIN, hs.PRESS_COPIES), (hs.SET, hs.PRESS_COPIES)):
      press = hs.ButtonPress(lfa_copies=hs.LFA_PRESS_COPIES, every_frame=True)
      press.start(100, button)
      out = [(f, press.copy(f, False)) for f in range(95, 140)]
      n = copies * hs.PRESS_INTERVAL_FRAMES
      expected = [(f, button) for f in range(100, 100 + n)] + [(f, hs.IDLE) for f in range(100 + n, 100 + n + hs.RELEASE_FRAMES)]
      self.assertEqual([o for o in out if o[1] is not None], expected, button)

  def test_driver_cancels_also_the_release(self):
    press = hs.ButtonPress(lfa_copies=hs.LFA_PRESS_COPIES, every_frame=True)
    press.start(100, hs.MAIN)
    self.assertEqual(press.copy(100, False), hs.MAIN)
    self.assertIsNone(press.copy(101, True))
    self.assertEqual([press.copy(f, False) for f in range(102, 112)], [None] * 10)


class TestCamera4B9(unittest.TestCase):
  CAN = SimpleNamespace(CAM=6)
  NOW = 50_000_000_000

  def cs(self, mode=0, age_ns=10_000_000, car_age_ns=None):
    return SimpleNamespace(lfahda_cam_mode=mode, lfahda_cam_nanos=self.NOW - age_ns,
                           car_4b9_nanos=0 if car_age_ns is None else self.NOW - car_age_ns)

  def frames(self, cs, start=0, n=1000):
    return [(f, hs.camera_4b9(f, cs, self.NOW, self.CAN)) for f in range(start, start + n)]

  def test_carrot_frames_while_camera_hda_off(self):
    out = [(f, msg) for f, msg in self.frames(self.cs()) if msg is not None]
    self.assertEqual([f for f, _ in out], [10, 20, 30, 40, 50, 60, 510, 520, 530, 540, 550, 560])
    for f, msg in out:
      self.assertEqual(msg, (0x4B9, hs.WAKE_4B9 if f % 500 < 40 else hs.FF_4B9, 6))
    self.assertEqual(hs.WAKE_4B9, bytes([0x00, 0x00, 0x80, 0x8A, 0x32, 0x30, 0x01, 0x00]))
    self.assertEqual(hs.FF_4B9, b"\xff" * 8)

  def test_nothing_while_camera_hda_on_or_unknown(self):
    for cs in (self.cs(mode=1), self.cs(mode=2), self.cs(age_ns=hs.CAMERA_HDA_MAX_AGE_NS + 1), SimpleNamespace(),
               self.cs(car_age_ns=0), self.cs(car_age_ns=hs.CAR_4B9_QUIET_NS - 1)):
      self.assertEqual([m for _, m in self.frames(cs) if m is not None], [], vars(cs))
    self.assertIsNone(hs.camera_4b9(10, self.cs(), None, self.CAN))
    self.assertIsNotNone(hs.camera_4b9(10, self.cs(car_age_ns=hs.CAR_4B9_QUIET_NS), self.NOW, self.CAN))


class TestCarController4B9(unittest.TestCase):
  def _drive(self, alt_exp, mode=0, frames=600):
    from opendbc.car.hyundai.carcontroller import CarController
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
    from opendbc.car.hyundai.values import CAR, DBC
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                                 True, False, False)
    controller = CarController(DBC[CP.carFingerprint], CP)
    CP.alternativeExperience = alt_exp
    now = 5_000_000_000
    CS = SimpleNamespace(
      out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, standstill=False, gearShifter=GearShifter.drive),
      lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
      cruise_info={"COUNTER": 0x20, "MainMode_ACC": 1, "ACCMode": 1}, ccnc_161={"LFA_ICON": 1}, ccnc_161_nanos=now,
      cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6,
      lfahda_cam_mode=mode, lfahda_cam_nanos=now, car_4b9_nanos=0)
    hud_control = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0, leadVisible=False, navigationActive=False,
                                  leftLaneLineSeen=False, rightLaneLineSeen=False, leftLaneChangeAvailable=False,
                                  rightLaneChangeAvailable=False)
    CC = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
    sent = []
    for frame in range(frames):
      controller.frame = frame
      for address, dat, bus in controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC, now):
        if address == 0x4B9:
          sent.append((frame, bus, bytes(dat)))
    return controller, sent

  def test_4b9_sent_with_the_sync_while_camera_hda_off(self):
    controller, sent = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
    self.assertEqual([f for f, _, _ in sent], [10, 20, 30, 40, 50, 60, 510, 520, 530, 540, 550, 560])
    self.assertEqual({bus for _, bus, _ in sent}, {controller.CAN.CAM})
    self.assertEqual([dat for _, _, dat in sent][:6], [hs.WAKE_4B9] * 3 + [hs.FF_4B9] * 3)
    _, sent = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, mode=1)
    self.assertEqual(sent, [])
    _, sent = self._drive(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(sent, [])


if __name__ == "__main__":
  unittest.main()
