"""KOVA kova_lfapress_1202 (janpoo 12/02 07:04 "시동 후 콤마가 LFA버튼을 먹힐 수 있게 ... 정차 상태에서 눌러 안되는거라면 크루즈가
enabled될때 켜지게 해줘"): with the kept camera the camera LFA is pressed only while openpilot cruise is engaged, one round of
MAX_TRIES presses per engagement, a new round for a camera that ignored them at most every LFA_ROUND_GAP_S, no new budget per
driver LFA press, nothing after the driver turned the steering off with the LFA button (kova_txfix_1202 1B), a driver button
cancels our press.

KOVA: 카메라 LFA 누름은 콤마 크루즈가 켜졌을 때만, 켜질 때마다 3번까지(2초 간격), 안 먹힌 카메라는 30초 안에 다시 안 누름,
운전자 LFA 누름으로 새로 누르지 않음, 운전자가 LFA로 조향을 끄면 안 누름, 운전자 버튼이 먼저."""
import unittest
from unittest import mock

from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_stock_hda_sync import Drive


class Base(unittest.TestCase):
  # kova_hdaset_1202: the camera MAIN here as before (kept without engagement, MAIN_ONLY_ENGAGED off); these pin the LFA. The
  # default MAIN only with openpilot cruise engaged is pinned in test_stock_hda_sync_hdaset_1202.py
  def setUp(self):
    for name, value in (("KEEP_CAMERA_HDA", True), ("MAIN_ONLY_ENGAGED", False)):
      p = mock.patch.object(hs, name, value)
      p.start()
      self.addCleanup(p.stop)

  def drive(self, reacts=True):
    d = Drive(always_on_lateral=True)
    d.camera.reacts = reacts
    return d

  def lfa(self, d):
    return [f for f, b in d.ours if b == hs.LFA]


class TestDefaults(Base):
  def test_switches(self):
    self.assertTrue(hs.LFA_ONLY_ENGAGED)
    self.assertEqual((hs.LFA_ENGAGE_ROUNDS, hs.MAX_TRIES, hs.KEEP_PRESS_GAP_S, hs.LFA_ROUND_GAP_S), (1, 3, 2.0, 30.0))


class TestLfaOnlyEngaged(Base):
  def test_no_lfa_before_engagement(self):
    # after ignition: openpilot MAIN on, not engaged, also with always-on steering alone (rlog 000007c8: 39 of our 92 LFA
    # presses came without openpilot cruise engaged)
    d = self.drive()
    d.run(60)
    self.assertEqual(self.lfa(d), [])
    d.lat_active = True
    d.run(60)
    self.assertEqual(self.lfa(d), [])
    self.assertTrue(d.camera.state[hs.MAIN])
    self.assertFalse(d.camera.state[hs.LFA])

  def test_lfa_when_cruise_engages(self):
    d = self.drive()
    d.run(10)
    d.enabled = d.lat_active = True
    start = d.frame
    d.run(10)
    frames = self.lfa(d)
    self.assertEqual(len(frames), 1)  # the camera follows the first press
    self.assertGreaterEqual(frames[0] - start, int(hs.TARGET_STABLE_S * 100))
    self.assertTrue(d.camera.state[hs.LFA])
    d.run(60)
    self.assertEqual(len(self.lfa(d)), 1)

  def test_ignoring_camera_three_presses_per_engagement(self):
    d = self.drive(reacts=False)
    d.camera.state[hs.MAIN] = True
    d.enabled = d.lat_active = True
    d.run(120)
    frames = self.lfa(d)
    self.assertEqual(len(frames), hs.MAX_TRIES)
    self.assertTrue(all(b - a >= int(hs.KEEP_PRESS_GAP_S * 100) for a, b in zip(frames, frames[1:], strict=False)))

  def test_new_engagement_within_round_gap_waits(self):
    d = self.drive(reacts=False)
    d.camera.state[hs.MAIN] = True
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(len(self.lfa(d)), hs.MAX_TRIES)
    first = self.lfa(d)[0]
    for _ in range(3):  # brake and resume, 5 s each
      d.enabled = False
      d.run(2)
      d.enabled = True
      d.run(3)
    self.assertEqual(len(self.lfa(d)), hs.MAX_TRIES)
    d.enabled = False
    d.run(20)
    d.enabled = True
    d.run(10)
    frames = self.lfa(d)
    self.assertEqual(len(frames), 2 * hs.MAX_TRIES)
    self.assertGreaterEqual(frames[hs.MAX_TRIES] - first, int(hs.LFA_ROUND_GAP_S * 100))

  def test_bounded_over_a_long_drive(self):
    # engage and disengage every 4 s for 10 minutes: at most MAX_TRIES per LFA_ROUND_GAP_S (+1 round)
    d = self.drive(reacts=False)
    d.camera.state[hs.MAIN] = True
    for _ in range(150):
      d.enabled = d.lat_active = True
      d.run(2)
      d.enabled = False
      d.run(2)
    self.assertLessEqual(len(self.lfa(d)), hs.MAX_TRIES * (600 // int(hs.LFA_ROUND_GAP_S) + 1))

  def test_following_camera_is_pressed_back_after_a_drop(self):
    d = self.drive()
    d.camera.state[hs.MAIN] = True
    d.enabled = d.lat_active = True
    d.run(10)
    for _ in range(3):
      d.camera.state[hs.LFA] = False  # the camera dropped its LFA by itself
      d.run(5)
      self.assertTrue(d.camera.state[hs.LFA])
    self.assertEqual(len(self.lfa(d)), 4)


class TestDriverFirst(Base):
  def test_driver_lfa_off_stays_off(self):
    # cruise rule 4 (janpoo 11/30), kova_txfix_1202 1B: the steering off with the LFA button
    d = self.drive()
    d.camera.state[hs.MAIN] = True
    d.enabled = d.lat_active = True
    d.run(10)
    n = len(self.lfa(d))

    def off():
      d.lat_active = False
      d.lateral_off = True
    d.driver_press(hs.LFA, off)
    d.run(60)
    self.assertEqual(len(self.lfa(d)), n)
    self.assertFalse(d.camera.state[hs.LFA])

  def test_driver_lfa_press_gives_no_new_budget(self):
    # before (KEEP_CAMERA_HDA, kova_camhda_1129): every driver LFA press re-armed the budget (rlog 000007ca 05:46:32.8 and
    # 05:46:55.9: our LFA 1.3 s after a driver LFA press)
    d = self.drive(reacts=False)
    d.camera.state[hs.MAIN] = True
    d.enabled = d.lat_active = True
    d.run(10)
    self.assertEqual(len(self.lfa(d)), hs.MAX_TRIES)
    for _ in range(5):
      d.driver_press(hs.LFA, lambda: None)
      d.run(5)
    self.assertEqual(len(self.lfa(d)), hs.MAX_TRIES)

  def test_no_press_during_or_right_after_a_driver_button(self):
    d = self.drive(reacts=False)
    d.camera.state[hs.MAIN] = True
    d.driver = (d.frame + 1, d.frame + 400, hs.LFA)  # the driver holds LFA for 4 s while cruise engages
    d.enabled = d.lat_active = True
    d.run(5)
    self.assertEqual(self.lfa(d), [])
    d.run(10)
    frames = self.lfa(d)
    self.assertTrue(frames)
    self.assertGreaterEqual(frames[0] - d.driver[1], int(hs.DRIVER_HOLDOFF_S * 100) - 1)

  def test_driver_button_cancels_our_copies(self):
    press = hs.ButtonPress(lfa_copies=hs.LFA_PRESS_COPIES, every_frame=True)
    press.start(100, hs.LFA)
    sent = [f for f in range(100, 130) if press.copy(f, f == 105) == hs.LFA]
    self.assertEqual(sent, [100, 101, 102, 103, 104])

  def test_main_unchanged_without_engagement(self):
    # MAIN keeps its kova_txfix_1202 behavior (on while the sync runs, the driver MAIN off stays off)
    d = self.drive()
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN])

    def off():
      d.available = False
      d.driver_main_off = True
    d.driver_press(hs.MAIN, off)
    d.run(10)
    self.assertEqual(d.names(), [hs.MAIN])
    self.assertFalse(d.camera.state[hs.MAIN])


class TestSwitchOff(Base):
  def test_switch_off_is_the_old_behavior(self):
    with mock.patch.object(hs, "LFA_ONLY_ENGAGED", False):
      d = self.drive()
      d.run(10)
    self.assertEqual(d.names(), [hs.MAIN, hs.LFA])


if __name__ == "__main__":
  unittest.main()
