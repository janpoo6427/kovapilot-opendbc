"""KOVA kova_camhda_1129 step 2 (janpoo 11/30 00:22 "응 0.3초로 줄여"): camera set speed +/- presses every SPEED_PRESS_GAP_S
(0.35 s, carrot 0.3 s, panda 0.3 s between two +/- presses) once the camera VSetDis moved, else SPEED_REACT_WAIT_S; MAIN, LFA and
SET presses wait OTHER_AFTER_SPEED_S after a +/- press (panda keeps 1 s for every other new press).

KOVA: 카메라 설정 속도 +/- 누름 간격 1초 → 0.35초(카메라가 따랐을 때), 안 따르면 1.1초, +/- 뒤 MAIN·LFA는 1.05초 기다림."""
import unittest

from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.tests.test_camera_set_speed_sync import GAP, SpeedCamera, SpeedDrive


def frames(seconds):
  return int(round(seconds / hs.DT_CTRL))


class TestSpeedPressGap(unittest.TestCase):
  def test_constants(self):
    self.assertEqual((frames(hs.SPEED_PRESS_GAP_S), frames(hs.SPEED_REACT_WAIT_S), frames(hs.OTHER_AFTER_SPEED_S)), (35, 110, 105))
    self.assertGreater(hs.SPEED_PRESS_GAP_S, 0.3)  # panda HYUNDAI_CANFD_HDA_SPEED_PRESS_GAP_US
    self.assertGreater(hs.OTHER_AFTER_SPEED_S, 1.0)  # panda HYUNDAI_CANFD_HDA_PRESS_GAP_US

  def test_following_camera_every_0_35_s(self):
    # 000007b1 73rd minute: openpilot 100, camera 80, the car at 81 km/h: one + jumps the camera to 81, then +1 per press
    d = SpeedDrive(100, SpeedCamera(80), 81).run(12)
    self.assertEqual(d.camera.vset, 100)
    gaps = [b - a for (a, _), (b, _) in zip(d.presses, d.presses[1:], strict=False)]
    self.assertEqual(len(d.presses), 20)  # 80 -> 81 (jump), 82 .. 100
    self.assertEqual(set(gaps), {GAP})
    last = d.presses[-1][0]
    self.assertLess(last, 800)  # about 7 s; before (1.1 s per press) about 22 s

  def test_late_camera_waits_for_the_step(self):
    # the camera moves 0.9 s after a press: the next press waits for it (no double step), at most SPEED_REACT_WAIT_S
    d = SpeedDrive(60, SpeedCamera(65, delay=90), 55).run(30)
    self.assertEqual(d.camera.vset, 60)
    self.assertEqual(d.names(), [hs.SPEED_DOWN] * 5)
    gaps = [b - a for (a, _), (b, _) in zip(d.presses, d.presses[1:], strict=False)]
    self.assertTrue(all(90 <= g <= frames(hs.SPEED_REACT_WAIT_S) for g in gaps), gaps)

  def test_ignoring_camera_presses_every_react_wait(self):
    d = SpeedDrive(80, SpeedCamera(70, reacts=False), 70).run(10)
    self.assertEqual(d.names(), [hs.SPEED_UP] * hs.SPEED_MAX_IGNORED)  # then it stops for this target
    gaps = [b - a for (a, _), (b, _) in zip(d.presses, d.presses[1:], strict=False)]
    self.assertEqual(set(gaps), {frames(hs.SPEED_REACT_WAIT_S)})

  def test_main_waits_after_a_speed_press(self):
    d = SpeedDrive(80, SpeedCamera(70), 70)
    while not d.presses:
      d.run(0.01)
    speed_frame = d.presses[0][0]
    d.main = False  # the camera MAIN drops right after the +/- press: the MAIN press waits for panda's 1 s
    d.run(3)
    mains = [f for f, b in d.presses if b == hs.MAIN]
    self.assertTrue(mains)
    self.assertGreaterEqual(mains[0] - speed_frame, frames(hs.OTHER_AFTER_SPEED_S))

  def test_copies_stay_three_per_speed_press(self):
    d = SpeedDrive(75, SpeedCamera(70), 70).run(5)
    # kova_hdasync_1201: the button every frame for the press time (copies x 20 ms), panda puts it into the driver frames
    copies = [c for c in d.copies if c[1] != hs.IDLE]  # the release frames after each press carry no button
    self.assertEqual(len(copies), hs.PRESS_COPIES * hs.PRESS_INTERVAL_FRAMES * len(d.presses))


if __name__ == "__main__":
  unittest.main()
