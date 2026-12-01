"""KOVA kova_txfix_1202 (janpoo 12/02 05:16, decision 1 = B): the cluster LCA icons change only after the new value held 1 s.

KOVA: 계기판 차선 변경(LCA) 아이콘은 바뀐 값이 1초 이어질 때만 바뀜(깜빡임 없앰, 1초 늦게 보임)."""
import unittest

from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import LCA_ICON_HOLD_NS, LcaIconHold
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_cluster_1129 import STOCK_MAIN_OFF, Car, car_control

GREEN, WHITE, GRAY = hyundaicanfd.CCNC_LCA_ICON_AVAILABLE, hyundaicanfd.CCNC_LCA_ICON_BLOCKED, hyundaicanfd.CCNC_LCA_ICON_UNSEEN
MS = 1_000_000


class TestLcaIconHold(unittest.TestCase):
  def test_first_value_at_once(self):
    h = LcaIconHold()
    self.assertEqual(h.update(0, (WHITE, GRAY)), (WHITE, GRAY))

  def test_change_after_one_second(self):
    h = LcaIconHold()
    h.update(0, (WHITE, WHITE))
    t = 50 * MS
    while t < 50 * MS + LCA_ICON_HOLD_NS:
      self.assertEqual(h.update(t, (GREEN, WHITE)), (WHITE, WHITE), t)
      t += 50 * MS
    self.assertEqual(h.update(t, (GREEN, WHITE)), (GREEN, WHITE))

  def test_short_flicker_never_shown(self):
    # green for 0.9 s, white for 0.1 s, again and again: the icon stays white
    h = LcaIconHold()
    h.update(0, (WHITE, WHITE))
    t = 0
    for _ in range(10):
      for _ in range(18):
        t += 50 * MS
        self.assertEqual(h.update(t, (GREEN, GREEN)), (WHITE, WHITE))
      for _ in range(2):
        t += 50 * MS
        self.assertEqual(h.update(t, (WHITE, WHITE)), (WHITE, WHITE))

  def test_sides_on_their_own(self):
    h = LcaIconHold()
    h.update(0, (WHITE, WHITE))
    for t in range(100, 600, 100):
      h.update(t * MS, (GREEN, WHITE))
    for t in range(600, 1100, 100):
      h.update(t * MS, (GREEN, GRAY))
    self.assertEqual(h.update(1100 * MS, (GREEN, GRAY)), (GREEN, WHITE))
    for t in range(1200, 1600, 100):
      h.update(t * MS, (GREEN, GRAY))
    self.assertEqual(h.update(1600 * MS, (GREEN, GRAY)), (GREEN, GRAY))

  def test_another_new_value_starts_again(self):
    h = LcaIconHold()
    h.update(0, (WHITE, WHITE))
    for t in range(100, 400, 100):
      self.assertEqual(h.update(t * MS, (GREEN, WHITE)), (WHITE, WHITE))
    for t in range(400, 1400, 100):  # another new value from 0.4 s: its own second
      self.assertEqual(h.update(t * MS, (GRAY, WHITE)), (WHITE, WHITE), t)
    self.assertEqual(h.update(1400 * MS, (GRAY, WHITE)), (GRAY, WHITE))

  def test_gap_or_reset_starts_from_live(self):
    h = LcaIconHold()
    h.update(0, (WHITE, WHITE))
    self.assertEqual(h.update(100 * MS, (GREEN, GREEN)), (WHITE, WHITE))
    self.assertEqual(h.update(100 * MS + hyundaicanfd.LCA_ICON_RESET_NS + 1, (GREEN, GREEN)), (GREEN, GREEN))
    h.reset()
    self.assertEqual(h.update(0, (GRAY, GRAY)), (GRAY, GRAY))


class TestLcaIconHoldCluster(unittest.TestCase):
  """The CCNC_0x161 copy while openpilot steers (carcontroller.py)."""
  def _run(self, car, lanes, seconds):
    out = []
    for _ in range(int(seconds * 1e9 / STEP_NS)):
      copy = car.copy(car_control(True, True, lanes), STOCK_MAIN_OFF)
      if copy is not None:
        out.append((car.i * STEP_NS, copy["LCA_LEFT_ICON"], copy["LCA_RIGHT_ICON"], copy["LANELINE_LEFT"]))
    return out

  def test_icon_and_lane_line_wait_one_second(self):
    # KOVA kova_lfapress2_1202 (janpoo 12/02 07:35): the lane line also waits 1 s now (hyundaicanfd.HOLD_LANE_LINES); before
    # kova_lfapress2_1202 it showed the lane change at once
    car = Car()
    car.step()
    seen = (True, True, False, False)
    left_change = (True, True, True, False)
    first = self._run(car, seen, 1.0)
    self.assertTrue(first)
    self.assertEqual({(left, right) for _, left, right, _ in first}, {(WHITE, WHITE)})
    out = self._run(car, left_change, 1.5)
    start = out[0][0]
    for t, left, right, line in out:
      held = t - start >= LCA_ICON_HOLD_NS
      self.assertEqual(line, hyundaicanfd.CCNC_LANE_LINE_CHANGE if held else hyundaicanfd.CCNC_LANE_LINE_SEEN, t - start)
      self.assertEqual(right, WHITE)
      self.assertEqual(left, GREEN if held else WHITE, t - start)
    self.assertEqual((out[-1][1], out[-1][3]), (GREEN, hyundaicanfd.CCNC_LANE_LINE_CHANGE))

  def test_lane_line_at_once_with_switch_off(self):
    from unittest import mock
    with mock.patch.object(hyundaicanfd, "HOLD_LANE_LINES", False):
      car = Car()
      car.step()
      self._run(car, (True, True, False, False), 1.0)
      out = self._run(car, (True, True, True, False), 0.5)
      self.assertEqual({line for _, _, _, line in out}, {hyundaicanfd.CCNC_LANE_LINE_CHANGE})

  def test_lane_line_short_flicker_never_shown(self):
    # rlog 000007cb: our lane line went unseen for 0.1 to 0.3 s and came back (71 times in 16 min); now it stays
    car = Car()
    car.step()
    self._run(car, (True, True, False, False), 1.0)
    lines = set()
    for _ in range(5):
      lines |= {line for _, _, _, line in self._run(car, (False, True, False, False), 0.3)}
      lines |= {line for _, _, _, line in self._run(car, (True, True, False, False), 0.7)}
    self.assertEqual(lines, {hyundaicanfd.CCNC_LANE_LINE_SEEN})

  def test_no_hold_without_steering(self):
    # without steering the copy keeps the camera LCA icons (stock), and the hold starts again from the live value
    car = Car()
    car.step()
    self._run(car, (True, True, False, False), 0.5)
    copy = car.copy(car_control(False, False, (True, True, True, True)), STOCK_MAIN_OFF)
    self.assertEqual((copy["LCA_LEFT_ICON"], copy["LCA_RIGHT_ICON"]), (0, 0))
    out = self._run(car, (True, True, True, True), 0.2)
    self.assertEqual((out[0][1], out[0][2]), (GREEN, GREEN))


if __name__ == "__main__":
  unittest.main()
