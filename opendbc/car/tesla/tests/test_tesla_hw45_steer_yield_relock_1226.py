#!/usr/bin/env python3
"""KOVA kova_teslaswayfix_1226 가 (장푸님 12/26 11:29:17 글 1586209259060863100 '조향 양보에 대한 조건을 섞어보면', 12:09:59 글
1586219501647560766 '응 넣어줘'): taking the wheel back hands it back only (carcontroller Gen2SteerYield, values.py
GEN2_YIELD_LOCK_QUIET_TIME). At 100 km/h:
(1) +2.5 Nm 0.8 s (a share) then -2.5 Nm: the share goes back to 0 at the hands-off rate within 1.5 s and never below 0 (the sent angle
    neither), then stays 0 while -2.5 Nm goes on (no follow the other way)
(2) the lock: 0 Nm for 0.9 s then -2.5 Nm: still locked (share 0); 0 Nm for 1.1 s then -2.5 Nm: the follow again (share < 0)
(3) the same side again (+, 0.5 s off, +): the follow goes on
(4) a pause, a hold or not steering clears the lock and the side; after a pause the take back share is the new side; below 50 km/h
    (no follow) a push against it does not lock
(5) the filtered torque never above 1.3 Nm: the same 0x488 bytes as without the follow
KOVA kova_teslaswayfix_1226 가: 되잡으면 돌려주기만 시험 — (1) 반대로 잡으면 몫이 손 뗀 때 빠르기로 0 까지만(1.5 s 안·0 밑 0), 그 뒤 안 따라감
(2) 1.3 Nm 밑 0.9 s 면 아직 잠금, 1.1 s 면 다시 따라감 (3) 같은 쪽 다시 = 따라감 (4) 쉼·붙듦·꺼짐 = 지움, 쉼 뒤 몫이 새 쪽, 50 km 밑 잠금 0
(5) 1.3 Nm 밑 바이트 같음."""
import math
import unittest

from opendbc.car.tesla.carcontroller import GEN2_YIELD_RETURN_RATE
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import RESUME_UPDATES
from opendbc.car.tesla.tests.test_tesla_hw45_steer_yield_1224 import Car, control_type, epas, frame_limit
from opendbc.car.tesla.values import GEN2_YIELD_LOCK_QUIET_TIME, GEN2_YIELD_RETURN_MIN_RATE, GEN2_YIELD_RETURN_TIME, GEN2_YIELD_START_TORQUE

DT = 0.01
KPH = 100.0
RETURN_UPDATES = round(GEN2_YIELD_RETURN_TIME / DT)


def start(kph=KPH):
  c = Car(kph)
  for _ in range(20):
    c.step(epas(0.0))
  return c


def hold(c, torque, n, hol=2):
  """n steps with the driver torque, the wheel where the request is: the rows (carState, steer_pause, 0x488, apply angle, share)"""
  return [c.step(epas(torque, angle=c.h.CI.CC.apply_angle_last, hol=hol)) for _ in range(n)]


def followed_then_taken_back():
  c = start()
  rows = hold(c, 2.5, 80)
  return c, rows[-1][4], hold(c, -2.5, RETURN_UPDATES)


class TestTakenBack(unittest.TestCase):
  def test_1_back_to_zero_only(self):
    c, s0, rows = followed_then_taken_back()
    self.assertGreater(s0, 1.0)
    y = c.h.CI.CC.gen2_yield
    self.assertTrue(y.locked)
    shares = [s0] + [r[4] for r in rows]
    self.assertTrue(all(s >= 0.0 for s in shares))  # never past 0 the other way
    self.assertEqual(shares[-1], 0.0)  # 0 within 1.5 s
    for a, b in zip(shares, shares[1:], strict=False):
      self.assertLessEqual(b, a + 1e-9)  # no new follow
      self.assertLessEqual(a - b, (GEN2_YIELD_RETURN_RATE * a + GEN2_YIELD_RETURN_MIN_RATE) * DT + 1e-9)  # not above the hands-off rate
    top = GEN2_YIELD_RETURN_RATE * s0 + GEN2_YIELD_RETURN_MIN_RATE  # at first: the hands-off rate at the share (100 km/h, the cap: 6.6 deg/s)
    self.assertLessEqual(max(a - b for a, b in zip(shares, shares[1:], strict=False)) / DT, top + 1e-6)
    sent = [r[3] for r in rows if r[2] is not None]
    self.assertTrue(all(control_type(r[2]) == 1 for r in rows if r[2] is not None))
    self.assertTrue(all(a >= 0.0 for a in sent))  # the sent angle neither
    self.assertTrue(all(abs(b - a) <= frame_limit(KPH) + 1e-6 for a, b in zip(sent, sent[1:], strict=False)))
    more = hold(c, -2.5, 100)  # still against: no follow the other way
    self.assertTrue(all(r[4] == 0.0 for r in more))

  def test_2_the_lock_and_the_quiet_time(self):
    quiet = round(GEN2_YIELD_LOCK_QUIET_TIME / DT)
    c, _, _ = followed_then_taken_back()
    hold(c, 0.0, quiet - 10)  # 0.9 s with the hands off
    self.assertTrue(c.h.CI.CC.gen2_yield.locked)
    rows = hold(c, -2.5, 60)
    self.assertTrue(all(r[4] == 0.0 for r in rows))  # still locked
    hold(c, 0.0, quiet + 10)  # 1.1 s
    y = c.h.CI.CC.gen2_yield
    self.assertFalse(y.locked)
    self.assertEqual(y.side, 0.0)
    rows = hold(c, -2.5, 60)
    self.assertLess(rows[-1][4], -0.5)  # the follow again


class TestSameSide(unittest.TestCase):
  def test_3_same_side_again(self):
    c = start()
    s1 = hold(c, 2.5, 50)[-1][4]
    s2 = hold(c, 0.0, 50)[-1][4]
    s3 = hold(c, 2.5, 50)[-1][4]
    self.assertGreater(s1, 0.5)
    self.assertLess(s2, s1)
    self.assertGreater(s3, s2 + 0.3)
    self.assertFalse(c.h.CI.CC.gen2_yield.locked)


def pause(c, gap, hold_bit=False):
  for _ in range(10):
    c.step(epas(2.7, angle=gap, hol=3, eac=0, err=3), hold=hold_bit)
  for _ in range(RESUME_UPDATES - 1):
    c.step(epas(0.0, angle=gap), hold=hold_bit)


class TestClear(unittest.TestCase):
  def test_4_pause_hold_and_off_clear(self):
    for hold_bit in (False, True):
      with self.subTest(hold=hold_bit):
        c, _, _ = followed_then_taken_back()
        self.assertTrue(c.h.CI.CC.gen2_yield.locked)
        pause(c, 6.0, hold_bit)
        y = c.h.CI.CC.gen2_yield
        self.assertFalse(y.locked)
        self.assertEqual(y.side, 0.0)
        r = c.step(epas(0.0, angle=6.0))
        self.assertFalse(r[1])  # the pause is over
        self.assertGreater(r[4], 5.0)  # the take back from the measured angle
        self.assertEqual(y.side, 1.0)  # its side is the new one
        hold(c, -2.5, 20)
        self.assertTrue(y.locked)  # against it: locked
    c, _, _ = followed_then_taken_back()
    c.step(epas(0.0), lat_active=False)
    y = c.h.CI.CC.gen2_yield
    self.assertFalse(y.locked)
    self.assertEqual(y.side, 0.0)
    self.assertEqual(y.share, 0.0)

  def test_4b_no_lock_below_50(self):
    c = start(40.0)
    pause(c, 6.0)
    r = c.step(epas(0.0, angle=6.0))
    self.assertGreater(r[4], 5.0)
    rows = hold(c, -2.5, 50)
    self.assertFalse(c.h.CI.CC.gen2_yield.locked)  # no follow here, so no lock either
    self.assertTrue(all(b <= a + 1e-9 for a, b in zip([r[4]] + [x[4] for x in rows], [x[4] for x in rows], strict=False)))


class TestNoTouch(unittest.TestCase):
  def test_5_same_bytes_below_the_start(self):
    for kph in (60.0, 100.0, 130.0):
      with self.subTest(kph=kph):
        new, old = Car(kph), Car(kph, yield_on=False)
        top = 0.0
        for i in range(800):
          tq = 0.9 * math.sin(i / 17.0) + (1.8 if i % 89 in (40, 41) else 0.0) - (1.8 if i % 89 in (80, 81) else 0.0)
          d = 3.0 * math.sin(i / 90.0)
          rn, ro = new.step(epas(tq, angle=d), d), old.step(epas(tq, angle=d), d)
          top = max(top, abs(new.h.CI.CC.gen2_yield.torque_f))
          self.assertEqual(rn[2], ro[2])
          self.assertEqual(rn[3], ro[3])
          self.assertEqual(rn[4], 0.0)
        self.assertLessEqual(top, GEN2_YIELD_START_TORQUE)
        self.assertFalse(new.h.CI.CC.gen2_yield.locked)


if __name__ == "__main__":
  unittest.main()
