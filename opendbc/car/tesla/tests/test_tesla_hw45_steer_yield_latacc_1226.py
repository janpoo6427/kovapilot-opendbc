#!/usr/bin/env python3
"""KOVA kova_teslaswayfix_1226 (장푸님 12/26 10:55:37 글 1586200785501421729 '조향 도움 중 운전자 개입이 겹쳐 좌우로 심하게 흔들림',
11:43:48 글 1586212911603392703 'A로 해보자'): the Gen2 follow (carcontroller Gen2SteerYield) by the lateral motion it makes —
values.py GEN2_YIELD_LAT_JERK (the follow rate per Nm above the start torque) and GEN2_YIELD_LAT_ACCEL_MAX (the cap while the torque
grows the share), with the vehicle model of the angle limits.
(1) the numbers at 60/100/130 km/h: the rate and the cap = the analysis (kova_teslasway_1226 RESULT 4·5절) within 5 %
(2) 60/100/130 km/h, 2 and 3 Nm for 0.5 s and 2 s: |share| <= the cap, its lateral accel <= 0.6 m/s^2, one step up <= the rate x (a - 1.3) x DT
(3) the filtered torque never above 1.3 Nm: the same 0x488 bytes as without the follow (60/100/130 km/h)
(4) a pause at 100 km/h holding 8 deg, then letting go: the first ANGLE frame at the measured angle, the share not cut to the cap,
    95 % back within 1.5 s; pushing the same way above the cap after it: the share does not grow and is not cut
(5) below 50 km/h no follow, 55 km/h below 65 km/h
(6) the speed rising (the cap falling) while the share is at the cap: not cut, every sent frame within the frame limit
(7) other Teslas and the bit off: no follow; the HW4.5 and the Model Y L: the follow with the controller's vehicle model
KOVA kova_teslaswayfix_1226: 테슬라 Gen2 따라감 옆 가속 기준 시험 — (1) 빠르기·상한 = 분석 ±5 % (2) 몫 ≤ 상한·옆 가속 ≤ 0.6·한 걸음 ≤ 빠르기
(3) 거른 힘 1.3 Nm 안 넘으면 바이트 같음 (4) 쉼 뒤 되잡기 = 잰 각·상한으로 안 자름·1.5 s 95 % (5) 50 km 밑 0·55 < 65
(6) 시속이 올라 상한이 줄어도 안 자름 (7) 다른 차·비트 끔 = 없음."""
import math
import unittest

from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_kova_modelyl_1218 import YL, params as yl_params
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import PAUSE, RESUME_UPDATES, hw45_CP
from opendbc.car.tesla.tests.test_tesla_hw45_steer_yield_1224 import Car, control_type, epas, frame_limit
from opendbc.car.tesla.values import (CAR, GEN2_YIELD_GAIN, GEN2_YIELD_LAT_ACCEL_MAX, GEN2_YIELD_LAT_JERK, GEN2_YIELD_RETURN_TIME,
                                      GEN2_YIELD_SPEED_BP, GEN2_YIELD_START_TORQUE)
from opendbc.car.vehicle_model import VehicleModel

VM = VehicleModel(get_gen2_safety_CP())
DT = 0.01
RETURN_UPDATES = round(GEN2_YIELD_RETURN_TIME / DT)
# the analysis numbers (kova_teslasway_1226 RESULT 4·5절, its caps x 0.6 / 0.5 for the 0.6 cap): km/h -> (the rate in deg/s per Nm, the cap in deg)
ANALYSIS = {60.0: (9.7, 5.9), 100.0: (4.3, 2.6), 130.0: (3.1, 1.9)}


def fade(v):
  return min(max((v - GEN2_YIELD_SPEED_BP[0]) / (GEN2_YIELD_SPEED_BP[1] - GEN2_YIELD_SPEED_BP[0]), 0.0), 1.0)


def lat_angle(lat, v):
  v = max(v, 1.0)
  return math.degrees(VM.get_steer_from_curvature(lat / v ** 2, v, 0))


def rate(v):
  return min(GEN2_YIELD_GAIN, lat_angle(GEN2_YIELD_LAT_JERK, v))


def cap(v):
  return lat_angle(GEN2_YIELD_LAT_ACCEL_MAX, v) * fade(v)


def lat_accel(share, v):
  return abs(VM.calc_curvature(math.radians(share), v, 0)) * v ** 2


def hold(c, torque, n):
  """n steps with the driver torque, the wheel where the request is (hands-on level 2): (row, filtered torque, vEgoRaw) each"""
  out = []
  for _ in range(n):
    r = c.step(epas(torque, angle=c.h.CI.CC.apply_angle_last, hol=2))
    out.append((r, c.h.CI.CC.gen2_yield.torque_f, r[0].vEgoRaw))
  return out


def start(kph):
  c = Car(kph)
  for _ in range(20):
    c.step(epas(0.0))
  return c


class TestNumbers(unittest.TestCase):
  def test_1_rate_and_cap_like_the_analysis(self):
    for CP in (hw45_CP(), yl_params(YL)):
      CC = CarInterface(CP).CC
      self.assertIs(CC.gen2_yield.VM, CC.VM)  # the vehicle model of the angle limits
      for kph, (r_a, c_a) in ANALYSIS.items():
        with self.subTest(car=CP.carFingerprint, kph=kph):
          v = kph / 3.6
          r = min(GEN2_YIELD_GAIN, CC.gen2_yield.lat_angle(GEN2_YIELD_LAT_JERK, v))
          c = CC.gen2_yield.lat_angle(GEN2_YIELD_LAT_ACCEL_MAX, v)
          self.assertLessEqual(abs(r - r_a), 0.05 * r_a)
          self.assertLessEqual(abs(c - c_a), 0.05 * c_a)
          self.assertAlmostEqual(r, rate(v), places=9)
          self.assertAlmostEqual(c, cap(v), places=9)
          self.assertAlmostEqual(lat_accel(c, v), GEN2_YIELD_LAT_ACCEL_MAX, places=6)


class TestCap(unittest.TestCase):
  def test_2_share_within_the_cap_and_the_rate(self):
    for kph in (60.0, 100.0, 130.0):
      for torque in (2.0, 3.0, -3.0):
        for seconds in (0.5, 2.0):
          with self.subTest(kph=kph, torque=torque, seconds=seconds):
            c = start(kph)
            rows = hold(c, torque, round(seconds / DT))
            shares = [0.0] + [r[0][4] for r in rows]
            lim = frame_limit(kph)
            sent = [r[0][3] for r in rows if r[0][2] is not None]
            self.assertTrue(all(control_type(r[0][2]) == 1 for r in rows if r[0][2] is not None))
            self.assertTrue(all(abs(b - a) <= lim + 1e-6 for a, b in zip(sent, sent[1:], strict=False)))
            for (_r, tf, v), a, b in zip(rows, shares[:-1], shares[1:], strict=True):
              self.assertGreaterEqual(b * torque, 0.0)  # toward the driver only
              self.assertLessEqual(abs(b), cap(v) + 1e-6)
              self.assertLessEqual(lat_accel(b, v), GEN2_YIELD_LAT_ACCEL_MAX + 1e-6)
              grow = rate(v) * max(abs(tf) - GEN2_YIELD_START_TORQUE, 0.0) * fade(v) * DT
              self.assertLessEqual(abs(b) - abs(a), grow + 1e-9)
            if seconds == 2.0:
              self.assertGreaterEqual(abs(shares[-1]), cap(rows[-1][2]) - 1e-6)  # it reaches the cap and stays


class TestNoTouch(unittest.TestCase):
  def test_3_same_bytes_while_the_filtered_torque_is_below_the_start(self):
    for kph in (60.0, 100.0, 130.0):
      with self.subTest(kph=kph):
        new, old = Car(kph), Car(kph, yield_on=False)
        raw_top = filt_top = 0.0
        for i in range(800):
          tq = 0.9 * math.sin(i / 23.0) + (1.8 if i % 97 in (50, 51) else 0.0)  # short pushes above 1.3 Nm, filtered below
          d = 3.0 * math.sin(i / 90.0)
          rn, ro = new.step(epas(tq, angle=d), d), old.step(epas(tq, angle=d), d)
          raw_top, filt_top = max(raw_top, abs(tq)), max(filt_top, abs(new.h.CI.CC.gen2_yield.torque_f))
          self.assertEqual(rn[2], ro[2])  # the same 0x488 bytes
          self.assertEqual(rn[3], ro[3])
          self.assertEqual(rn[4], 0.0)
        self.assertGreater(raw_top, GEN2_YIELD_START_TORQUE)
        self.assertLessEqual(filt_top, GEN2_YIELD_START_TORQUE)


def pause_and_let_go(kph, gap, hold_bit=False):
  """the driver holds the wheel at gap deg (the model at 0) into a pause (hands-on level 3), then lets go with the wheel there"""
  c = Car(kph)
  for _ in range(10):
    c.step(epas(0.0))
  for _ in range(10):
    c.step(epas(2.7, angle=gap, hol=3, eac=0, err=3), hold=hold_bit)
  for _ in range(RESUME_UPDATES - 1):
    c.step(epas(0.0, angle=gap), hold=hold_bit)
  return c


class TestTakeBack(unittest.TestCase):
  def test_4_after_a_pause_not_cut_to_the_cap(self):
    kph, gap = 100.0, 8.0
    for hold_bit in (False, True):
      with self.subTest(hold=hold_bit):
        c = pause_and_let_go(kph, gap, hold_bit)
        rows = [c.step(epas(0.0, angle=gap)) for _ in range(RETURN_UPDATES)]
        self.assertFalse(rows[0][1])  # the pause is over
        sent = [r[3] for r in rows if r[2] is not None]
        self.assertTrue(all(control_type(r[2]) == 1 for r in rows if r[2] is not None))
        self.assertLessEqual(abs(sent[0] - gap), frame_limit(kph) + 1e-6)  # the first ANGLE frame at the measured angle
        self.assertGreater(rows[0][4], cap(kph / 3.6) + 4.0)  # the share is the measured one, not cut to the cap (2.6 deg)
        self.assertTrue(all(0.0 <= b <= a + 1e-9 for a, b in zip(sent, sent[1:], strict=False)))  # no jump, overshoot or sign flip
        self.assertLessEqual(sent[-1], 0.05 * gap)  # 95 % within the return time

  def test_4b_pushing_the_same_way_above_the_cap(self):
    kph, gap = 100.0, 8.0
    c = pause_and_let_go(kph, gap)
    for _ in range(5):  # taking back (the rate still growing)
      c.step(epas(0.0, angle=gap))
    s0 = c.h.CI.CC.gen2_yield.share
    self.assertGreater(s0, cap(kph / 3.6) + 3.0)
    rows = hold(c, 2.5, 50)
    shares = [s0] + [r[0][4] for r in rows]
    self.assertTrue(all(b <= a + 1e-9 for a, b in zip(shares, shares[1:], strict=False)))  # no growth above the cap
    self.assertGreater(min(shares), cap(kph / 3.6) + 3.0)  # and not cut to it (no jump)


class TestSpeeds(unittest.TestCase):
  def test_5_below_50_none_55_below_65(self):
    top = {kph: max(abs(r[0][4]) for r in hold(start(kph), 2.5, 200)) for kph in (30.0, 49.0, 55.0, 65.0)}
    self.assertEqual(top[30.0], 0.0)
    self.assertEqual(top[49.0], 0.0)
    self.assertGreater(top[55.0], 0.0)
    self.assertLess(top[55.0], top[65.0])

  def test_6_speed_rising_does_not_cut(self):
    c = start(70.0)
    rows = hold(c, 2.5, 100)
    s0 = rows[-1][0][4]
    self.assertAlmostEqual(s0, cap(rows[-1][2]), places=6)  # at the cap at 70 km/h
    out = []
    for i in range(300):  # 70 -> 130 km/h in 3 s, the torque on
      c.kph = 70.0 + 0.2 * (i + 1)
      out += hold(c, 2.5, 1)
    shares = [s0] + [r[0][4] for r in out]
    self.assertTrue(all(b >= a - 1e-9 for a, b in zip(shares, shares[1:], strict=False)))  # not cut while the cap falls
    self.assertGreater(shares[-1], cap(out[-1][2]) + 1.0)
    prev = rows[-1][0][3]
    for r, _, v in out:
      if r[2] is not None:
        self.assertLessEqual(abs(r[3] - prev), frame_limit(v * 3.6) + 1e-6)
        prev = r[3]


class TestOtherCars(unittest.TestCase):
  def test_7_no_follow_without_the_bit(self):
    for car in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      for alpha_long in (False, True):
        with self.subTest(car=car, alpha_long=alpha_long):
          self.assertIsNone(CarInterface(get_params(car, gen1_fingerprint(), alpha_long)).CC.gen2_yield)
    CP = hw45_CP()
    CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
    self.assertIsNone(CarInterface(CP).CC.gen2_yield)
    for alpha_long in (False, True):
      for CP in (hw45_CP(alpha_long), yl_params(YL, alpha_long=alpha_long)):
        CC = CarInterface(CP).CC
        self.assertIsNotNone(CC.gen2_yield)
        self.assertIs(CC.gen2_yield.VM, CC.VM)


if __name__ == "__main__":
  unittest.main()
