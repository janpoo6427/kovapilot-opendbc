#!/usr/bin/env python3
"""KOVA kova_teslayield_1224 (장푸님 12/24 20:30:40 글 1585620724679184606 '툭 넘어가', 20:36:44 글 1585622252810928149 'A 해서
시험해보고 알려줘', 21:56:08 글 1585642234206887969 '1. A1 2.A'): the Tesla Gen2 layout with the pause bit hands the wheel over
(carcontroller Gen2SteerYield, values.py GEN2_YIELD_*).
(a) no touch (|torque| below the start torque): the same 0x488 bytes as the controller without the yield (the 599d4e58b lines)
(b) torque up and down: the driver share is continuous (ANGLE all the way, every frame within the limit, no sign flip); A1: no
    follow below 50 km/h, faded in up to 60 km/h
(c) let go: 95 % back within GEN2_YIELD_RETURN_TIME without a jump, then exactly 0 and the same bytes as without the yield again
(d) pause then take back: the first ANGLE frame at the measured angle, 95 % within GEN2_YIELD_RETURN_TIME, never ahead of the old
    300 deg/s^2 take back, the largest rate in 0.3 s below it
(e) other Teslas and the bit off: no yield; the HW4.5 and the Model Y L with the bit: the yield
(f) closed loop model [model]: an EPS angle servo (4 Hz, 0.3 deg/Nm give) and the driver's arm (spring 0.6 Nm/deg) through the CAN
    harness, the EPS letting go by itself at the hands-on level 3 (filtered torque 2.6 Nm, 2.4 too): the old vs the new controller —
    driver torque, pauses, the jump after a release, the take back rate and the shake (torque sign changes per s, 3-8 Hz)
KOVA kova_teslayield_1224: 테슬라 Gen2+쉼 비트 핸들 넘겨주기 시험 — (a) 손 안 댐 = 0x488 바이트 같음 (b) 힘 오르내림 = 몫 이어짐·A1 시속
(c) 손 풂 = 1.5 s 안 95 %·튐 0·그 뒤 0 (d) 쉼 뒤 = 잰 각에서·1.5 s 안 95 %·옛 되잡기보다 안 빠름 (e) 다른 테슬라·비트 끔 = 없음
(f) 닫힌 고리 모형 = 지금 대 새(손 힘·놓임·툭·다시 잡기·떨림)."""
import math
import unittest

import numpy as np

from opendbc.car import structs
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_kova_modelyl_1218 import YL, params as yl_params
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR, PAUSE, RESUME_UPDATES, Drive, hw45_CP
from opendbc.car.tesla.values import CAR, CarControllerParams, GEN2_YIELD_GAIN, GEN2_YIELD_RETURN_TIME, GEN2_YIELD_START_TORQUE
from opendbc.car.vehicle_model import VehicleModel

VM = VehicleModel(get_gen2_safety_CP())
DT = 0.01
RETURN_UPDATES = round(GEN2_YIELD_RETURN_TIME / DT)


def frame_limit(kph):
  return min(get_max_angle_delta_vm(max(kph / 3.6, 1), VM, CarControllerParams), CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)


def epas(torque, angle=0.0, hol=0, eac=1, err=0):
  """EPAS3S_sysStatus for carState.steeringTorque = torque and carState.steeringAngleDeg = angle (carstate: both the negative)"""
  return dict(CLEAR, EPAS3S_torsionBarTorque=-torque, EPAS3S_internalSAS=-angle, EPAS3S_handsOnLevel=hol, EPAS3S_eacStatus=eac,
              EPAS3S_eacErrorCode=err)


class Car(Drive):
  def __init__(self, kph, yield_on=True, CP=None):
    super().__init__(CP, kph)
    if not yield_on:
      self.h.CI.CC.gen2_yield = None  # the lines without the yield (599d4e58b)

  def step(self, ep, desired=0.0, lat_active=True, hold=False):
    """one car update and controller step: (carState, steer_pause, our 0x488 bytes or None, apply angle, driver share)"""
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.kovaSteerHold = hold
    CC.actuators.steeringAngleDeg = desired
    CS = self.h.belt(1, 1, self.values(ep))
    _, sends = self.h.CI.apply(CC.as_reader(), self.h.t)
    msg = [bytes(dat) for addr, dat, _ in sends if addr == 0x488]
    y = self.h.CI.CC.gen2_yield
    return CS, self.h.CI.CS.steer_pause, (msg[0] if msg else None), self.h.CI.CC.apply_angle_last, (y.share if y is not None else 0.0)


def control_type(msg):
  return msg[2] >> 5


class TestNoTouch(unittest.TestCase):
  def test_a_same_bytes_below_the_start_torque(self):
    for kph in (20.0, 55.0, 100.0):
      with self.subTest(kph=kph):
        new, old = Car(kph), Car(kph, yield_on=False)
        for i in range(600):
          tq = (GEN2_YIELD_START_TORQUE - 0.05) * math.sin(i / 37.0)
          d = 3.0 * math.sin(i / 90.0)
          rn, ro = new.step(epas(tq, angle=d), d), old.step(epas(tq, angle=d), d)
          self.assertEqual(rn[2], ro[2])  # the same 0x488 bytes
          self.assertEqual(rn[3], ro[3])
          self.assertEqual(rn[4], 0.0)


def push(kph, peak=2.3, n=300):
  """0 -> peak -> 0 Nm over n updates (hands-on level 2, no pause), the wheel where the request is"""
  c = Car(kph)
  for _ in range(20):
    c.step(epas(0.0))
  return [c.step(epas(peak * math.sin(math.pi * i / n), angle=c.h.CI.CC.apply_angle_last, hol=2)) for i in range(n)]


class TestFollow(unittest.TestCase):
  def test_b_up_and_down_is_continuous(self):
    for kph in (65.0, 100.0):
      with self.subTest(kph=kph):
        rows = push(kph)
        sent = [r for r in rows if r[2] is not None]
        self.assertTrue(all(control_type(r[2]) == 1 for r in sent))  # ANGLE all the way
        lim = frame_limit(kph)
        self.assertTrue(all(abs(b[3] - a[3]) <= lim + 1e-6 for a, b in zip(sent, sent[1:], strict=False)))
        shares = [r[4] for r in rows]
        self.assertTrue(all(s >= 0.0 for s in shares))  # toward the driver only (no sign flip)
        self.assertGreater(max(shares), 1.0)
        # no jump in the share: one follow step up, or down to what was sent where the limits cut it (65 km/h: the lateral accel angle)
        step = GEN2_YIELD_GAIN * (2.3 - GEN2_YIELD_START_TORQUE) * DT
        self.assertTrue(all(b - a <= step + 1e-6 for a, b in zip(shares, shares[1:], strict=False)))
        self.assertTrue(all(a - b <= step + lim + 1e-6 for a, b in zip(shares, shares[1:], strict=False)))

  def test_b_a1_speeds(self):
    top = {kph: max(r[4] for r in push(kph)) for kph in (30.0, 49.0, 55.0, 65.0)}
    self.assertEqual(top[30.0], 0.0)
    self.assertEqual(top[49.0], 0.0)
    self.assertGreater(top[55.0], 0.0)
    self.assertGreater(top[65.0], top[55.0])


class TestReturn(unittest.TestCase):
  def test_c_back_within_the_return_time(self):
    for kph in (65.0, 100.0):
      with self.subTest(kph=kph):
        new, old = Car(kph), Car(kph, yield_on=False)
        for _ in range(20):
          new.step(epas(0.0))
          old.step(epas(0.0))
        for _ in range(150):
          ep = epas(2.2, angle=new.h.CI.CC.apply_angle_last, hol=2)
          new.step(ep)
          old.step(ep)
        s0 = new.h.CI.CC.gen2_yield.share
        self.assertGreater(s0, 1.0)
        rows = [new.step(epas(0.0)) for _ in range(RETURN_UPDATES)]
        for _ in range(RETURN_UPDATES):
          old.step(epas(0.0))
        self.assertLessEqual(rows[-1][4], 0.05 * s0)  # 95 % back within the return time
        sent = [r[3] for r in rows if r[2] is not None]
        top = int(np.argmax(sent))
        self.assertLessEqual(top, 5)  # still following for the filter time only
        self.assertTrue(all(0.0 <= b <= a + 1e-9 for a, b in zip(sent[top:], sent[top + 1:], strict=False)))  # no jump or overshoot
        # then exactly 0, and the frames are the ones without the yield again
        more = [(new.step(epas(0.0)), old.step(epas(0.0))) for _ in range(200)]
        zero = next(i for i, (rn, _) in enumerate(more) if rn[4] == 0.0)
        self.assertLess(zero, 100)
        tail = [(rn[2], ro[2]) for rn, ro in more[zero + 10:] if rn[2] is not None]
        self.assertGreater(len(tail), 10)
        self.assertTrue(all(a == b for a, b in tail))


def take_back(kph, gap, yield_on, hold=False):
  """the driver holds the wheel at gap deg (the model at 0) into a pause (hands-on level 3), lets go: the frames after the pause"""
  c = Car(kph, yield_on)
  for _ in range(10):
    c.step(epas(0.0))
  for _ in range(10):
    c.step(epas(2.7, angle=gap, hol=3, eac=0, err=3), hold=hold)
  for _ in range(RESUME_UPDATES - 1):
    c.step(epas(0.0, angle=gap), hold=hold)
  return [c.step(epas(0.0, angle=gap)) for _ in range(RETURN_UPDATES)]


class TestTakeBack(unittest.TestCase):
  def test_d_from_the_measured_angle(self):
    # the gaps of the 12/24 logs at those speeds (1차본 1(d): 0-30 km/h median 28-32 deg, 30-60 up to 7 deg, 60+ up to 4.6 deg)
    for kph, gap in ((20.0, 20.0), (60.0, 8.0), (100.0, 4.0)):
      for hold in (False, True):
        with self.subTest(kph=kph, hold=hold):
          new, old = take_back(kph, gap, True, hold), take_back(kph, gap, False, hold)
          self.assertFalse(new[0][1])  # the pause is over
          sn = [r[3] for r in new if r[2] is not None]
          so = [r[3] for r in old if r[2] is not None]
          self.assertTrue(all(control_type(r[2]) == 1 for r in new if r[2] is not None))
          lim = frame_limit(kph)
          self.assertLessEqual(abs(sn[0] - gap), lim + 1e-6)  # the first ANGLE frame at the measured angle
          self.assertTrue(all(0.0 <= a <= gap + 1e-6 for a in sn))  # no overshoot or sign flip
          self.assertLessEqual(sn[-1], 0.05 * gap)  # 95 % within the take back time
          self.assertTrue(all(a >= b - 1e-6 for a, b in zip(sn, so, strict=True)))  # never ahead of the old take back
          rate = [abs(b - a) / 0.02 for a, b in zip([gap] + sn, sn, strict=False)]
          rate_old = [abs(b - a) / 0.02 for a, b in zip([gap] + so, so, strict=False)]
          self.assertLess(max(rate[:15]), max(rate_old[:15]))  # the largest rate in 0.3 s below the old one
          self.assertLessEqual(max(rate), max(rate_old) + 1e-6)


class TestOtherCars(unittest.TestCase):
  def test_e_no_yield_without_the_bit(self):
    for car in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      for alpha_long in (False, True):
        with self.subTest(car=car, alpha_long=alpha_long):
          self.assertIsNone(CarInterface(get_params(car, gen1_fingerprint(), alpha_long)).CC.gen2_yield)
    CP = hw45_CP()
    CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
    self.assertIsNone(CarInterface(CP).CC.gen2_yield)
    for alpha_long in (False, True):
      self.assertIsNotNone(CarInterface(hw45_CP(alpha_long)).CC.gen2_yield)
      self.assertIsNotNone(CarInterface(yl_params(YL, alpha_long=alpha_long)).CC.gen2_yield)


# ---- (f) closed loop model [model] — 1차본 6절 (s/model2.py) numbers, the real controllers through the CAN harness
W_EPS, Z_EPS, C_EPS, T_FREE = 2 * math.pi * 4.0, 0.9, 0.30, 0.10  # EPS servo (rad/s, damping), give (deg/Nm, 1(b)), free wheel (s)
K_ARM, B_ARM = 0.60, 0.004  # Nm/deg, Nm s/deg: the driver's arm (1(a): a 2.9 Nm release moved 4.3 deg in 0.3 s at high speed)


def smooth(x):
  x = min(max(x, 0.0), 1.0)
  return x * x * (3 - 2 * x)


def lane_change(amp):
  """the driver turns amp deg in 1 s, holds 1.5 s, back in 1 s, hands off at 5.5 s (the model at 0)"""
  return lambda t: (amp * (smooth(t - 1.0) - smooth(t - 3.5)), 0.5 <= t < 5.5)


def push_release(amp):
  """the driver turns amp deg in 1 s and holds it, hands off at 3 s (the wheel stays): the take back and the return"""
  return lambda t: (amp * smooth(t - 1.0), 0.5 <= t < 3.0)


SCENES = {("lane_change", 100.0, 4.0): lane_change(4.0), ("lane_change", 100.0, 8.0): lane_change(8.0),
          ("lane_change", 85.0, 10.0): lane_change(10.0), ("lane_change", 60.0, 8.0): lane_change(8.0),
          ("lane_change", 30.0, 20.0): lane_change(20.0), ("lane_change", 10.0, 45.0): lane_change(45.0),
          ("push_release", 100.0, 4.0): push_release(4.0), ("push_release", 60.0, 8.0): push_release(8.0),
          ("push_release", 30.0, 20.0): push_release(20.0)}


def closed_loop(kph, scene, yield_on, hol3=2.6, T=9.0):
  c = Car(kph, yield_on)
  m = mdot = tau = tau_hol = 0.0
  level3, avail_at, angle_cmd = False, 0.0, False
  rows = []
  for i in range(round(T / DT)):
    t = i * DT
    theta, hands = scene(t)
    hol = 3 if level3 else (2 if abs(tau_hol) >= 2.0 else (1 if abs(tau_hol) >= 0.8 else 0))
    inhibited = level3 or t < avail_at
    _, paused, msg, o, _ = c.step(epas(tau, angle=m, hol=hol, eac=0 if inhibited else 1, err=3 if inhibited else 0))
    if msg is not None:
      angle_cmd = control_type(msg) == 1
    if angle_cmd and not inhibited:  # the EPS steers to our angle, giving a little to the driver
      mdot += (W_EPS ** 2 * (o + C_EPS * tau - m) - 2 * Z_EPS * W_EPS * mdot) * DT
    elif hands:  # let go (NONE or by itself): the arm turns the wheel
      mdot = (theta - m) / T_FREE
    else:
      mdot *= 0.97
    m += mdot * DT
    tau = min(max(K_ARM * (theta - m) - B_ARM * mdot, -8.0), 8.0) if hands else 0.0
    tau_hol += (tau - tau_hol) * DT / 0.15
    if abs(tau_hol) >= hol3:
      level3 = True
    elif level3 and abs(tau_hol) < 2.2:
      level3, avail_at = False, t + 0.3
    rows.append((m, o, tau, float(paused)))
  return np.array(rows)


def metrics(R):
  m, o, tau, pause = R[:, 0], R[:, 1], R[:, 2], R[:, 3]
  on = np.nonzero((pause[1:] > 0.5) & (pause[:-1] < 0.5))[0] + 1
  off = np.nonzero((pause[1:] < 0.5) & (pause[:-1] > 0.5))[0] + 1
  jump = max((abs(m[min(i + 30, len(m) - 1)] - m[i]) for i in on), default=0.0)
  take_back = max((float(np.max(np.abs(np.diff(o[i:i + 31:2])))) / (2 * DT) for i in off if i + 4 < len(o)), default=0.0)
  sgn = np.sign(tau[np.abs(tau) > 0.05])
  flips = int(np.sum(sgn[1:] != sgn[:-1])) if len(sgn) > 1 else 0
  x = tau - np.convolve(tau, np.ones(41) / 41, mode="same")
  f = np.fft.rfftfreq(len(x), DT)
  X = np.fft.rfft(x)
  osc = float(np.sqrt(2 * np.sum(np.abs(X[(f >= 3) & (f <= 8)]) ** 2)) / len(x))
  return {"tau_max": float(np.max(np.abs(tau))), "pauses": int(len(on)), "jump": float(jump), "take_back": take_back,
          "flips": flips / (len(tau) * DT), "osc": osc}


def compare(hol3=2.6):
  out = {}
  for (name, kph, amp), scene in SCENES.items():
    out[(name, kph, amp)] = (metrics(closed_loop(kph, scene, False, hol3)), metrics(closed_loop(kph, scene, True, hol3)))
  return out


class TestClosedLoopModel(unittest.TestCase):
  def test_f_new_not_worse(self):
    for hol3 in (2.6, 2.4):
      for key, (b, n) in compare(hol3).items():
        with self.subTest(scene=key, hol3=hol3):
          self.assertLessEqual(n["tau_max"], b["tau_max"] + 0.05)
          self.assertLessEqual(n["pauses"], b["pauses"])
          self.assertLessEqual(n["jump"], b["jump"] + 0.2)
          self.assertLessEqual(n["take_back"], b["take_back"] + 0.5)
          # the shake (NOTE 21:59 (다)): not (N - B > 0.01 and N > 1.2 B) for the 3-8 Hz strength, sign changes not 0.5/s above
          self.assertFalse(n["osc"] - b["osc"] > 0.01 and n["osc"] > 1.2 * b["osc"])
          self.assertLessEqual(n["flips"], b["flips"] + 0.5)


if __name__ == "__main__":
  unittest.main()
