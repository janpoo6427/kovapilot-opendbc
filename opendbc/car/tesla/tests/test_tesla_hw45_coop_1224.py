#!/usr/bin/env python3
"""KOVA kova_teslacoop_1224 (janpoo 12/24 06:58:17 글 1585416284307464304 '다시 넣고 문제 없는지 테스트 돌려'; the help itself: janpoo 12/11
17:59:29 글 1580871638021443589 ① B, 20:05:20 글 1580903307629559870 ② B): Tesla Gen2 steering help put back, car side. The 12/11 tests
(kova_teslacoop_1211) on today's code, their expectations moved to today's rules where those changed (the pause resume 0.5 s and
1.0 Nm, the low speed pause of kova_ilusteer_1222, the Model Y L), and more: the low speed pause wins in the 25-30 km/h band, the
cars the help is on for, the Model Y L sending the same frames, the hand left on the wheel after a pause.
While openpilot steers, the driver's torsion bar torque moves the target angle toward the driver (coop_steer.py): above 25 km/h,
nothing up to 0.5 Nm, then 1.0 m/s^2 of lateral acceleration per Nm (2.0 per 2.0 Nm), the torque counted up to 2.3 Nm (1.8 m/s^2
at most), the angle from the Gen2 limits vehicle model, then the normal angle limits. No help while paused (also the low speed
pause), while the pause waits, while openpilot takes the wheel back, with carState.kovaSteerPause set, during the lane change hold
(CarControl.kovaSteerHold) and the take back after it. Released, the command is back at the lateral jerk limit (1.8 m/s^2 in
0.52 s). Lane change: pushing toward the new lane helps, toward the old one brings the target back. Other Teslas, the Gen2 layout
without the pause bit, and the Gen2 frames without help (up to 0.5 Nm, up to 25 km/h): every frame as before (digests of b7ce76eb1).
KOVA kova_teslacoop_1224: 테슬라 Gen2 핸들 '도움' 다시 넣기 차 쪽 — 12/11 시험(kova_teslacoop_1211)을 지금 코드에, 바뀐 규칙(쉼 풀림 0.5초·1.0 Nm,
12/22 저속 먼저 쉼, Model Y L)에 맞춘 기대 + 더함: 시속 25~30 km 띠에서 먼저 쉼이 이김 · 켜지는 차 표 · Y L 도 같은 장 · 쉼 풀린 뒤 남은 손.
콤마 조향 중 운전자 비틀림만큼 목표 각을 그쪽으로(coop_steer.py): 시속 25 km 넘을 때 · 0.5 Nm 까지 0 · 1 Nm 당 옆 가속 1.0 m/s² · 2.3 Nm 까지
(가장 많이 1.8 m/s²) · Gen2 한계용 차 모델 각 → 보통 각도 한계. 쉼(먼저 쉼 포함)·기다림·되잡기·kovaSteerPause·붙듦 중 도움 0 · 놓으면 0.52초 ·
차선 변경: 새 차로 쪽 = 도움, 원래 쪽 = 돌아옴 · 다른 테슬라·쉼 비트 없는 Gen2·도움 없는 Gen2 장 = 장마다 전과 같음(b7ce76eb1 지문)."""
import hashlib
import math
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car import structs
from opendbc.car.lateral import MAX_LATERAL_JERK, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.tests.test_gen2_layout import (CLOSED_DOORS, REGULAR_PLATFORMS, CanHarness, gen1_fingerprint, gen2_fingerprint,
                                                     get_params, merge)
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness
from opendbc.car.tesla.values import (CANBUS, CAR, CarControllerParams, GEN2_LOW_SPEED_PAUSE_TIME, GEN2_PAUSE_RESUME_TIME,
                                      TeslaSafetyFlags)
from opendbc.car.vehicle_model import VehicleModel

EPAS = "EPAS3S_sysStatus"
PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
# panda tesla.h TESLA_GEN2_STEERING_PARAMS and lateral.h get_angle_from_curvature: an independent model for the expected angles
# (판다 tesla.h Gen2 묶음·lateral.h 식 — 기대 각을 따로 셈)
PANDA_SLIP_FACTOR = -0.000580374383851451
PANDA_STEER_RATIO = 14.0
PANDA_WHEELBASE = 2.89
SPEEDS_KPH = (30.0, 48.0, 60.0, 78.0, 100.0)
# 1 Nm above the dead zone = 1.0 m/s^2 (1 Nm 당 각, 12/11 [셈] 5절 표): 30 → 34.7°, 48 → 14.4°, 60 → 9.69°, 78 → 6.28°, 100 → 4.35°
DEG_PER_NM = {30.0: 34.73, 48.0: 14.39, 60.0: 9.69, 78.0: 6.28, 100.0: 4.35}
FRAME_S = CarControllerParams.STEER_STEP * 0.01  # one 0x488 frame = 2 card updates = 0.02 s
RESUME_UPDATES = round(GEN2_PAUSE_RESUME_TIME / 0.01)  # 50 since kova_ilusteer_1222 (100 on 12/11)
LOW_SPEED_UPDATES = round(GEN2_LOW_SPEED_PAUSE_TIME / 0.01)  # 20: the low speed pause starts on this update (kova_ilusteer_1222)
HANDS_ON_3 = dict(level=3, torque=-2.7, eac=0, err=3)  # carState torque -2.7 Nm (EPAS +2.7), EAC_INHIBITED
HELP = "opendbc.car.tesla.coop_steer.coop_target_angle"  # patched to None = the same code without the help (도움 뺀 같은 코드)
# the 25-30 km/h band, DI_vehicleSpeed steps of 0.08 km/h: 30.0 km/h decodes to 8.3333330 m/s (float32), under GEN2_LOW_SPEED_PAUSE_SPEED
# 8.3333333, so it is in the band too (12/24 07:2x 잰 것: 시속 30.0 km 는 float32 로 살짝 밑 → 먼저 쉼 띠 안, 30.08 km 부터 밖)
BAND_KPH = (25.04, 27.04, 29.92, 30.0)
ABOVE_BAND_KPH = (30.08, 31.04)


def push_torque(kph: float, torque: float) -> float:
  """the 12/11 tests push 2.3/2.45 Nm; in the low speed pause band (up to 30.0 km/h) they push 1.9/1.95 Nm instead, under the 2.0 Nm
  low speed pause torque (12/11 시험의 2.3/2.45 Nm — 먼저 쉼 띠(30.0 km 까지)에선 2.0 Nm 밑 1.9/1.95 Nm)"""
  if kph <= BAND_KPH[-1] and abs(torque) >= 2.0:
    return math.copysign(1.9 if abs(torque) <= 2.3 else 1.95, torque)
  return torque


def panda_deg(lat_accel: float, kph: float) -> float:
  v = kph / 3.6
  curvature_factor = 1.0 / (1.0 - PANDA_SLIP_FACTOR * v * v) / PANDA_WHEELBASE
  return math.degrees(lat_accel / (v * v) * PANDA_STEER_RATIO / curvature_factor)


def hw45_CP(alpha_long=False):
  return get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)


def yl_CP(alpha_long=False):
  return get_params(CAR.TESLA_MODEL_Y_L, gen2_fingerprint(), alpha_long)


def car_values(kph, torque=0.0, level=0, eac=1, err=0, sas=0.0, cruise=2):
  """the CAN values for one update; torque and sas in carState signs (+ = left: EPAS3S_torsionBarTorque and internalSAS are negated)"""
  epas = {"EPAS3S_handsOnLevel": level, "EPAS3S_torsionBarTorque": -torque, "EPAS3S_eacStatus": eac, "EPAS3S_eacErrorCode": err,
          "EPAS3S_internalSAS": -sas}
  return merge(CLOSED_DOORS, {EPAS: epas, "DI_speed": {"DI_vehicleSpeed": kph}, "DI_state": {"DI_cruiseState": cruise}})


def car_control(angle=0.0, lat_active=True, left=False, right=False, hold=False):
  CC = structs.CarControl()
  CC.enabled = lat_active
  CC.latActive = lat_active
  CC.actuators.steeringAngleDeg = angle
  CC.leftBlinker = left
  CC.rightBlinker = right
  CC.kovaSteerHold = hold  # the softov 4th round lane change hold
  return CC.as_reader()


class CoopDrive:
  """Gen2Harness: one car update and one controller step at a time (card, 100 Hz); 0x488 goes out every second step"""

  def __init__(self, CP=None, kph=60.0):
    self.h = Gen2Harness(CP or hw45_CP())
    self.h.belt(1, 60, car_values(kph))

  def step(self, kph=60.0, angle=0.0, lat_active=True, left=False, right=False, hold=False, **epas):
    """(carState, the angle sent, [our 0x488], the resume rate after this step)"""
    CS = self.h.belt(1, 1, car_values(kph, **epas))
    _, sends = self.h.CI.apply(car_control(angle, lat_active, left, right, hold), self.h.t)
    msgs = [(addr, bytes(dat)) for addr, dat, _ in sends if addr == 0x488]
    return CS, self.h.CI.CC.apply_angle_last, msgs, self.h.CI.CC.resume_rate_dps

  def run(self, n, **kw):
    return [self.step(**kw) for _ in range(n)]

  def run_help_off(self, n, **kw):
    """the same steps with the help taken out (coop_target_angle gives None): the code before the help for these frames"""
    with mock.patch(HELP, return_value=None):
      return self.run(n, **kw)

  def v_ego_raw(self):
    """the speed the controller limits with (DI_vehicleSpeed as decoded)"""
    return self.h.CI.CS.out.vEgoRaw

  def sent(self, n, **kw):
    """the 0x488 angles (float, before CAN rounding) of n updates"""
    return [angle for _, angle, msgs, _ in self.run(n, **kw) if msgs]


def frames(rows):
  return [r[2] for r in rows]


def angles(rows):
  return [r[1] for r in rows]


def digest_rows(rows):
  """sha256 over every frame: all CAN sends and the angle sent (모든 보낸 장·보낸 각)"""
  return hashlib.sha256(repr(rows).encode()).hexdigest()


def other_car_script(help_free_only=False):
  """(kph, torque, level, angle, lat_active) for 12 updates per row — speeds 10~130 km/h, torques up to 2.45 Nm both ways.
  help_free_only: only the rows the help must leave alone (|torque| up to 0.5 Nm, or up to 25 km/h)"""
  rows = []
  block = 0
  for kph in (10.0, 24.96, 25.04, 30.0, 48.0, 60.0, 78.0, 100.0, 130.0):
    for torque in (0.0, 0.3, 0.5, 0.51, 1.0, 1.5, 2.3, 2.45, -0.3, -0.5, -1.2, -2.3, -2.45):
      block += 1
      if help_free_only and not (abs(torque) <= 0.5 or kph <= 25.0):
        continue
      level = 2 if abs(torque) > 1.5 else 1 if abs(torque) > 0.5 else 0
      for k in range(12):
        angle = round(5.0 * math.sin((block * 12 + k) / 15.0), 3)
        rows.append((kph, torque, level, angle, block % 7 != 0))
  return rows


def run_script(CP, rows, gen2=True):
  if gen2:
    h = Gen2Harness(CP)
    h.belt(1, 60, car_values(60.0))
    car = lambda values: h.belt(1, 1, values)  # noqa: E731
  else:
    h = CanHarness(CP)
    h.run(60, car_values(60.0))
    car = h.step
  out = []
  for kph, torque, level, angle, lat_active in rows:
    car(car_values(kph, torque=torque, level=level))
    _, sends = h.CI.apply(car_control(angle, lat_active), h.t)
    out.append((tuple((addr, bytes(dat).hex(), bus) for addr, dat, bus in sends), repr(h.CI.CC.apply_angle_last)))
  return out


def bit8_off(CP):
  CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
  return CP


def other_car_digests():
  """every case the help must not change, run on this code: {name: sha256}"""
  ret = {}
  for candidate in REGULAR_PLATFORMS:
    for alpha_long in (False, True):
      ret[f"{candidate}_long{int(alpha_long)}"] = digest_rows(run_script(get_params(candidate, gen1_fingerprint(), alpha_long),
                                                                         other_car_script(), gen2=False))
  ret["hw45_bit8_off"] = digest_rows(run_script(bit8_off(hw45_CP()), other_car_script()))
  ret["hw45_help_free_rows"] = digest_rows(run_script(hw45_CP(), other_car_script(help_free_only=True)))
  ret["yl_bit8_off"] = digest_rows(run_script(bit8_off(yl_CP()), other_car_script()))
  ret["yl_help_free_rows"] = digest_rows(run_script(yl_CP(), other_car_script(help_free_only=True)))
  return ret


# other_car_digests() on the code before this change, opendbc b7ce76eb1 (kovapilot e0dfacd41, s/gold_coop.py 12/24 07:2x) and on this
# change give the same: 1,404 updates a case (732 for the help-free Gen2 rows). The other Teslas and hw45_bit8_off are the 12/11
# digests (1e280cfd) too; the help-free HW4.5 rows are not (the 12/22 low speed pause changes the 10-24.96 km/h rows of 2.0 Nm and more)
# (바탕 b7ce76eb1 지문 = 도움 판 지문 · 다른 테슬라·bit8 끔은 12/11 과도 같음 · 도움 없는 HW4.5 장은 12/22 먼저 쉬어서 12/11 과 다름)
BASE_DIGESTS = {
  "TESLA_MODEL_3_long0": "1b033d7073c93c6a74e5e833108d4c8f5f8f8cdcaa3ed1ffc0671c02c92f8ae6",
  "TESLA_MODEL_3_long1": "bbe1ef5ce4a24e34b37fb938052b4b059ece0f3702ae9395275b5782a2df280f",
  "TESLA_MODEL_Y_long0": "1b033d7073c93c6a74e5e833108d4c8f5f8f8cdcaa3ed1ffc0671c02c92f8ae6",
  "TESLA_MODEL_Y_long1": "bbe1ef5ce4a24e34b37fb938052b4b059ece0f3702ae9395275b5782a2df280f",
  "TESLA_MODEL_X_long0": "1b033d7073c93c6a74e5e833108d4c8f5f8f8cdcaa3ed1ffc0671c02c92f8ae6",
  "TESLA_MODEL_X_long1": "bbe1ef5ce4a24e34b37fb938052b4b059ece0f3702ae9395275b5782a2df280f",
  "hw45_bit8_off": "b5948746cfbfa68dc9a9feb2ecc03911b2585e7c3975afc2de31f9368ac386fd",
  "hw45_help_free_rows": "22fb5b8e71f9a5367e618f2e0a0e8d6f84d984777323e11c17f57e25455cf8d1",
  "yl_bit8_off": "b5948746cfbfa68dc9a9feb2ecc03911b2585e7c3975afc2de31f9368ac386fd",
  "yl_help_free_rows": "22fb5b8e71f9a5367e618f2e0a0e8d6f84d984777323e11c17f57e25455cf8d1",
}


class TestHW45CoopFunctions(unittest.TestCase):
  def test_enabled_cars(self):
    """the cars the help is on for = the carstate pause cars: the HW4.5 Model Y and the Model Y L on the complete Gen2 layout
    (panda param 4 + 8); off for the other Teslas, the Gen2 layout without the pause bit, without bus 1 or without 0x489
    (켜지는 차 = carstate 쉼 켜진 차: HW4.5·Y L 완전한 Gen2(판다 4+8) — 그 밖 테슬라·비트 8 끔·버스 1 없음·0x489 없음 = 끔)"""
    from opendbc.car.tesla.coop_steer import coop_steer_enabled
    for alpha_long in (False, True):
      for candidate in (CAR.TESLA_MODEL_Y_HW45, CAR.TESLA_MODEL_Y_L):
        with self.subTest(candidate=candidate, alpha_long=alpha_long):
          CP = get_params(candidate, gen2_fingerprint(), alpha_long)
          self.assertEqual(CP.safetyConfigs[0].safetyParam & (int(TeslaSafetyFlags.GEN2_LAYOUT) | int(PAUSE)),
                           int(TeslaSafetyFlags.GEN2_LAYOUT) | int(PAUSE))
          self.assertTrue(coop_steer_enabled(CP))
          self.assertTrue(CarState(CP).gen2_steer_pause_enabled)
          self.assertFalse(coop_steer_enabled(bit8_off(CP)))
          self.assertFalse(CarState(CP).gen2_steer_pause_enabled)
          for name in ("no_bus1", "no_489"):
            fp = gen2_fingerprint()
            if name == "no_bus1":
              fp[CANBUS.vehicle].pop(0x3F5, None)
            else:
              fp[CANBUS.autopilot_party].pop(0x489, None)
            CP = get_params(candidate, fp, alpha_long)
            self.assertFalse(coop_steer_enabled(CP), name)
            self.assertFalse(CarState(CP).gen2_steer_pause_enabled, name)
          CP = get_params(candidate, gen1_fingerprint(), alpha_long)
          self.assertFalse(coop_steer_enabled(CP))
          self.assertFalse(CarState(CP).gen2_steer_pause_enabled)
      for candidate in REGULAR_PLATFORMS:
        for fp in (gen1_fingerprint(), gen2_fingerprint()):
          CP = get_params(candidate, fp, alpha_long)
          self.assertFalse(coop_steer_enabled(CP))
          self.assertFalse(CarState(CP).gen2_steer_pause_enabled)

  def test_lateral_accel_share(self):
    from opendbc.car.tesla.coop_steer import coop_lat_accel
    for torque, expected in ((0.0, 0.0), (0.3, 0.0), (0.5, 0.0), (0.51, 0.01), (1.0, 0.5), (1.5, 1.0), (2.0, 1.5), (2.3, 1.8),
                             (2.31, 1.8), (2.45, 1.8), (3.0, 1.8), (5.0, 1.8)):
      with self.subTest(torque=torque):
        self.assertAlmostEqual(coop_lat_accel(torque), expected, places=9)
        self.assertAlmostEqual(coop_lat_accel(-torque), -expected, places=9)

  def test_pause_signal_wins(self):
    from opendbc.car.tesla.coop_steer import coop_target_angle
    CP = hw45_CP()
    VM = VehicleModel(get_gen2_safety_CP())
    for steer_pause, kova_steer_pause, lat_active, resuming in ((False, False, True, False), (True, False, True, False),
                                                                (False, True, True, False), (False, False, False, False),
                                                                (False, False, True, True)):
      with self.subTest(steer_pause=steer_pause, kova_steer_pause=kova_steer_pause, lat_active=lat_active, resuming=resuming):
        CS = SimpleNamespace(steer_pause=steer_pause, out=SimpleNamespace(kovaSteerPause=kova_steer_pause, steeringTorque=1.5,
                                                                          vEgoRaw=60 / 3.6))
        target = coop_target_angle(CP, VM, CS, 2.0, lat_active, resuming)
        if steer_pause or kova_steer_pause or not lat_active or resuming:
          self.assertIsNone(target)
        else:
          self.assertAlmostEqual(target, 2.0 + panda_deg(1.0, 60.0), delta=1e-5)

  def test_model_y_l_vehicle_model(self):
    """the help angle on the Model Y L is computed with the carcontroller vehicle model, the Gen2 limits one (2.89 m, steer ratio 14,
    the same as panda tesla.h TESLA_GEN2_STEERING_PARAMS), not with its own 3.040 m control path model (Y L 도움 각 = carcontroller
    Gen2 한계용 모델 2.89 m·14 = 판다와 같음, Y L 제어 길 3.040 m 모델 아님)"""
    from opendbc.car.tesla.interface import CarInterface
    for CP in (hw45_CP(), yl_CP()):
      VM = CarInterface(CP).CC.VM
      self.assertAlmostEqual(VM.l, PANDA_WHEELBASE, places=5)
      self.assertEqual(VM.sR, PANDA_STEER_RATIO)
    self.assertAlmostEqual(yl_CP().wheelbase, 3.04, places=5)
    self.assertEqual(yl_CP().steerRatio, 14.0)


class TestHW45CoopDrive(unittest.TestCase):
  def test_degrees_per_nm_by_speed(self):
    for kph in SPEEDS_KPH:
      for torque in (1.5, -1.5, push_torque(kph, 2.3), push_torque(kph, 2.45)):
        with self.subTest(kph=kph, torque=torque):
          d = CoopDrive(kph=kph)
          d.run(20, kph=kph)
          sent = d.sent(150, kph=kph, torque=torque, level=1)
          lat_accel = math.copysign(min(abs(torque), 2.3) - 0.5, torque)
          self.assertAlmostEqual(sent[-1], panda_deg(lat_accel, kph), delta=1e-3)
          if abs(torque) == 1.5:
            self.assertAlmostEqual(abs(sent[-1]), DEG_PER_NM[kph], delta=0.01)
      # the 0x488 angle on CAN is the same value rounded to 0.1 deg (DAS_steeringAngleRequest is the negated angle, teslacan.py)
      _, angle, msgs, _ = next(row for row in d.run(2, kph=kph, torque=push_torque(kph, 2.3), level=1) if row[2])
      raw = ((msgs[0][1][0] & 0x7F) << 8) | msgs[0][1][1]
      self.assertAlmostEqual(-(raw * 0.1 - 1638.35), angle, delta=0.051)

  def test_dead_zone_and_speed(self):
    # up to 0.5 Nm, and up to 25 km/h below the low speed pause torque: the same frames as no torque at all
    cases = [(60.0, t) for t in (0.3, 0.5, -0.5, 0.49)] + [(24.96, 1.9), (10.0, 1.5), (24.96, -1.9)]
    for kph, torque in cases:
      with self.subTest(kph=kph, torque=torque):
        a, b = CoopDrive(kph=kph), CoopDrive(kph=kph)
        rows_a = a.run(120, kph=kph, angle=3.0, torque=torque, level=1)
        rows_b = b.run(120, kph=kph, angle=3.0, torque=0.0, level=1)
        self.assertEqual(frames(rows_a), frames(rows_b))
        self.assertEqual(angles(rows_a), angles(rows_b))
    # up to 25 km/h with 2.0 Nm and more the 12/22 low speed pause changes the frames (as before this change): the same frames as the
    # same torque without the help (12/22 저속 먼저 쉼이 장을 바꿈 — 도움 뺀 같은 힘과 장마다 같음)
    for kph, torque in ((24.96, 2.0), (10.0, 2.3), (24.96, -2.3)):
      with self.subTest(kph=kph, torque=torque, help_off=True):
        a, b = CoopDrive(kph=kph), CoopDrive(kph=kph)
        rows_a = a.run(120, kph=kph, angle=3.0, torque=torque, level=1)
        rows_b = b.run_help_off(120, kph=kph, angle=3.0, torque=torque, level=1)
        self.assertEqual(frames(rows_a), frames(rows_b))
        self.assertEqual(angles(rows_a), angles(rows_b))
        self.assertTrue(rows_a[LOW_SPEED_UPDATES - 1][0].kovaSteerPause)
    # just above 25 km/h (DI_vehicleSpeed 25.04) the help is there
    a, b = CoopDrive(kph=25.04), CoopDrive(kph=25.04)
    self.assertNotEqual(a.sent(120, kph=25.04, torque=1.9, level=1), b.sent(120, kph=25.04, torque=0.0, level=1))

  def test_torque_counted_up_to_2_3_nm(self):
    for kph in (48.0, 100.0):
      with self.subTest(kph=kph):
        drives = {t: CoopDrive(kph=kph) for t in (2.3, 2.45, 3.0)}
        sent = {t: d.sent(150, kph=kph, torque=t, level=2) for t, d in drives.items()}
        for t in (2.45, 3.0):
          self.assertEqual(len(sent[t]), len(sent[2.3]))
          for a, b in zip(sent[2.3], sent[t], strict=True):
            self.assertAlmostEqual(a, b, delta=1e-5)  # 2.30 Nm decodes within 1e-7 Nm of 2.3
        self.assertAlmostEqual(sent[2.3][-1], panda_deg(1.8, kph), delta=1e-3)

  def test_within_angle_limits(self):
    VM = VehicleModel(get_gen2_safety_CP())
    for kph in (26.0,) + SPEEDS_KPH + (130.0,):
      with self.subTest(kph=kph):
        # in the low speed pause band (up to 30.0 km/h) 1.9 Nm: 2.3 Nm would start the 12/22 low speed pause after 0.2 s (tested in
        # TestHW45CoopToday) (먼저 쉼 띠에선 1.9 Nm — 2.3 Nm 면 0.2초 뒤 12/22 먼저 쉼)
        big = push_torque(kph, 2.3)
        d = CoopDrive(kph=kph)
        d.run(10, kph=kph)
        v = d.v_ego_raw()
        self.assertAlmostEqual(v, kph / 3.6, delta=1e-6)
        max_delta = min(get_max_angle_delta_vm(v, VM, CarControllerParams), CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
        max_angle = get_max_angle_vm(v, VM, CarControllerParams)
        sent = []
        # pushing out from a request near the lateral accel limit, flips, a step and a release
        for torque, angle, n in ((big, 0.9 * max_angle, 120), (-big, 0.9 * max_angle, 120), (big, -0.5 * max_angle, 60),
                                 (0.0, -0.5 * max_angle, 60), (-1.7, 0.0, 60), (1.7, 0.0, 60)):
          sent += d.sent(n, kph=kph, angle=angle, torque=torque, level=1)
        for a, b in zip(sent, sent[1:], strict=False):
          self.assertLessEqual(abs(b - a), max_delta + 1e-9)
        self.assertLessEqual(max(abs(a) for a in sent), max_angle + 1e-9)
        self.assertAlmostEqual(max(sent), max_angle, delta=1e-6)  # held at the lateral accel limit

  def test_released_back_within_about_half_a_second(self):
    VM = VehicleModel(get_gen2_safety_CP())
    for kph in SPEEDS_KPH:
      # in the low speed pause band (30.0 km/h) 1.9 Nm = 1.4 m/s^2: back in 20 frames (먼저 쉼 띠 1.9 Nm → 20장)
      pushes = ((1.9, 20), (-1.9, 20), (1.5, 14)) if kph <= BAND_KPH[-1] else ((2.3, 26), (-2.3, 26), (1.5, 14))
      for torque, frames_back in pushes:
        with self.subTest(kph=kph, torque=torque):
          d = CoopDrive(kph=kph)
          d.run(10, kph=kph)
          held = d.sent(150, kph=kph, angle=1.0, torque=torque, level=1)
          offset = held[-1] - 1.0
          back = d.sent(80, kph=kph, angle=1.0)
          first_back = next(i for i, a in enumerate(back) if abs(a - 1.0) < 1e-9) + 1
          self.assertEqual(first_back, frames_back)  # 0x488 frames of 0.02 s: 2.3 Nm 0.52 s, 1.5 Nm 0.28 s
          if abs(torque) == 2.3:
            # at 0.50 s less than 0.5 % of the help is left (1.8 m/s^2 at the lateral jerk limit)
            self.assertLess(abs(back[24] - 1.0), 0.005 * abs(offset))
          step = get_max_angle_delta_vm(d.v_ego_raw(), VM, CarControllerParams)
          self.assertAlmostEqual(abs(back[0] - held[-1]), step, delta=1e-9)
          self.assertAlmostEqual(step / FRAME_S, MAX_LATERAL_JERK * panda_deg(1.0, kph), delta=1e-6 * step / FRAME_S)

  def test_no_help_during_pause_wait_and_resume(self):
    kph = 60.0
    a, b = CoopDrive(kph=kph), CoopDrive(kph=kph)
    for d, torque in ((a, 1.5), (b, 0.0)):
      d.run(10, kph=kph)
      d.run(60, kph=kph, angle=4.0, torque=torque, level=1)  # helping (a) / not (b)
    rows_a = a.run(30, kph=kph, angle=4.0, **HANDS_ON_3)
    rows_b = b.run(30, kph=kph, angle=4.0, **HANDS_ON_3)
    for rows in (rows_a, rows_b):
      self.assertTrue(all(r[0].kovaSteerPause for r in rows))
      self.assertEqual({dat[2] >> 5 for r in rows for _, dat in r[2]}, {0})
      self.assertEqual(rows[-1][1], 0.0)  # the measured angle (0 here)
    # the 0.5 s wait (1.0 s on 12/11): torque must stay under 1.0 Nm (0.5 Nm on 12/11), still nothing sent but NONE at the measured angle
    wait_a = a.run(RESUME_UPDATES, kph=kph, angle=4.0, torque=0.4)
    wait_b = b.run(RESUME_UPDATES, kph=kph, angle=4.0, torque=0.0)
    self.assertEqual(frames(wait_a), frames(wait_b))
    self.assertFalse(wait_a[-1][0].kovaSteerPause)
    # taking the wheel back (resume rate limit): pushing 1.5 Nm changes nothing until it ends
    ramp_a = a.run(120, kph=kph, angle=4.0, torque=1.5, level=1)
    ramp_b = b.run(120, kph=kph, angle=4.0, torque=0.0, level=1)
    self.assertEqual([r[3] is None for r in ramp_a], [r[3] is None for r in ramp_b])
    ramp_end = next(i for i, r in enumerate(ramp_b) if r[3] is None)  # the update the resume rate limit ends on
    self.assertGreater(ramp_end, 60)  # 0.84 s: the resume rate grows 6 deg/s a frame up to above 5 deg a frame
    self.assertTrue(all(r[3] is not None for r in ramp_b[:ramp_end]))
    self.assertEqual(angles(ramp_a[:ramp_end + 1]), angles(ramp_b[:ramp_end + 1]))
    self.assertEqual(frames(ramp_a[:ramp_end + 1]), frames(ramp_b[:ramp_end + 1]))
    self.assertEqual(ramp_b[ramp_end][1], 4.0)
    # after it the help comes in
    self.assertGreater(ramp_a[-1][1], ramp_b[-1][1] + 5.0)

  def test_no_help_during_the_lane_change_hold(self):
    # the softov 4th round hold (CarControl.kovaSteerHold with latActive, after a lane change the driver ended against it):
    # NONE like the pause, a 1.5 Nm push changes no frame during the hold and the take back after it, then the help comes in
    kph = 60.0
    a, b = CoopDrive(kph=kph), CoopDrive(kph=kph)
    for d, torque in ((a, 1.5), (b, 0.0)):
      d.run(10, kph=kph)
      d.run(60, kph=kph, angle=4.0, torque=torque, level=1)
    hold_a = a.run(100, kph=kph, angle=4.0, torque=1.5, level=1, hold=True)
    hold_b = b.run(100, kph=kph, angle=4.0, torque=0.0, level=1, hold=True)
    self.assertEqual({dat[2] >> 5 for r in hold_a for _, dat in r[2]}, {0})
    self.assertEqual(angles(hold_a), angles(hold_b))
    self.assertEqual(hold_a[-1][1], 0.0)  # the measured angle (0 here)
    self.assertTrue(all(r[0].kovaSteerPause for r in hold_a[1:]))  # carstate shows it from the next update
    back_a = a.run(120, kph=kph, angle=4.0, torque=1.5, level=1)
    back_b = b.run(120, kph=kph, angle=4.0, torque=0.0, level=1)
    self.assertEqual([r[3] is None for r in back_a], [r[3] is None for r in back_b])
    ramp_end = next(i for i, r in enumerate(back_b) if r[3] is None)
    self.assertGreater(ramp_end, 60)
    self.assertEqual(angles(back_a[:ramp_end + 1]), angles(back_b[:ramp_end + 1]))
    self.assertEqual(frames(back_a[:ramp_end + 1]), frames(back_b[:ramp_end + 1]))
    self.assertGreater(back_a[-1][1], back_b[-1][1] + 5.0)

  def test_lane_change_same_side_and_opposite_side(self):
    for kph in (48.0, 78.0):
      for left, right, sign in ((True, False, 1.0), (False, True, -1.0)):
        with self.subTest(kph=kph, left=left):
          request = 3.0 * sign  # the model steers toward the new lane
          toward = CoopDrive(kph=kph).sent(100, kph=kph, angle=request, left=left, right=right, torque=1.5 * sign, level=1)
          away = CoopDrive(kph=kph).sent(100, kph=kph, angle=request, left=left, right=right, torque=-1.5 * sign, level=1)
          plain = CoopDrive(kph=kph).sent(100, kph=kph, angle=request, torque=1.5 * sign, level=1)
          self.assertAlmostEqual(toward[-1], request + sign * panda_deg(1.0, kph), delta=1e-3)  # helps toward the new lane
          self.assertAlmostEqual(away[-1], request - sign * panda_deg(1.0, kph), delta=1e-3)  # the target comes back
          self.assertEqual(toward, plain)  # the blinkers change nothing
          # 1.0 Nm toward the old lane for 0.3 s (15 frames): the help at that speed, reached at the jerk limit
          d = CoopDrive(kph=kph)
          d.run(10, kph=kph, angle=request, left=left, right=right)
          back = d.sent(30, kph=kph, angle=request, left=left, right=right, torque=-1.0 * sign, level=1)
          self.assertAlmostEqual(back[-1], request - sign * panda_deg(0.5, kph), delta=1e-3)


class TestHW45CoopToday(unittest.TestCase):
  """12/24: the help with today's pause rules (kova_ilusteer_1222) and the Model Y L (12/24: 지금 쉼 규칙·Y L 과 함께)"""

  def test_low_speed_band_help_then_the_pause_wins(self):
    """25-30 km/h: the help works up to 1.99 Nm; 2.0 Nm and more for 0.2 s starts the low speed pause (carstate steer_pause) and from
    that update every frame is the same as without the help; above 30 km/h no low speed pause (시속 25~30 km 띠: 1.99 Nm 까지 도움 ·
    2.0 Nm 0.2초면 먼저 쉼(steer_pause) → 그 장부터 도움 뺀 판과 장마다 같음 · 30 km 넘으면 먼저 쉼 0)"""
    for kph in BAND_KPH:
      for torque in (1.5, 1.99, -1.99):
        with self.subTest(kph=kph, torque=torque):
          d = CoopDrive(kph=kph)
          d.run(10, kph=kph)
          rows = d.run(150, kph=kph, angle=2.0, torque=torque, level=1)
          self.assertFalse(any(r[0].kovaSteerPause for r in rows))
          self.assertEqual({dat[2] >> 5 for r in rows for _, dat in r[2]}, {1})
          lat_accel = math.copysign(abs(torque) - 0.5, torque)
          self.assertAlmostEqual(rows[-1][1], 2.0 + panda_deg(lat_accel, kph), delta=1e-3)
      for torque in (2.0, 2.2, -2.3):
        with self.subTest(kph=kph, torque=torque, pause=True):
          a, b = CoopDrive(kph=kph), CoopDrive(kph=kph)
          a.run(10, kph=kph)
          b.run(10, kph=kph)
          rows_a = a.run(120, kph=kph, angle=2.0, torque=torque, level=1)
          rows_b = b.run_help_off(120, kph=kph, angle=2.0, torque=torque, level=1)
          pause_a = [r[0].kovaSteerPause for r in rows_a]
          self.assertEqual(pause_a, [r[0].kovaSteerPause for r in rows_b])
          start = pause_a.index(True)
          self.assertEqual(start, LOW_SPEED_UPDATES - 1)  # the 20th update (0.2 s) — the same as without the help
          self.assertNotEqual(angles(rows_a[:start]), angles(rows_b[:start]))  # helping before it
          self.assertEqual(frames(rows_a[start:]), frames(rows_b[start:]))  # the pause wins: no help from then on
          # the angles of the frames sent (the pause starts on an update without 0x488, which keeps the last angle sent)
          self.assertEqual([r[1] for r in rows_a[start:] if r[2]], [r[1] for r in rows_b[start:] if r[2]])
          self.assertEqual({dat[2] >> 5 for r in rows_a[start:] for _, dat in r[2]}, {0})
          # let go: the 0.5 s wait and the take back are the same too
          rel_a = a.run(150, kph=kph, angle=2.0)
          with mock.patch(HELP, return_value=None):
            rel_b = b.run(150, kph=kph, angle=2.0)
          self.assertEqual(frames(rel_a), frames(rel_b))
          self.assertEqual(angles(rel_a), angles(rel_b))
    # above 30 km/h (from 30.08 km/h) 2.2 Nm is help, no pause (30 km 넘으면(30.08 km 부터) 2.2 Nm 도 도움)
    for kph in ABOVE_BAND_KPH:
      d = CoopDrive(kph=kph)
      d.run(10, kph=kph)
      rows = d.run(150, kph=kph, angle=2.0, torque=2.2, level=1)
      self.assertFalse(any(r[0].kovaSteerPause for r in rows))
      self.assertAlmostEqual(rows[-1][1], 2.0 + panda_deg(1.7, kph), delta=1e-3)

  def test_hand_left_on_after_the_pause(self):
    """a pause, then the hand stays on with 0.6-0.9 Nm (under the 1.0 Nm resume torque): the pause ends after 0.5 s, the take back
    runs without help, then the help of that torque comes in (0.9 Nm = 0.4 m/s^2: 3.9 deg at 60 km/h)
    (쉼 뒤 손이 0.6~0.9 Nm 남음: 0.5초 뒤 풀림 → 되잡기 동안 도움 0 → 그 뒤 그 힘의 도움(0.9 Nm = 0.4 m/s², 시속 60 km 3.9°))"""
    for kph in (27.04, 60.0, 100.0):
      for torque in (0.6, 0.9, -0.9):
        with self.subTest(kph=kph, torque=torque):
          a, b = CoopDrive(kph=kph), CoopDrive(kph=kph)
          for d in (a, b):
            d.run(10, kph=kph, angle=4.0)
          pa = a.run(30, kph=kph, angle=4.0, **HANDS_ON_3)
          pb = b.run_help_off(30, kph=kph, angle=4.0, **HANDS_ON_3)
          self.assertEqual(frames(pa), frames(pb))
          wait_a = a.run(RESUME_UPDATES, kph=kph, angle=4.0, torque=torque, level=1)
          wait_b = b.run_help_off(RESUME_UPDATES, kph=kph, angle=4.0, torque=torque, level=1)
          self.assertEqual(frames(wait_a), frames(wait_b))
          self.assertTrue(wait_a[-2][0].kovaSteerPause)
          self.assertFalse(wait_a[-1][0].kovaSteerPause)  # ended after 0.5 s under 1.0 Nm
          ramp_a = a.run(200, kph=kph, angle=4.0, torque=torque, level=1)
          ramp_b = b.run_help_off(200, kph=kph, angle=4.0, torque=torque, level=1)
          ramp_end = next(i for i, r in enumerate(ramp_a) if r[3] is None)
          self.assertEqual(ramp_end, next(i for i, r in enumerate(ramp_b) if r[3] is None))
          self.assertGreater(ramp_end, 60)
          self.assertEqual(frames(ramp_a[:ramp_end + 1]), frames(ramp_b[:ramp_end + 1]))  # no help while taking back
          self.assertEqual(ramp_b[-1][1], 4.0)
          help_deg = panda_deg(math.copysign(abs(torque) - 0.5, torque), kph)
          self.assertAlmostEqual(ramp_a[-1][1], 4.0 + help_deg, delta=1e-3)  # then the help of that torque

  def test_model_y_l_sends_the_same_frames(self):
    """the Model Y L and the HW4.5 send the same 0x488 frames for the same pushes (one carcontroller vehicle model, the help on both)
    (Y L·HW4.5 같은 밀기에 같은 0x488 — carcontroller 차 모델 하나, 둘 다 도움)"""
    for kph in (27.04, 48.0, 100.0):
      with self.subTest(kph=kph):
        out = {}
        for name, CP in (("hw45", hw45_CP()), ("yl", yl_CP())):
          d = CoopDrive(CP, kph=kph)
          rows = []
          for torque, angle, n in ((1.5, 2.0, 80), (-1.9, -3.0, 80), (0.0, 1.0, 40), (2.3, 0.0, 60), (0.0, 0.0, 80)):
            rows += d.run(n, kph=kph, angle=angle, torque=torque, level=1)
          out[name] = [(r[2], r[1]) for r in rows]
        self.assertEqual(out["hw45"], out["yl"])
        # and the Y L frames are not the frames without the help (Y L 도 도움이 장을 바꿈)
        d = CoopDrive(yl_CP(), kph=kph)
        rows = []
        with mock.patch(HELP, return_value=None):
          for torque, angle, n in ((1.5, 2.0, 80), (-1.9, -3.0, 80), (0.0, 1.0, 40), (2.3, 0.0, 60), (0.0, 0.0, 80)):
            rows += d.run(n, kph=kph, angle=angle, torque=torque, level=1)
        self.assertNotEqual([(r[2], r[1]) for r in rows], out["yl"])
        d = CoopDrive(yl_CP(), kph=kph)
        d.run(10, kph=kph)
        sent = d.sent(150, kph=kph, angle=2.0, torque=1.5, level=1)
        self.assertAlmostEqual(sent[-1], 2.0 + panda_deg(1.0, kph), delta=1e-3)


class TestHW45CoopOtherCarsSame(unittest.TestCase):
  def test_frame_by_frame_as_before(self):
    self.assertEqual(len(BASE_DIGESTS), 10)
    self.assertEqual(other_car_digests(), BASE_DIGESTS)
    # the same updates with the help (Gen2, pause bit on) do change frames: the digest is not blind to it
    self.assertNotEqual(digest_rows(run_script(hw45_CP(), other_car_script())), BASE_DIGESTS["hw45_bit8_off"])
    self.assertNotEqual(digest_rows(run_script(yl_CP(), other_car_script())), BASE_DIGESTS["yl_bit8_off"])


if __name__ == "__main__":
  unittest.main()
