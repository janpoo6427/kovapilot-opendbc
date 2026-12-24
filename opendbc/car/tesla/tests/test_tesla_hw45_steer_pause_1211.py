#!/usr/bin/env python3
"""KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청, 17:59:29 승인 ①B ②B ③A ④ ⑤A): Tesla Model Y HW4.5 (Gen2) steering
pause, car side. The Gen2 CarParams always carry panda param + 8 (no setting). A driver override (hands-on level 3, above 5 Nm) is
not steeringDisengage: steering pauses (DAS_steeringControl NONE at the measured angle), no cruise cancel is sent, the EPS
EAC_INHIBITED is no steering fault during the pause up to 1.0 s after the last override frame. Steering comes back after hands-on
< 3, EAC_AVAILABLE and |torque| < 0.5 Nm held 1.0 s, its angle rate growing by 300 deg/s^2 from the measured angle. The fast
override (EAC_INHIBITED with the high angle rate error) still disengages. Bit 8 off: as before.
KOVA kova_teslasoftovimpl_1211: 테슬라 HW4.5(Gen2) 핸들 쉼 차 쪽 — Gen2 CarParams 에 판다 +8 늘(설정 0) · 세게 잡음(손 감지 3·5 Nm) =
steeringDisengage 아님 → 조향만 쉼(0x488 NONE·지금 각)·TACC 끄기 0·쉼 중 EAC_INHIBITED 는 세게 잡은 뒤 1.0 s 까지 고장 아님 · 손 감지 < 3 ∧
EAC_AVAILABLE ∧ 비틀림 < 0.5 Nm 1.0 s 뒤 다시(각속도 300 °/s² 로 키움) · 빠른 급조향(EAC 오류 9) = 해제 그대로 · 비트 8 끔 = 그대로."""
import unittest

from opendbc.car import structs
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness
from opendbc.car.tesla.values import (CAR, CarControllerParams, GEN2_PAUSE_FAULT_GRACE, GEN2_PAUSE_RESUME_ANGLE_ACCEL,
                                      GEN2_PAUSE_RESUME_TIME, GEN2_PAUSE_RESUME_TORQUE, TeslaKovaFlags, TeslaSafetyFlags)
from opendbc.car.vehicle_model import VehicleModel

SafetyModel = CarParams.SafetyModel
GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
LONG = TeslaSafetyFlags.LONG_CONTROL
EPAS = "EPAS3S_sysStatus"
CLEAR = {"EPAS3S_handsOnLevel": 0, "EPAS3S_torsionBarTorque": 0.0, "EPAS3S_eacStatus": 1, "EPAS3S_eacErrorCode": 0,
         "EPAS3S_internalSAS": 0.0}
HANDS_ON_3 = {"EPAS3S_handsOnLevel": 3, "EPAS3S_torsionBarTorque": 2.7, "EPAS3S_eacStatus": 0, "EPAS3S_eacErrorCode": 3,
              "EPAS3S_internalSAS": 0.0}
OVERRIDES = {"hands_on_level_3": HANDS_ON_3,
             "torque_5.01nm": dict(CLEAR, EPAS3S_torsionBarTorque=5.01), "torque_-5.01nm": dict(CLEAR, EPAS3S_torsionBarTorque=-5.01),
             "torque_8nm_inhibited": dict(HANDS_ON_3, EPAS3S_torsionBarTorque=8.0)}
FAST = dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=9)
RESUME_UPDATES = round(GEN2_PAUSE_RESUME_TIME / 0.01)
GRACE_UPDATES = round(GEN2_PAUSE_FAULT_GRACE / 0.01)


def hw45_CP(alpha_long=False):
  return get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)


class Drive:
  def __init__(self, CP=None, kph=60.0):
    self.h = Gen2Harness(CP or hw45_CP())
    self.kph = kph
    self.h.belt(1, 60, self.values(CLEAR))

  def values(self, epas):
    return merge(CLOSED_DOORS, {EPAS: epas, "DI_speed": {"DI_vehicleSpeed": self.kph}, "DI_state": {"DI_cruiseState": 2}})

  def run(self, n, epas, lat_active=True, angle=0.0):
    """n car updates and controller steps: every (carState, steer_pause, [our 0x488 types], [our 0x2B9], apply angle)"""
    out = []
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = angle
    for _ in range(n):
      CS = self.h.belt(1, 1, self.values(epas))
      _, sends = self.h.CI.apply(CC.as_reader(), self.h.t)
      out.append((CS, self.h.CI.CS.steer_pause, [dat[2] >> 5 for addr, dat, _ in sends if addr == 0x488],
                  [dat for addr, dat, _ in sends if addr == 0x2B9], self.h.CI.CC.apply_angle_last))
    return out


class TestHW45SteerPauseParams(unittest.TestCase):
  def test_gen2_always_has_the_bit(self):
    self.assertEqual(int(PAUSE), 8)
    for alpha_long, param in ((False, GEN2 | PAUSE), (True, GEN2 | LONG | PAUSE)):
      with self.subTest(alpha_long=alpha_long):
        CP = hw45_CP(alpha_long)
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.tesla, param)])
        self.assertEqual(CP.kovaFlags, TeslaKovaFlags.PASSIVE_ONLY | TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS)
        self.assertFalse(CP.dashcamOnly)

  def test_other_tesla_no_bit(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      for alpha_long in (False, True):
        CP = get_params(candidate, gen1_fingerprint(), alpha_long)
        self.assertEqual(CP.safetyConfigs[0].safetyParam & PAUSE, 0)
    # a Gen2 layout missing a required message: receive only as before
    fingerprint = gen2_fingerprint()
    del fingerprint[1][0x3F5]
    CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
    self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.noOutput, 0)])


class TestHW45SteerPause(unittest.TestCase):
  def test_override_pauses_instead_of_disengage(self):
    for name, override in OVERRIDES.items():
      with self.subTest(override=name):
        d = Drive()
        before = d.run(20, CLEAR)
        self.assertEqual({t for row in before for t in row[2]}, {1})
        held = d.run(30, override)
        for cs, paused, types, das, _ in held:
          self.assertFalse(cs.steeringDisengage)
          self.assertFalse(cs.steerFaultTemporary)
          self.assertTrue(paused)
          self.assertTrue(set(types) <= {0})
          self.assertEqual(das, [])  # no cruise cancel (0x2B9 13)
        self.assertEqual({t for row in held for t in row[2]}, {0})
        # the angle sent is the measured one (0 here)
        self.assertEqual(held[-1][4], 0.0)

  def test_steering_pressed_unchanged(self):
    d = Drive()
    d.run(10, CLEAR)
    held = d.run(20, dict(HANDS_ON_3, EPAS3S_torsionBarTorque=-2.7))
    self.assertTrue(held[-1][0].steeringPressed)
    self.assertGreater(held[-1][0].steeringTorque, 1.0)  # carstate steeringTorque = -EPAS3S_torsionBarTorque

  def test_resume_after_one_second(self):
    d = Drive()
    d.run(10, CLEAR)
    d.run(10, HANDS_ON_3)
    rows = d.run(RESUME_UPDATES - 1, CLEAR)
    self.assertTrue(all(row[1] for row in rows))
    self.assertEqual({t for row in rows for t in row[2]}, {0})
    rows = d.run(10, CLEAR)
    self.assertFalse(rows[0][1])  # the 100th clear update ends the pause
    self.assertEqual({t for row in rows for t in row[2]}, {1})
    self.assertFalse(any(row[0].steeringDisengage for row in rows))

  def test_resume_needs_all_three_held(self):
    breaks = {"torque_0.5": dict(CLEAR, EPAS3S_torsionBarTorque=0.5), "torque_-0.5": dict(CLEAR, EPAS3S_torsionBarTorque=-0.5),
              "inhibited": dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=3), "active": dict(CLEAR, EPAS3S_eacStatus=2),
              "hands_on_3": dict(CLEAR, EPAS3S_handsOnLevel=3)}
    for name, epas in breaks.items():
      with self.subTest(break_=name):
        d = Drive()
        d.run(10, CLEAR)
        d.run(5, HANDS_ON_3)
        d.run(RESUME_UPDATES - 10, CLEAR)
        d.run(1, epas)  # one frame breaks the 1.0 s
        rows = d.run(RESUME_UPDATES - 1, CLEAR)
        self.assertTrue(all(row[1] for row in rows))
        self.assertFalse(d.run(1, CLEAR)[0][1])
    # 0.49 Nm and level 2 count as clear
    d = Drive()
    d.run(10, CLEAR)
    d.run(5, HANDS_ON_3)
    rows = d.run(RESUME_UPDATES, dict(CLEAR, EPAS3S_torsionBarTorque=GEN2_PAUSE_RESUME_TORQUE - 0.01, EPAS3S_handsOnLevel=2))
    self.assertFalse(rows[-1][1])

  def test_fault_grace(self):
    inhibited = dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=3)
    d = Drive()
    d.run(10, CLEAR)
    d.run(10, HANDS_ON_3)
    rows = d.run(GRACE_UPDATES + 10, inhibited)
    faults = [row[0].steerFaultTemporary for row in rows]
    self.assertEqual(faults, [False] * (GRACE_UPDATES - 1) + [True] * 11)
    self.assertTrue(all(row[1] for row in rows))  # still paused
    self.assertFalse(any(row[0].steeringDisengage for row in rows))
    # not paused: EAC_INHIBITED is a fault as before
    d = Drive()
    rows = d.run(5, inhibited)
    self.assertTrue(all(row[0].steerFaultTemporary for row in rows))
    self.assertFalse(any(row[1] for row in rows))

  def test_fast_override_still_disengages(self):
    for epas in (FAST, dict(FAST, EPAS3S_handsOnLevel=3)):
      with self.subTest(epas=epas):
        d = Drive()
        d.run(10, CLEAR)
        rows = d.run(3, epas)
        self.assertTrue(all(row[0].steeringDisengage for row in rows))
        self.assertEqual(any(row[1] for row in rows), epas["EPAS3S_handsOnLevel"] == 3)  # paused only with level 3 too

  def test_bit_off_as_before(self):
    CP = hw45_CP()
    CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
    for name, override in OVERRIDES.items():
      with self.subTest(override=name):
        d = Drive(CP)
        self.assertFalse(d.h.CI.CS.gen2_steer_pause_enabled)
        d.run(10, CLEAR)
        rows = d.run(5, override)
        self.assertTrue(all(row[0].steeringDisengage for row in rows))
        self.assertFalse(any(row[1] for row in rows))
        if override["EPAS3S_eacStatus"] == 0:
          self.assertTrue(all(row[0].steerFaultTemporary for row in rows))
        rows = d.run(3, CLEAR)
        self.assertEqual({t for row in rows for t in row[2]}, {1})  # no 1.0 s wait

  def test_resume_angle_rate_grows(self):
    for kph in (20.0, 60.0):
      with self.subTest(kph=kph):
        d = Drive(kph=kph)
        d.run(10, CLEAR)
        d.run(10, HANDS_ON_3)
        d.run(RESUME_UPDATES - 1, CLEAR, angle=30.0)
        rows = d.run(120, CLEAR, angle=30.0)
        sent = [row[4] for row in rows if row[2]]
        deltas = [b - a for a, b in zip([0.0] + sent, sent, strict=False)]
        VM = VehicleModel(get_gen2_safety_CP())
        normal = min(get_max_angle_delta_vm(max(kph / 3.6, 1), VM, CarControllerParams), CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
        step = GEN2_PAUSE_RESUME_ANGLE_ACCEL * 0.02 * 0.02
        for k, delta in enumerate(deltas[:20], start=1):
          self.assertLessEqual(delta, min(step * k, normal) + 1e-6)
          # KOVA kova_teslayield_1224: was self.assertGreaterEqual(delta, min(step * k, normal) - 1e-6) (the 300 deg/s^2 growth itself)
          self.assertGreaterEqual(delta, 0.0)
        # KOVA kova_teslayield_1224 (장푸님 12/24 21:56:08 글 1585642234206887969 '2.A'): the take back is the driver share going back
        # (carcontroller Gen2SteerYield): the first frame at the measured angle (0 here), not faster than the old growth (the line above),
        # no overshoot or sign flip, 95 % of the way within GEN2_YIELD_RETURN_TIME. KOVA kova_teslayield_1224: 되잡기 = 운전자 몫 돌아옴 —
        # KOVA kova_teslayield_1224: 첫 장 = 잰 각 · 옛 키움보다 안 빠름 · 넘침·부호 뒤집힘 0 · 1.5 s 안 95 %
        from opendbc.car.tesla.values import GEN2_YIELD_RETURN_TIME
        sent += [row[4] for row in d.run(round(GEN2_YIELD_RETURN_TIME / 0.01) - len(rows), CLEAR, angle=30.0) if row[2]]
        self.assertLessEqual(abs(sent[0]), normal + 1e-6)
        self.assertTrue(all(0.0 <= a <= 30.0 + 1e-6 for a in sent))
        self.assertGreaterEqual(sent[-1], 0.95 * 30.0)
        # a fresh start without a pause takes the normal limit on the first frame
        d2 = Drive(kph=kph)
        d2.run(10, CLEAR, lat_active=False)
        first = [row[4] for row in d2.run(4, CLEAR, angle=30.0) if row[2]][0]
        self.assertAlmostEqual(first, normal, places=5)


if __name__ == "__main__":
  unittest.main()
