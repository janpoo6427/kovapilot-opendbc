#!/usr/bin/env python3
"""KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 17:57 '브레이크 때 조향 유지 = kova 상시조향', 18:13 '상시조향 켬이
유지, 끔이 끔'): panda tesla.h on the Gen2 layout (param 4) with ALT_EXP_ALWAYS_ON_LATERAL (always-on lateral, the setting on) and without.
With the flag the TACC engagement arms always-on lateral and our ANGLE_CONTROL goes on after the brake ends TACC (also after the
release); the steering override (hands-on level 3, the EAC high angle rate error, 5 Nm torsion bar torque) ends it on its rising edge
until TACC engages again (P1); the stock LANE_KEEP_ASSIST or other stock steering starting while it steers is not latched (P2); the
stock Autosteer (ANGLE_CONTROL) ends it, so the brake ending that stock TACC does not hand the wheel to comma (plan 1-4). Standstill
blocks and moving again allows as before. Without the flag lateral_engaged is never set and the same frames give the same results.
KOVA kova_teslaaolimpl_1210: 판다 tesla.h Gen2(param 4) 항시 조향 비트 켬·끔 — 켬: TACC 켬 = 무장, 브레이크로 TACC 꺼져도(뗀 뒤도) 콤마 ANGLE 통과 ·
핸들 세게(손 감지 3·EAC 오류·5 Nm) 오름 = 끝(TACC 다시 켤 때까지, P1) · 조향 중 순정 LKAS 등 오름 안 잡음(P2) · 순정 오토스티어 = 무장 지움(1-4) ·
정차 막힘·출발 다시 그대로 / 끔: lateral_engaged 늘 거짓, 같은 장에 같은 결과."""
import unittest

from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.test_tesla_hw45_lateral_1210 import TeslaHW45PandaBase

NONE, ANGLE, LKAS = 0, 1, 2  # DAS_steeringControlType
SPEED = 11.0  # m/s, about 40 km/h
ALWAYS_ON = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL


class TeslaHW45AlwaysLateralBase(TeslaHW45PandaBase):
  ALT_EXP = ALWAYS_ON

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(self.ALT_EXP)

  def _start(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.init_tests()
    self.safety.set_alternative_experience(self.ALT_EXP)

  def _epas(self, torque: float = 0.0, hands_on_level: int = 0, eac_status: int = 1, eac_error_code: int = 0):
    return self.packer.make_can_msg_safety("EPAS3S_sysStatus", 0, {"EPAS3S_internalSAS": 0.0, "EPAS3S_handsOnLevel": hands_on_level,
                                                                  "EPAS3S_eacStatus": eac_status, "EPAS3S_eacErrorCode": eac_error_code,
                                                                  "EPAS3S_torsionBarTorque": torque})

  def _brake(self, pressed: bool):
    return self.packer.make_can_msg_safety("ESP_status", 0, {"ESP_driverBrakeApply": 2 if pressed else 1})

  def _gas(self, pressed: bool):
    return self.packer.make_can_msg_safety("DI_systemStatus", 0, {"DI_accelPedalPos": 20 if pressed else 0})

  def _esp_b(self, speed: float):
    return self.packer.make_can_msg_safety("ESP_B", 0, {"ESP_vehicleSpeed": speed * 3.6, "ESP_wheelSpeedsQF": 1,
                                                       "ESP_vehicleStandstillSts": 0 if speed > 0.0 else 1})

  def _drive(self, speed: float = SPEED, brake: bool = False, epas: dict | None = None):
    """one 20 ms frame of the car: speeds, EPAS (a new frame each time, epas = its _epas values), brake"""
    self.assertTrue(self._rx(self._speed_msg(speed)))
    self.assertTrue(self._rx(self._esp_b(speed)))
    self.assertTrue(self._rx(self._epas(**(epas or {}))))
    self.assertTrue(self._rx(self._brake(brake)))

  def _tacc(self, on: bool):
    self.assertTrue(self._rx(self._pcm(on)))

  def _engage(self):
    """the driver engages TACC while driving, comma steers"""
    self._drive()
    self._tacc(False)
    self._tacc(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle_cmd(0, ANGLE)))

  def _brake_ends_tacc(self):
    """the driver brakes: the car ends TACC (controls_allowed exits on the brake)"""
    self._drive(brake=True)
    self._tacc(False)
    self.assertFalse(self.safety.get_controls_allowed())

  def _ours(self, n: int = 1, control_type: int = ANGLE, **drive):
    """our DAS_steeringControl over n frames: how many went through"""
    ok = 0
    for _ in range(n):
      self._drive(**drive)
      ok += self._tx(self._angle_cmd(0, control_type))
    return ok


class TestTeslaHW45AlwaysLateralOn(TeslaHW45AlwaysLateralBase):
  def test_brake_keeps_steering_while_held_and_after(self):
    self._engage()
    self.assertTrue(self.safety.get_lateral_engaged())
    self._brake_ends_tacc()
    self.assertTrue(self.safety.get_lateral_engaged())
    self.assertEqual(50, self._ours(50, brake=True))  # 1 s while braking
    self.assertEqual(250, self._ours(250))  # 5 s after the release
    self.assertEqual(-1, self._fwd_488())  # the stock frame stays blocked

  def test_tacc_off_without_brake_keeps_steering(self):
    # the stalk ends TACC: comma keeps steering (it does not cancel TACC: openpilot side)
    self._engage()
    self._tacc(False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(100, self._ours(100))

  def test_steering_override_ends_until_tacc_again(self):
    overrides = {"hands_on_level_3": dict(hands_on_level=3), "torque_6nm": dict(torque=6.0), "torque_-6nm": dict(torque=-6.0),
                 "eac_high_angle_rate": dict(eac_status=0, eac_error_code=9)}
    for name, override in overrides.items():
      with self.subTest(override=name):
        self._start()
        self._engage()
        self._brake_ends_tacc()
        self.assertEqual(10, self._ours(10))
        # the override: our steering is blocked from its first frame, also held and after the release
        self.assertEqual(0, self._ours(20, epas=override))
        self.assertFalse(self.safety.get_lateral_engaged())
        self.assertEqual(0, self._ours(100))
        # TACC again: armed again
        self._tacc(True)
        self.assertTrue(self.safety.get_lateral_engaged())
        self.assertEqual(50, self._ours(50))
        self._brake_ends_tacc()
        self.assertEqual(50, self._ours(50))

  def test_steering_override_with_tacc_ends_both(self):
    self._engage()
    self.assertEqual(0, self._ours(10, epas=dict(torque=6.0)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_lateral_engaged())
    self.assertEqual(0, self._ours(100))
    # TACC off and on again
    self._tacc(False)
    self._tacc(True)
    self.assertEqual(50, self._ours(50))

  def test_override_held_before_tacc_is_not_an_edge(self):
    # the override held from before the engagement: TACC still engages and arms (only the rising edge ends, like controls)
    self._drive(epas=dict(hands_on_level=3))
    self._tacc(False)
    self._tacc(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_lateral_engaged())
    self._drive(epas=dict(hands_on_level=3))
    self.assertTrue(self.safety.get_lateral_engaged())
    self._drive()
    self.assertTrue(self.safety.get_lateral_engaged())
    # a new rising edge ends it
    self._drive(epas=dict(hands_on_level=3))
    self.assertFalse(self.safety.get_lateral_engaged())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_below_override_keeps_steering(self):
    self._engage()
    self._brake_ends_tacc()
    for epas in (dict(hands_on_level=2), dict(torque=4.9), dict(torque=-4.9), dict(eac_status=0, eac_error_code=8)):
      self.assertEqual(10, self._ours(10, epas=epas))
      self.assertTrue(self.safety.get_lateral_engaged())

  def test_stock_lkas_after_brake_not_latched(self):
    # P2: stock LANE_KEEP_ASSIST (and the other stock types but ANGLE) starting while always-on lateral steers after the brake
    for stock_type in range(2, 8):
      with self.subTest(stock_type=stock_type):
        self._start()
        self._engage()
        self._brake_ends_tacc()
        self.assertEqual(5, self._ours(5))
        self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
        self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
        self.assertEqual(-1, self._fwd_488())  # not forwarded, ours goes on
        self.assertEqual(50, self._ours(50))
        self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
        self.assertEqual(50, self._ours(50))

  def test_stock_lkas_while_our_none_latches(self):
    # our NONE last (always-on lateral paused): a stock rising edge latches as with TACC
    self._engage()
    self._brake_ends_tacc()
    self.assertEqual(5, self._ours(5, control_type=NONE))
    self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
    self.assertTrue(self._rx(self._angle_cmd(0, LKAS, bus=2)))
    self.assertEqual(0, self._fwd_488())
    self.assertEqual(0, self._ours(5))
    self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
    self.assertEqual(5, self._ours(5))

  def test_stock_autosteer_ends_arming(self):
    # plan 1-4: TACC with the car's Autosteer setting on - the stock ANGLE_CONTROL after the engagement
    self._drive()
    self._tacc(False)
    self._tacc(True)
    self.assertTrue(self.safety.get_lateral_engaged())
    self.assertTrue(self._tx(self._angle_cmd(0, NONE)))  # comma does not engage (NO_ENTRY), sends NONE
    for _ in range(25):
      self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
      self.assertEqual(0, self._fwd_488())
    self.assertFalse(self.safety.get_lateral_engaged())
    # the brake ends that stock TACC and the stock Autosteer: comma does not take over
    self._brake_ends_tacc()
    self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
    self.assertEqual(-1, self._fwd_488())
    self.assertEqual(0, self._ours(100))
    # TACC again (the setting off): armed
    self._tacc(True)
    self.assertTrue(self.safety.get_lateral_engaged())
    self.assertEqual(50, self._ours(50))

  def test_stock_autosteer_while_always_on_steers(self):
    # B of 12/10 11:22 unchanged: the stock ANGLE_CONTROL always latches and is forwarded; it also ends always-on lateral
    self._engage()
    self._brake_ends_tacc()
    self.assertEqual(5, self._ours(5))
    self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
    self.assertEqual(0, self._fwd_488())
    self.assertFalse(self.safety.get_lateral_engaged())
    self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
    self.assertEqual(0, self._ours(50))

  def test_standstill_blocks_and_moving_again_allows(self):
    self._engage()
    self._brake_ends_tacc()
    self.assertEqual(0, self._ours(50, speed=0.0, brake=True))  # standing still: blocked
    self.assertTrue(self.safety.get_lateral_engaged())
    self.assertEqual(50, self._ours(50, speed=2.0))  # moving again

  def test_new_tacc_while_armed(self):
    self._engage()
    self._brake_ends_tacc()
    self.assertEqual(10, self._ours(10))  # brake released
    self._tacc(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(50, self._ours(50))


class TestTeslaHW45AlwaysLateralOff(TeslaHW45AlwaysLateralBase):
  """the setting off (no flag): the same frames, lateral_engaged never set, our steering only with controls_allowed"""
  ALT_EXP = ALTERNATIVE_EXPERIENCE.DEFAULT

  def _ours_checked(self, n: int = 1, control_type: int = ANGLE, **drive):
    ok = 0
    for _ in range(n):
      self._drive(**drive)
      sent = self._tx(self._angle_cmd(0, control_type))
      self.assertFalse(self.safety.get_lateral_engaged())
      ok += sent
    return ok

  def test_brake_ends_steering(self):
    self._engage()
    self.assertFalse(self.safety.get_lateral_engaged())
    self._brake_ends_tacc()
    self.assertEqual(0, self._ours_checked(50, brake=True))
    self.assertEqual(0, self._ours_checked(250))

  def test_tacc_off_ends_steering(self):
    self._engage()
    self._tacc(False)
    self.assertEqual(0, self._ours_checked(100))

  def test_steering_override_with_tacc(self):
    self._engage()
    self.assertEqual(0, self._ours_checked(10, epas=dict(torque=6.0)))
    self.assertEqual(0, self._ours_checked(50))
    self._tacc(False)
    self._tacc(True)
    self.assertEqual(50, self._ours_checked(50))

  def test_stock_lkas_latch_follows_controls(self):
    for allowed in (False, True):
      for stock_type in range(2, 8):
        with self.subTest(allowed=allowed, stock_type=stock_type):
          self._start()
          self.safety.set_alternative_experience(self.ALT_EXP)
          self._drive()
          self.safety.set_controls_allowed(allowed)
          self.assertTrue(self._tx(self._angle_cmd(0, ANGLE if allowed else NONE)))
          self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
          self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
          self.assertEqual(-1 if allowed else 0, self._fwd_488())
          self.assertFalse(self.safety.get_lateral_engaged())

  def test_stock_autosteer_then_brake(self):
    self._drive()
    self._tacc(False)
    self._tacc(True)
    self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
    self.assertEqual(0, self._fwd_488())
    self._brake_ends_tacc()
    self.assertTrue(self._rx(self._angle_cmd(0, NONE, bus=2)))
    self.assertEqual(0, self._ours_checked(50))


class TestTeslaHW45AlwaysLateralLateralEngagedOnlyWithFlag(TeslaHW45AlwaysLateralBase):
  def test_same_frames_both_settings(self):
    # one drive with every event of this file: without the flag lateral_engaged stays false and our ANGLE goes through only
    # with controls allowed and nothing latched; with the flag the extra frames are only those after TACC ended
    results = {}
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALWAYS_ON):
      self._start()
      self.safety.set_alternative_experience(alt_exp)
      rows = []
      self._engage()
      for step in range(400):
        brake = 100 <= step < 120
        epas = dict(torque=6.0) if 300 <= step < 305 else None
        if step == 120:
          self._tacc(False)
        if step == 250:
          self._tacc(True)
        self._drive(brake=brake, epas=epas)
        sent = self._tx(self._angle_cmd(0, ANGLE))
        rows.append((self.safety.get_controls_allowed(), sent, self.safety.get_lateral_engaged()))
      results[alt_exp] = rows
    off, on = results[ALTERNATIVE_EXPERIENCE.DEFAULT], results[ALWAYS_ON]
    self.assertTrue(all(not lat for _, _, lat in off))
    self.assertTrue(all(sent == allowed for allowed, sent, _ in off))
    self.assertEqual([r[0] for r in off], [r[0] for r in on])  # controls_allowed the same
    extra = [i for i, (a, b) in enumerate(zip(off, on, strict=True)) if a[1] != b[1]]
    self.assertEqual(list(range(100, 250)), extra)  # the brake and after, until TACC again; the override ends both
    self.assertTrue(all(not on[i][1] for i in range(300, 400)))


if __name__ == "__main__":
  unittest.main()
