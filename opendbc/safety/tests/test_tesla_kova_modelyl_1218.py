#!/usr/bin/env python3
"""KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 글 1583222031434915992 'YL 도 활성해줘', 05:50:10 글 1583224815521763551 'B'): panda tesla.h
with the Tesla Model Y L CarParams (no panda C change). The panda param and the panda flags are taken from the Model Y L CarParams opendbc
makes (CarInterface.get_params, the car's flag judgements) - no number written by hand.
KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391 'Y에서 되는 기능은 모두 동일하게 허용'): the Model Y L CarParams give
the HW4.5 param and flags now (12, + 1 with openpilot longitudinal; the automatic cruise and vibration flags), so panda - the same C code -
acts the same on both; kova_modelyl_1218 pinned the Model Y L never + 1 and without flags (test names kept).
- the param is the HW4.5 one (Gen2 layout + steering pause, + 1 with the setting saved on), the flags the HW4.5 ones.
- O1: without openpilot longitudinal no DAS_control acceleration (only acc_state 13 with the inactive accel values), with and without
  controls allowed; with it the acceleration goes through while controls are allowed - the Model Y L and the HW4.5 alike.
- the angle limits are the HW4.5 ones (the same commands at the same speeds are let through or blocked alike).
- O7, what panda cannot tell apart: the stock cruise cancel 13 goes through on the Gen2 param (the car controllers send it alike now); the
  0x3C2 press follows the host flag (the Model Y L CarParams flags have it as the HW4.5 ones: through; without the flag: blocked on both).
- R1, panda side, from openpilot steering (TACC ENABLED, controls allowed, ANGLE through): (1) ENABLED -> STANDBY (2) ENABLED -> PRE_CANCEL ->
  STANDBY (3) the right wheel press on bus 1 then TACC off: controls allowed false at the first DI_state out of the engaged set and ANGLE
  blocked from then (NONE still through), PRE_CANCEL counts as engaged; (4) openpilot off first with TACC still ENABLED: controls stay
  allowed and ANGLE goes through until the heartbeat check (openpilot not engaged) ends them at its third call; the HW4.5 param the same.
KOVA kova_modelyl_1218_b: 판다 tesla.h × Y L CarParams(판다 C 고침 0) — Y L 이 내는 param·비트 = HW4.5(12, 켬이면 13, 자동 크루즈·진동 비트) →
판다 동작 둘 다 같음 · O1 종방향 끔 = 가감속 거부, 켬 = 허락 있을 때 통과 · 각 한계 HW4.5 와 같음 · O7 0x2B9 13 통과·0x3C2 는 호스트 비트(Y L 도 있음) ·
R1 ①②③ 켜짐 집합 밖 첫 0x286 에 허락 거짓·그 뒤 ANGLE 막힘(PRE_CANCEL 은 켜짐) · ④ TACC 남음 = 허락 유지, heartbeat 검사 세 번째에 꺼짐 ·
시험 이름은 앞 일 그대로."""
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import tesla_auto_cruise_supported
from opendbc.car.tesla.teslacan import lane_departure_haptic_supported
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint
from opendbc.car.tesla.values import CAR, TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.test_tesla_hw45_auto_cruise_1211 import (ENABLED, OFF, PRE_CANCEL, STANDBY, STANDSTILL, OVERRIDE, PRE_FAULT,
                                                                    TeslaHW45AutoCruisePandaBase)

Ecu = CarParams.Ecu
YL_FW = b"TeMYG4_Main_0.0.0 (92),Y4OC.E80.003.11.2"
NONE, ANGLE = 0, 1  # DAS_steeringControlType
WHEEL_PRESS = bytes.fromhex("2965000000003100")  # 0x3C2 page 1, VCLEFT_swcRightPressed 2
WHEEL_IDLE = bytes.fromhex("2955000000003100")


def car_params(candidate, alpha_long=False):
  car_fw = [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=YL_FW)] if candidate == CAR.TESLA_MODEL_Y_L else []
  return CarInterface.get_params(candidate, gen2_fingerprint(), car_fw, alpha_long, False, False)


def panda_param(CP) -> int:
  assert [c.safetyModel for c in CP.safetyConfigs] == [CarParams.SafetyModel.tesla]
  return int(CP.safetyConfigs[0].safetyParam)


def panda_flags(CP) -> int:
  """the Tesla panda flags the car allows (card sets them only where the car judgement says so; always-on lateral is judged in kovapilot)"""
  flags = 0
  if tesla_auto_cruise_supported(CP):
    flags |= ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  if lane_departure_haptic_supported(CP):
    flags |= ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
  return flags


YL_CP = car_params(CAR.TESLA_MODEL_Y_L)
YL_PARAM = panda_param(YL_CP)
YL_FLAGS = panda_flags(YL_CP)
YL_LONG_PARAM = panda_param(car_params(CAR.TESLA_MODEL_Y_L, alpha_long=True))
HW45_PARAM = panda_param(car_params(CAR.TESLA_MODEL_Y_HW45))
HW45_FLAGS = panda_flags(car_params(CAR.TESLA_MODEL_Y_HW45))
HW45_LONG_PARAM = panda_param(car_params(CAR.TESLA_MODEL_Y_HW45, alpha_long=True))


class TestTeslaModelYLPanda(TeslaHW45AutoCruisePandaBase):
  SAFETY_PARAM = YL_PARAM
  ALT_EXP = YL_FLAGS

  def _angle(self, angle: float, control_type: int, dt_ms: float = 20.0):
    self._at(dt_ms)
    return self.packer.make_can_msg_safety("DAS_steeringControl", 0, {"DAS_steeringAngleRequest": angle,
                                                                      "DAS_steeringControlType": control_type})

  def _long(self, acc_state: int, accel_min: float = 0.0, accel_max: float = 0.0):
    self._at(40)
    return self.packer.make_can_msg_safety("DAS_control", 0, {"DAS_setSpeed": 40, "DAS_accState": acc_state, "DAS_aebEvent": 0,
                                                              "DAS_jerkMin": 0, "DAS_jerkMax": 0,
                                                              "DAS_accelMin": accel_min, "DAS_accelMax": accel_max})

  def _steering(self, param=None):
    """openpilot steering: TACC ENABLED (controls allowed on its rising edge) and an ANGLE frame let through"""
    self._start(param)
    self._rx_at(self._meas())
    self._rx_at(self._speed(10.0))
    self._rx_at(self._state(STANDBY))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx_at(self._state(ENABLED))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle(0, ANGLE)))

  def test_param_is_the_hw45_one_without_longitudinal(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the Model Y L never + 1 and without flags -> the HW4.5
    # param with the setting off and on and the HW4.5 flags (the name stays). KOVA kova_modelyl_1218_b: 기대값 +1·비트 없음 → HW4.5 와 같음
    self.assertEqual(YL_PARAM, HW45_PARAM)
    self.assertEqual(YL_LONG_PARAM, HW45_LONG_PARAM)  # the setting saved on: + 1 as on the HW4.5
    self.assertEqual(YL_PARAM & TeslaSafetyFlags.LONG_CONTROL, 0)
    self.assertEqual(YL_PARAM, TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE)
    self.assertEqual(HW45_LONG_PARAM, HW45_PARAM | TeslaSafetyFlags.LONG_CONTROL)  # the HW4.5 with the setting: + 1 as before
    self.assertEqual(YL_FLAGS, HW45_FLAGS)
    self.assertEqual(YL_FLAGS, ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE | ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
    self.assertEqual(self.safety.get_current_safety_param(), YL_PARAM)
    self.assertEqual(self.safety.get_rx_checks_len(), 8)

  def test_o1_no_acceleration(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): the Model Y L without the setting as before (no acceleration);
    # pinned the HW4.5 with openpilot longitudinal as the only one to take it -> the Model Y L with the setting too (the name stays).
    # KOVA kova_modelyl_1218_b: 기대값 가감속은 HW4.5 종방향 켬만 → Y L 종방향 켬도 같이 통과
    for allowed in (False, True):
      with self.subTest(allowed=allowed):
        self._start()
        self.safety.set_controls_allowed(allowed)
        self.assertFalse(self._tx(self._long(4, -1.0, 1.0)))  # ACC_ON with acceleration
        self.assertFalse(self._tx(self._long(4)))             # ACC_ON at the inactive values
        self.assertFalse(self._tx(self._long(13, -1.0, 0.0)))  # cancel with acceleration
    # the Model Y L and the HW4.5 with openpilot longitudinal take the same frame while controls are allowed
    for param in (YL_LONG_PARAM, HW45_LONG_PARAM):
      with self.subTest(param=param):
        self._start(param)
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._tx(self._long(4, -1.0, 1.0)))

  def test_o7_cancel_goes_through(self):
    # panda lets the cancel through on the Gen2 param (the Model Y L and the HW4.5 car controllers send it alike now)
    for allowed in (False, True):
      with self.subTest(allowed=allowed):
        self._start()
        self.safety.set_controls_allowed(allowed)
        self.assertTrue(self._tx(self._long(13)))

  def test_o7_wheel_press_follows_the_host_flag(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the Model Y L flags without the automatic cruise
    # flag (press blocked) -> its flags are the HW4.5 ones (press through); without the flag blocked on both (the name stays).
    # KOVA kova_modelyl_1218_b: 기대값 Y L 비트 없음(누름 거부) → HW4.5 와 같은 비트(통과), 비트 없으면 둘 다 거부
    for param, flags in ((YL_PARAM, YL_FLAGS), (HW45_PARAM, HW45_FLAGS)):
      with self.subTest(param=param, flags=flags):
        self._start(param, flags)
        self._ready()
        self.assertTrue(self._press())
        self._start(param, 0)
        self._ready()
        self.assertFalse(self._press())

  def test_angle_limits_are_the_hw45_ones(self):
    def run(param):
      out = []
      for speed in (0.0, 3.0, 10.0, 20.0, 35.0):
        self._start(param)
        self._rx_at(self._meas())
        self._rx_at(self._speed(speed))
        self.safety.set_controls_allowed(True)
        last = 0.0
        for target in (0.5, 2.0, 5.0, 12.0, 30.0, 80.0, 200.0, 359.0, 361.0, -5.0, -40.0):
          ok = bool(self._tx(self._angle(target, ANGLE)))
          out.append((speed, last, target, ok))
          if ok:
            last = target
      return out
    yl, hw45 = run(YL_PARAM), run(HW45_PARAM)
    self.assertEqual(yl, hw45)
    self.assertTrue(any(ok for *_, ok in yl) and not all(ok for *_, ok in yl))

  def _r1(self, out_states, param=None):
    """TACC leaves the engaged set through out_states; returns [(state, controls allowed, ANGLE through, NONE through)] per DI_state"""
    self._steering(param)
    rows = []
    for state in out_states:
      self._rx_at(self._state(state), dt_ms=100)  # DI_state every 0.1 s
      allowed = bool(self.safety.get_controls_allowed())
      rows.append((state, allowed, bool(self._tx(self._angle(0, ANGLE))), bool(self._tx(self._angle(0, NONE)))))
    return rows

  def test_r1_tacc_off_ends_controls_at_its_first_frame(self):
    for param in (YL_PARAM, HW45_PARAM):
      with self.subTest(param=param):
        # (1) ENABLED -> STANDBY
        self.assertEqual(self._r1([STANDBY, STANDBY], param), [(STANDBY, False, False, True)] * 2)
        # (2) ENABLED -> PRE_CANCEL -> STANDBY: PRE_CANCEL is engaged
        self.assertEqual(self._r1([PRE_CANCEL, PRE_CANCEL, STANDBY], param),
                         [(PRE_CANCEL, True, True, True)] * 2 + [(STANDBY, False, False, True)])
        # every state out of the engaged set ends it, every one in it keeps it
        for state in (OFF, STANDBY, 5):  # 5 FAULT
          self.assertEqual(self._r1([state], param)[0][:3], (state, False, False))
        for state in (ENABLED, STANDSTILL, OVERRIDE, PRE_FAULT, PRE_CANCEL):
          self.assertEqual(self._r1([state], param)[0][:3], (state, True, True))

  def test_r1_wheel_press_then_tacc_off(self):
    for param in (YL_PARAM, HW45_PARAM):
      with self.subTest(param=param):
        self._steering(param)
        for _ in range(3):  # the press on bus 1 (0.3 s): panda does not read it here, controls stay
          self._rx_at(self._swc(WHEEL_PRESS), dt_ms=100)
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self._tx(self._angle(0, ANGLE)))
        self._rx_at(self._swc(WHEEL_IDLE), dt_ms=100)
        self._rx_at(self._state(STANDBY), dt_ms=10)  # TACC off after the release
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertFalse(self._tx(self._angle(0, ANGLE)))
        self.assertTrue(self._tx(self._angle(0, NONE)))

  def test_r1_openpilot_off_first_tacc_stays(self):
    for param in (YL_PARAM, HW45_PARAM):
      with self.subTest(param=param):
        self._steering(param)
        self.safety.safety_heartbeat(True)
        self.safety.safety_heartbeat_check()
        self.assertTrue(self.safety.get_controls_allowed())
        # openpilot disengages (pandad sends the heartbeat with selfdriveState.enabled false), TACC stays ENABLED
        self.safety.safety_heartbeat(False)
        rows = []
        for _ in range(4):  # the panda firmware calls the check at 1 Hz
          self._rx_at(self._state(ENABLED), dt_ms=100)
          self.safety.safety_heartbeat_check()
          rows.append((bool(self.safety.get_controls_allowed()), bool(self._tx(self._angle(0, ANGLE)))))
        self.assertEqual(rows, [(True, True), (True, True), (False, False), (False, False)])


if __name__ == "__main__":
  unittest.main()
