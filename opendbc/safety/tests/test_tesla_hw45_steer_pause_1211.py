#!/usr/bin/env python3
"""KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청, 17:59:29 승인 ①B ②B ③A ④ ⑤A): panda tesla.h Gen2 steering pause
(param 4 + 8). A driver override (hands-on level 3, above 5 Nm) no longer disengages: controls_allowed, lateral_engaged
(always-on lateral) and longitudinal stay, only ANGLE_CONTROL is blocked until a frame with hands-on < 3, EAC_AVAILABLE and
|torque| < 0.5 Nm; NONE frames still go through. After that frame our ANGLE_CONTROL goes through again without a new TACC
engagement. The fast override (EAC_INHIBITED with the high angle rate error 9) still disengages as before. Without bit 8 (param 4)
and with bit 8 alone (no Gen2 layout) nothing changes. carcontroller and panda fed the same CAN: no blocked frame.
KOVA kova_teslasoftovimpl_1211: 판다 tesla.h Gen2 핸들 쉼(param 4+8) — 세게 잡음(손 감지 3·5 Nm) = 해제 아님(허락·항시 조향·종방향 그대로),
ANGLE 만 막음(NONE 은 통과), 손 감지 < 3 ∧ EAC_AVAILABLE ∧ 비틀림 < 0.5 Nm 장 뒤엔 TACC 다시 켬 없이 ANGLE 통과 · 빠른 급조향(EAC 오류 9) = 지금처럼
해제 · 비트 8 끔(param 4)·Gen2 없는 비트 8 = 바뀜 0 · carcontroller ↔ 판다 막힘 0."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.can import CANPacker
from opendbc.car.structs import CarParams
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import CAR, TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_tesla_hw45_always_lateral_1210 import ANGLE, NONE, TeslaHW45AlwaysLateralBase

PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
LONG = TeslaSafetyFlags.LONG_CONTROL
OVERRIDES = {"hands_on_level_3": dict(hands_on_level=3, eac_status=0, eac_error_code=3), "torque_5.01nm": dict(torque=5.01),
             "torque_-5.01nm": dict(torque=-5.01), "torque_8nm_level_3": dict(torque=8.0, hands_on_level=3, eac_status=0)}
FAST = dict(eac_status=0, eac_error_code=9)


class TeslaHW45SteerPauseBase(TeslaHW45AlwaysLateralBase):
  SAFETY_PARAM = GEN2 | PAUSE
  ALT_EXP = ALTERNATIVE_EXPERIENCE.DEFAULT

  def _none(self, n: int = 1, **drive):
    """our NONE frames over n frames: how many went through"""
    return self._ours(n, control_type=NONE, **drive)


class TestTeslaHW45SteerPause(TeslaHW45SteerPauseBase):
  def test_param(self):
    self.assertEqual(PAUSE, 8)
    self.assertEqual(self.safety.get_current_safety_param(), 12)
    self.assertEqual(self.safety.get_rx_checks_len(), 8)  # receive checks unchanged

  def test_override_pauses_instead_of_disengage(self):
    for name, override in OVERRIDES.items():
      with self.subTest(override=name):
        self._start()
        self._engage()
        self.assertEqual(10, self._ours(10))
        # held: ANGLE blocked from the first frame, NONE goes through, still engaged, no disengage edge
        self.assertEqual(0, self._ours(20, epas=override))
        self.assertEqual(5, self._none(5, epas=override))
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertFalse(self.safety.get_steering_disengage_prev())
        # the first frame with hands-on < 3, EAC_AVAILABLE and |torque| < 0.5 Nm ends it: ANGLE again, no new TACC engagement
        self.assertEqual(50, self._ours(50))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_resume_needs_all_three(self):
    held = [dict(hands_on_level=2, torque=1.0, eac_status=1), dict(torque=0.5, eac_status=1), dict(torque=-0.5, eac_status=1),
            dict(torque=0.49, eac_status=0, eac_error_code=3), dict(torque=0.0, eac_status=2), dict(torque=0.0, eac_status=3),
            dict(hands_on_level=3, torque=0.0, eac_status=1)]
    for epas in held:
      with self.subTest(epas=epas):
        self._start()
        self._engage()
        self.assertEqual(0, self._ours(5, epas=OVERRIDES["hands_on_level_3"]))
        self.assertEqual(0, self._ours(20, epas=epas))  # still paused
        self.assertTrue(self.safety.get_controls_allowed())
    for torque in (0.49, -0.49, 0.0):
      with self.subTest(torque=torque):
        self._start()
        self._engage()
        self.assertEqual(0, self._ours(5, epas=OVERRIDES["hands_on_level_3"]))
        self.assertEqual(10, self._ours(10, epas=dict(hands_on_level=2, torque=torque, eac_status=1)))

  def test_paused_again(self):
    self._engage()
    for _ in range(3):
      self.assertEqual(0, self._ours(10, epas=dict(torque=6.0)))
      self.assertEqual(10, self._ours(10))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_fast_override_still_disengages(self):
    self._engage()
    self.assertEqual(0, self._ours(1, epas=FAST))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_steering_disengage_prev())
    self.assertEqual(0, self._ours(50))
    # also together with hands-on level 3
    self._start()
    self._engage()
    self.assertEqual(0, self._ours(1, epas=dict(FAST, hands_on_level=3)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_still_disengages_during_pause(self):
    self._engage()
    self.assertEqual(0, self._ours(5, epas=dict(torque=6.0)))
    self._drive(brake=True, epas=dict(torque=6.0))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(0, self._ours(20))

  def test_override_before_engagement(self):
    # held before TACC: TACC still engages, ANGLE waits for the clear frame
    self._drive(epas=OVERRIDES["hands_on_level_3"])
    self._tacc(False)
    self._tacc(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(0, self._ours(5, epas=OVERRIDES["hands_on_level_3"]))
    self.assertEqual(5, self._ours(5))


class TestTeslaHW45SteerPauseLongitudinal(TeslaHW45SteerPauseBase):
  SAFETY_PARAM = GEN2 | PAUSE | LONG

  def _long(self, accel: float):
    values = {"DAS_setSpeed": 30, "DAS_accState": 4, "DAS_aebEvent": 0, "DAS_jerkMin": -1, "DAS_jerkMax": 1,
              "DAS_accelMin": min(accel, 0), "DAS_accelMax": max(accel, 0)}
    return self.packer.make_can_msg_safety("DAS_control", 0, values)

  def test_longitudinal_stays_during_pause(self):
    self._engage()
    self.assertTrue(self._tx(self._long(1.0)))
    for accel in (1.0, -1.0, 0.0):
      self.assertEqual(0, self._ours(5, epas=dict(torque=6.0)))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertTrue(self._tx(self._long(accel)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, 0x2b9))  # the stock DAS_control stays blocked
    self.assertEqual(5, self._ours(5))

  def test_fast_override_ends_longitudinal(self):
    self._engage()
    self.assertEqual(0, self._ours(1, epas=FAST))
    self.assertFalse(self._tx(self._long(1.0)))


class TestTeslaHW45SteerPauseAlwaysOn(TeslaHW45SteerPauseBase):
  ALT_EXP = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL

  def test_always_on_lateral_stays(self):
    for name, override in OVERRIDES.items():
      with self.subTest(override=name):
        self._start()
        self._engage()
        self._brake_ends_tacc()
        self.assertEqual(10, self._ours(10))
        self.assertEqual(0, self._ours(20, epas=override))
        self.assertTrue(self.safety.get_lateral_engaged())
        self.assertEqual(50, self._ours(50))

  def test_fast_override_ends_always_on(self):
    self._engage()
    self._brake_ends_tacc()
    self.assertEqual(0, self._ours(1, epas=FAST))
    self.assertFalse(self.safety.get_lateral_engaged())
    self.assertEqual(0, self._ours(50))


class TestTeslaHW45SteerPauseOff(TeslaHW45SteerPauseBase):
  """param 4 (bit 8 off) and param 8 alone (no Gen2 layout): the override disengages as before"""
  def test_off_disengages(self):
    for param in (GEN2, GEN2 | LONG, PAUSE, 0):
      for name, override in OVERRIDES.items():
        if param & GEN2 == 0 and "level_3" not in name:
          continue  # without the Gen2 layout only the hands-on level disengages
        with self.subTest(param=int(param), override=name):
          self.safety.set_safety_hooks(self.SAFETY_MODEL, int(param))
          self.safety.init_tests()
          self.safety.set_alternative_experience(self.ALT_EXP)
          if param & GEN2:
            self._engage()
          else:
            self.assertTrue(self._rx(self._meas()))
            self.safety.set_controls_allowed(True)
          self.assertTrue(self._rx(self._epas(**override)) if param & GEN2 else self._rx(self._meas(hands_on_level=3)))
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertTrue(self.safety.get_steering_disengage_prev())


class TestTeslaHW45SteerPauseCarControllerAndPanda(unittest.TestCase):
  """carcontroller and panda (the CarParams panda param, 4 + 8) fed the same CAN: no blocked frame, panda stays engaged"""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.CI = CarInterface(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
    cfg = self.CI.CP.safetyConfigs[0]
    self.assertEqual(cfg.safetyParam, GEN2 | PAUSE)
    self.safety.set_safety_hooks(cfg.safetyModel.raw, int(cfg.safetyParam))
    self.safety.init_tests()
    self.parsers = self.CI.can_parsers
    self.CI.update([])
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.frame = 0
    self.t = 0
    self.blocked = []
    self.sent_types = []
    self.allowed = []

  def step(self, lat_active, cruise, torque=0.0, hands_on_level=0, eac_status=1):
    values = merge(CLOSED_DOORS, {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": torque, "EPAS3S_eacStatus": eac_status,
                                                       "EPAS3S_handsOnLevel": hands_on_level, "EPAS3S_internalSAS": 0.0},
                                  "DI_state": {"DI_cruiseState": 2 if cruise else 1},
                                  "ESP_B": {"ESP_wheelSpeedsQF": 1}, "ESP_status": {"ESP_driverBrakeApply": 1},
                                  "DI_speed": {"DI_vehicleSpeed": 0.0},
                                  "ID3A1VCFRONT_vehicleStatus": {"VCFRONT_vehicleStatusPage": self.frame % 2,
                                                                 "VCFRONT_driverBuckleStatus": 1 - self.frame % 2}})
    frames = []
    for key, parser in self.parsers.items():
      for state in parser.message_states.values():
        msg_values = dict(values.get(state.name, {}))
        for sig in state.signals:
          if sig.name.endswith("Counter"):
            msg_values[sig.name] = self.frame % (1 << sig.size)
        frames.append(CanData(*self.packers[key].make_can_msg(state.name, parser.bus, msg_values)))
    self.frame += 1
    self.t += 10_000_000  # 100 Hz, like card
    self.safety.set_timer(self.t // 1000)
    for f in frames:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(f.address, f.src, f.dat))
    self.allowed.append(self.safety.get_controls_allowed())
    self.CI.update([(self.t, frames)])
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = 0.0
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    for addr, dat, bus in sends:
      if addr == 0x488:
        self.sent_types.append((self.frame, dat[2] >> 5))
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked.append((self.frame, hex(addr), dat[2] >> 5 if addr == 0x488 else None))

  def test_no_blocked_frames(self):
    script = ([(False, False)] * 20 + [(False, True)] * 5 + [(True, True)] * 40 +
              [(True, True, 3.0, 3, 0)] * 30 + [(True, True, 0.3, 1, 0)] * 30 + [(True, True)] * 150 +
              [(True, True, 6.0, 3, 0)] * 20 + [(True, True)] * 150 + [(True, True, -5.5)] * 10 + [(True, True)] * 150)
    for row in script:
      self.step(*row)
    self.assertEqual(self.blocked, [])
    self.assertTrue(all(self.allowed[25:]))
    self.assertEqual({t for _, t in self.sent_types}, {0, 1})

    def types(first, last):
      return {t for f, t in self.sent_types if first <= f <= last}
    # frames (card updates, 100 Hz): steering 26-65, override 66-95, released but EAC_INHIBITED 96-125, clear from 126 ->
    # steering again from update 225 (1.0 s = 100 clear updates); 6 Nm 276-295 -> again from 395; -5.5 Nm 446-455 -> 555
    self.assertEqual(types(40, 65), {1})
    self.assertEqual(types(66, 224), {0})
    self.assertEqual(types(227, 275), {1})
    self.assertEqual(types(276, 394), {0})
    self.assertEqual(types(397, 445), {1})
    self.assertEqual(types(446, 554), {0})
    self.assertEqual(types(557, 605), {1})


if __name__ == "__main__":
  unittest.main()
