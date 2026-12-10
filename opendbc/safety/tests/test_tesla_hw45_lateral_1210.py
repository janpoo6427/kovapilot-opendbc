#!/usr/bin/env python3
"""KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): panda tesla.h on the Gen2 layout (param 4).
Stock steering of any type but NONE is latched and forwarded unless openpilot is steering (②A), above 5 Nm torsion bar torque
disengages (②A), the angle limits use steer ratio 14 (①B), the receive checks are unchanged, openpilot may still only send NONE
or ANGLE_CONTROL; the other Tesla layout (param 0) is unchanged. carcontroller and panda together: no blocked message.
KOVA kova_teslasteer_1210: 판다 tesla.h Gen2(param 4) 시험 — 순정 조향 래치·넘김(②A)·5 Nm 해제(②A)·한계 조향비 14(①B)·받기 검사 그대로·
콤마 종류 NONE·ANGLE 만, 다른 테슬라(param 0) 그대로, carcontroller ↔ 판다 막힘 0."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP, get_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import CAR, CarControllerParams, TeslaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import MAX_WRONG_COUNTERS


class TeslaHW45PandaBase(common.SafetyTestBase):
  DBC = "tesla_model3_party"
  SAFETY_MODEL = CarParams.SafetyModel.tesla
  SAFETY_PARAM = TeslaSafetyFlags.GEN2_LAYOUT
  cnt = 0

  def _angle_cmd(self, angle: float, control_type: int, bus: int = 0):
    self.safety.set_timer(self.__class__.cnt * 20000)
    self.__class__.cnt += 1
    return self.packer.make_can_msg_safety("DAS_steeringControl", bus,
                                           {"DAS_steeringAngleRequest": angle, "DAS_steeringControlType": control_type})

  def _meas(self, angle: float = 0.0, torque: float = 0.0, hands_on_level: int = 0):
    return self.packer.make_can_msg_safety("EPAS3S_sysStatus", 0, {"EPAS3S_internalSAS": angle, "EPAS3S_handsOnLevel": hands_on_level,
                                                                  "EPAS3S_eacStatus": 1, "EPAS3S_torsionBarTorque": torque})

  def _pcm(self, enable: bool):
    return self.packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": 2 if enable else 0})

  def _speed_msg(self, speed: float):
    return self.packer.make_can_msg_safety("DI_speed", 0, {"DI_vehicleSpeed": speed * 3.6})

  def _speed(self, speed: float):
    return self._speed_msg(speed)

  def _steering(self):
    """openpilot steering: controls allowed and an ANGLE_CONTROL frame let through"""
    self.assertTrue(self._rx(self._meas()))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._angle_cmd(0, 1)))

  def _fwd_488(self):
    return self.safety.safety_fwd_hook(2, 0x488)


class TestTeslaHW45PandaGen2(TeslaHW45PandaBase):
  def test_rx_checks_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    self.assertEqual(self.safety.get_rx_checks_len(), 9)

  def test_any_stock_type_latches_while_not_steering(self):
    for stock_type in range(1, 8):
      with self.subTest(stock_type=stock_type):
        self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
        self.safety.init_tests()
        self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
        self.assertEqual(-1, self._fwd_488())
        self.assertTrue(self._tx(self._angle_cmd(0, 0)))
        # stock steering starts: forwarded, ours blocked (NONE and ANGLE)
        self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
        self.assertEqual(0, self._fwd_488())
        self.assertFalse(self._tx(self._angle_cmd(0, 0)))
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._tx(self._angle_cmd(0, 1)))
        # stock back to NONE: blocked again, ours allowed
        self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
        self.assertEqual(-1, self._fwd_488())
        self.assertTrue(self._tx(self._angle_cmd(0, 0)))

  def test_stock_autosteer_after_acc_engaged(self):
    # target car order (route 1, three times): DI_state ENABLED 0.03-0.05 s before the stock ANGLE_CONTROL
    self.assertTrue(self._rx(self._pcm(False)))
    self.assertTrue(self._rx(self._pcm(True)))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle_cmd(0, 0)))  # openpilot not steering (NO_ENTRY), sends NONE
    self.assertTrue(self._rx(self._angle_cmd(0, 1, bus=2)))
    self.assertEqual(0, self._fwd_488())
    self.assertFalse(self._tx(self._angle_cmd(0, 0)))
    # pinned before (param 0 / commaai latch): not latched while controls are allowed
    self.safety.set_safety_hooks(self.SAFETY_MODEL, 0)
    self.safety.init_tests()
    self.assertTrue(self._rx(self._pcm(False)))
    self.assertTrue(self._rx(self._pcm(True)))
    self.assertTrue(self._tx(self._angle_cmd(0, 0)))
    self.assertTrue(self._rx(self._angle_cmd(0, 1, bus=2)))
    self.assertEqual(-1, self._fwd_488())

  def test_not_latched_while_openpilot_steering(self):
    for stock_type in range(1, 8):
      with self.subTest(stock_type=stock_type):
        self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
        self.safety.init_tests()
        self._steering()
        self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
        # KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A):
        # the stock ANGLE_CONTROL (1) now latches also while openpilot steers (forwarded, ours blocked); 2-7 unchanged
        # KOVA kova_teslasplit_1210: 순정 종류 1 은 이제 콤마 조향 중에도 잡음(순정 넘김·콤마 막힘), 2~7 은 그대로
        latched = stock_type == 1
        self.assertEqual(0 if latched else -1, self._fwd_488())
        self.assertEqual(not latched, self._tx(self._angle_cmd(0, 1)))
        # our NONE in between: a new stock rising edge latches
        self.assertEqual(not latched, self._tx(self._angle_cmd(0, 0)))
        self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
        self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
        self.assertEqual(0, self._fwd_488())

  def test_lkas_latch_still_there(self):
    # the existing LANE_KEEP_ASSIST latch (rising edge while controls are not allowed) also forwards
    self._steering()
    self.assertTrue(self._rx(self._angle_cmd(0, 3, bus=2)))  # emergency lane keep while steering: not latched
    self.assertEqual(-1, self._fwd_488())
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._rx(self._angle_cmd(0, 2, bus=2)))  # LKAS rising edge, controls not allowed
    self.assertEqual(0, self._fwd_488())
    self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
    self.assertEqual(-1, self._fwd_488())

  def test_torsion_bar_disengage(self):
    for torque, disengage in ((0.0, False), (4.99, False), (5.0, False), (-5.0, False), (5.01, True), (-5.01, True),
                              (20.45, True), (-20.5, True)):
      with self.subTest(torque=torque):
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._rx(self._meas(torque=torque)))
        self.assertEqual(not disengage, self.safety.get_controls_allowed())
        self.assertEqual(disengage, self.safety.get_steering_disengage_prev())
        self.assertTrue(self._rx(self._meas()))
        self.assertEqual(not disengage, self.safety.get_controls_allowed())

  def test_only_none_and_angle(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._meas()))
    for control_type in range(8):
      self.assertEqual(control_type in (0, 1), self._tx(self._angle_cmd(0, control_type)), control_type)

  def test_angle_limit_steer_ratio_14(self):
    vm12, vm14 = VehicleModel(get_safety_CP()), VehicleModel(get_gen2_safety_CP())
    for kph in (30, 50, 90):
      speed = kph / 3.6
      a12, a14 = get_max_angle_vm(speed, vm12, CarControllerParams), get_max_angle_vm(speed, vm14, CarControllerParams)
      angle = round((a12 + a14) / 2, 1)  # above the steer ratio 12 limit, below the 14 one
      for param, allowed in ((self.SAFETY_PARAM, True), (0, False)):
        with self.subTest(kph=kph, param=param):
          self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
          self.safety.init_tests()
          self.safety.set_controls_allowed(True)
          common.AngleSteeringSafetyTest._reset_speed_measurement(self, speed + 1)  # panda fudges the speed by 1 m/s
          self.assertTrue(self._rx(self._meas(angle)))
          self.safety.set_desired_angle_last(round(angle * 10))
          self.assertEqual(allowed, self._tx(self._angle_cmd(angle, 1)))

  def test_rx_checks_still_checked(self):
    # a bad counter on a checked message still makes it invalid and drops controls
    msg = self._speed(0)
    for _ in range(MAX_WRONG_COUNTERS + 1):
      self.safety.set_controls_allowed(True)
      self._rx(msg)
    self.assertFalse(self.safety.get_controls_allowed())


class TestTeslaHW45PandaOtherTesla(TeslaHW45PandaBase):
  SAFETY_PARAM = 0

  def test_only_lkas_latches(self):
    for stock_type in range(1, 8):
      with self.subTest(stock_type=stock_type):
        self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
        self.safety.init_tests()
        self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
        self.assertEqual(0 if stock_type == 2 else -1, self._fwd_488())

  def test_no_torsion_disengage(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._meas(torque=8.0)))
    self.assertTrue(self.safety.get_controls_allowed())


class TestTeslaHW45CarControllerAndPanda(TeslaHW45PandaBase):
  """carcontroller and panda fed the same CAN: every frame carcontroller sends is let through."""

  def setUp(self):
    super().setUp()
    self.CI = CarInterface(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
    self.parsers = self.CI.can_parsers
    self.CI.update([])
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.frame = 0
    self.t = 0
    self.blocked = 0
    self.blocked_at = []
    self.drop_at = []
    self.sent_types = []

  def step(self, stock_type, lat_active, cruise, torque=0.0):
    values = merge(CLOSED_DOORS, {"DAS_steeringControl": {"DAS_steeringControlType": stock_type},
                                  "EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": torque, "EPAS3S_eacStatus": 1},
                                  "DI_state": {"DI_cruiseState": 2 if cruise else 1},
                                  "ESP_B": {"ESP_wheelSpeedsQF": 1}, "ESP_status": {"ESP_driverBrakeApply": 1},
                                  "DI_speed": {"DI_vehicleSpeed": 0.0},  # raw 0 would be -40 km/h: speed mismatch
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
    self.t += 20_000_000
    self.safety.set_timer(self.t // 1000)
    for f in frames:
      was = self.safety.get_controls_allowed()
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(f.address, f.src, f.dat))
      if was and not self.safety.get_controls_allowed() and len(self.drop_at) < 6:
        self.drop_at.append((self.frame, hex(f.address), f.src, bytes(f.dat).hex()))
    self.CI.update([(self.t, frames)])
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = 0.0
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    for addr, dat, bus in sends:
      if addr == 0x488:
        self.sent_types.append(dat[2] >> 5)
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked += 1
        self.blocked_at.append((self.frame, hex(addr), dat[2] >> 5 if addr == 0x488 else None,
                                self.safety.get_controls_allowed()))

  def test_no_blocked_frames(self):
    # stock ACC and Autosteer used without openpilot, then openpilot steering, then the stock system starts while openpilot steers
    script = ([(0, False, False)] * 20 + [(0, False, True)] * 5 + [(1, False, True)] * 30 + [(0, False, True)] * 10 +
              [(0, False, False)] * 10 + [(0, True, True)] * 30 + [(3, True, True)] * 10 + [(0, True, True)] * 10 +
              [(0, True, True, 6.0)] * 5 + [(0, False, False)] * 10)
    for row in script:
      self.step(*row)
    self.assertEqual(self.blocked, 0, (self.blocked_at[:6], self.drop_at))
    self.assertIn(1, self.sent_types)
    self.assertTrue(set(self.sent_types) <= {0, 1})


if __name__ == "__main__":
  unittest.main()
