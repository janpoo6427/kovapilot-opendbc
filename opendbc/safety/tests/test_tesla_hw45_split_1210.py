#!/usr/bin/env python3
"""KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A): panda tesla.h on the
Gen2 layout (param 4). A stock ANGLE_CONTROL frame (the stock Autosteer) always latches: also while openpilot steers and without a
rising edge (2 -> 1). While latched the stock DAS_steeringControl is forwarded and ours is blocked; NONE releases. The other stock
types, the other Tesla layout (param 0) and the receive checks are unchanged. carcontroller and panda fed the same CAN: no blocked frame.
KOVA kova_teslasplit_1210: 판다 tesla.h Gen2(param 4) — 순정 종류 1(ANGLE) 장이면 콤마 조향 중이어도·오름이 아니어도 늘 래치(순정 넘김·콤마 막힘),
NONE 에 풂 · 종류 2~7·다른 테슬라(param 0)·받기 검사 그대로 · carcontroller ↔ 판다 막힘 0."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import CAR
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_tesla_hw45_lateral_1210 import TeslaHW45PandaBase

ANGLE = 1  # DAS_steeringControlType ANGLE_CONTROL


class TestTeslaHW45SplitPanda(TeslaHW45PandaBase):
  def _start(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    self.safety.init_tests()

  def test_angle_latches_while_openpilot_steering(self):
    self._steering()
    self.assertEqual(-1, self._fwd_488())
    self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
    self.assertEqual(0, self._fwd_488())  # the stock frame is forwarded
    self.assertFalse(self._tx(self._angle_cmd(0, ANGLE)))  # ours is blocked, NONE too
    self.assertFalse(self._tx(self._angle_cmd(0, 0)))
    self.assertTrue(self.safety.get_controls_allowed())  # the latch only forwards and blocks
    for _ in range(5):
      self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
      self.assertEqual(0, self._fwd_488())
    # NONE releases: the stock frame is blocked again, ours goes through
    self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
    self.assertEqual(-1, self._fwd_488())
    self.assertTrue(self._tx(self._angle_cmd(0, ANGLE)))

  def test_angle_latches_without_rising_edge(self):
    for prev_type in range(2, 8):
      with self.subTest(prev_type=prev_type):
        self._start()
        self._steering()
        # another stock type starts while openpilot steers: not latched (unchanged)
        self.assertTrue(self._rx(self._angle_cmd(0, prev_type, bus=2)))
        self.assertEqual(-1, self._fwd_488())
        self.assertTrue(self._tx(self._angle_cmd(0, ANGLE)))
        # then it turns into ANGLE_CONTROL (no rising edge): latched
        self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
        self.assertEqual(0, self._fwd_488())
        self.assertFalse(self._tx(self._angle_cmd(0, ANGLE)))

  def test_other_types_while_steering_unchanged(self):
    for stock_type in range(2, 8):
      with self.subTest(stock_type=stock_type):
        self._start()
        self._steering()
        for _ in range(3):
          self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
          self.assertEqual(-1, self._fwd_488())
          self.assertTrue(self._tx(self._angle_cmd(0, ANGLE)))

  def test_angle_while_not_steering_unchanged(self):
    # openpilot not steering (controls not allowed, or allowed with our NONE): latched as before
    for allowed in (False, True):
      with self.subTest(allowed=allowed):
        self._start()
        self.safety.set_controls_allowed(allowed)
        self.assertTrue(self._rx(self._meas()))
        self.assertTrue(self._tx(self._angle_cmd(0, 0)))
        self.assertTrue(self._rx(self._angle_cmd(0, ANGLE, bus=2)))
        self.assertEqual(0, self._fwd_488())
        self.assertFalse(self._tx(self._angle_cmd(0, 0)))
        self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
        self.assertEqual(-1, self._fwd_488())
        self.assertTrue(self._tx(self._angle_cmd(0, 0)))

  def test_rx_checks_unchanged(self):
    self.assertEqual(self.safety.get_rx_checks_len(), 8)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    self.assertEqual(self.safety.get_rx_checks_len(), 9)


class TestTeslaHW45SplitPandaOtherTesla(TeslaHW45PandaBase):
  SAFETY_PARAM = 0

  def test_only_lkas_latch(self):
    # other Tesla (param 0): only the LANE_KEEP_ASSIST rising edge while controls are not allowed latches, ANGLE never (unchanged)
    for allowed in (False, True):
      for stock_type in range(1, 8):
        with self.subTest(allowed=allowed, stock_type=stock_type):
          self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
          self.safety.init_tests()
          self.safety.set_controls_allowed(allowed)
          self.assertTrue(self._rx(self._angle_cmd(0, 0, bus=2)))
          self.assertTrue(self._rx(self._angle_cmd(0, stock_type, bus=2)))
          self.assertEqual(0 if (stock_type == 2 and not allowed) else -1, self._fwd_488())


class TestTeslaHW45SplitCarControllerAndPanda(TeslaHW45PandaBase):
  """carcontroller and panda fed the same CAN (the 12/10 lateral harness pattern): the stock Autosteer starts while openpilot steers.
  fwd = the panda decision for the next stock DAS_steeringControl after this update's frames."""

  def setUp(self):
    super().setUp()
    self.CI = CarInterface(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
    self.parsers = self.CI.can_parsers
    self.CI.update([])
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.frame = 0
    self.t = 0
    self.blocked = []
    self.rows = []  # (stock type, our DAS_steeringControlType sent or None, fwd)

  def step(self, stock_type, lat_active, cruise=True):
    values = merge(CLOSED_DOORS, {"DAS_steeringControl": {"DAS_steeringControlType": stock_type},
                                  "EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0, "EPAS3S_eacStatus": 1},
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
    self.t += 20_000_000
    self.safety.set_timer(self.t // 1000)
    for f in frames:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(f.address, f.src, f.dat))
    fwd = self.safety.safety_fwd_hook(2, 0x488)
    self.CI.update([(self.t, frames)])
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = 0.0
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    ours = None
    for addr, dat, bus in sends:
      if addr == 0x488:
        ours = dat[2] >> 5
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked.append((self.frame, hex(addr), dat[2] >> 5 if addr == 0x488 else None))
    self.rows.append((stock_type, ours, fwd))

  def test_stock_autosteer_starts_while_steering(self):
    script = ([(0, False, False)] * 20 + [(0, False, True)] * 5 + [(0, True, True)] * 30 + [(ANGLE, True, True)] * 30 +
              [(0, True, True)] * 10 + [(2, True, True)] * 6 + [(ANGLE, True, True)] * 10 + [(0, True, True)] * 10)
    for row in script:
      self.step(*row)
    self.assertEqual(self.blocked, [])
    steering = self.rows[25:55]
    self.assertIn(ANGLE, [ours for _, ours, _ in steering])
    angle = self.rows[55:85]
    self.assertEqual({ours for _, ours, _ in angle}, {None})  # nothing sent while the stock Autosteer steers
    self.assertEqual({fwd for _, _, fwd in angle}, {0})  # and panda forwards it
    lkas = self.rows[95:101]
    self.assertIn(ANGLE, [ours for _, ours, _ in lkas])  # LANE_KEEP_ASSIST while steering: we keep steering (unchanged)
    self.assertEqual({fwd for _, _, fwd in lkas}, {-1})
    angle2 = self.rows[101:111]
    self.assertEqual({ours for _, ours, _ in angle2}, {None})  # 2 -> 1: latched
    self.assertEqual({fwd for _, _, fwd in angle2}, {0})
    after = self.rows[112:121]
    self.assertIn(ANGLE, [ours for _, ours, _ in after])  # NONE: steering again
    self.assertEqual({fwd for _, _, fwd in after}, {-1})


if __name__ == "__main__":
  unittest.main()
