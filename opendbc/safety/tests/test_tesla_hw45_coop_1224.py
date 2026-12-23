#!/usr/bin/env python3
"""KOVA kova_teslacoop_1224 (janpoo 12/24 06:58:17 글 1585416284307464304 '다시 넣고 문제 없는지 테스트 돌려'; the help itself: janpoo 12/11
17:59:29 글 1580871638021443589 ① B, 20:05:20 글 1580903307629559870 ② B): Tesla Gen2 steering help put back, with panda tesla.h
unchanged (param 4 + 8). The 12/11 test (kova_teslacoop_1211) on today's code, on the HW4.5 Model Y and the Model Y L: carcontroller
and panda fed the same CAN (100 Hz, like card) while the driver pushes up to 2.3 Nm both ways at 26-130 km/h, flips sides, lets go,
pushes out from a request near the lateral accel limit and with a lane change blinker, and through a steering pause in between: no
blocked frame, panda stays engaged, and the help is really there (the angle sent moves off the request). Below 30 km/h the 2.3 Nm and
2.0 Nm pushes start the 12/22 low speed pause (NONE frames), so the largest help there comes from the 1.5 Nm push.
KOVA kova_teslacoop_1224: 테슬라 Gen2 핸들 '도움' 다시 넣기 — 판다 tesla.h 그대로(param 4+8). 12/11 시험을 지금 코드에, HW4.5·Y L 둘로:
carcontroller ↔ 판다 같은 CAN(100 Hz, card 꼴)에 시속 26~130 km 에서 양쪽 2.3 Nm 까지 밀기·쪽 바꿈·놓기·옆 가속 한계 가까운 요청에서 밖으로 밀기·
차선 변경 깜빡이·중간에 쉼 → 막힘 0, 판다 허락 그대로, 보낸 각이 요청에서 실제로 옮겨 감. 시속 30 km 밑은 2.3·2.0 Nm 밀기가 12/22 먼저 쉼(NONE) →
그 속도에서 가장 큰 도움은 1.5 Nm 밀기 몫."""
import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import MAX_LATERAL_ACCEL, get_max_angle_vm
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import CAR, CarControllerParams, GEN2_LOW_SPEED_PAUSE_SPEED, TeslaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
SPEEDS_KPH = (26.0, 30.0, 48.0, 60.0, 78.0, 100.0, 130.0)


class TestTeslaHW45CoopCarControllerAndPanda(unittest.TestCase):
  """carcontroller and panda (the CarParams panda param, 4 + 8) fed the same CAN"""

  def setUp(self, candidate=CAR.TESLA_MODEL_Y_HW45):
    self.safety = libsafety_py.libsafety
    self.CI = CarInterface(get_params(candidate, gen2_fingerprint()))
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
    self.allowed = []
    self.sent = []  # (frame, type, angle sent, request, torque, hands-on level)
    self.VM = VehicleModel(get_gen2_safety_CP())

  def step(self, kph, lat_active=True, cruise=True, torque=0.0, level=0, eac=1, request=0.0, left=False, right=False):
    """one 10 ms update; torque in carState signs (+ = left, EPAS3S_torsionBarTorque is negated)"""
    values = merge(CLOSED_DOORS, {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": -torque, "EPAS3S_eacStatus": eac,
                                                       "EPAS3S_handsOnLevel": level, "EPAS3S_internalSAS": 0.0},
                                  "DI_state": {"DI_cruiseState": 2 if cruise else 1},
                                  "ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": kph, "ESP_vehicleStandstillSts": 0},
                                  "ESP_status": {"ESP_driverBrakeApply": 1},
                                  "DI_speed": {"DI_vehicleSpeed": kph},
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
    CC.actuators.steeringAngleDeg = request
    CC.leftBlinker = left
    CC.rightBlinker = right
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    for addr, dat, bus in sends:
      if addr == 0x488:
        self.sent.append((self.frame, dat[2] >> 5, self.CI.CC.apply_angle_last, request, torque, level))
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked.append((self.frame, hex(addr), dat[2] >> 5 if addr == 0x488 else None))

  def run_case(self, candidate, kph):
    self.setUp(candidate)
    max_angle = get_max_angle_vm(kph / 3.6, self.VM, CarControllerParams)
    for _ in range(20):
      self.step(kph, lat_active=False, cruise=False)
    for _ in range(5):
      self.step(kph, lat_active=False)
    self.v_ego = self.CI.CS.out.vEgo  # 30.0 km/h decodes to 8.3333330 m/s (float32): in the low speed pause band (30.0 km 도 띠 안)
    script = []
    # (n updates, torque, level, request, left, right)
    script += [(40, 0.0, 0, 0.0, False, False)]
    script += [(5, 0.5 + 0.36 * k, 1, 0.0, False, False) for k in range(6)]  # ramp up to 2.3 Nm
    script += [(100, 2.3, 2, 0.0, False, False), (100, -2.3, 2, 0.0, False, False), (60, 0.0, 0, 0.0, False, False)]
    script += [(100, 2.3, 2, 0.9 * max_angle, False, False), (60, -1.7, 1, 0.9 * max_angle, False, False)]
    script += [(80, 1.5, 1, 0.3 * max_angle, True, False), (80, -1.0, 1, 0.3 * max_angle, True, False)]
    script += [(80, -1.5, 1, -0.3 * max_angle, False, True), (30, 0.0, 0, -0.3 * max_angle, False, True)]
    script += [(30, 3.0, 3, 0.0, False, False), (120, 0.0, 0, 0.0, False, False)]  # pause, the 0.5 s wait, back
    script += [(100, 1.5, 1, 0.0, False, False), (100, -2.0, 2, 0.0, False, False), (100, 0.0, 0, 0.0, False, False)]
    for k in range(200):  # a request moving like a curve while the push changes
      script.append((1, 2.3 * math.sin(k / 9.0), 1, 0.5 * max_angle * math.sin(k / 23.0), False, False))
    for n, torque, level, request, left, right in script:
      for _ in range(n):
        self.step(kph, torque=round(torque, 2), level=level, request=request, left=left, right=right,
                  eac=0 if level == 3 else 1)
    return max_angle

  def check(self, candidate):
    for kph in SPEEDS_KPH:
      with self.subTest(candidate=candidate, kph=kph):
        max_angle = self.run_case(candidate, kph)
        self.assertEqual(self.blocked, [])
        self.assertTrue(all(self.allowed[25:]))
        types = {t for _, t, _, _, _, _ in self.sent}
        self.assertEqual(types, {0, 1})
        moved = max(abs(angle - request) for _, t, angle, request, _, _ in self.sent if t == 1)
        # NONE frames while pushing 2.0-2.3 Nm with hands-on level 2 (not the level 3 pause): only the low speed pause
        low_speed_pause = any(t == 0 and level == 2 and abs(tq) >= 2.0 for _, t, _, _, tq, level in self.sent)
        if self.v_ego >= GEN2_LOW_SPEED_PAUSE_SPEED:
          self.assertFalse(low_speed_pause)
          self.assertGreater(moved, 0.4 * max_angle)  # the help moved the angle sent off the request (1.8 m/s^2 = 50 %)
        else:
          # the 12/22 low speed pause: NONE during the 2.3 Nm push (from its 0.2 s), the 1.5 Nm help (1.0 m/s^2 = 28 %) is there
          self.assertTrue(low_speed_pause)
          self.assertGreater(moved, 0.9 * 1.0 / MAX_LATERAL_ACCEL * max_angle)

  def test_no_blocked_frames(self):
    self.check(CAR.TESLA_MODEL_Y_HW45)

  def test_no_blocked_frames_model_y_l(self):
    self.check(CAR.TESLA_MODEL_Y_L)


if __name__ == "__main__":
  unittest.main()
