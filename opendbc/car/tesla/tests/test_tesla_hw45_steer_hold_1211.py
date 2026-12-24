#!/usr/bin/env python3
"""KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A', 글 1580904340313481348): the hold after a lane change the
driver ended against it during the Tesla Model Y HW4.5 steering pause, car side. CarControl.kovaSteerHold with latActive on the
Gen2 layout with the pause bit steers as the pause (DAS_steeringControl NONE at the measured angle, no cruise cancel, no
steeringDisengage) and carState.kovaSteerPause is true from the next update. When the hold ends the pause rule takes the wheel
back: at once with the slow start when the driver has let go for 1.0 s already, else after it. Without latActive, with the bit
off and on other Teslas it changes nothing; only the Tesla car controller reads it; panda blocks no frame (NONE is always
allowed, panda C unchanged).
KOVA kova_teslasoftovimpl_1211 4차: 붙듦 차 쪽 — 쉼과 같은 조향(NONE·지금 각·TACC 끄기 0·해제 0)·다음 갱신부터 kovaSteerPause 참 · 풀리면 쉼
규칙대로(이미 1.0초 손 뗐으면 곧바로 천천히) · latActive 거짓·비트 끔·다른 테슬라 = 그대로 · 테슬라 carcontroller 만 읽음 · 판다 막힘 0."""
import unittest
from pathlib import Path

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.can import CANPacker
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR, HANDS_ON_3, RESUME_UPDATES, Drive, hw45_CP
from opendbc.car.tesla.values import CAR, CarControllerParams, GEN2_PAUSE_RESUME_ANGLE_ACCEL, TeslaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
CAR_DIR = Path(__file__).resolve().parents[2]


class HoldDrive(Drive):
  def run(self, n, epas, lat_active=True, angle=0.0, hold=False):
    """Drive.run with CarControl.kovaSteerHold: every (carState, steer_pause, [our 0x488 types], [our 0x2B9], apply angle)"""
    out = []
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.kovaSteerHold = hold
    CC.actuators.steeringAngleDeg = angle
    for _ in range(n):
      CS = self.h.belt(1, 1, self.values(epas))
      _, sends = self.h.CI.apply(CC.as_reader(), self.h.t)
      out.append((CS, self.h.CI.CS.steer_pause, [dat[2] >> 5 for addr, dat, _ in sends if addr == 0x488],
                  [dat for addr, dat, _ in sends if addr == 0x2B9], self.h.CI.CC.apply_angle_last))
    return out


def types(rows):
  return {t for row in rows for t in row[2]}


def bit_off_CP():
  CP = hw45_CP()
  CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
  return CP


class TestHW45SteerHoldField(unittest.TestCase):
  def test_field(self):
    field = structs.CarControl.schema.fields["kovaSteerHold"]
    self.assertEqual(field.proto.ordinal.explicit, 25)
    self.assertEqual(structs.CarControl.schema.fields["kovaTurnSignalHold"].proto.ordinal.explicit, 24)
    self.assertFalse(structs.CarControl().kovaSteerHold)

  def test_only_the_tesla_car_controller_reads_it(self):
    def reads(p):
      return any("kovaSteerHold" in line and not line.strip().startswith("#") for line in p.read_text().splitlines())
    readers = sorted(str(p.relative_to(CAR_DIR)) for p in CAR_DIR.rglob("*.py") if "tests" not in p.parts and reads(p))
    self.assertEqual(readers, ["tesla/carcontroller.py"])


class TestHW45SteerHold(unittest.TestCase):
  def test_hold_steers_as_the_pause(self):
    d = HoldDrive()
    self.assertEqual(types(d.run(20, CLEAR)), {1})
    rows = d.run(60, CLEAR, angle=10.0, hold=True)
    self.assertEqual(types(rows), {0})
    for cs, paused, _, das, angle in rows:
      self.assertFalse(paused)  # the pause itself is not on
      self.assertFalse(cs.steeringDisengage)
      self.assertEqual(das, [])  # no cruise cancel (0x2B9 13)
      self.assertEqual(angle, 0.0)  # the measured angle
    self.assertFalse(rows[0][0].kovaSteerPause)  # the update before the first held step
    self.assertTrue(all(row[0].kovaSteerPause for row in rows[1:]))

  def test_hold_after_the_driver_let_go_takes_back_at_once_slowly(self):
    for kph in (20.0, 60.0):
      with self.subTest(kph=kph):
        d = HoldDrive(kph=kph)
        d.run(10, CLEAR)
        d.run(10, HANDS_ON_3, hold=True)  # the pause and the hold from (2)
        held = d.run(RESUME_UPDATES + 50, CLEAR, angle=30.0, hold=True)
        self.assertTrue(held[RESUME_UPDATES - 2][1] and not held[RESUME_UPDATES][1])  # the pause ends after 1.0 s
        self.assertEqual(types(held), {0})  # the hold keeps steering off
        self.assertTrue(all(row[0].kovaSteerPause for row in held))
        rows = d.run(120, CLEAR, angle=30.0)
        self.assertEqual((rows[0][2] or rows[1][2]), [1])  # the hold ends: steering again at once (the first 0x488)
        self.assertFalse(rows[1][0].kovaSteerPause)
        sent = [row[4] for row in rows if row[2]]
        deltas = [b - a for a, b in zip([0.0] + sent, sent, strict=False)]
        VM = VehicleModel(get_gen2_safety_CP())
        normal = min(get_max_angle_delta_vm(max(kph / 3.6, 1), VM, CarControllerParams), CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
        step = GEN2_PAUSE_RESUME_ANGLE_ACCEL * 0.02 * 0.02
        for k, delta in enumerate(deltas[:20], start=1):  # the slow start of the pause rule
          # KOVA kova_teslayield_1224: was self.assertAlmostEqual(delta, min(step * k, normal), places=6) (the 300 deg/s^2 growth itself)
          self.assertLessEqual(delta, min(step * k, normal) + 1e-6)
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

  def test_hold_end_before_the_pause_rule_waits_for_it(self):
    d = HoldDrive()
    d.run(10, CLEAR)
    d.run(10, HANDS_ON_3, hold=True)
    d.run(40, CLEAR, hold=True)  # let go 0.4 s, the hold ends
    rows = d.run(RESUME_UPDATES - 41, CLEAR)
    self.assertEqual(types(rows), {0})
    self.assertTrue(all(row[1] and row[0].kovaSteerPause for row in rows))
    rows = d.run(10, CLEAR)
    self.assertFalse(rows[0][1])  # the 100th clear update
    self.assertEqual(types(rows), {1})

  def test_hold_with_the_driver_holding_on_keeps_the_pause(self):
    d = HoldDrive()
    d.run(10, CLEAR)
    d.run(10, HANDS_ON_3, hold=True)
    d.run(30, dict(CLEAR, EPAS3S_handsOnLevel=2, EPAS3S_torsionBarTorque=1.5), hold=True)
    rows = d.run(30, dict(CLEAR, EPAS3S_handsOnLevel=2, EPAS3S_torsionBarTorque=1.5))  # hold off, the hand on: still the pause
    self.assertEqual(types(rows), {0})
    self.assertTrue(all(row[1] for row in rows))

  def test_hold_needs_lat_active(self):
    rows = {}
    for hold in (False, True):
      d = HoldDrive()
      d.run(20, CLEAR)
      rows[hold] = d.run(40, CLEAR, lat_active=False, hold=hold) + d.run(40, CLEAR)
    self.assertEqual([(r[2], r[4], r[0].kovaSteerPause) for r in rows[True]], [(r[2], r[4], r[0].kovaSteerPause) for r in rows[False]])
    self.assertFalse(any(r[0].kovaSteerPause for r in rows[True]))

  def test_bit_off_ignores_it(self):
    out = {}
    for hold in (False, True):
      d = HoldDrive(bit_off_CP())
      self.assertFalse(d.h.CI.CC.gen2_steer_hold_enabled)
      rows = d.run(20, CLEAR, hold=hold) + d.run(60, CLEAR, angle=5.0, hold=hold)
      out[hold] = [(r[2], r[4], r[0].kovaSteerPause, r[0].steeringDisengage) for r in rows]
    self.assertEqual(out[True], out[False])
    self.assertEqual({t for r in out[True] for t in r[0]}, {1})

  def test_other_teslas_ignore_it(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      with self.subTest(candidate=candidate):
        sends = {}
        for hold in (False, True):
          CI = CarInterface(get_params(candidate, gen1_fingerprint()))
          self.assertFalse(CI.CC.gen2_steer_hold_enabled)
          CC = structs.CarControl()
          CC.enabled = CC.latActive = True
          CC.kovaSteerHold = hold
          CC.actuators.steeringAngleDeg = 3.0
          out = []
          for i in range(20):
            cs = CI.update([])
            _, s = CI.apply(CC.as_reader(), (i + 1) * 10_000_000)
            out.append((sorted(s), cs.kovaSteerPause, CI.CS.steer_hold))
          sends[hold] = out
        self.assertEqual(sends[True], sends[False])
        self.assertFalse(any(r[1] or r[2] for r in sends[True]))


class TestHW45SteerHoldCarControllerAndPanda(unittest.TestCase):
  """carcontroller and panda (param 4 + 8) fed the same CAN through a pause, the hold and the take back: no blocked frame"""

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

  def step(self, lat_active, cruise, torque=0.0, hands_on_level=0, eac_status=1, hold=False):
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
    CC.kovaSteerHold = hold
    CC.actuators.steeringAngleDeg = 0.0
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    for addr, dat, bus in sends:
      if addr == 0x488:
        self.sent_types.append((self.frame, dat[2] >> 5))
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked.append((self.frame, hex(addr), dat[2] >> 5 if addr == 0x488 else None))

  def test_no_blocked_frames(self):
    script = ([(False, False)] * 20 + [(False, True)] * 5 + [(True, True)] * 40 +
              [(True, True, 3.0, 3, 0, True)] * 30 + [(True, True, 0.0, 0, 1, True)] * 300 + [(True, True)] * 100 +
              [(True, True, 3.0, 3, 0, True)] * 20 + [(True, True, 0.0, 0, 1, True)] * 30 + [(True, True)] * 150)
    for row in script:
      self.step(*row)
    self.assertEqual(self.blocked, [])
    self.assertTrue(all(self.allowed[25:]))

    def types(first, last):
      return {t for f, t in self.sent_types if first <= f <= last}
    # frames (card updates, 100 Hz): steering 26-65, override with the hold 66-95, the hold with the hands off 96-395 (the pause
    # itself ends at 195) -> steering at once from 396; override 496-515, the hold to 545, the pause until 614 -> steering from 615
    self.assertEqual(types(40, 65), {1})
    self.assertEqual(types(66, 395), {0})
    self.assertEqual(types(397, 495), {1})
    self.assertEqual(types(496, 614), {0})
    self.assertEqual(types(617, 665), {1})


if __name__ == "__main__":
  unittest.main()
