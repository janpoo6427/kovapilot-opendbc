"""KOVA kova_hillhold_fix_1201: standstill hold frame (standstill_hold.py), the AUTO HOLD / parking brake / rolling backward
reads (carstate.update_canfd_hold_state) and the SCC_CONTROL frame the controller sends while held."""
import math
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import CanBus, create_acc_control, create_acc_control_from_stock
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.standstill_hold import (GRAVITY, JERK_STEP, LAUNCH_ACCEL_MAX, LAUNCH_MAX_FRAMES, HoldFrame,
                                                 StandstillHold, slope_accel)
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS, ioniq9
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarControl
from opendbc.car.hyundai.carstate import BLINDSPOT_FRESH_NS

DBC_NAME = "hyundai_canfd_generated"


def pitch(deg):
  return [0.0, math.radians(deg), 0.0]


def cc(hold):
  c = CarControl.new_message()
  c.kovaStandstillHold = hold
  c.orientationNED = pitch(10.2)
  return c.as_reader()


def must(frame: HoldFrame | None) -> HoldFrame:
  assert frame is not None
  return frame


def decode_scc(msg):
  addr, dat, bus = msg
  parser = CANParser(DBC_NAME, [("SCC_CONTROL", math.nan)], bus)
  parser.update([(STEP_NS, [CanData(addr, dat, bus)])])
  return parser.vl["SCC_CONTROL"]


class TestSlopeAccel(unittest.TestCase):
  def test_flat_downhill_and_unknown(self):
    for orientation in ([], [0.0, math.nan, 0.0], pitch(0.0), pitch(1.4), pitch(-5.0)):
      self.assertEqual(slope_accel(orientation), 0.0)

  def test_uphill(self):
    self.assertAlmostEqual(slope_accel(pitch(1.5)), GRAVITY * math.sin(math.radians(1.5)), places=5)
    self.assertAlmostEqual(slope_accel(pitch(10.2)), GRAVITY * math.sin(math.radians(10.2)), places=5)  # 7ba 20:37:24
    self.assertEqual(slope_accel(pitch(15.0)), LAUNCH_ACCEL_MAX)


class TestStandstillHoldFrame(unittest.TestCase):
  def test_hold_goes_to_stop_accel_within_the_jerk_step(self):
    hold = StandstillHold(-2.0)
    last, values = 0.0, []
    for _ in range(25):
      frame = must(hold.update(True, False, 0.0, last, 0.0))
      self.assertTrue(frame.stop_req)
      self.assertEqual(frame.accel_raw, -2.0)
      self.assertLessEqual(abs(frame.accel - last), JERK_STEP + 1e-9)
      last = frame.accel
      values.append(last)
    self.assertAlmostEqual(values[0], -JERK_STEP)
    self.assertAlmostEqual(values[-1], -2.0)
    self.assertTrue(all(v <= 0.0 for v in values))

  def test_let_go_without_longitudinal_at_once(self):
    hold = StandstillHold(-2.0)
    hold.update(True, False, 0.0, 0.0, 1.7)
    self.assertIsNone(hold.update(False, False, 0.0, -2.0, 1.7))
    self.assertFalse(hold.held)

  def test_let_go_on_flat_ground_at_once(self):
    hold = StandstillHold(-2.0)
    hold.update(True, True, 0.0, 0.0, 0.0)
    self.assertIsNone(hold.update(False, True, 0.5, -2.0, 0.0))

  def test_launch_keeps_stop_req_until_the_slope_is_held(self):
    slope = slope_accel(pitch(10.2))
    hold = StandstillHold(-2.0)
    hold.update(True, True, -2.0, -2.0, slope)
    last, frames = -2.0, []
    while True:
      frame = hold.update(False, True, 0.3, last, slope)
      if frame is None:
        break
      frames.append(frame)
      last = frame.accel
      self.assertLess(len(frames), LAUNCH_MAX_FRAMES + 2)
    self.assertTrue(all(f.stop_req for f in frames[:-1]))
    self.assertFalse(frames[-1].stop_req)
    self.assertGreaterEqual(frames[-1].accel + 1e-6, slope)
    self.assertTrue(all(f.accel + 1e-6 < slope for f in frames[:-1]))
    self.assertTrue(all(f.accel_raw == slope for f in frames))  # at least the slope while the planner asks 0.3
    self.assertIsNone(hold.update(False, True, 0.3, last, slope))

  def test_launch_time_limit(self):
    hold = StandstillHold(-2.0)
    hold.update(True, True, -2.0, -2.0, 1.0)
    frames = [must(hold.update(False, True, 0.5, -2.0, 1.0)) for _ in range(LAUNCH_MAX_FRAMES)]
    self.assertTrue(all(f.stop_req for f in frames[:-1]))
    self.assertFalse(frames[-1].stop_req)

  def test_launch_only_when_the_planner_accelerates(self):
    hold = StandstillHold(-2.0)
    hold.update(True, True, -2.0, -2.0, 1.0)
    self.assertIsNone(hold.update(False, True, -0.5, -2.0, 1.0))

  def test_never_held_without_request(self):
    self.assertIsNone(StandstillHold(-2.0).update(False, True, 1.0, 0.0, 1.7))


class TestHoldFrameValues(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.CAN = SimpleNamespace(ECAN=0)
    self.hud = SimpleNamespace(leadDistanceBars=2)

  def test_cruise_off_hold_frame(self):
    for build in (lambda h: create_acc_control(self.packer, self.CAN, False, 0.0, 0.0, False, False, 0, self.hud, hold=h),
                  lambda h: create_acc_control_from_stock(self.packer, self.CAN, False, 0.0, 0.0, False, False, 0, self.hud,
                                                          {"COUNTER": 3}, hold=h)):
      normal = decode_scc(build(None))
      self.assertEqual((normal["ACCMode"], normal["StopReq"], normal["aReqValue"]), (0, 0, 0))
      held = decode_scc(build(HoldFrame(-2.0, -0.5, True)))
      self.assertEqual((held["ACCMode"], held["StopReq"]), (1, 1))
      self.assertAlmostEqual(held["aReqValue"], -0.5, places=2)
      self.assertAlmostEqual(held["aReqRaw"], -2.0, places=2)
      self.assertEqual(held["JerkLowerLimit"], 5)
      released = decode_scc(build(HoldFrame(1.7, 1.7, False)))
      self.assertEqual((released["ACCMode"], released["StopReq"]), (1, 0))


class TestControllerHold(unittest.TestCase):
  def interface(self):
    helper = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), True, False, False)
    self.assertTrue(CP.openpilotLongitudinalControl)
    CI = CarInterface(CP)
    CI.update([(STEP_NS, [])])
    return CI

  def scc_frames(self, CI, CC, frames):
    out = []
    for i in range(frames):
      _, sends = CI.apply(CC, (i + 2) * STEP_NS)
      out += [decode_scc(m) for m in sends if m[0] == 0x1A0]
    return out

  def test_cruise_off_hold_and_release(self):
    CI = self.interface()
    values = self.scc_frames(CI, cc(True), 50)
    self.assertEqual(len(values), 25)
    self.assertTrue(all(v["ACCMode"] == 1 and v["StopReq"] == 1 for v in values))
    self.assertTrue(all(v["aReqValue"] <= 0 for v in values))
    self.assertAlmostEqual(values[-1]["aReqValue"], -2.0, places=2)
    v = self.scc_frames(CI, cc(False), 2)[-1]
    self.assertEqual((v["ACCMode"], v["StopReq"], v["aReqValue"]), (0, 0, 0))

  def test_no_hold_no_change(self):
    CI = self.interface()
    v = self.scc_frames(CI, cc(False), 2)[-1]
    self.assertEqual((v["ACCMode"], v["StopReq"], v["aReqValue"]), (0, 0, 0))


class TestHoldState(unittest.TestCase):
  def run_frames(self, CI, packer, msgs, frames=5, t0=STEP_NS):
    CS = None
    t = t0
    for _ in range(frames):
      CS = CI.update([(t, [CanData(*packer.make_can_msg(name, CanBus(CI.CP).ECAN, values)) for name, values in msgs])])
      t += STEP_NS
    return CS, t

  def test_auto_hold_lamp(self):
    # 7ba segment 2: stock AUTO HOLD after a brake stop AVH_Sta 1 / AVH_LAMP 2; openpilot's own hold AVH_Sta 1 / AVH_LAMP 3
    _, CI, packer = ioniq9()
    CS, _ = self.run_frames(CI, packer, [("ESP_STATUS", {"AVH_Sta": 1, "AVH_LAMP": 2})])
    self.assertTrue(CS.brakeHoldActive)
    _, CI, packer = ioniq9()
    CS, _ = self.run_frames(CI, packer, [("ESP_STATUS", {"AVH_Sta": 1, "AVH_LAMP": 3})])
    self.assertFalse(CS.brakeHoldActive)
    _, CI, packer = ioniq9()
    CS, _ = self.run_frames(CI, packer, [("ESP_STATUS", {"AVH_Sta": 2, "AVH_LAMP": 3})])
    self.assertFalse(CS.brakeHoldActive)

  def test_auto_hold_stale_frame(self):
    _, CI, packer = ioniq9()
    CS, t = self.run_frames(CI, packer, [("ESP_STATUS", {"AVH_Sta": 1, "AVH_LAMP": 2})], frames=1)
    self.assertTrue(CS.brakeHoldActive)
    CS, _ = self.run_frames(CI, packer, [("BLINKERS", {})], frames=BLINDSPOT_FRESH_NS // STEP_NS + 1, t0=t)
    self.assertFalse(CS.brakeHoldActive)

  def test_parking_brake(self):
    _, CI, packer = ioniq9()
    CS, _ = self.run_frames(CI, packer, [("TCS", {"ESC_PrkBrkActvSta": 1})])
    self.assertTrue(CS.parkingBrake)
    for value in (0, 2, 3):
      _, CI, packer = ioniq9()
      CS, _ = self.run_frames(CI, packer, [("TCS", {"ESC_PrkBrkActvSta": value})])
      self.assertFalse(CS.parkingBrake)

  def test_rolling_backward(self):
    cases = {(0, 1, 0, 0): True, (0, 0, 0, 1): True, (0, 1, 0, 1): True, (1, 0, 1, 0): False, (1, 1, 0, 0): False,
             (0, 0, 0, 0): False}
    for (fwd, back, fwd2, back2), expected in cases.items():
      _, CI, packer = ioniq9()
      CS, _ = self.run_frames(CI, packer, [("WHEEL_SPEEDS", {"MOVING_FORWARD": fwd, "MOVING_BACKWARD": back,
                                                             "MOVING_FORWARD2": fwd2, "MOVING_BACKWARD2": back2})])
      self.assertEqual(CS.kovaRollingBackward, expected, (fwd, back, fwd2, back2))

  def test_pedal_depth(self):
    # kova_holdrel_1202: carState.kovaGasDepth = ACCELERATOR_PEDAL / 255 on CAN-FD EVs (7cb 72: 202 = 79 %)
    for raw, gas in ((0, 0.0), (1, 1 / 255), (13, 13 / 255), (51, 0.2), (202, 202 / 255), (255, 1.0)):
      _, CI, packer = ioniq9()
      CS, _ = self.run_frames(CI, packer, [("ACCELERATOR", {"ACCELERATOR_PEDAL": raw})])
      self.assertAlmostEqual(CS.kovaGasDepth, gas, places=6, msg=raw)
      self.assertEqual(CS.gasPressed, raw > 0, raw)


if __name__ == "__main__":
  unittest.main()
