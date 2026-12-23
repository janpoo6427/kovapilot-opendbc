"""KOVA kova_stopgo2_1223 (janpoo 12/23 16:11:02 message 1585192997786484787, 16:42:17 message 1585200864056975502 '추천대로 진행해줘'
3 A): the standstill hold frame lets go in the frame kovapilot lets go, also on an uphill with openpilot longitudinal accelerating
(StopReq is no longer kept until the sent acceleration holds the slope); while held as before (-2.0 within the jerk step, StopReq).
KOVA: 출발 때 '경사만큼 될 때까지 StopReq 더 쥠(최대 1초)' 뺌 — 놓는 그 장부터 보통 프레임(StopReq 0·걸음은 잡던 값에서), 잡는 동안
−2.0+StopReq·판다 받는 범위 그대로."""
import unittest

from opendbc.car import structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.standstill_hold import JERK_STEP, StandstillHold, slope_accel
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_standstill_hold import decode_scc, pitch
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import CarControl

LongCtrlState = structs.CarControl.Actuators.LongControlState


class TestLetGoAtOnce(unittest.TestCase):
  def test_uphill_start_has_no_launch_frames(self):
    for deg in (1.5, 3.0, 10.2):
      slope = slope_accel(pitch(deg))
      self.assertGreater(slope, 0.0)
      hold = StandstillHold(-2.0)
      last = 0.0
      for _ in range(25):
        last = hold.update(True, True, -2.0, last, slope).accel
      self.assertIsNone(hold.update(False, True, 0.3, last, slope), deg)
      self.assertFalse(hold.held)
      self.assertIsNone(hold.update(False, True, 0.3, last, slope))

  def test_held_as_before(self):
    hold = StandstillHold(-2.0)
    last = 0.0
    for _ in range(25):
      frame = hold.update(True, True, -2.0, last, slope_accel(pitch(3.0)))
      self.assertTrue(frame.stop_req)
      self.assertEqual(frame.accel_raw, -2.0)
      self.assertLessEqual(abs(frame.accel - last), JERK_STEP + 1e-9)
      last = frame.accel
    self.assertAlmostEqual(last, -2.0)


class TestControllerStart(unittest.TestCase):
  def test_ioniq9_uphill_start_frame(self):
    helper = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), True, False, False)
    self.assertTrue(CP.openpilotLongitudinalControl)
    CI = CarInterface(CP)
    CI.update([(STEP_NS, [])])

    def frames(i, held, accel, stopping):
      c = CarControl.new_message()
      c.enabled = c.longActive = True
      c.kovaStandstillHold = held
      c.orientationNED = pitch(3.0)
      c.actuators.accel = accel
      c.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
      _, sends = CI.apply(c.as_reader(), (i + 2) * STEP_NS)
      return [decode_scc(m) for m in sends if m[0] == 0x1A0]

    held = []
    for i in range(50):
      held += frames(i, True, 0.0, True)
    self.assertTrue(all(v["StopReq"] == 1 and v["ACCMode"] == 1 for v in held))
    self.assertAlmostEqual(held[-1]["aReqValue"], -2.0, places=2)
    out = []
    for i in range(50, 54):
      out += frames(i, False, 0.3, False)
    self.assertEqual(len(out), 2)
    self.assertTrue(all(v["StopReq"] == 0 and v["ACCMode"] == 1 for v in out))   # before: StopReq 1 until the slope (0.51 at 3 deg)
    self.assertAlmostEqual(out[0]["aReqValue"], -1.9, places=2)   # the jerk step from the held value, as before
    self.assertAlmostEqual(out[0]["aReqRaw"], 0.3, places=2)


if __name__ == "__main__":
  unittest.main()
