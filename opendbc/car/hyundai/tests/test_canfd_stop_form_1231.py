"""KOVA kova_longsm4_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 -> the parent's decision 1588196963432529921 '정한 것'
3, 4, 7 - stage 4): the CAN-FD SCC stop form (canfd_stop_form.py). Without the bit the controller frame is as before (kovaPlanJerk and the
speed not read); with it: StopReq below 0.7 m/s with a request of 0 sent as 0 at once, StopReq 0 above it, JerkUpperLimit twice the plan's
jerk (1.0 to 5.0); only StopReq, aReqRaw, aReqValue and JerkUpperLimit change; every request within the panda's limits.
KOVA: 정차 칸 꼴 — 비트 없으면 그대로 · 시속 2.5 km 밑 StopReq + 0(그 장에) · 위 StopReq 0 · JU 2×계획 jerk(1~5) · 바뀌는 칸 넷뿐 · 판다 한도 안."""
import itertools
import math
import types
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.canfd_stop_form import (ENTRY_SPEED, JERK_UPPER_GAIN, JERK_UPPER_MAX, JERK_UPPER_MIN, StopForm, jerk_upper,
                                                 stop_form_enabled, stop_form_values)
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.standstill_hold import HoldFrame
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiKovaFlags
from opendbc.car.structs import CarControl

DBC_PT = "hyundai_canfd_generated"
STOCK = {"COUNTER": 0x10, "ACCMode": 1, "MainMode_ACC": 1, "ACC_ObjDist": 60.0, "ACC_ObjRelSpd": -17.0, "SET_ME_3": 2, "ObjValid": 0,
         "OBJ_STATUS": 0, "SET_ME_TMP_64": 100}
FORM_FIELDS = ("StopReq", "aReqRaw", "aReqValue", "JerkUpperLimit")
PACKED = ("COUNTER", "CHECKSUM")  # the packer counts create_acc_control's frames itself


def hud():
  return SimpleNamespace(leadDistanceBars=2)


class TestStopFormFrame(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC_PT)
    self.CAN = types.SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    self.msg = self.packer.dbc.name_to_msg["SCC_CONTROL"]

  def sig(self, dat, name):
    s = self.msg.sigs[name]
    return s.get_raw_value(dat) * s.factor + s.offset

  def both(self, en, al, a, st, go, **kw):
    """the data of create_acc_control and create_acc_control_from_stock with the same arguments"""
    _, d1, _ = hyundaicanfd.create_acc_control(self.packer, self.CAN, en, al, a, st, go, 70, hud(), **kw)
    _, d2, _ = hyundaicanfd.create_acc_control_from_stock(self.packer, self.CAN, en, al, a, st, go, 70, hud(), STOCK, 0x11, **kw)
    return d1, d2

  def test_constants(self):
    self.assertEqual((ENTRY_SPEED, JERK_UPPER_GAIN, JERK_UPPER_MIN, JERK_UPPER_MAX), (0.7, 2.0, 1.0, 5.0))
    self.assertEqual(stop_form_values(None, True, False, True, 0.0), {})

  def test_slow_stop_request_zero_at_once(self):
    for v in (0.0, 0.3, 0.69):
      on = self.both(True, -0.6, 0.0, True, False, stop_form=StopForm(v, 0.0))
      off = self.both(True, -0.6, 0.0, True, False)
      for d_on, d_off in zip(on, off, strict=True):
        self.assertEqual(self.sig(d_on, "StopReq"), 1)
        self.assertAlmostEqual(self.sig(d_on, "aReqRaw"), 0.0, places=2)
        self.assertAlmostEqual(self.sig(d_on, "aReqValue"), 0.0, places=2)
        self.assertEqual(self.sig(d_off, "StopReq"), 1)
        self.assertAlmostEqual(self.sig(d_off, "aReqValue"), -0.5, places=2)  # before: the 0.1 step from -0.6

  def test_slow_negative_request_as_before(self):
    # stop_go's brake (rolling, uphill) and a plan below stopAccel keep their value with StopReq
    for a in (-2.0, -3.5, -0.4):
      on = self.both(True, a + 0.05, a, True, False, stop_form=StopForm(0.3, 0.0))
      off = self.both(True, a + 0.05, a, True, False)
      for d_on, d_off in zip(on, off, strict=True):
        self.assertEqual(self.sig(d_on, "StopReq"), 1)
        for name in ("aReqRaw", "aReqValue"):
          self.assertAlmostEqual(self.sig(d_on, name), self.sig(d_off, name), places=3)

  def test_at_or_above_entry_no_stop_request(self):
    for v in (ENTRY_SPEED, 0.71, 1.0, 3.0):
      on = self.both(True, -0.8, -0.8, True, False, stop_form=StopForm(v, 0.0))
      off = self.both(True, -0.8, -0.8, True, False)
      for d_on, d_off in zip(on, off, strict=True):
        self.assertEqual(self.sig(d_on, "StopReq"), 0)
        self.assertEqual(self.sig(d_off, "StopReq"), 1)
        for name in ("aReqRaw", "aReqValue"):
          self.assertAlmostEqual(self.sig(d_on, name), self.sig(d_off, name), places=3)

  def test_not_stopping_no_stop_request(self):
    for v in (0.0, 0.5, 5.0):
      for d in self.both(True, 0.2, 0.3, False, False, stop_form=StopForm(v, 0.0)):
        self.assertEqual(self.sig(d, "StopReq"), 0)

  def test_jerk_upper(self):
    for j, ju in ((0.0, 1.0), (0.3, 1.0), (0.5, 1.0), (1.0, 2.0), (1.7, 3.4), (2.5, 5.0), (9.0, 5.0), (-3.0, 1.0), (math.nan, 1.0),
                  (math.inf, 1.0)):
      self.assertAlmostEqual(jerk_upper(j), ju, places=6)
      for d in self.both(True, 0.0, 0.3, False, False, stop_form=StopForm(10.0, j)):
        self.assertAlmostEqual(self.sig(d, "JerkUpperLimit"), ju, delta=0.05)
    for d in self.both(True, 0.0, 0.3, False, False):
      self.assertAlmostEqual(self.sig(d, "JerkUpperLimit"), 3.0, delta=0.05)  # before: 3.0

  def test_not_engaged_or_accelerator_only_stop_request(self):
    for en, go, v, j in itertools.product((False, True), (False, True), (0.3, 1.0), (0.0, 2.0)):
      if en and not go:
        continue
      on = self.both(en, -0.6, 0.0, True, go, stop_form=StopForm(v, j))
      off = self.both(en, -0.6, 0.0, True, go)
      for d_on, d_off in zip(on, off, strict=True):
        self.assertEqual(self.sig(d_on, "StopReq"), 1 if v < ENTRY_SPEED else 0)
        for name, s in self.msg.sigs.items():
          if name not in ("StopReq",) + PACKED:
            self.assertEqual(s.get_raw_value(d_on), s.get_raw_value(d_off), name)

  def test_only_its_fields_change(self):
    for v, al, a, st, j in itertools.product((0.0, 0.3, 0.7, 2.0), (-3.5, -0.6, 0.0, 1.0), (-2.0, -0.6, 0.0, 0.5), (False, True),
                                             (0.0, 1.2, 4.0)):
      on = self.both(True, al, a, st, False, stop_form=StopForm(v, j))
      off = self.both(True, al, a, st, False)
      for d_on, d_off in zip(on, off, strict=True):
        for name, s in self.msg.sigs.items():
          if name not in FORM_FIELDS + PACKED:
            self.assertEqual(s.get_raw_value(d_on), s.get_raw_value(d_off), name)

  def test_requests_within_the_panda_limits(self):
    # safety hyundai_canfd.h tx hook (0x1A0): aReqRaw and aReqValue within -3.5 to 2.0 m/s^2 (or 0); StopReq and the jerk limits unchecked
    for v, al, a, st, go, j in itertools.product((0.0, 0.3, 0.69, 0.7, 2.0), (-3.5, -0.6, 0.0, 2.0), (-3.5, -2.0, -0.6, 0.0, 0.5, 2.0),
                                                 (False, True), (False, True), (0.0, 3.0)):
      for d in self.both(True, al, a, st, go, stop_form=StopForm(v, j)):
        for name in ("aReqRaw", "aReqValue"):
          x = self.sig(d, name)
          self.assertTrue(-3.5 - 1e-6 <= x <= 2.0 + 1e-6, (name, x))

  def test_the_hold_frame_after_it(self):
    hold = HoldFrame(accel_raw=-0.5, accel=-0.4, stop_req=True)
    for d_on, d_off in zip(self.both(True, -0.6, 0.0, True, False, hold=hold, stop_form=StopForm(1.0, 0.0)),
                           self.both(True, -0.6, 0.0, True, False, hold=hold), strict=True):
      for name in ("StopReq", "aReqRaw", "aReqValue", "ACCMode", "JerkLowerLimit"):
        self.assertEqual(self.msg.sigs[name].get_raw_value(d_on), self.msg.sigs[name].get_raw_value(d_off), name)


class TestCarControllerStopForm(unittest.TestCase):
  def _frame(self, bit, v_ego=0.3, jerk=None, accel=0.0, stopping=True, last=-0.6):
    TH = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TH._ioniq9_fingerprint(), TH._ioniq9_fw(), True, False, False)
    self.assertTrue(CP.openpilotLongitudinalControl)
    if bit:
      CP.kovaFlags = int(CP.kovaFlags) | int(HyundaiKovaFlags.CANFD_STOP_FORM)
    controller = CarController(DBC[CP.carFingerprint], CP)
    CS = SimpleNamespace(out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, vEgo=v_ego), lfa_alt={},
                         mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0}, cruise_info={"COUNTER": 0x20})
    CC = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
    if jerk is not None:
      CC.kovaPlanJerk = jerk
    controller.frame = 0
    controller.accel_last = last
    msgs = controller.create_canfd_msgs(True, 0, 80, accel, stopping, hud(), CS, CC)
    return next(dat for address, dat, _ in msgs if address == 0x1A0)

  def sig(self, dat, name):
    s = CANPacker(DBC_PT).dbc.name_to_msg["SCC_CONTROL"].sigs[name]
    return s.get_raw_value(dat) * s.factor + s.offset

  def test_without_the_bit_as_before(self):
    base = self._frame(False)
    for v, j in itertools.product((0.0, 0.3, 1.0, 5.0), (None, 0.0, 2.0)):
      self.assertEqual(self._frame(False, v_ego=v, jerk=j), base)
    self.assertEqual(self.sig(base, "StopReq"), 1)
    self.assertAlmostEqual(self.sig(base, "JerkUpperLimit"), 3.0, delta=0.05)

  def test_with_the_bit(self):
    slow = self._frame(True, v_ego=0.3, jerk=1.2)
    self.assertEqual(self.sig(slow, "StopReq"), 1)
    self.assertAlmostEqual(self.sig(slow, "aReqValue"), 0.0, places=2)
    self.assertAlmostEqual(self.sig(slow, "JerkUpperLimit"), 2.4, delta=0.05)
    fast = self._frame(True, v_ego=1.5, jerk=None, accel=-0.7)
    self.assertEqual(self.sig(fast, "StopReq"), 0)
    self.assertAlmostEqual(self.sig(fast, "aReqRaw"), -0.7, places=2)
    self.assertAlmostEqual(self.sig(fast, "JerkUpperLimit"), 1.0, delta=0.05)  # no kovaPlanJerk (older CarControl): 0 -> 1.0

  def test_enabled_only_on_canfd_with_the_bit(self):
    on = SimpleNamespace(kovaFlags=int(HyundaiKovaFlags.CANFD_STOP_FORM), flags=int(HyundaiFlags.CANFD))
    self.assertTrue(stop_form_enabled(on))
    self.assertFalse(stop_form_enabled(SimpleNamespace(kovaFlags=int(HyundaiKovaFlags.CANFD_STOP_FORM), flags=0)))
    self.assertFalse(stop_form_enabled(SimpleNamespace(kovaFlags=0, flags=int(HyundaiFlags.CANFD))))
    self.assertFalse(stop_form_enabled(SimpleNamespace(flags=int(HyundaiFlags.CANFD))))

  def test_the_bit_is_its_own(self):
    values = [int(f) for f in HyundaiKovaFlags]
    self.assertEqual(len(values), len(set(values)))
    self.assertTrue(all(v & (v - 1) == 0 for v in values))
    self.assertEqual(int(HyundaiKovaFlags.CANFD_STOP_FORM), 2048)

  def test_car_control_field(self):
    cc = CarControl.new_message()
    self.assertEqual(cc.kovaPlanJerk, 0.0)
    cc.kovaPlanJerk = 1.25
    self.assertAlmostEqual(cc.as_reader().kovaPlanJerk, 1.25, places=6)


if __name__ == "__main__":
  unittest.main()
