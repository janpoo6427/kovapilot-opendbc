"""KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B, 이건 링크에도 전송 되도록', 16:13 '링크에도 그려줘'): while openpilot
steers, the cluster shows the lane change: CCNC_0x161 LCA_LEFT_ARROW / LCA_RIGHT_ARROW 2 on the side of the driver's turn
signal (hudControl.left/rightLaneChangeArrow, both with the hazard lights) and LANE_LEFT / LANE_RIGHT 1 (GREEN) for the target
lane of a started lane change (hudControl.left/rightLaneChangeTarget). A field that is false keeps the camera's value (never
written as 0); without openpilot steering the copy keeps the camera's values. kovapilot decides the four fields
(kovapilot/hud/lane_change_display.py); opendbc only draws them.

KOVA: 콤마 조향 중 차선을 바꿀 때 계기판에 깜빡이 쪽 화살표(2)와 넘어갈 차로 바닥 초록(1). 칸이 꺼짐이면 순정 값 그대로(0으로 안
덮음), 조향 안 하면 카메라 값 그대로."""
import itertools
import random
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_hands_on import CHECKSUM_BITS, DBC_NAME, bits, copy_of, random_ccnc
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.safety import ALTERNATIVE_EXPERIENCE

# DBC BO_ 353 CCNC_0x161 (start|size, little endian)
FIELDS = {"LCA_LEFT_ARROW": (57, 3), "LCA_RIGHT_ARROW": (60, 3), "LANE_LEFT": (120, 3), "LANE_RIGHT": (123, 3)}
FIELD_BITS = {name: set(range(start, start + size)) for name, (start, size) in FIELDS.items()}
ARROWS = ("LCA_LEFT_ARROW", "LCA_RIGHT_ARROW")
TARGETS = ("LANE_LEFT", "LANE_RIGHT")
DBC_FILE = Path(hyundaicanfd.__file__).resolve().parents[2] / "dbc" / "generator" / "hyundai" / "hyundai_canfd.dbc"


def raw(dat, name):
  start, size = FIELDS[name]
  return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)


def raws(dat):
  return tuple(raw(dat, name) for name in FIELDS)


class TestLaneChangeDisplayValues(unittest.TestCase):
  def test_switch_values_and_dbc_fields(self):
    self.assertTrue(hyundaicanfd.DRAW_LANE_CHANGE_DISPLAY)
    self.assertEqual((hyundaicanfd.CCNC_LANE_CHANGE_ARROW, hyundaicanfd.CCNC_LANE_CHANGE_TARGET), (2, 1))
    sigs = CANPacker(DBC_NAME).dbc.name_to_msg["CCNC_0x161"].sigs
    for name, (start, size) in FIELDS.items():
      self.assertEqual((sigs[name].start_bit, sigs[name].size), (start, size), name)
    # panda HOST_BITS: byte 7 bits 1-6 and byte 15 bits 0-5 are exactly these four fields
    self.assertEqual(FIELD_BITS["LCA_LEFT_ARROW"] | FIELD_BITS["LCA_RIGHT_ARROW"], {7 * 8 + b for b in range(1, 7)})
    self.assertEqual(FIELD_BITS["LANE_LEFT"] | FIELD_BITS["LANE_RIGHT"], {15 * 8 + b for b in range(6)})
    # the target lane value 1 is GREEN in the DBC value table (the arrow 2 is carrot's and sunnypilot's, not in the table)
    dbc = DBC_FILE.read_text()
    self.assertTrue('VAL_ 353 LANE_LEFT 0 "HIDDEN" 1 "GREEN";' in dbc)
    self.assertTrue('VAL_ 353 LANE_RIGHT 0 "HIDDEN" 1 "GREEN";' in dbc)
    self.assertTrue('VAL_ 353 LCA_LEFT_ARROW 0 "HIDDEN" 1 "VISIBLE";' in dbc)

  def test_hud_fields_read(self):
    CC = structs.CarControl()
    self.assertEqual(hyundaicanfd.ccnc_lane_change_display(CC.as_reader().hudControl), ((False, False), (False, False)))
    for values in itertools.product((False, True), repeat=4):
      CC = structs.CarControl()
      hud = CC.hudControl
      hud.leftLaneChangeArrow, hud.rightLaneChangeArrow, hud.leftLaneChangeTarget, hud.rightLaneChangeTarget = values
      got = hyundaicanfd.ccnc_lane_change_display(CC.as_reader().hudControl)
      self.assertEqual(got, (values[:2], values[2:]), values)
    # an object without the fields (older schema): nothing drawn
    self.assertEqual(hyundaicanfd.ccnc_lane_change_display(SimpleNamespace()), ((False, False), (False, False)))

  def test_copy_changes_only_the_drawn_fields(self):
    packer = CANPacker(DBC_NAME)
    rng = random.Random(0x1205)
    for _ in range(400):
      _, dat, _ = random_ccnc(packer, rng)
      arrows = (rng.random() < 0.5, rng.random() < 0.5)
      targets = (rng.random() < 0.5, rng.random() < 0.5)
      _, out, _ = copy_of(packer, dat, clear_hands_on=False, lane_change_arrows=arrows, lane_change_targets=targets)
      _, plain, _ = copy_of(packer, dat, clear_hands_on=False)
      drawn = {name for name, on in zip(ARROWS + TARGETS, arrows + targets, strict=True) if on}
      allowed = set().union(*(FIELD_BITS[name] for name in drawn)) if drawn else set()
      before, after = bits(plain), bits(out)
      changed = {i for i in range(len(before)) if before[i] != after[i]}
      self.assertTrue(changed <= (allowed | CHECKSUM_BITS), changed - allowed - CHECKSUM_BITS)
      for name in FIELDS:
        value = hyundaicanfd.CCNC_LANE_CHANGE_ARROW if name in ARROWS else hyundaicanfd.CCNC_LANE_CHANGE_TARGET
        self.assertEqual(raw(out, name), value if name in drawn else raw(dat, name), name)
      self.assertEqual(out[2], dat[2])  # stock COUNTER

  def test_false_or_none_keeps_the_camera_values(self):
    # never written as 0: a stock value other than 0 stays where kovapilot draws nothing
    packer = CANPacker(DBC_NAME)
    rng = random.Random(0x161)
    for _ in range(200):
      stock = {name: rng.randrange(1, 8) for name in FIELDS}
      _, dat, _ = random_ccnc(packer, rng, **stock)
      _, plain, _ = copy_of(packer, dat, clear_hands_on=False)
      for arrows, targets in (((False, False), (False, False)), (None, None), ((False, False), None), (None, (False, False))):
        _, out, _ = copy_of(packer, dat, clear_hands_on=False, lane_change_arrows=arrows, lane_change_targets=targets)
        self.assertEqual(out, plain, (arrows, targets))
        self.assertEqual(raws(out), tuple(stock[name] for name in FIELDS))
      # one side drawn: the other keeps its stock value
      _, out, _ = copy_of(packer, dat, clear_hands_on=False, lane_change_arrows=(True, False), lane_change_targets=(False, True))
      self.assertEqual(raws(out), (2, stock["LCA_RIGHT_ARROW"], stock["LANE_LEFT"], 1))


def car_control(enabled, lat_active, fields):
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.latActive = lat_active
  hud = CC.hudControl
  hud.leftLaneChangeArrow, hud.rightLaneChangeArrow, hud.leftLaneChangeTarget, hud.rightLaneChangeTarget = fields
  return CC.as_reader()


class TestLaneChangeDisplayController(unittest.TestCase):
  STOCK = {"LCA_LEFT_ARROW": 0, "LCA_RIGHT_ARROW": 0, "LANE_LEFT": 0, "LANE_RIGHT": 0}

  def _sends(self, alt_exp, enabled, lat_active, fields, stock=None, frames=40):
    helper = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), True, False, False)
    CI = CarInterface(CP)
    CP.alternativeExperience = alt_exp
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    stock = self.STOCK if stock is None else stock
    out = []
    for frame in range(frames):
      msgs = []
      if frame % 5 == 0:
        msgs.append(CanData(*packer.make_can_msg("CCNC_0x161", CanBus(CP).CAM, {"COUNTER": frame // 5, **stock})))
      t = (frame + 1) * STEP_NS
      CI.update([(t, msgs)])
      _, sends = CI.apply(car_control(enabled, lat_active, fields), t)
      out.append(sends)
    return out

  def _ccnc(self, *args, **kwargs):
    return [raws(s[1]) for sends in self._sends(*args, **kwargs) for s in sends if s[0] == 0x161]

  def test_drawn_while_steering(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC):
      for fields in itertools.product((False, True), repeat=4):
        got = self._ccnc(alt_exp, True, True, fields)
        self.assertGreater(len(got), 3)
        want = (2 if fields[0] else 0, 2 if fields[1] else 0, 1 if fields[2] else 0, 1 if fields[3] else 0)
        self.assertEqual(set(got), {want}, (alt_exp, fields))

  def test_hazard_lights_both_arrows_and_stock_values_stay(self):
    stock = {"LCA_LEFT_ARROW": 1, "LCA_RIGHT_ARROW": 3, "LANE_LEFT": 4, "LANE_RIGHT": 5}
    got = self._ccnc(ALTERNATIVE_EXPERIENCE.DEFAULT, True, True, (True, True, False, False), stock=stock)
    self.assertGreater(len(got), 3)
    self.assertEqual(set(got), {(2, 2, 4, 5)})
    got = self._ccnc(ALTERNATIVE_EXPERIENCE.DEFAULT, True, True, (False, False, False, True), stock=stock)
    self.assertEqual(set(got), {(1, 3, 4, 1)})

  def test_camera_values_when_not_steering(self):
    # openpilot cruise engaged without steering: the copy keeps the camera's values, also with the fields set
    for stock in (self.STOCK, {"LCA_LEFT_ARROW": 1, "LCA_RIGHT_ARROW": 1, "LANE_LEFT": 1, "LANE_RIGHT": 0}):
      got = self._ccnc(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True, False, (True, True, True, True), stock=stock)
      self.assertGreater(len(got), 3)
      self.assertEqual(set(got), {tuple(stock[name] for name in FIELDS)})

  def test_always_on_lateral_without_cruise(self):
    got = self._ccnc(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, False, True, (False, True, False, True))
    self.assertGreater(len(got), 3)
    self.assertEqual(set(got), {(0, 2, 0, 1)})
    # latActive without cruise and without always-on lateral (no lateral HUD, no green LFA): the camera's values
    got = self._ccnc(ALTERNATIVE_EXPERIENCE.DEFAULT, False, True, (True, True, True, True))
    self.assertEqual(set(got), {(0, 0, 0, 0)})

  def test_switch_off_keeps_the_camera_values(self):
    with mock.patch.object(hyundaicanfd, "DRAW_LANE_CHANGE_DISPLAY", False):
      got = self._ccnc(ALTERNATIVE_EXPERIENCE.DEFAULT, True, True, (True, True, True, True))
    self.assertGreater(len(got), 3)
    self.assertEqual(set(got), {(0, 0, 0, 0)})

  def test_only_these_bits_of_the_cluster_copy_change(self):
    # every other message and every other bit of the cluster copy is the same with the fields on or off (steering, gas and
    # brake frames are byte for byte the same)
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL):
      off = self._sends(alt_exp, True, True, (False, False, False, False))
      on = self._sends(alt_exp, True, True, (True, True, True, True))
      self.assertEqual(len(off), len(on))
      n161 = 0
      for a, b in zip(off, on, strict=True):
        self.assertEqual([(s[0], s[2]) for s in a], [(s[0], s[2]) for s in b])
        for x, y in zip(a, b, strict=True):
          if x[0] != 0x161:
            self.assertEqual(x[1], y[1], hex(x[0]))
            continue
          n161 += 1
          bx, by = bits(x[1]), bits(y[1])
          changed = {i for i in range(len(bx)) if bx[i] != by[i]}
          self.assertTrue(changed <= (set().union(*FIELD_BITS.values()) | CHECKSUM_BITS), changed)
          self.assertEqual(raws(y[1]), (2, 2, 1, 1))
      self.assertGreater(n161, 3, alt_exp)


if __name__ == "__main__":
  unittest.main()
