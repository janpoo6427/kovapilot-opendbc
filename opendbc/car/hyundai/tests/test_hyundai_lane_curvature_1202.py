"""KOVA kova_hdaset_1202 (janpoo 12/02 10:27, plan B): while openpilot steers, the cluster lane curvature (CCNC_0x161
LANELINE_CURVATURE bits 100-104: 4 bits size, bit 104 direction) comes from the openpilot curvature on the camera scale
(hyundaicanfd.ccnc_curvature); otherwise the camera's. Only with the stock HDA sync (Ioniq 9 openpilot longitudinal).

KOVA: 콤마가 조향 중이면 계기판 차선 휨(0x161 비트 100~104)을 콤마 곡률로 카메라 눈금에 맞춰 채움, 아니면 카메라 값 그대로."""
import random
import unittest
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

CURVATURE_BITS = set(range(100, 105))


def raw_curvature(dat):
  return (dat[12] >> 4) | ((dat[13] & 1) << 4)


class TestCurvatureScale(unittest.TestCase):
  def test_switch_and_scale(self):
    self.assertTrue(hyundaicanfd.DRAW_LANE_CURVATURE)
    self.assertEqual((hyundaicanfd.CCNC_CURVATURE_STEP, hyundaicanfd.CCNC_CURVATURE_MAX, hyundaicanfd.CCNC_CURVATURE_MIN_SPEED),
                     (0.00031, 15, 6.5))

  def test_no_curvature_below_the_camera_speed(self):
    # the camera draws none slower than about 6.5 m/s (rlogs 798, 79c)
    f = hyundaicanfd.ccnc_curvature
    for v in (0.0, 3.0, 6.49):
      self.assertEqual(f(-0.005, v), (0, 0), v)
      self.assertEqual(f(0.005, v), (0, 0), v)
    self.assertEqual(f(-0.005, 6.5), (15, 0))

  def test_scale(self):
    f = lambda k: hyundaicanfd.ccnc_curvature(k, 20.0)  # noqa: E731
    step = hyundaicanfd.CCNC_CURVATURE_STEP
    # kovapilot sign: carControl.actuators.curvature is negative to the left (controlsd: -VM.calc_curvature)
    self.assertEqual(f(0.0), (0, 0))
    self.assertEqual(f(-0.4 * step), (0, 0))
    self.assertEqual(f(0.4 * step), (0, 0))
    self.assertEqual(f(-step), (1, 0))
    self.assertEqual(f(step), (0, 1))  # to the right one less, like the camera and carrot
    self.assertEqual(f(-0.0021), (7, 0))
    self.assertEqual(f(0.0021), (6, 1))
    self.assertEqual(f(-0.0011), (4, 0))
    self.assertEqual(f(-1.0), (15, 0))
    self.assertEqual(f(1.0), (14, 1))
    # monotone in the size on each side, never more than 15
    last = {0: 0, 1: 0}
    for i in range(2000):
      k = i * 0.000005
      for sign, d in ((-1, 0), (1, 1)):
        size, direction = f(sign * k)
        self.assertLessEqual(size, 15)
        self.assertIn(direction, (0, d))
        self.assertGreaterEqual(size, last[d] if direction == d else 0)
        if direction == d:
          last[d] = size

  def test_value_has_the_raw_bits(self):
    packer = CANPacker(DBC_NAME)
    for size in range(16):
      for direction in (0, 1):
        _, dat, _ = packer.make_can_msg("CCNC_0x161", 0,
                                        {"LANELINE_CURVATURE": hyundaicanfd.ccnc_curvature_value(size, direction)})
        self.assertEqual(raw_curvature(dat), size | (direction << 4), (size, direction))

  def test_copy_changes_only_the_curvature(self):
    packer = CANPacker(DBC_NAME)
    rng = random.Random(0x1202)
    for _ in range(300):
      _, dat, _ = random_ccnc(packer, rng)
      size, direction = rng.randrange(16), rng.randrange(2)
      _, out, _ = copy_of(packer, dat, clear_hands_on=False, lane_curvature=(size, direction))
      before, after = bits(dat), bits(out)
      changed = {i for i in range(len(before)) if before[i] != after[i]}
      self.assertTrue(changed <= (CURVATURE_BITS | CHECKSUM_BITS), changed - CURVATURE_BITS - CHECKSUM_BITS)
      self.assertEqual(raw_curvature(out), size | (direction << 4))
      self.assertEqual(out[2], dat[2])  # stock COUNTER
      # without lane_curvature the camera's curvature stays
      _, out, _ = copy_of(packer, dat, clear_hands_on=False)
      self.assertEqual(raw_curvature(out), raw_curvature(dat))


def car_control(enabled, lat_active, curvature):
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.latActive = lat_active
  CC.actuators.curvature = curvature
  return CC.as_reader()


class TestCurvatureController(unittest.TestCase):
  def setUp(self):
    # no wheel speed frames here (vEgo 0): the speed gate is tested in TestCurvatureScale
    p = mock.patch.object(hyundaicanfd, "CCNC_CURVATURE_MIN_SPEED", -1.0)
    p.start()
    self.addCleanup(p.stop)

  def _copies(self, alt_exp, enabled, lat_active, curvature, stock_raw=9, frames=40):
    helper = test_hyundai.TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), True, False, False)
    CI = CarInterface(CP)
    CP.alternativeExperience = alt_exp  # card sets the flags after the controller exists
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    stock_value = (stock_raw - 32 if stock_raw >= 16 else stock_raw) + 15
    raws = []
    for frame in range(frames):
      msgs = []
      if frame % 5 == 0:
        ccnc = {"COUNTER": frame // 5, "LANELINE_CURVATURE": stock_value, "LKA_ICON": 4}
        msgs.append(CanData(*packer.make_can_msg("CCNC_0x161", CanBus(CP).CAM, ccnc)))
      t = (frame + 1) * STEP_NS
      CI.update([(t, msgs)])
      _, sends = CI.apply(car_control(enabled, lat_active, curvature), t)
      raws += [raw_curvature(s[1]) for s in sends if s[0] == 0x161]
    return raws

  def test_curvature_while_steering_with_sync(self):
    raws = self._copies(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True, True, -0.0021)
    self.assertGreater(len(raws), 3)
    # the first copy comes before the sync exists (created at the first frame), then ours: left 7
    self.assertEqual(raws[1:], [7] * (len(raws) - 1))
    raws = self._copies(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True, True, 0.0021)
    self.assertEqual(raws[1:], [6 | 16] * (len(raws) - 1))

  def test_camera_curvature_when_not_steering(self):
    # openpilot cruise engaged without steering: the copy keeps the camera's curvature
    raws = self._copies(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True, False, -0.0021, stock_raw=3)
    self.assertGreater(len(raws), 3)
    self.assertEqual(set(raws), {3})

  def test_camera_curvature_without_sync_or_switch(self):
    raws = self._copies(ALTERNATIVE_EXPERIENCE.DEFAULT, True, True, -0.0021, stock_raw=19)
    self.assertGreater(len(raws), 3)
    self.assertEqual(set(raws), {19})
    with mock.patch.object(hyundaicanfd, "DRAW_LANE_CURVATURE", False):
      raws = self._copies(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True, True, -0.0021, stock_raw=19)
    self.assertEqual(set(raws), {19})


if __name__ == "__main__":
  unittest.main()
