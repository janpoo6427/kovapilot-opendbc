"""KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A): TESLA_MODEL_Y_HW45
Gen2, car side. carcontroller: a stock ANGLE_CONTROL frame always latches like panda tesla.h (also while we steer and without a rising
edge), we send no DAS_steeringControl while latched, NONE releases, the other stock types unchanged. Other Tesla platforms unchanged.
KOVA kova_teslasplit_1210: 테슬라 모델 Y HW4.5 Gen2 차 쪽 — carcontroller 순정 종류 1 늘 래치(판다와 같음, 래치 중 0x488 안 보냄, NONE 에 풂)·
다른 테슬라 그대로."""
import unittest

from opendbc.car import structs
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness, gen2_CP
from opendbc.car.tesla.values import CAR

ANGLE = 1  # DAS_steeringControlType ANGLE_CONTROL


def run_cc(h: Gen2Harness, n: int, lat_active: bool, stock_type: int = 0) -> list[int]:
  """n car updates and controller steps; returns the DAS_steeringControlType of every DAS_steeringControl we sent."""
  sent = []
  CC = structs.CarControl()
  CC.enabled = lat_active
  CC.latActive = lat_active
  CC.actuators.steeringAngleDeg = 1.0
  values = merge(CLOSED_DOORS, {"DAS_steeringControl": {"DAS_steeringControlType": stock_type}})
  for _ in range(n):
    h.belt(1, 1, values)
    _, sends = h.CI.apply(CC.as_reader(), h.t)
    sent += [dat[2] >> 5 for addr, dat, _bus in sends if addr == 0x488]
  return sent


class TestHW45SplitCarController(unittest.TestCase):
  def setUp(self):
    self.h = Gen2Harness(gen2_CP())
    self.h.belt(1, 60, CLOSED_DOORS)

  def test_angle_latches_while_steering(self):
    self.assertEqual(set(run_cc(self.h, 10, True)), {ANGLE})
    self.assertEqual(run_cc(self.h, 6, True, stock_type=ANGLE), [])
    self.assertTrue(self.h.CI.CC.stock_steering_latched)
    self.assertTrue(self.h.CI.CS.out.stockLkas)
    # NONE: sending and steering again
    self.assertEqual(set(run_cc(self.h, 4, True)), {ANGLE})
    self.assertFalse(self.h.CI.CC.stock_steering_latched)

  def test_angle_latches_without_rising_edge(self):
    for prev_type in range(2, 8):
      with self.subTest(prev_type=prev_type):
        self.assertEqual(set(run_cc(self.h, 4, True)), {ANGLE})
        self.assertEqual(set(run_cc(self.h, 4, True, stock_type=prev_type)), {ANGLE})  # not latched while steering (unchanged)
        self.assertEqual(run_cc(self.h, 4, True, stock_type=ANGLE), [])  # prev_type -> ANGLE: latched
        self.assertEqual(set(run_cc(self.h, 4, True)), {ANGLE})

  def test_other_types_while_steering_unchanged(self):
    for stock_type in range(2, 8):
      with self.subTest(stock_type=stock_type):
        self.assertEqual(set(run_cc(self.h, 4, True)), {ANGLE})
        self.assertEqual(set(run_cc(self.h, 6, True, stock_type=stock_type)), {ANGLE})
        self.assertFalse(self.h.CI.CC.stock_steering_latched)

  def test_angle_while_not_steering_unchanged(self):
    self.assertEqual(set(run_cc(self.h, 4, False)), {0})
    self.assertEqual(run_cc(self.h, 4, False, stock_type=ANGLE), [])
    self.assertEqual(run_cc(self.h, 4, True, stock_type=ANGLE), [])  # still latched with openpilot asking to steer
    self.assertEqual(set(run_cc(self.h, 4, False)), {0})

  def test_regular_platform_unchanged(self):
    # other Tesla: no stock steering latch in carcontroller, the stock ANGLE does not stop us
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    self.assertFalse(h.CI.CC.gen2_layout)
    CC = structs.CarControl()
    CC.enabled = True
    CC.latActive = True
    sent = []
    for _ in range(10):
      h.step({"DAS_steeringControl": {"DAS_steeringControlType": ANGLE}})
      _, sends = h.CI.apply(CC.as_reader(), h.t)
      sent += [dat[2] >> 5 for addr, dat, _bus in sends if addr == 0x488]
    self.assertEqual(set(sent), {ANGLE})


if __name__ == "__main__":
  unittest.main()
