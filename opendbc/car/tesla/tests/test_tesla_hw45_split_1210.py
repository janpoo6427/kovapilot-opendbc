"""KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A): TESLA_MODEL_Y_HW45
Gen2, car side. carcontroller: a stock ANGLE_CONTROL frame always latches like panda tesla.h (also while we steer and without a rising
edge), we send no DAS_steeringControl while latched, NONE releases, the other stock types unchanged. carstate: while the car's
Autosteer setting (DAS_settings DAS_autosteerEnabled) is on, cruiseState.enabled reads false; available, speed, accFaulted and the
rest are unchanged. Other Tesla platforms unchanged.
KOVA kova_teslasplit_1210: 테슬라 모델 Y HW4.5 Gen2 차 쪽 — carcontroller 순정 종류 1 늘 래치(판다와 같음, 래치 중 0x488 안 보냄, NONE 에 풂)·
carstate 메뉴 오토스티어 켬이면 cruiseState.enabled 거짓(나머지 칸 그대로)·다른 테슬라 그대로.
KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): once the setting is on during a stock cruise, cruiseState.enabled reads false until that
cruise ends, also with the setting off again (test_setting_toggles_with_cruise_on here, the rest in test_tesla_hw45_wait_1210.py).
KOVA kova_teslawait_1210: B — TACC 동안 메뉴가 한 번 켜지면 메뉴를 다시 꺼도 그 TACC 끝까지 enabled 거짓(여기 toggles 시험, 나머지는 wait 시험 파일)."""
import unittest

from opendbc.car import structs
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness, gen2_CP
from opendbc.car.tesla.values import CAR

ANGLE = 1  # DAS_steeringControlType ANGLE_CONTROL
ENGAGED_STATES = (2, 3, 4, 6, 7)  # DI_cruiseState ENABLED, STANDSTILL, OVERRIDE, PRE_FAULT, PRE_CANCEL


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


def cruise_values(cruise_state: int, autosteer: int, kph: float = 50.0) -> dict:
  return merge(CLOSED_DOORS, {"DI_state": {"DI_cruiseState": cruise_state, "DI_speedUnits": 1, "DI_digitalSpeed": kph},
                              "DAS_settings": {"DAS_autosteerEnabled": autosteer},
                              "DI_systemStatus": {"DI_gear": 4}})


def flat(d: dict, pre: str = "") -> dict:
  out = {}
  for k, v in d.items():
    if isinstance(v, dict):
      out.update(flat(v, pre + k + "."))
    else:
      out[pre + k] = v
  return out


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


class TestHW45SplitAutosteerSetting(unittest.TestCase):
  def setUp(self):
    self.h = Gen2Harness(gen2_CP())
    self.h.belt(1, 60, CLOSED_DOORS)

  def test_setting_off_cruise_engaged(self):
    for state in ENGAGED_STATES:
      with self.subTest(state=state):
        ret = self.h.belt(1, 5, cruise_values(state, 0))
        self.assertTrue(ret.cruiseState.enabled)
        self.assertTrue(ret.cruiseState.available)
        self.assertFalse(ret.invalidLkasSetting)

  def test_setting_on_cruise_not_engaged(self):
    for state in ENGAGED_STATES:
      with self.subTest(state=state):
        ret = self.h.belt(1, 5, cruise_values(state, 1))
        self.assertFalse(ret.cruiseState.enabled)
        self.assertTrue(ret.cruiseState.available)  # the real TACC state: no wrongCarMode
        self.assertAlmostEqual(ret.cruiseState.speed, 50 / 3.6, places=4)
        self.assertFalse(ret.accFaulted)
        self.assertTrue(ret.invalidLkasSetting)

  def test_only_enabled_changes(self):
    # the same CAN with the setting off and on: only cruiseState.enabled (cruise engaged states) and invalidLkasSetting differ
    for state in range(8):
      with self.subTest(state=state):
        h_off, h_on = Gen2Harness(gen2_CP()), Gen2Harness(gen2_CP())
        h_off.belt(1, 60, CLOSED_DOORS)
        h_on.belt(1, 60, CLOSED_DOORS)
        off = flat(h_off.belt(1, 5, cruise_values(state, 0)).to_dict())
        on = flat(h_on.belt(1, 5, cruise_values(state, 1)).to_dict())
        self.assertEqual(set(off), set(on))
        changed = {k for k in off if off[k] != on[k]}
        self.assertEqual(changed, {"invalidLkasSetting"} | ({"cruiseState.enabled"} if state in ENGAGED_STATES else set()))

  def test_setting_toggles_with_cruise_on(self):
    # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): every update invalidLkasSetting follows the setting; cruiseState.enabled reads
    # true only until the setting is first on in this cruise, then false to its end (kova_teslasplit_1210 A: enabled followed the setting)
    # KOVA kova_teslawait_1210: invalidLkasSetting 은 장마다 메뉴를 따름, enabled 는 이 TACC 에서 메뉴가 처음 켜질 때까지만 참(A 는 메뉴를 따랐음)
    for autosteer, enabled in zip((0, 1, 1, 0, 0, 1, 0), (True, False, False, False, False, False, False), strict=True):
      ret = self.h.belt(1, 1, cruise_values(2, autosteer))
      self.assertEqual(ret.invalidLkasSetting, bool(autosteer))
      self.assertEqual(ret.cruiseState.enabled, enabled)
      self.assertTrue(ret.cruiseState.available)

  def test_other_tesla_unchanged(self):
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    ret = h.run(60, {"DI_state": {"DI_cruiseState": 2}, "DAS_settings": {"DAS_autosteerEnabled": 1}})
    self.assertTrue(ret.canValid)
    self.assertTrue(ret.invalidLkasSetting)
    self.assertTrue(ret.cruiseState.enabled)


if __name__ == "__main__":
  unittest.main()
