"""KOVA kova_teslasyncfix_1226 (janpoo 12/26 09:16:53 message 1586175937265795073 '최대가 97인데 차량은 100으로 달리네?', 10:30:24 message
1586194440807252052 '추천대로 적용해줘' = decision 2 B): carState.vEgoCluster on Tesla is the number the cluster shows (DI_speed DI_uiSpeed in the
cluster's and the TACC number's unit DI_state DI_speedUnits), trusted after CLUSTER_SPEED_CONFIRM_FRAMES updates that matched the wheel speed
while moving (the Hyundai CAN-FD cluster speed form), else the wheel speed (vEgo) as before. DI_speed DI_uiSpeedUnits is not used: it reads
0 'DI_SPEED_MPH' on the km/h car of 12/26 (rlogs 00000049) all the time.
KOVA kova_teslasyncfix_1226: 테슬라 vEgoCluster = 계기판 숫자(단위 = DI_state DI_speedUnits) — 움직이며 100 걸음 맞은 뒤, 아니면 지금처럼 vEgo.
"""
import unittest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla import carstate as tesla_carstate
from opendbc.car.tesla.carstate import (CLUSTER_SPEED_CONFIRM_FRAMES, CLUSTER_SPEED_CONFIRM_KPH, CLUSTER_SPEED_FRESH_NS,
                                        CLUSTER_SPEED_MAX_DIFF_KPH, CLUSTER_SPEED_MAX_DIFF_RATIO, CLUSTER_SPEED_MIN_DIFF_KPH,
                                        DI_UI_SPEED_SNA)
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import CAR

KPH, MPH = 1, 0  # DI_state DI_speedUnits (carState keeps float32: 100 km/h reads 100.000003, hence places=4)


def speeds(wheel_kph: float, ui: int | None = None, units: int = KPH, ui_units: int = 0) -> dict:
  sigs = {"DI_vehicleSpeed": wheel_kph}
  if ui is not None:
    sigs.update({"DI_uiSpeed": ui, "DI_uiSpeedUnits": ui_units})
  return merge(CLOSED_DOORS, {"DI_speed": sigs, "DI_state": {"DI_speedUnits": units}})


class TestTeslaClusterSpeed1226(unittest.TestCase):
  def setUp(self):
    self.h = CanHarness(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))

  def test_numbers_are_the_hyundai_canfd_ones(self):
    # the same trust, window and switch over as hyundai/carstate.py canfd_cluster_speed (the form named in the commit)
    from opendbc.car.hyundai import carstate as hyundai_carstate
    for name in ("CLUSTER_SPEED_FRESH_NS", "CLUSTER_SPEED_CONFIRM_FRAMES", "CLUSTER_SPEED_CONFIRM_KPH", "CLUSTER_SPEED_MIN_DIFF_KPH",
                 "CLUSTER_SPEED_MAX_DIFF_KPH", "CLUSTER_SPEED_MAX_DIFF_RATIO"):
      self.assertEqual(getattr(tesla_carstate, name), getattr(hyundai_carstate, name), name)
    self.assertEqual((CLUSTER_SPEED_FRESH_NS, CLUSTER_SPEED_CONFIRM_FRAMES, CLUSTER_SPEED_CONFIRM_KPH), (500_000_000, 100, 10.))
    self.assertEqual((CLUSTER_SPEED_MIN_DIFF_KPH, CLUSTER_SPEED_MAX_DIFF_KPH, CLUSTER_SPEED_MAX_DIFF_RATIO), (-3., 7., 0.1))
    self.assertEqual(DI_UI_SPEED_SNA, 255)

  def test_kph_cluster_number_after_confirm(self):
    # 09:16 of 12/26: wheel 97, cluster 100 -> the wheel speed for 99 updates, the cluster number from the 100th
    for i in range(1, CLUSTER_SPEED_CONFIRM_FRAMES):
      ret = self.h.step(speeds(97.0, 100))
      self.assertEqual(ret.vEgoCluster, ret.vEgo, i)
    ret = self.h.step(speeds(97.0, 100))
    self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, 100.0, places=4)
    self.assertAlmostEqual(ret.vEgoRaw * CV.MS_TO_KPH, 97.0, places=1)

  def test_ui_speed_units_bit_is_not_used(self):
    # the car of 12/26 sends DI_uiSpeedUnits 0 ('DI_SPEED_MPH') with km/h numbers: either value, the number is km/h by DI_speedUnits
    for ui_units in (0, 1):
      h = CanHarness(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
      ret = h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(54.16, 56, KPH, ui_units))
      self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, 56.0, places=4, msg=ui_units)

  def test_mph_cluster_number(self):
    ret = self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(97.0, 62, MPH))
    self.assertAlmostEqual(ret.vEgoCluster, 62 * CV.MPH_TO_MS, places=5)
    # the same number in km/h units is not the mph one
    ret = self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(97.0, 100, KPH))
    self.assertAlmostEqual(ret.vEgoCluster, 100 * CV.KPH_TO_MS, places=5)

  def test_integer_number_kept_no_half_step(self):
    # the shown integer itself, every step of a 99 <-> 100 flicker (no 0.5 km/h hysteresis gap of GM/Toyota on an integer number)
    self.assertEqual(self.h.CI.CS.cluster_speed_hyst_gap, 0.0)
    self.assertEqual(self.h.CI.CS.cluster_min_speed, 0.0)
    self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(96.5, 99))
    for ui in (100, 99, 100, 100, 99, 99, 100):
      ret = self.h.step(speeds(96.5, ui))
      self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, float(ui), places=4)

  def test_hysteresis_on_after_confirm_off_at_once(self):
    self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(97.0, 100))
    # SNA: the wheel speed at once
    ret = self.h.step(speeds(97.0, DI_UI_SPEED_SNA))
    self.assertEqual(ret.vEgoCluster, ret.vEgo)
    # then the full confirm again
    for i in range(1, CLUSTER_SPEED_CONFIRM_FRAMES):
      ret = self.h.step(speeds(97.0, 100))
      self.assertEqual(ret.vEgoCluster, ret.vEgo, i)
    ret = self.h.step(speeds(97.0, 100))
    self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, 100.0, places=4)
    # outside the window (23 km/h over at 97: over max(7, 9.7)): the wheel speed at once
    ret = self.h.step(speeds(97.0, 120))
    self.assertEqual(ret.vEgoCluster, ret.vEgo)
    # under the window (-3.5 km/h)
    self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(97.0, 100))
    ret = self.h.step(speeds(97.5, 94))
    self.assertEqual(ret.vEgoCluster, ret.vEgo)

  def test_window_edges(self):
    # under +7 km/h at 50 (the fixed part) and under +10 % at 140 (13 > 7) are in, over is out; -3 under
    for wheel, ui, inside in ((50.0, 56, True), (50.0, 58, False), (140.0, 153, True), (140.0, 155, False), (50.4, 48, True), (50.4, 47, False)):
      h = CanHarness(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
      ret = h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(wheel, ui))
      if inside:
        self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, float(ui), places=4, msg=(wheel, ui))
      else:
        self.assertEqual(ret.vEgoCluster, ret.vEgo, (wheel, ui))

  def test_slow_does_not_confirm_but_keeps_a_trusted_number(self):
    ret = self.h.run(3 * CLUSTER_SPEED_CONFIRM_FRAMES, speeds(CLUSTER_SPEED_CONFIRM_KPH - 2.0, 8))
    self.assertEqual(ret.vEgoCluster, ret.vEgo)
    self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(50.0, 52))
    ret = self.h.step(speeds(5.0, 5))
    self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, 5.0, places=4)
    ret = self.h.step(speeds(0.0, 0))
    self.assertEqual(ret.vEgoCluster, 0.0)

  def test_no_signal_is_the_wheel_speed_as_before(self):
    # a test that does not give DI_uiSpeed packs 0 (and DI_speedUnits 0 = mph): no cluster number, vEgo exactly at any speed
    for wheel in (0.0, 5.0, 36.0, 97.0, 140.0):
      h = CanHarness(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
      ret = h.run(3 * CLUSTER_SPEED_CONFIRM_FRAMES, merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": wheel}}))
      self.assertEqual(ret.vEgoCluster, ret.vEgo, wheel)

  def test_stale_signal_is_the_wheel_speed(self):
    self.h.run(CLUSTER_SPEED_CONFIRM_FRAMES, speeds(97.0, 100))
    stale_steps = CLUSTER_SPEED_FRESH_NS // 20_000_000  # 50 Hz harness
    ret = None
    for i in range(stale_steps + 3):
      ret = self.h.step(merge(CLOSED_DOORS, {"DI_state": {"DI_speedUnits": KPH}}), skip=("DI_speed",))
      if i < stale_steps:
        self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, 100.0, places=4, msg=i)
    self.assertEqual(ret.vEgoCluster, ret.vEgo)

  def test_regular_platform_too(self):
    # every Tesla with the signal (Model Y gen1 layout here)
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    ret = h.run(CLUSTER_SPEED_CONFIRM_FRAMES, {"DI_speed": {"DI_vehicleSpeed": 97.0, "DI_uiSpeed": 100}, "DI_state": {"DI_speedUnits": KPH}})
    self.assertAlmostEqual(ret.vEgoCluster * CV.MS_TO_KPH, 100.0, places=4)
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    ret = h.run(CLUSTER_SPEED_CONFIRM_FRAMES, {"DI_speed": {"DI_vehicleSpeed": 97.0}})
    self.assertEqual(ret.vEgoCluster, ret.vEgo)


if __name__ == "__main__":
  unittest.main()
