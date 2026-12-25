"""KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): the stock HDA answers card asks in every step, once a step.

- step_judged (CarState once a step, the controller of that step takes it) gives what the three functions give, for every
  combination of the CarParams fields they read (brand, flags, kovaFlags, openpilot longitudinal, alternativeExperience).
- one key a step: CarState works the answers out once and the controller of that step does not ask again (before: 3 a step).
- a CarParams field changed between steps is followed at the next step; a controller frame without a new CarState update or
  with a CarState of other CarParams asks itself (as before).
On the code before this change the same-answer tests pass and the one-key-a-step tests fail.
KOVA: 판정 셋 한 걸음 한 번 — 값은 세 함수와 같음(모든 조합), 걸음 사이 바뀜은 다음 걸음에 따라감.
"""
import itertools
import linecache
import sys
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car import structs
from opendbc.car.hyundai import carcontroller, carstate, stock_hda_road, stock_hda_sync
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai  # the module, so its test class is not collected here again
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiKovaFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
ROAD = ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD
HANDS_OFF = ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR
FLAG_BITS = (HyundaiFlags.CANFD, HyundaiFlags.CANFD_CAMERA_SCC, HyundaiFlags.CANFD_LKA_STEER_MSG, HyundaiFlags.CANFD_ALT_BUTTONS,
             HyundaiFlags.EV)
KOVA_BITS = (HyundaiKovaFlags.CANFD_ANGLE_STEERING, HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE, HyundaiKovaFlags.SPAS_BLINKER)
ALT_BITS = (SYNC, ROAD, HANDS_OFF, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)


def subsets(bits):
  for n in range(len(bits) + 1):
    for combo in itertools.combinations(bits, n):
      yield sum(int(b) for b in combo)


def reference(brand, flags, kova, oplong, alt):
  """The three answers worked out from the field values (stock_hda_sync.py / stock_hda_road.py rules)."""
  sync = bool(brand == "hyundai" and flags & HyundaiFlags.CANFD and flags & HyundaiFlags.CANFD_CAMERA_SCC and
              kova & HyundaiKovaFlags.CANFD_ANGLE_STEERING and kova & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE and
              not flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not flags & HyundaiFlags.CANFD_ALT_BUTTONS and oplong)
  hands = bool(brand == "hyundai" and flags & HyundaiFlags.CANFD and kova & HyundaiKovaFlags.CANFD_ANGLE_STEERING and
               not flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
  return sync, sync and bool(alt & ROAD), hands and bool(alt & HANDS_OFF)


def card_answers(CP):
  """What card's step uses: step_judged (this change) or, before it, the three functions."""
  judged = getattr(stock_hda_road, "step_judged", None)
  if judged is not None:
    j = judged(CP)
    return j.sync_supported, j.road_enabled, j.hands_off_clear_enabled
  return (stock_hda_sync.driver_main_off_supported(CP), stock_hda_road.stock_hda_road_enabled(CP),
          stock_hda_road.stock_hands_off_clear_enabled(CP))


def ioniq9_ci(alt_exp):
  helper = test_hyundai.TestHyundaiFingerprint
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), True, False, False)
  CI = CarInterface(CP)
  CP.alternativeExperience = alt_exp  # card sets the flags after the interface exists
  return CI


def car_control(lat_active=True):
  CC = structs.CarControl()
  CC.enabled = lat_active
  CC.latActive = lat_active
  return CC.as_reader()  # card hands the controller a reader (it makes its own builders from it)


class NewFrameCalls:
  """Which of the controller's two copy gates got past its answer (new_frame is asked only after it): 'lfa' / 'nav'."""
  def __init__(self):
    self.calls = []
    self._orig = carcontroller.new_frame

  def __call__(self, *a, **k):
    fr = sys._getframe(1)
    line = linecache.getline(fr.f_code.co_filename, fr.f_lineno)
    self.calls.append("nav" if "nav_nanos" in line else "lfa" if "lfa_nanos" in line else line.strip())
    return self._orig(*a, **k)


class TestStepJudgedSameAnswers(unittest.TestCase):
  def test_every_combination(self):
    CP = structs.CarParams()  # one CarParams changed field by field, as a host would
    n = 0
    for brand, flags, kova, oplong, alt in itertools.product(("hyundai", "toyota"), subsets(FLAG_BITS), subsets(KOVA_BITS), (False, True),
                                                            subsets(ALT_BITS)):
      CP.brand, CP.flags, CP.kovaFlags, CP.openpilotLongitudinalControl, CP.alternativeExperience = brand, flags, kova, oplong, alt
      want = reference(brand, flags, kova, oplong, alt)
      for _ in range(2):  # the second answer comes from the stored one
        self.assertEqual(card_answers(CP), want, (brand, flags, kova, oplong, alt))
      self.assertEqual((stock_hda_sync.driver_main_off_supported(CP), stock_hda_road.stock_hda_road_enabled(CP),
                        stock_hda_road.stock_hands_off_clear_enabled(CP)), want)
      n += 1
    self.assertEqual(n, 2 * 32 * 8 * 2 * 16)

  def test_ioniq9_interface(self):
    for alt in subsets(ALT_BITS):
      CI = ioniq9_ci(alt)
      self.assertEqual(card_answers(CI.CP), reference(CI.CP.brand, CI.CP.flags, CI.CP.kovaFlags, CI.CP.openpilotLongitudinalControl, alt))


class TestOneKeyAStep(unittest.TestCase):
  def counting(self):
    counts = {"n": 0}

    def wrap(f):
      def counted(*a, **k):
        counts["n"] += 1
        return f(*a, **k)
      return counted
    patches = [mock.patch.object(stock_hda_sync, "stock_hda_sync_supported", wrap(stock_hda_sync.stock_hda_sync_supported)),
               mock.patch.object(stock_hda_road, "stock_hda_sync_supported", wrap(stock_hda_road.stock_hda_sync_supported)),
               mock.patch.object(stock_hda_road, "stock_hands_off_clear_supported", wrap(stock_hda_road.stock_hands_off_clear_supported))]
    for module in (stock_hda_road, carstate, carcontroller):
      if hasattr(module, "step_judged"):
        patches.append(mock.patch.object(module, "step_judged", wrap(module.step_judged)))
    return counts, patches

  def test_one_key_in_each_step(self):
    CI = ioniq9_ci(SYNC | ROAD | HANDS_OFF)
    CC = car_control()
    counts, patches = self.counting()
    for p in patches:
      p.start()
    try:
      per_step = []
      for step in range(30):
        n0 = counts["n"]
        CI.update([])
        CI.apply(CC, (step + 1) * 10_000_000)
        per_step.append(counts["n"] - n0)
    finally:
      for p in patches:
        p.stop()
    self.assertEqual(per_step[2:], [1] * 28, per_step)  # before: 3 a step (carstate 1, controller 2 while steering)

  def test_controller_takes_this_steps_carstate_answers(self):
    CI = ioniq9_ci(SYNC | ROAD | HANDS_OFF)
    CC = car_control()
    calls = NewFrameCalls()
    with mock.patch.object(carcontroller, "new_frame", calls):
      CI.update([])
      CI.apply(CC, 10_000_000)
      self.assertEqual(sorted(calls.calls), ["lfa", "nav"])
      del calls.calls[:]
      CI.update([])
      # this step's CarState answers: both copies off - the controller of this step goes by them, not by asking again
      CI.CS.kova_hda_judged = SimpleNamespace(sync_supported=True, road_enabled=False, hands_off_clear_enabled=False)
      CI.apply(CC, 20_000_000)
      self.assertEqual(calls.calls, [])


class TestFollowsCarParams(unittest.TestCase):
  def test_changed_between_steps_followed_at_the_next_step(self):
    CI = ioniq9_ci(SYNC | ROAD | HANDS_OFF)
    CC = car_control()
    calls = NewFrameCalls()
    seen = []
    with mock.patch.object(carcontroller, "new_frame", calls):
      for step, alt in enumerate((SYNC | ROAD | HANDS_OFF, SYNC | ROAD | HANDS_OFF, SYNC, ROAD, HANDS_OFF, SYNC | ROAD | HANDS_OFF, 0)):
        CI.CP.alternativeExperience = alt  # between steps
        del calls.calls[:]
        CI.update([])
        CI.apply(CC, (step + 1) * 10_000_000)
        seen.append(sorted(calls.calls))
    self.assertEqual(seen, [["lfa", "nav"], ["lfa", "nav"], [], ["nav"], ["lfa"], ["lfa", "nav"], []])

  def test_frame_without_a_new_carstate_update_asks_itself(self):
    CI = ioniq9_ci(SYNC | ROAD | HANDS_OFF)
    CC = car_control()
    calls = NewFrameCalls()
    with mock.patch.object(carcontroller, "new_frame", calls):
      CI.update([])
      CI.apply(CC, 10_000_000)
      self.assertEqual(sorted(calls.calls), ["lfa", "nav"])
      CI.CP.alternativeExperience = SYNC  # changed with no CarState update before the next controller frame
      del calls.calls[:]
      CI.apply(CC, 20_000_000)
      self.assertEqual(calls.calls, [])
      CI.CP.alternativeExperience = SYNC | ROAD
      del calls.calls[:]
      CI.apply(CC, 30_000_000)
      self.assertEqual(calls.calls, ["nav"])

  def test_carstate_of_other_carparams_or_a_stand_in(self):
    CI = ioniq9_ci(SYNC | ROAD | HANDS_OFF)
    other = ioniq9_ci(SYNC)
    CC = car_control()
    calls = NewFrameCalls()
    with mock.patch.object(carcontroller, "new_frame", calls):
      other.update([])  # a CarState of other CarParams (SYNC only): the controller asks its own CarParams
      CI.CC.update(CC, other.CS, 10_000_000)
      self.assertEqual(sorted(calls.calls), ["lfa", "nav"])


if __name__ == "__main__":
  unittest.main()
