"""KOVA kova_teslawait_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 10:10 A, 11:00·11:22 B '메뉴 켰던 TACC 동안 콤마 기다림'):
TESLA_MODEL_Y_HW45 Gen2 carstate. Once the car's Autosteer setting (DAS_settings DAS_autosteerEnabled) is on in any update of a stock
cruise (cruise_enabled and not autopark), cruiseState.enabled reads false until that cruise ends, also after the setting is turned off
again; TACC off and on again with the setting off reads engaged. A setting change while the cruise is off does not wait.
invalidLkasSetting, available, speed and accFaulted keep the real values. Other Tesla platforms unchanged.
KOVA kova_teslawait_1210: 테슬라 모델 Y HW4.5 Gen2 carstate — TACC 동안 메뉴가 한 장이라도 켜지면 그 TACC 가 끝날 때까지 cruiseState.enabled 거짓
(메뉴를 다시 꺼도), 메뉴 끔으로 TACC 끄고 다시 켜면 참, TACC 꺼진 동안의 메뉴 바꿈은 기다림 0, 나머지 칸 실제 값, 다른 테슬라 그대로."""
import unittest

from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness, gen2_CP
from opendbc.car.tesla.values import CAR

OFF, STANDBY, ENABLED, FAULT = 0, 1, 2, 5  # DI_cruiseState
ENGAGED_STATES = (2, 3, 4, 6, 7)  # ENABLED, STANDSTILL, OVERRIDE, PRE_FAULT, PRE_CANCEL: cruise_enabled
NOT_ENGAGED_STATES = (0, 1, 5)  # OFF, STANDBY, FAULT
AUTOPARK_ACTIVE = 3  # DI_autoparkState ACTIVE
SECOND = 50  # Gen2Harness updates per second (50 Hz)


def values(cruise_state: int, autosteer: int, kph: float = 50.0, autopark: int = 0) -> dict:
  return merge(CLOSED_DOORS, {"DI_state": {"DI_cruiseState": cruise_state, "DI_speedUnits": 1, "DI_digitalSpeed": kph,
                                           "DI_autoparkState": autopark},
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


class Drive:
  def __init__(self):
    self.h = Gen2Harness(gen2_CP())
    self.h.belt(1, 60, CLOSED_DOORS)

  def run(self, n: int, cruise_state: int, autosteer: int, **kw) -> list:
    """n updates with the same CAN values; every carState"""
    return [self.h.belt(1, 1, values(cruise_state, autosteer, **kw)) for _ in range(n)]


def engaged(rets: list) -> list[bool]:
  return [r.cruiseState.enabled for r in rets]


class TestHW45AutosteerWait(unittest.TestCase):
  def setUp(self):
    self.d = Drive()

  def test_setting_off_cruise_engaged(self):
    self.assertTrue(all(engaged(self.d.run(5 * SECOND, ENABLED, 0))))

  def test_setting_on_cruise_not_engaged(self):
    self.assertFalse(any(engaged(self.d.run(5 * SECOND, ENABLED, 1))))

  def test_setting_off_again_waits_until_cruise_ends(self):
    self.assertTrue(all(engaged(self.d.run(SECOND, ENABLED, 0))))
    self.assertFalse(any(engaged(self.d.run(1, ENABLED, 1))))  # a single update with the setting on
    rets = self.d.run(10 * SECOND, ENABLED, 0)  # setting off again with TACC on: 10 s, 500 updates
    self.assertFalse(any(engaged(rets)))
    self.assertTrue(all(r.cruiseState.available and not r.invalidLkasSetting for r in rets))
    # TACC off with the button, then on again with the setting off: engaged from the first update
    self.assertFalse(any(engaged(self.d.run(SECOND, STANDBY, 0))))
    self.assertTrue(all(engaged(self.d.run(5 * SECOND, ENABLED, 0))))

  def test_setting_changed_while_cruise_off_does_not_wait(self):
    self.d.run(SECOND, STANDBY, 1)
    self.d.run(SECOND, STANDBY, 0)
    self.assertTrue(all(engaged(self.d.run(5 * SECOND, ENABLED, 0))))

  def test_cruise_rises_with_setting_on(self):
    self.d.run(SECOND, STANDBY, 1)
    self.assertFalse(any(engaged(self.d.run(SECOND, ENABLED, 1))))  # from the first update of the cruise
    self.assertFalse(any(engaged(self.d.run(5 * SECOND, ENABLED, 0))))

  def test_engaged_substates_keep_the_wait(self):
    self.d.run(SECOND, ENABLED, 1)
    for state in (*ENGAGED_STATES, ENABLED):
      with self.subTest(state=state):
        self.assertFalse(any(engaged(self.d.run(SECOND, state, 0))))

  def test_cruise_off_states_end_the_wait(self):
    for state in NOT_ENGAGED_STATES:
      with self.subTest(state=state):
        self.d.run(SECOND, ENABLED, 1)
        self.assertFalse(any(engaged(self.d.run(SECOND, ENABLED, 0))))
        self.assertFalse(any(engaged(self.d.run(1, state, 0))))  # one update with the cruise not engaged
        self.assertTrue(all(engaged(self.d.run(SECOND, ENABLED, 0))))

  def test_autopark_does_not_start_or_keep_the_wait(self):
    # autopark reads as not engaged (panda cruise engaged logic): it is not part of a stock cruise for the wait
    self.d.run(SECOND, STANDBY, 0)
    self.assertFalse(any(engaged(self.d.run(SECOND, ENABLED, 1, autopark=AUTOPARK_ACTIVE))))
    self.assertTrue(all(engaged(self.d.run(SECOND, ENABLED, 0))))
    # a wait that started in the cruise ends when the cruise ends, whatever the autopark state
    self.assertFalse(any(engaged(self.d.run(SECOND, ENABLED, 1))))
    self.assertFalse(any(engaged(self.d.run(SECOND, ENABLED, 0))))
    self.assertFalse(any(engaged(self.d.run(1, OFF, 0))))
    self.assertTrue(all(engaged(self.d.run(SECOND, ENABLED, 0))))

  def test_real_values_while_waiting(self):
    self.d.run(SECOND, ENABLED, 1)
    for autosteer in (0, 1, 0):
      with self.subTest(autosteer=autosteer):
        ret = self.d.run(SECOND, ENABLED, autosteer, kph=72.0)[-1]
        self.assertFalse(ret.cruiseState.enabled)
        self.assertEqual(ret.invalidLkasSetting, bool(autosteer))
        self.assertTrue(ret.cruiseState.available)  # the real TACC state: no wrongCarMode
        self.assertAlmostEqual(ret.cruiseState.speed, 72 / 3.6, places=4)
        self.assertFalse(ret.accFaulted)
    ret = self.d.run(1, FAULT, 0)[-1]
    self.assertTrue(ret.accFaulted)
    self.assertFalse(ret.cruiseState.available)

  def test_only_enabled_changes_while_waiting(self):
    # the same CAN now; one harness saw the setting on earlier in this cruise: only cruiseState.enabled differs
    wait, fresh = Drive(), Drive()
    wait.run(SECOND, ENABLED, 1)
    fresh.run(SECOND, ENABLED, 0)
    a = flat(wait.run(SECOND, ENABLED, 0)[-1].to_dict())
    b = flat(fresh.run(SECOND, ENABLED, 0)[-1].to_dict())
    self.assertEqual(set(a), set(b))
    self.assertEqual({k for k in a if a[k] != b[k]}, {"cruiseState.enabled"})

  def test_other_tesla_unchanged(self):
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    h.run(60, {"DI_state": {"DI_cruiseState": ENABLED}, "DAS_settings": {"DAS_autosteerEnabled": 0}})
    for autosteer in (0, 1, 0, 0, 1, 0):
      with self.subTest(autosteer=autosteer):
        ret = h.run(10, {"DI_state": {"DI_cruiseState": ENABLED}, "DAS_settings": {"DAS_autosteerEnabled": autosteer}})
        self.assertTrue(ret.canValid)
        self.assertEqual(ret.invalidLkasSetting, bool(autosteer))
        self.assertTrue(ret.cruiseState.enabled)


if __name__ == "__main__":
  unittest.main()
