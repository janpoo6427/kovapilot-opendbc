"""KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 '그래 B로 하고 일단 제어가 되는지 부터 확인한다음에 상세 기능을 연결하자',
22:56:09 '그래 그렇게 구현해봐'): TESLA_MODEL_Y_HW45 Gen2 openpilot longitudinal during TACC, car side.
interface: offered like the stock lines (alpha, off by default) - off: the setting shows (alphaLongitudinalAvailable), no openpilot
longitudinal, panda param 4; on: openpilot longitudinal, param 4 + 1; any missing Gen2 condition and the other Teslas unchanged.
carstate: with openpilot longitudinal a TACC driven with the car's Autosteer setting on keeps its real state (no wait); off: the wait.
carcontroller: with openpilot longitudinal that TACC is cancelled (13), also while engaged; engaged with the setting off: ACC_ON (4)
and the accel clipped to -3.48..2.0 m/s^2; TACC off: ACC_ON with accel 0 as before; setting off: no DAS_control (stock cancel only).
KOVA kova_teslalongimpl_1210: 테슬라 모델 Y HW4.5 Gen2 콤마 종방향(TACC 동안 가감속도 콤마) 차 쪽 시험 — 기본 꺼짐(칸 보임·종방향 거짓·
param 4)·켬(종방향 참·param 5)·조건 빠짐·다른 테슬라 그대로 · 콤마 종방향 켬 + 순정 오토스티어로 달리는 TACC = 상태 그대로(기다림 0)·
콤마가 끔(13, 콤마가 켜져 있어도) · 메뉴 끔 콤마 켜짐 = 4·가속 −3.48~2.0 · 종방향 끔 = 지금(기다림·0x2B9 0)."""
import unittest

from opendbc.car import structs
from opendbc.car.structs import CarParams
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness
from opendbc.car.tesla.values import CANBUS, CAR, GEN2_REQUIRED_MSGS, CarControllerParams, TeslaSafetyFlags

SafetyModel = CarParams.SafetyModel
STANDBY, ENABLED = 1, 2  # DI_cruiseState
ENGAGED_STATES = (2, 3, 4, 6, 7)  # cruise_enabled: ENABLED, STANDSTILL, OVERRIDE, PRE_FAULT, PRE_CANCEL
ACC_ON, ACC_CANCEL = 4, 13  # DAS_accState
DAS_CONTROL = 0x2B9
SECOND = 50  # Gen2Harness updates per second (50 Hz)
REGULAR_PLATFORMS = (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_X)


def hw45_CP(alpha_long: bool):
  return get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)


def flat(d: dict, pre: str = "") -> dict:
  out = {}
  for k, v in d.items():
    if isinstance(v, dict):
      out.update(flat(v, pre + k + "."))
    else:
      out[pre + k] = v
  return out


def cruise_values(cruise_state: int, autosteer: int, kph: float = 50.0) -> dict:
  return merge(CLOSED_DOORS, {"DI_state": {"DI_cruiseState": cruise_state, "DI_speedUnits": 1, "DI_digitalSpeed": kph},
                              "DAS_settings": {"DAS_autosteerEnabled": autosteer},
                              "DI_systemStatus": {"DI_gear": 4}})


def das_control(dat: bytes) -> tuple[int, float, float]:
  """(DAS_accState, DAS_accelMin, DAS_accelMax) of a DAS_control we sent (tesla_model3_party.dbc bits, as panda tesla.h reads them)."""
  raw_min = (dat[4] >> 3) | ((dat[5] & 0x0F) << 5)
  raw_max = (dat[5] >> 4) | ((dat[6] & 0x1F) << 4)
  return dat[1] >> 4, raw_min * 0.04 - 15, raw_max * 0.04 - 15


def control(CS, enabled: bool, accel: float, cancel: bool | None) -> structs.CarControl:
  CC = structs.CarControl()
  CC.enabled = enabled
  CC.latActive = enabled
  CC.longActive = enabled
  CC.actuators.accel = accel
  # controlsd.py:206 with pcmCruise: cancel = cruiseState.enabled and not enabled
  CC.cruiseControl.cancel = (CS.cruiseState.enabled and not enabled) if cancel is None else cancel
  return CC


class Drive:
  def __init__(self, alpha_long: bool):
    self.h = Gen2Harness(hw45_CP(alpha_long))
    self.h.belt(1, 60, CLOSED_DOORS)

  def run(self, n: int, cruise_state: int, autosteer: int, enabled: bool = False, accel: float = 0.0, cancel: bool | None = None):
    """n car updates and controller steps: every (carState, [our DAS_control decoded])."""
    out = []
    for _ in range(n):
      CS = self.h.belt(1, 1, cruise_values(cruise_state, autosteer))
      _, sends = self.h.CI.apply(control(CS, enabled, accel, cancel).as_reader(), self.h.t)
      out.append((CS, [das_control(dat) for addr, dat, bus in sends if addr == DAS_CONTROL and bus == CANBUS.party]))
    return out


def sent(out) -> list[tuple[int, float, float]]:
  return [msg for _, msgs in out for msg in msgs]


class TestHW45LongitudinalParams(unittest.TestCase):
  def test_off_by_default_shows_the_setting(self):
    CP = hw45_CP(False)
    self.assertTrue(CP.alphaLongitudinalAvailable)
    self.assertFalse(CP.openpilotLongitudinalControl)
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A'): pinned 4 -> 12 (+ GEN2_STEER_PAUSE, always on this path)
    # KOVA kova_teslasoftovimpl_1211: 기대값 4 → 12(+ GEN2_STEER_PAUSE, 이 길에 늘 켬)
    self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.tesla, 12)])
    self.assertFalse(CP.dashcamOnly)

  def test_on(self):
    CP = hw45_CP(True)
    self.assertTrue(CP.alphaLongitudinalAvailable)
    self.assertTrue(CP.openpilotLongitudinalControl)
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A'): pinned 5 -> 13 (+ GEN2_STEER_PAUSE, always on this path)
    # KOVA kova_teslasoftovimpl_1211: 기대값 5 → 13(+ GEN2_STEER_PAUSE, 이 길에 늘 켬)
    self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.tesla, 13)])
    self.assertEqual(TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.LONG_CONTROL, 5)
    self.assertTrue(CP.pcmCruise)
    self.assertTrue(CP.radarUnavailable)
    self.assertFalse(CP.dashcamOnly)

  def test_only_longitudinal_fields_differ(self):
    off, on = flat(hw45_CP(False).to_dict()), flat(hw45_CP(True).to_dict())
    self.assertEqual(set(off), set(on))
    self.assertEqual({k for k in off if off[k] != on[k]}, {"openpilotLongitudinalControl", "safetyConfigs"})

  def test_any_missing_condition_no_longitudinal(self):
    cases = [(f"missing {bus}:{hex(addr)}", bus, addr, False) for bus, addrs in GEN2_REQUIRED_MSGS.items() for addr in addrs]
    cases += [("missing 3-bit marker", CANBUS.autopilot_party, 0x489, False), ("UI_warning present", CANBUS.party, 0x311, True)]
    for name, bus, addr, add in cases:
      with self.subTest(name):
        fingerprint = gen2_fingerprint()
        if add:
          fingerprint[bus][addr] = 7
        else:
          del fingerprint[bus][addr]
        CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint, True)
        self.assertTrue(CP.dashcamOnly)
        self.assertEqual([c.safetyModel for c in CP.safetyConfigs], [SafetyModel.noOutput])
        self.assertFalse(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.openpilotLongitudinalControl)

  def test_other_tesla_unchanged(self):
    for platform in REGULAR_PLATFORMS:
      for alpha_long in (False, True):
        with self.subTest(platform=platform, alpha_long=alpha_long):
          CP = get_params(platform, gen1_fingerprint(), alpha_long)
          self.assertTrue(CP.alphaLongitudinalAvailable)
          self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
          self.assertEqual(CP.safetyConfigs[0].safetyParam, TeslaSafetyFlags.LONG_CONTROL if alpha_long else 0)


class TestHW45LongitudinalCarState(unittest.TestCase):
  def test_autosteer_tacc_keeps_real_state(self):
    for CS, _ in Drive(True).run(5 * SECOND, ENABLED, 1):
      self.assertTrue(CS.cruiseState.enabled)
      self.assertTrue(CS.invalidLkasSetting)
      self.assertTrue(CS.cruiseState.available)

  def test_no_wait_after_setting_off(self):
    d = Drive(True)
    self.assertTrue(all(CS.cruiseState.enabled for CS, _ in d.run(SECOND, ENABLED, 0)))
    self.assertTrue(all(CS.cruiseState.enabled for CS, _ in d.run(1, ENABLED, 1)))
    self.assertTrue(all(CS.cruiseState.enabled and not CS.invalidLkasSetting for CS, _ in d.run(5 * SECOND, ENABLED, 0)))

  def test_longitudinal_off_keeps_the_wait(self):
    d = Drive(False)
    self.assertFalse(any(CS.cruiseState.enabled for CS, _ in d.run(SECOND, ENABLED, 1)))
    self.assertFalse(any(CS.cruiseState.enabled for CS, _ in d.run(5 * SECOND, ENABLED, 0)))
    d.run(SECOND, STANDBY, 0)
    self.assertTrue(all(CS.cruiseState.enabled for CS, _ in d.run(SECOND, ENABLED, 0)))

  def test_only_enabled_differs_from_longitudinal_off(self):
    for state in range(8):
      for autosteer in (0, 1):
        with self.subTest(state=state, autosteer=autosteer):
          off = flat(Drive(False).run(5, state, autosteer)[-1][0].to_dict())
          on = flat(Drive(True).run(5, state, autosteer)[-1][0].to_dict())
          self.assertEqual(set(off), set(on))
          expected = {"cruiseState.enabled"} if autosteer and state in ENGAGED_STATES else set()
          self.assertEqual({k for k in off if off[k] != on[k]}, expected)


class TestHW45LongitudinalCarController(unittest.TestCase):
  def test_autosteer_tacc_cancelled(self):
    d = Drive(True)
    d.run(SECOND, STANDBY, 1)
    msgs = sent(d.run(5 * SECOND, ENABLED, 1))
    self.assertEqual(len(msgs), 5 * SECOND // 4)  # every 4th frame, 25 Hz
    self.assertEqual({state for state, _, _ in msgs}, {ACC_CANCEL})

  def test_autosteer_on_while_engaged_cancelled(self):
    d = Drive(True)
    engaged = sent(d.run(SECOND, ENABLED, 0, enabled=True, accel=-1.0))
    self.assertEqual({state for state, _, _ in engaged}, {ACC_ON})
    # openpilot stays engaged (invalidLkasSetting is NO_ENTRY only), so controlsd does not cancel: carcontroller does
    msgs = sent(d.run(SECOND, ENABLED, 1, enabled=True, accel=-1.0, cancel=False))
    self.assertTrue(msgs)
    self.assertEqual({state for state, _, _ in msgs}, {ACC_CANCEL})

  def test_engaged_accel_clipped(self):
    for accel in (-5.0, -3.48, -1.0, 0.0, 1.0, 2.0, 3.0):
      with self.subTest(accel=accel):
        msgs = sent(Drive(True).run(8, ENABLED, 0, enabled=True, accel=accel))
        clipped = min(max(accel, CarControllerParams.ACCEL_MIN), CarControllerParams.ACCEL_MAX)
        self.assertTrue(msgs)
        for state, accel_min, accel_max in msgs:
          self.assertEqual(state, ACC_ON)
          self.assertAlmostEqual(accel_min, clipped, delta=0.04)
          self.assertAlmostEqual(accel_max, max(clipped, 0.0), delta=0.04)
          self.assertGreaterEqual(accel_max, -0.02)

  def test_tacc_off_not_cancelled(self):
    for autosteer in (0, 1):
      with self.subTest(autosteer=autosteer):
        msgs = sent(Drive(True).run(SECOND, STANDBY, autosteer))
        self.assertTrue(msgs)
        self.assertEqual({(state, round(lo, 2), round(hi, 2)) for state, lo, hi in msgs}, {(ACC_ON, 0.0, 0.0)})

  def test_longitudinal_off_unchanged(self):
    # the wait: no cancel, no DAS_control (the stock cancel path sends 13 only with cruiseState.enabled and not engaged)
    d = Drive(False)
    self.assertEqual(sent(d.run(SECOND, ENABLED, 1)), [])
    self.assertEqual(sent(d.run(SECOND, ENABLED, 0)), [])
    self.assertEqual(sent(d.run(SECOND, STANDBY, 1)), [])

  def test_other_tesla_unchanged(self):
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint(), True))
    CS = h.run(60, {"DI_state": {"DI_cruiseState": ENABLED}, "DAS_settings": {"DAS_autosteerEnabled": 1}})
    self.assertTrue(CS.cruiseState.enabled)
    self.assertTrue(CS.invalidLkasSetting)
    states = set()
    for _ in range(8):
      CS = h.step({"DI_state": {"DI_cruiseState": ENABLED}, "DAS_settings": {"DAS_autosteerEnabled": 1}})
      _, sends = h.CI.apply(control(CS, True, 0.5, False).as_reader(), h.t)
      states |= {das_control(dat)[0] for addr, dat, bus in sends if addr == DAS_CONTROL}
    self.assertEqual(states, {ACC_ON})


if __name__ == "__main__":
  unittest.main()
