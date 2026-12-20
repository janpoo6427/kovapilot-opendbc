"""KOVA kova_modelyl_1218_int (비서실장님 safety review 12/18 09:34:29 글 1583281263740063846 REVIEW 2절, 부모 09:40 글 1583282721017303193): R2 -
the disengagement and resume matrix of the Gen2 control path, the Model Y L next to the HW4.5, at the opendbc level: CarState ->
CarController -> panda tesla.h (libsafety, the debug build the tests load: ALLOW_DEBUG) with every frame of the same synthetic CAN
(100 Hz, the 1211 Car harness), an ANGLE probe frame into panda at 5 Hz (odd steps; the car controller sends 0x488 on even ones), the
heartbeat every step and the 1 Hz tick and heartbeat check. The host here is the minimal one of the opendbc tests (openpilot engaged =
TACC engaged, latActive unless a steering fault, no cancel); the full host chain (CarEvents, the selfdrived state machine, the always-on
lateral runtime, controlsd) is openpilot/kovapilot/tests/test_tesla_modelyl_r2_1218.py on this harness.
- matrix: longitudinal off/on (alpha_long, panda param + 1) x the always-on lateral panda flag off/on (ALTERNATIVE_EXPERIENCE) x events:
  the brake, TACC off (DI_cruiseState STANDBY), the real right wheel press then TACC off, the driver override pause (5 Nm or hands-on
  level 3, GEN2_STEER_PAUSE always in this path) and its resume (met / not met: 1 Nm held, EAC_INHIBITED), the fast override (EAC
  error 9), the EPS fault (EAC_FAULT) and each of the 8 panda RX check messages stopping.
- per step: our 0x488 type and panda's answer, 0x27D APS_eacAllow, 0x2B9, panda controls_allowed, lateral_engaged, the pause, the RX
  checks invalid flag, vehicle moving and the effective lateral permission (lateral.h lateral_controls_allowed from those fields).
- here: the Model Y L rows equal the HW4.5 rows byte for byte, and the panda contract of the code (tesla.h, lateral.h, safety.h).
- synthetic only: the car's answers (TACC off at the brake or after the wheel press, the EPS states) are assumed inputs, no Y L log.
KOVA kova_modelyl_1218_int: R2 해제·재개 행렬(opendbc 쪽) — 종방향 끔/켬 × 항시 조향 비트 끔/켬 × 브레이크·TACC 꺼짐·휠 누름·핸들 힘 쉼과 재개
(맞음/안 맞음)·빠른 덮어쓰기·EPS 고장·판다 받기 검사 장 하나씩 끊김, 같은 합성 CAN 을 CarState → CarController → 판다(libsafety 디버그 빌드)에 —
Y L 행 = HW4.5 행, 판다 쪽 규칙은 tesla.h·lateral.h·safety.h 그대로. 호스트는 최소 꼴(TACC = 켜짐), 전체 호스트 사슬은 kovapilot 쪽 시험."""
import hashlib
import json
from dataclasses import asdict, dataclass, field

import pytest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import STEP_NS, SWITCH, Car
from opendbc.car.tesla.values import CANBUS, CAR, TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

Ecu = CarParams.Ecu
YL, HW45 = CAR.TESLA_MODEL_Y_L, CAR.TESLA_MODEL_Y_HW45
YL_FW = b"TeMYG4_Main_0.0.0 (92),Y4OC.E80.003.11.2"
STANDBY, ENABLED = 1, 2  # DI_cruiseState
EAC_INHIBITED, EAC_AVAILABLE, EAC_FAULT = 0, 1, 3  # EPAS3S_eacStatus
HIGH_ANGLE_RATE_SAFETY = 9  # EPAS3S_eacErrorCode
NONE, ANGLE = 0, 1  # DAS_steeringControlType
STEERING_CONTROL, EAC_MONITOR, DAS_CONTROL = 0x488, 0x27D, 0x2B9
# the RX checks of the Gen2 layout (tesla.h tesla_gen2_rx_checks): (message, address, bus)
RX_CHECKS = (("DAS_control", 0x2B9, 2), ("DAS_steeringControl", 0x488, 2), ("DI_speed", 0x257, 0), ("ESP_B", 0x155, 0),
             ("EPAS3S_sysStatus", 0x370, 0), ("DI_systemStatus", 0x118, 0), ("ESP_status", 0x145, 0), ("DI_state", 0x286, 0))
PROBE_EVERY = 20  # steps: one ANGLE probe frame every 0.2 s, on odd steps
ENGAGED_AT = 300  # steps: 1 s STANDBY + 2 s ENABLED before every event
EVENTS = ("brake", "tacc_off", "wheel", "pause_met", "pause_hands", "pause_not_met_torque", "pause_not_met_eac", "fast_override",
          "eps_fault") + tuple(f"rx_{name}" for name, _, _ in RX_CHECKS)
CONFIGS = tuple((long, always_on) for long in (False, True) for always_on in (False, True))


def params(candidate, long=False, always_on=False):
  car_fw = [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=YL_FW)] if candidate == YL else []
  CP = CarInterface.get_params(candidate, gen2_fingerprint(), car_fw, long, False, False)
  if always_on:
    # what card sets with steering.always_on on a supported car (kovapilot vehicle/always_lateral.py apply_always_on_lateral)
    CP.alternativeExperience |= int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
  return CP


@dataclass
class Row:
  step: int
  phase: str
  cruise: int
  enabled: bool
  lat_active: bool
  host_pause: bool
  can_valid: bool
  sent_488: list = field(default_factory=list)  # (type, panda ok)
  sent_27d: list = field(default_factory=list)  # (APS_eacAllow, panda ok)
  sent_2b9: list = field(default_factory=list)  # (DAS_accState, panda ok)
  probe: bool | None = None                     # an ANGLE frame at the measured angle let through
  controls_allowed: bool = False
  lateral_engaged: bool = False
  pause: bool = False
  rx_invalid: bool = False
  moving: bool = False
  effective: bool = False                       # lateral.h lateral_controls_allowed from the fields above


class R2Car(Car):
  """The 1211 Car harness with panda fed the same CAN (rx), every frame we send (tx), the probe, the heartbeat and the 1 Hz tick.
  LIB None = the debug libsafety the tests load (ALLOW_DEBUG), or a library handle (the release build, test_r2_release_build_*)."""
  LIB = None

  def __init__(self, candidate, long=False, always_on=False):
    from opendbc.safety.tests.libsafety import libsafety_py
    CP = params(candidate, long, always_on)
    super().__init__(CP)
    self.CP = self.CI.CP
    self.lib, self.safety = libsafety_py, (libsafety_py.libsafety if self.LIB is None else self.LIB)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, int(CP.safetyConfigs[0].safetyParam))
    self.safety.init_tests()
    self.safety.set_alternative_experience(int(CP.alternativeExperience))
    self.always_on = always_on
    self.rows: list[Row] = []
    self.steps = 0
    self.phase = "start"
    self.enabled = False

  def host(self, cs) -> tuple[bool, bool, bool, bool]:
    """(enabled, latActive, cancel, longActive): the minimal host of the opendbc tests"""
    enabled = bool(cs.cruiseState.enabled)
    return enabled, enabled and not cs.steerFaultTemporary and not cs.steerFaultPermanent, False, enabled

  def step(self, cruise=ENABLED, brake=False, torque=0.0, hands=0, eac=EAC_AVAILABLE, err=0, wheel=False, drop=()) -> Row:
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, PRESS_FRAME if wheel else IDLE_FRAME, CANBUS.vehicle))
    values = merge(self.values(cruise=cruise, kph=60.0, brake=brake),
                   {"ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": 60.0},  # panda reads its quality flag and speed
                    "EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": -torque, "EPAS3S_handsOnLevel": hands, "EPAS3S_eacStatus": eac,
                                         "EPAS3S_eacErrorCode": err}})
    all_frames = self.common(values, (SWITCH,) + tuple(drop)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    self.safety.set_timer((self.t // 1000) % (1 << 32))
    for addr, dat, bus in all_frames:
      if bus < 128:
        self.safety.safety_rx_hook(self.lib.make_CANPacket(addr, bus, dat))
    cs = self.CI.update([(self.t, all_frames)])
    self.enabled, lat_active, cancel, long_active = self.host(cs)
    CC = structs.CarControl()
    CC.enabled = self.enabled
    CC.latActive = lat_active
    CC.longActive = long_active
    CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg)
    CC.actuators.accel = 0.0
    CC.cruiseControl.cancel = cancel
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    # pandad sends the heartbeat with selfdriveState.enabled; panda ticks and checks it at 1 Hz (main.c)
    self.safety.safety_heartbeat(self.enabled)
    if self.steps % 100 == 99:
      self.safety.safety_tick()
      self.safety.safety_heartbeat_check()
    row = Row(self.steps, self.phase, cruise, self.enabled, lat_active, bool(self.CI.CS.steer_pause), bool(cs.canValid))
    for addr, dat, bus in sends:
      ok = bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))
      if addr == STEERING_CONTROL:
        row.sent_488.append((dat[2] >> 5, ok))
      elif addr == EAC_MONITOR:
        row.sent_27d.append((dat[0] & 0x03, ok))  # APS_eacAllow 0|2@1+ (1 ALLOW)
      elif addr == DAS_CONTROL:
        row.sent_2b9.append((dat[1] >> 4, ok))  # DAS_accState (13 ACC_CANCEL_GENERIC_SILENT)
    if self.steps % PROBE_EVERY == PROBE_EVERY - 1:
      row.probe = self.try_angle()
    state = self.safety.safety_a.state
    row.controls_allowed = bool(self.safety.get_controls_allowed())
    row.lateral_engaged = bool(state.lateral_engaged)
    row.pause = bool(state.tesla_steer_pause)
    row.rx_invalid = bool(state.safety_rx_checks_invalid)
    row.moving = bool(state.vehicle_moving)
    row.effective = row.controls_allowed or (self.always_on and row.lateral_engaged and row.moving and not row.rx_invalid)
    self.rows.append(row)
    self.steps += 1
    return row

  def run(self, seconds: float, phase: str | None = None, **kw) -> list[Row]:
    if phase is not None:
      self.phase = phase
    return [self.step(**kw) for _ in range(int(round(seconds * 100)))]

  def try_angle(self) -> bool:
    """an ANGLE frame at the measured angle (0) into panda now, not from the car controller"""
    addr, dat, bus = self.CI.CC.packer.make_can_msg("DAS_steeringControl", CANBUS.party, {
      "DAS_steeringAngleRequest": 0.0, "DAS_steeringControlType": ANGLE, "DAS_steeringControlCounter": self.frame % 16})
    return bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))

  def engage(self) -> None:
    self.run(1.0, "standby", cruise=STANDBY)
    self.run(2.0, "engaged", cruise=ENABLED)


def run_event(car: R2Car, event: str) -> int | None:
  """the event after engage(); returns the step the resume inputs start (pause cases) or None"""
  release = None
  if event == "brake":
    car.run(0.5, "event", cruise=STANDBY, brake=True)  # the car's TACC ends at the brake (assumed)
    car.run(2.5, "after", cruise=STANDBY)
  elif event == "tacc_off":
    car.run(3.0, "event", cruise=STANDBY)
  elif event == "wheel":
    car.run(0.2, "event", cruise=ENABLED, wheel=True)  # the real right wheel press on bus 1 (0x3C2 page 1), TACC on
    car.run(0.1, "event", cruise=ENABLED)              # released, TACC still on
    car.run(3.0, "after", cruise=STANDBY)              # the car's TACC ends (assumed: the stock DAS or our 13)
  elif event in ("pause_met", "pause_not_met_torque", "pause_not_met_eac"):
    car.run(0.5, "event", torque=6.0)                  # the driver above 5 Nm
    release = car.steps
    if event == "pause_met":
      car.run(3.0, "after")
    elif event == "pause_not_met_torque":
      car.run(3.0, "after", torque=1.0)                # between 0.5 and 5 Nm held
    else:
      car.run(3.0, "after", eac=EAC_INHIBITED)
  elif event == "pause_hands":
    car.run(0.5, "event", hands=3)
    release = car.steps
    car.run(3.0, "after")
  elif event == "fast_override":
    car.run(0.3, "event", eac=EAC_INHIBITED, err=HIGH_ANGLE_RATE_SAFETY)
    car.run(2.7, "after")
  elif event == "eps_fault":
    car.run(4.0, "event", eac=EAC_FAULT)
  elif event.startswith("rx_"):
    car.run(3.0, "event", drop=(event[3:],))
  else:
    raise ValueError(event)
  return release


def first(rows, pred):
  return next((i for i, r in enumerate(rows) if pred(r)), None)


def summary(rows: list[Row], release: int | None) -> dict:
  """frames from the event (step ENGAGED_AT), 10 ms each"""
  ev = rows[ENGAGED_AT:]
  types_after = sorted({t for r in ev for t, _ in r.sent_488})
  probes = [(r.step - ENGAGED_AT, r.probe) for r in ev if r.probe is not None]
  out = {
    "host_first_none": first(ev, lambda r: any(t == NONE for t, _ in r.sent_488)),
    "host_last_angle": max((r.step - ENGAGED_AT for r in ev if any(t == ANGLE for t, _ in r.sent_488)), default=None),
    "host_types_after": types_after,
    "panda_ca_false": first(ev, lambda r: not r.controls_allowed),
    "panda_effective_false": first(ev, lambda r: not r.effective),
    "panda_pause_first": first(ev, lambda r: r.pause),
    "probes_ok": sum(ok for _, ok in probes), "probes": len(probes),
    "probe_first_refused": next((s for s, ok in probes if not ok), None),
    "probe_last": probes[-1][1] if probes else None,
    "end": {k: getattr(ev[-1], k) for k in ("enabled", "lat_active", "controls_allowed", "lateral_engaged", "pause", "rx_invalid",
                                            "effective", "can_valid")},
    "blocked": sum(not ok for r in rows for _, ok in r.sent_488 + r.sent_27d + r.sent_2b9),
    "eac_allow": sorted({v for r in rows for v, _ in r.sent_27d}),
    "n_2b9_13_after": sum(1 for r in ev for s, _ in r.sent_2b9 if s == 13),
    "n_2b9_after": sum(len(r.sent_2b9) for r in ev),
    "host_can_invalid_first": first(ev, lambda r: not r.can_valid),
  }
  if release is not None:
    rel = rows[release:]
    out["release_at"] = release - ENGAGED_AT
    out["panda_resume"] = first(rel, lambda r: not r.pause)
    out["host_pause_end"] = first(rel, lambda r: not r.host_pause)
    out["host_first_angle"] = first(rel, lambda r: any(t == ANGLE for t, _ in r.sent_488))
    out["probe_first_ok_after_release"] = next((r.step - release for r in rel if r.probe), None)
  return out


def rows_hash(rows: list[Row]) -> str:
  return hashlib.sha256(json.dumps([asdict(r) for r in rows]).encode()).hexdigest()


def case(car_cls, candidate, long, always_on, event):
  car = car_cls(candidate, long, always_on)
  car.engage()
  release = run_event(car, event)
  return car, summary(car.rows, release)


# ------------------------------------------------------------------ the opendbc level matrix
@pytest.mark.parametrize("event", EVENTS)
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_model_y_l_is_the_hw45(long, always_on, event):
  """the Model Y L rows equal the HW4.5 rows in every step (same param, same frames, same panda answers)"""
  yl, s_yl = case(R2Car, YL, long, always_on, event)
  hw45, s_hw45 = case(R2Car, HW45, long, always_on, event)
  assert int(yl.CP.safetyConfigs[0].safetyParam) == int(hw45.CP.safetyConfigs[0].safetyParam)
  assert int(yl.CP.safetyConfigs[0].safetyParam) & TeslaSafetyFlags.GEN2_STEER_PAUSE  # always on this path (interface.py)
  assert rows_hash(yl.rows) == rows_hash(hw45.rows)
  assert s_yl == s_hw45


@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_engaged_before_every_event(long, always_on):
  car = R2Car(YL, long, always_on)
  car.engage()
  last = car.rows[-1]
  assert last.enabled and last.controls_allowed and last.effective and not last.pause
  assert last.lateral_engaged == always_on  # the rising edge of controls_allowed arms it only with the flag (safety.h rx_hook_copy)
  assert any(r.sent_488 == [(ANGLE, True)] for r in car.rows[-10:])


@pytest.mark.parametrize("event", ("brake", "tacc_off"))
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_brake_and_tacc_off(long, always_on, event):
  _, s = case(R2Car, YL, long, always_on, event)
  assert s["panda_ca_false"] == 0               # the same step (generic_rx_checks brake, pcm_cruise_check)
  assert s["blocked"] == 0
  if always_on:
    # lateral.h: always-on lateral keeps the lateral permission after the brake or TACC off while moving with valid RX checks
    assert s["panda_effective_false"] is None and s["probes_ok"] == s["probes"] > 0
  else:
    assert s["panda_effective_false"] == 0 and s["probes_ok"] == 0


@pytest.mark.parametrize("event", ("pause_met", "pause_hands", "pause_not_met_torque", "pause_not_met_eac"))
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_pause_and_resume(long, always_on, event):
  car, s = case(R2Car, YL, long, always_on, event)
  ev = car.rows[ENGAGED_AT:ENGAGED_AT + 50]
  assert s["panda_pause_first"] == 0 and s["host_first_none"] is not None and s["host_first_none"] <= 1
  assert all(r.controls_allowed for r in ev)    # the pause keeps controls allowed (tesla.h GEN2_STEER_PAUSE)
  assert not any(r.probe for r in ev)           # ANGLE blocked while paused
  assert s["blocked"] == 0
  if event in ("pause_met", "pause_hands"):
    assert s["panda_resume"] == 0               # panda: the first frame with hands-on < 3, EAC_AVAILABLE and |torque| < 0.5 Nm
    assert 99 <= s["host_pause_end"] <= 100    # carstate: those held GEN2_PAUSE_RESUME_TIME (1.0 s, the 100th clear update)
    assert s["host_first_angle"] is not None and s["host_first_angle"] >= 100
  else:
    assert s["panda_resume"] is None and s["host_pause_end"] is None and s["host_first_angle"] is None
    assert s["probe_first_ok_after_release"] is None


@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_fast_override_ends_everything(long, always_on):
  _, s = case(R2Car, YL, long, always_on, "fast_override")
  assert s["panda_ca_false"] == 0 and s["panda_effective_false"] == 0   # steering_disengage edge, lateral_engaged cleared
  assert s["probes_ok"] == 0 and not s["end"]["lateral_engaged"]


@pytest.mark.parametrize("name", [name for name, _, _ in RX_CHECKS])
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_rx_check_message_stops(long, always_on, name):
  car, s = case(R2Car, YL, long, always_on, f"rx_{name}")
  # safety.h tick_copy: lagging after more than 1 s, seen at the next 1 Hz tick (step 499 here, 1.99 s after the last frame)
  assert 100 < s["panda_effective_false"] <= 200
  assert s["end"]["rx_invalid"] and not s["end"]["controls_allowed"] and not s["end"]["lateral_engaged"]
  assert s["probe_last"] is False


def release_lib():
  from opendbc.safety.tests.libsafety import libsafety_py
  return libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(release=True))


def test_r2_release_build_refuses_openpilot_longitudinal():
  """REVIEW 3: tesla.h reads the longitudinal bit only under ALLOW_DEBUG (tesla_init). The same longitudinal-on Model Y L start through
  the release build: the bit is ignored, our 0x2B9 ACC_ON frames are refused (only the cancel 13 with no acceleration may pass), while
  the debug build the tests load lets them through. The packaged firmware build is not known here (no device read).
  KOVA kova_modelyl_1218_int: release 빌드 판다는 종방향 비트를 안 읽음 → 우리 0x2B9 4 장 거부, 디버그 빌드(시험)는 통과 — 장치 펌웨어 빌드는 미확인."""
  class ReleaseCar(R2Car):
    LIB = release_lib()

  debug_car, debug = case(R2Car, YL, True, False, "tacc_off")
  release_car, release = case(ReleaseCar, YL, True, False, "tacc_off")
  assert int(debug_car.CP.safetyConfigs[0].safetyParam) == int(release_car.CP.safetyConfigs[0].safetyParam)
  assert int(debug_car.CP.safetyConfigs[0].safetyParam) & TeslaSafetyFlags.LONG_CONTROL
  assert bool(debug_car.safety.safety_a.setup.tesla_longitudinal) is True
  assert bool(release_car.safety.safety_a.setup.tesla_longitudinal) is False
  engaged = lambda car: [ok for r in car.rows[100:ENGAGED_AT] for s, ok in r.sent_2b9 if s == 4]  # noqa: E731
  assert engaged(debug_car) and all(engaged(debug_car))
  assert engaged(release_car) and not any(engaged(release_car))
  assert debug["blocked"] == 0 and release["blocked"] > 0
