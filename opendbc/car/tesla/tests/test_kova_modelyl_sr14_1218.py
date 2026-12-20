"""KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 글 1583328973851463804 '1. B', 회장님 12:05:24 글 1583319242751615056 '장푸님 말
들어'): the Model Y L control-path steer ratio is 14.0, the HW4.5 value (the 12/18 Model Y L log fits 13.80-14.19 in five speed bins, the
HW4.5 logs 14.07-14.15 the same way - a value from that log, not a verified one). The host car controller clips the angle with the Gen2
limits' vehicle model (carcontroller get_gen2_safety_CP: TESLA_MODEL_Y 2.89 m with steer ratio 14 = panda tesla.h
TESLA_GEN2_STEERING_PARAMS), not with CarParams.steerRatio, so a steer ratio change does not widen the host limits past panda's.
Here at 0, 10, 30, 50, 70, 90, 110 and 130 km/h through CarState -> CarController -> panda (libsafety, the debug build the tests load):
- the largest curvature request (twice the lateral accel limit, turned into an angle with the car's own vehicle model as controlsd does),
  full left, full right, flips every 0.1 s and a step to the steering angle limit: every 0x488 ANGLE frame we send is let through (none
  blocked) on the Model Y L at 14.0, on the Model Y L at the old 13.31 and on the HW4.5, and the frames are byte for byte the same;
- a request below the limit (0.8 of it): the Model Y L at 14.0 asks 14.0 / 13.31 the angle of 13.31 (above 30 km/h; below that the
  request is above the 360 degree limit), let through as well.
Synthetic: the car's measured angle follows our last sent angle (the harness assumption), no Model Y L EPS answer.
KOVA kova_modelyl_1218_ilufix: Y L 조향비 14.0(장푸님 ①B) — 호스트 각 자름 = Gen2 한계 차 모델(2.89 m·14, 판다와 같음)이라 CarParams 조향비가
바뀌어도 판다보다 넓어지지 않음. 시속 0·10·30·50·70·90·110·130 km 최대 굽음(한계 두 배)·왼끝·오른끝·0.1 s 뒤집기·끝까지 한 번에 → 우리
0x488 ANGLE 막힘 0(14.0·13.31·HW4.5, 보낸 장 바이트까지 같음) · 한계 안 요청(0.8)은 14.0 이 13.31 의 14.0 ÷ 13.31 배 각(시속 30 km 넘음). 합성
(잰 각 = 마지막으로 보낸 각, Y L EPS 답 아님)."""
import json
import math
import sys

import pytest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, SWC_ADDR
from opendbc.car.tesla.tests.test_gen2_layout import merge
from opendbc.car.tesla.tests.test_kova_modelyl_r2_1218 import params
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import STEP_NS, SWITCH, Car
from opendbc.car.tesla.values import CANBUS, CAR, HW45_GEN2_STEER_RATIO, YL_GEN2_STEER_RATIO, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel

YL, HW45 = CAR.TESLA_MODEL_Y_L, CAR.TESLA_MODEL_Y_HW45
OLD_YL_STEER_RATIO = 13.31  # the Model Y L control-path steer ratio before kova_modelyl_1218_ilufix (kova_modelyl_1218_b)
SPEEDS_KPH = (0, 10, 30, 50, 70, 90, 110, 130)
CASES = (("yl", YL, None), ("yl_13.31", YL, OLD_YL_STEER_RATIO), ("hw45", HW45, None))
STANDBY, ENABLED = 1, 2  # DI_cruiseState
STEERING_CONTROL, ANGLE = 0x488, 1
LIMITS = CarControllerParams.ANGLE_LIMITS
# the phases: (name, steps of 10 ms, request) - request "big" = twice the lateral accel limit curvature, "small" = 0.8 of it
PHASES = (("standby", 50, None), ("engaged", 50, 0.0), ("max_left", 150, "+big"), ("max_right", 150, "-big"), ("flip", 100, "flip"),
          ("zero", 30, 0.0), ("step", 30, "+max"), ("below", 150, "+small"))
OVER_LIMIT = ("max_left", "max_right", "flip", "zero", "step")  # every request above the limit (or 0): the same frames on every case


class LimitCar(Car):
  """The 1211 Car harness at a set speed with an angle request, panda (libsafety) fed the same CAN (rx), every frame we send (tx), the
  heartbeat every step and the 1 Hz tick; the measured angle follows our last sent angle."""

  def __init__(self, candidate, steer_ratio=None):
    from opendbc.safety.tests.libsafety import libsafety_py
    CP = params(candidate)
    if steer_ratio is not None:
      CP.steerRatio = steer_ratio  # the CarParams the old value gave (controlsd's vehicle model; the car controller limits ignore it)
    super().__init__(CP)
    self.lib, self.safety = libsafety_py, libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, int(CP.safetyConfigs[0].safetyParam))
    self.safety.init_tests()
    self.safety.set_alternative_experience(int(CP.alternativeExperience))
    self.VM = VehicleModel(self.CI.CP)
    self.VM.update_params(1.0, self.CI.CP.steerRatio)  # controlsd.py with paramsd's start values
    self.measured = 0.0
    self.steps = 0
    self.sent: list[tuple[str, int, float, bool, bytes]] = []  # (phase, type, angle, panda ok, frame bytes)

  def request_angle(self, kph: float, factor: float) -> float:
    """controlsd: the angle for factor x the lateral accel limit curvature, with the car's own vehicle model"""
    v = max(kph / 3.6, 1.0)
    return math.degrees(self.VM.get_steer_from_curvature(factor * LIMITS.MAX_LATERAL_ACCEL / v ** 2, v, 0.0))

  def step(self, phase: str, kph: float, request: float | None) -> None:
    cruise = STANDBY if request is None else ENABLED
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, IDLE_FRAME, CANBUS.vehicle))
    values = merge(self.values(cruise=cruise, kph=kph, angle=self.measured),
                   {"ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": kph, "ESP_vehicleStandstillSts": int(kph == 0)},
                    "EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0, "EPAS3S_handsOnLevel": 0, "EPAS3S_eacErrorCode": 0}})
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    self.safety.set_timer((self.t // 1000) % (1 << 32))
    for addr, dat, bus in all_frames:
      if bus < 128:
        self.safety.safety_rx_hook(self.lib.make_CANPacket(addr, bus, dat))
    cs = self.CI.update([(self.t, all_frames)])
    enabled = bool(cs.cruiseState.enabled)
    CC = structs.CarControl()
    CC.enabled = enabled
    CC.latActive = enabled and not cs.steerFaultTemporary and not cs.steerFaultPermanent
    CC.longActive = enabled
    CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg if request is None else request)
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    self.safety.safety_heartbeat(enabled)
    if self.steps % 100 == 99:
      self.safety.safety_tick()
      self.safety.safety_heartbeat_check()
    for addr, dat, bus in sends:
      ok = bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))
      if addr == STEERING_CONTROL:
        kind = dat[2] >> 5
        angle = float(self.CI.CC.apply_angle_last)
        self.sent.append((phase, kind, angle, ok, bytes(dat)))
        if kind == ANGLE:
          self.measured = angle  # the EPS follows (harness assumption)
    self.steps += 1


def drive(candidate, steer_ratio, kph) -> LimitCar:
  car = LimitCar(candidate, steer_ratio)
  big, small = car.request_angle(kph, 2.0), car.request_angle(kph, 0.8)
  for phase, steps, how in PHASES:
    for i in range(steps):
      if how is None or isinstance(how, float):
        request = how
      elif how == "+big":
        request = big
      elif how == "-big":
        request = -big
      elif how == "flip":
        request = big if (i // 10) % 2 == 0 else -big
      elif how == "+max":
        request = LIMITS.STEER_ANGLE_MAX + 100.0
      else:
        request = small
      car.step(phase, kph, request)
  return car


def summary(car: LimitCar, kph: float) -> dict:
  angle = [(phase, a, ok) for phase, kind, a, ok, _ in car.sent if kind == ANGLE]
  v = max(kph / 3.6, 1.0)
  vm = VehicleModel(get_gen2_safety_CP())
  host_max = math.degrees(vm.get_steer_from_curvature(LIMITS.MAX_LATERAL_ACCEL / v ** 2, v, 0.0))
  steps = [abs(b[1] - a[1]) for a, b in zip(angle, angle[1:], strict=False) if a[0] == b[0]]
  below = [a for phase, a, _ in angle if phase == "below"]
  return {"angle_frames": len(angle), "blocked": sum(not ok for *_, ok in angle),
          "max_abs_angle": round(max(abs(a) for _, a, _ in angle), 3), "max_step": round(max(steps), 3),
          "host_limit_angle": round(min(host_max, LIMITS.STEER_ANGLE_MAX), 3), "below_last": round(below[-1], 3),
          "request_big": round(car.request_angle(kph, 2.0), 3), "request_small": round(car.request_angle(kph, 0.8), 3)}


def over_limit_frames(car: LimitCar) -> list[tuple[int, bytes]]:
  return [(kind, dat) for phase, kind, _, _, dat in car.sent if phase in OVER_LIMIT]


def test_the_model_y_l_steer_ratio_is_the_hw45_value():
  assert YL_GEN2_STEER_RATIO == HW45_GEN2_STEER_RATIO == 14.0
  assert params(YL).steerRatio == pytest.approx(14.0)
  # the host limits' vehicle model (and panda's): TESLA_MODEL_Y 2.89 m with 14, whatever the platform's CarParams
  safety = get_gen2_safety_CP()
  assert (safety.carFingerprint, safety.steerRatio) == (CAR.TESLA_MODEL_Y, HW45_GEN2_STEER_RATIO)
  assert safety.wheelbase == pytest.approx(2.890)


@pytest.mark.parametrize("kph", SPEEDS_KPH)
def test_no_blocked_angle_frames_and_the_same_limits(kph):
  cars = {name: drive(candidate, steer_ratio, kph) for name, candidate, steer_ratio in CASES}
  for name, car in cars.items():
    s = summary(car, kph)
    assert s["angle_frames"] > 300, name             # ANGLE frames went out at 50 Hz in every engaged phase
    assert s["blocked"] == 0, (name, s)              # panda let every one through
    assert s["max_abs_angle"] <= s["host_limit_angle"] + 1e-6, (name, s)
  # above the limit the frames do not depend on the vehicle model: Model Y L 14.0 = Model Y L 13.31 = HW4.5, byte for byte
  assert over_limit_frames(cars["yl"]) == over_limit_frames(cars["yl_13.31"]) == over_limit_frames(cars["hw45"])
  # below the limit (only where the request is under the 360 degree limit): 14.0 asks 14.0 / 13.31 the angle of 13.31
  yl, old = summary(cars["yl"], kph), summary(cars["yl_13.31"], kph)
  if old["request_small"] < LIMITS.STEER_ANGLE_MAX and yl["request_small"] < LIMITS.STEER_ANGLE_MAX:
    assert yl["below_last"] / old["below_last"] == pytest.approx(14.0 / OLD_YL_STEER_RATIO, rel=2e-3)


if __name__ == "__main__":
  table = {}
  for kph in SPEEDS_KPH:
    cars = {name: drive(candidate, steer_ratio, kph) for name, candidate, steer_ratio in CASES}
    row = {name: summary(car, kph) for name, car in cars.items()}
    row["over_limit_same"] = over_limit_frames(cars["yl"]) == over_limit_frames(cars["yl_13.31"]) == over_limit_frames(cars["hw45"])
    table[kph] = row
  json.dump(table, open(sys.argv[1], "w") if len(sys.argv) > 1 else sys.stdout, indent=1)
