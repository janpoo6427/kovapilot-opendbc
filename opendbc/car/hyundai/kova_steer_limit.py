"""KOVA kova_latdelay_1219 (janpoo 12/19 09:14:24 '3.A', 09:19 받음 글 1583639926506004717): the steering torque limit setting
(steering.torque_limit, kovapilot vehicle/steer_torque_limit.py) on the Hyundai/Kia CAN torque cars whose stock limit is 255.

- Which cars (raisable): Hyundai/Kia/Genesis torque steering (not dashcam, passive or notCar), not CAN FD, no ALT_LIMITS or
  ALT_LIMITS_2 car flag, a panda safety mode hyundai/hyundaiLegacy whose safetyParam has no ALT limit bit (so the panda limit is
  HYUNDAI_STEERING_LIMITS 384), and the stock CarControllerParams STEER_MAX of the car is 255 (the list of 12 in values.py - read
  from there, not written again here; KIA_OPTIMA_H of it is dashcam only in opendbc, so 11 cars steer with it).
- The chosen limit rides in CarParams.kovaFlags (HyundaiKovaFlags.STEER_TORQUE_LIMIT_288..384, one bit a value); none or a car that
  cannot take it = the stock limit. Several bits: the lowest (the safe side).
- The command keeps the 255 scale: new_torque = round(torque x 255) and actuatorsOutput.torque = apply / 255 as before, so the same
  request gives the same torque up to 255 and only a request above 1.0 goes beyond 255, up to the chosen limit. The driver limit:
  while the driver pushes against the command so far that the stock (255) driver limit falls below 255, the stock limit applies;
  otherwise the chosen limit. The rate limit (3 up / 7 down) is the stock one. The panda (384, the same driver formula) takes it.
KOVA kova_latdelay_1219: 조향 힘 한도 — 255 목록 CAN 토크 차(판다 384)만, 비트 하나에 값 하나, 눈금은 255 그대로(255 까지 같은 요구 같은 힘),
운전자가 반대로 밀어 지금 한도가 255 밑이면 지금 한도, 아니면 고른 한도까지, 오르내림 3/7 그대로.
"""
import numpy as np

from opendbc.car import structs
from opendbc.car.hyundai.values import CarControllerParams, HyundaiFlags, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.car.kova_flags import kova_flags

BASE_STEER_MAX = 255
RAISED_LIMITS = (288, 320, 352, 384)  # ascending: the lowest set bit wins
LIMIT_BITS = {
  288: HyundaiKovaFlags.STEER_TORQUE_LIMIT_288,
  320: HyundaiKovaFlags.STEER_TORQUE_LIMIT_320,
  352: HyundaiKovaFlags.STEER_TORQUE_LIMIT_352,
  384: HyundaiKovaFlags.STEER_TORQUE_LIMIT_384,
}
ALL_BITS = int(HyundaiKovaFlags.STEER_TORQUE_LIMIT_288 | HyundaiKovaFlags.STEER_TORQUE_LIMIT_320 |
               HyundaiKovaFlags.STEER_TORQUE_LIMIT_352 | HyundaiKovaFlags.STEER_TORQUE_LIMIT_384)
PANDA_MODELS = (structs.CarParams.SafetyModel.hyundai, structs.CarParams.SafetyModel.hyundaiLegacy)
ALT_CAR_FLAGS = int(HyundaiFlags.CANFD | HyundaiFlags.ALT_LIMITS | HyundaiFlags.ALT_LIMITS_2)
ALT_PANDA_FLAGS = int(HyundaiSafetyFlags.ALT_LIMITS | HyundaiSafetyFlags.ALT_LIMITS_2)


def raisable(CP) -> bool:
  """This car takes a raised limit (see the module text). Never raises: False then."""
  try:
    if CP.brand != "hyundai" or CP.steerControlType != structs.CarParams.SteerControlType.torque:
      return False
    if CP.dashcamOnly or CP.notCar or CP.passive:
      return False  # no steering at all
    if int(CP.flags) & ALT_CAR_FLAGS or len(CP.safetyConfigs) == 0:
      return False
    config = CP.safetyConfigs[-1]
    if config.safetyModel not in PANDA_MODELS or int(config.safetyParam) & ALT_PANDA_FLAGS:
      return False
    return CarControllerParams(CP).STEER_MAX == BASE_STEER_MAX
  except Exception:
    return False


def limit_from_bits(kova: int) -> int | None:
  """The lowest chosen limit whose bit is set, None without one."""
  for value in RAISED_LIMITS:
    if kova & LIMIT_BITS[value]:
      return value
  return None


def torque_limit(CP) -> int | None:
  """The raised limit this start runs, None for the stock limit (no bit, or a car that cannot take it)."""
  value = limit_from_bits(kova_flags(CP))
  return value if value is not None and raisable(CP) else None


def set_limit_bits(CP, value) -> int | None:
  """Clear the four bits on a CarParams builder and set the one of value on a car that takes it; returns the limit set (None: the
  stock limit - 255, a value not in RAISED_LIMITS or a car that cannot take it)."""
  kova = kova_flags(CP) & ~ALL_BITS
  chosen = value if type(value) is int and value in LIMIT_BITS and raisable(CP) else None
  if chosen is not None:
    kova |= int(LIMIT_BITS[chosen])
  CP.kovaFlags = kova
  return chosen


def raised_torque_limits(apply_torque: int, apply_torque_last: int, driver_torque: float, LIMITS, limit: int) -> int:
  """lateral.apply_driver_steer_torque_limits on the stock scale (LIMITS.STEER_MAX, 255) with the chosen limit in place of it while
  the driver does not push the stock driver limit below the stock limit (on that side); the same rate limit and rounding."""
  base = LIMITS.STEER_MAX
  driver_max_torque = base + (LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  driver_min_torque = -base + (-LIMITS.STEER_DRIVER_ALLOWANCE + driver_torque * LIMITS.STEER_DRIVER_FACTOR) * LIMITS.STEER_DRIVER_MULTIPLIER
  max_steer_allowed = limit if driver_max_torque >= base else max(min(base, driver_max_torque), 0)
  min_steer_allowed = -limit if driver_min_torque <= -base else min(max(-base, driver_min_torque), 0)
  apply_torque = np.clip(apply_torque, min_steer_allowed, max_steer_allowed)

  # slow rate if steer torque increases in magnitude (the stock lines)
  if apply_torque_last > 0:
    apply_torque = np.clip(apply_torque, max(apply_torque_last - LIMITS.STEER_DELTA_DOWN, -LIMITS.STEER_DELTA_UP),
                           apply_torque_last + LIMITS.STEER_DELTA_UP)
  else:
    apply_torque = np.clip(apply_torque, apply_torque_last - LIMITS.STEER_DELTA_UP,
                           min(apply_torque_last + LIMITS.STEER_DELTA_DOWN, LIMITS.STEER_DELTA_UP))

  return int(round(float(apply_torque)))
