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
import copy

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


# ---- KOVA kova_sorfixa_1230 (janpoo 2026-12-30 17:26:47 글 1587748775873609731 '나. A'): the low driver torque allowance ------------
# The driver limit lets the command follow the driver's opposite torque from STEER_DRIVER_ALLOWANCE (50) on, also below
# STEER_THRESHOLD (150, a driver not counted as steering): on the 12/30 Sorento drives (limit 255) 6~24 % of the hands-off frames over
# 15 km/h were cut by it, by 65~95 of 255 on average (sorramp 1-2). While |driver torque| < STEER_THRESHOLD the allowance is
#   A = min(LOW_ALLOWANCE_MAX, PANDA_DRIVER_ALLOWANCE + (PANDA_STEER_MAX - M) // 2)
# with M the car's STEER_MAX: 255 -> 100 (the formula gives 288 -> 98, 320 -> 82, 352 -> 66, 384 -> 50 for a raised limit, which
# keeps its own line for now - low_allowance_params). M + 2 A <= 384 + 100, so the command stays inside the panda's own driver line
# (384 + (50 + driver) x 2, the panda as it is); from STEER_THRESHOLD on the allowance is 50 as before. Last the panda's check of this
# frame (driver_limit_check and max_limit_check with HYUNDAI_STEERING_LIMITS) clips the value once more: the guarantee line (with A
# above it changes nothing).
# The cars: Hyundai/Kia/Genesis CAN torque steering whose panda limit is 384 (hyundai/hyundaiLegacy, no ALT bit), not CAN FD and no
# ALT_LIMITS / ALT_LIMITS_2 car flag (their panda limit is their own STEER_MAX, so A would be 50); only M < 384 changes anything.
# The rate limit (3 up / 7 down), the angle cut (85 deg, 89 / 2) and lateral.py are as they are.
# KOVA kova_sorfixa_1230: 핸들 힘 150 밑에서만 운전자 여유 A = min(100, 50 + (384 − M)//2)(255→100, 올린 한도는 답 전까지 그대로),
# 150 넘으면 50 그대로, 끝에 판다 줄(384 + 2·(50 + 핸들 힘))로 한 번 더 자름. 판다 384 인 CAN 토크 차 한 규칙(실제 바뀜 = M < 384).
PANDA_STEER_MAX = 384  # panda HYUNDAI_STEERING_LIMITS = HYUNDAI_LIMITS(384, 3, 7) (safety/modes/hyundai.h)
PANDA_RATE_UP = 3
PANDA_RATE_DOWN = 7
PANDA_DRIVER_ALLOWANCE = 50
PANDA_DRIVER_MULTIPLIER = 2
LOW_ALLOWANCE_MAX = 100


def low_allowance(steer_max: int) -> int:
  """The allowance while the driver torque is under STEER_THRESHOLD for a limit M (never below the stock 50)."""
  return max(PANDA_DRIVER_ALLOWANCE, min(LOW_ALLOWANCE_MAX, PANDA_DRIVER_ALLOWANCE + (PANDA_STEER_MAX - int(steer_max)) // 2))


def panda_384_car(CP) -> bool:
  """A Hyundai/Kia/Genesis CAN torque car whose panda steering limit is HYUNDAI_STEERING_LIMITS (384). Never raises: False then."""
  try:
    if CP.brand != "hyundai" or CP.steerControlType != structs.CarParams.SteerControlType.torque:
      return False
    if int(CP.flags) & ALT_CAR_FLAGS or len(CP.safetyConfigs) == 0:
      return False
    config = CP.safetyConfigs[-1]
    return config.safetyModel in PANDA_MODELS and not int(config.safetyParam) & ALT_PANDA_FLAGS
  except Exception:
    return False


def low_allowance_params(CP, params, limit: int | None):
  """A copy of the car's CarControllerParams with the low allowance, None where nothing changes (another car, or A = 50).
  A raised limit (288..384) keeps its driver line as it is: its 12/19 test (test_kova_steer_limit_1219 test_b_limit_rate_and_driver,
  'the stock limit while the driver pushes against it') says so, and the rule there waits for janpoo's answer (kova_sorfixa_1230
  RESULT, decision 1). KOVA: 올린 한도는 지금 그대로(옛 시험이 그 줄을 지킴) — 장푸님 답 뒤."""
  if limit is not None or not panda_384_car(CP):
    return None
  steer_max = params.STEER_MAX
  if params.STEER_DRIVER_ALLOWANCE != PANDA_DRIVER_ALLOWANCE or params.STEER_DRIVER_MULTIPLIER != PANDA_DRIVER_MULTIPLIER or \
     params.STEER_DRIVER_FACTOR != 1 or steer_max > PANDA_STEER_MAX:
    return None  # not the stock CAN values the formula is for
  allowance = low_allowance(steer_max)
  if allowance <= PANDA_DRIVER_ALLOWANCE:
    return None
  low = copy.copy(params)
  low.STEER_DRIVER_ALLOWANCE = allowance
  return low


def panda_driver_guard(apply_torque: int, apply_torque_last: int, driver_torque: float) -> int:
  """The value clipped into what panda's torque checks allow after apply_torque_last for this driver torque (lateral.h
  driver_limit_check + max_limit_check, HYUNDAI_STEERING_LIMITS); the same int rounding as the controller."""
  driver_max = PANDA_STEER_MAX + (PANDA_DRIVER_ALLOWANCE + driver_torque) * PANDA_DRIVER_MULTIPLIER
  driver_min = -PANDA_STEER_MAX + (-PANDA_DRIVER_ALLOWANCE + driver_torque) * PANDA_DRIVER_MULTIPLIER
  highest = min(max(apply_torque_last, 0) + PANDA_RATE_UP, max(apply_torque_last - PANDA_RATE_DOWN, max(driver_max, 0)))
  lowest = max(min(apply_torque_last, 0) - PANDA_RATE_UP, min(apply_torque_last + PANDA_RATE_DOWN, min(driver_min, 0)))
  highest, lowest = min(highest, PANDA_STEER_MAX), max(lowest, -PANDA_STEER_MAX)
  return int(round(float(np.clip(apply_torque, lowest, highest))))


def low_allowance_torque(new_torque: int, apply_torque_last: int, driver_torque: float, params, low_params, limit: int | None,
                         apply_torque: int) -> int:
  """The command of this frame: with |driver| < STEER_THRESHOLD the driver limit again with the low allowance (the stock function, or
  raised_torque_limits with a raised limit), else apply_torque as the stock lines made it; then panda_driver_guard."""
  if abs(driver_torque) < params.STEER_THRESHOLD:
    if limit is None:
      from opendbc.car.lateral import apply_driver_steer_torque_limits
      apply_torque = apply_driver_steer_torque_limits(new_torque, apply_torque_last, driver_torque, low_params)
    else:
      apply_torque = raised_torque_limits(new_torque, apply_torque_last, driver_torque, low_params, limit)
  return panda_driver_guard(apply_torque, apply_torque_last, driver_torque)
