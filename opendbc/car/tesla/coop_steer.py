"""KOVA kova_teslacoop_1211 (janpoo 12/11 17:59:29 글 1580871638021443589 ① B, 20:05:20 글 1580903307629559870 ② B): Tesla Gen2
steering help, step 2 of 'yield when the driver holds the wheel'.
KOVA kova_teslacoop_1224 (janpoo 12/24 06:58:17 글 1585416284307464304 '다시 넣고 문제 없는지 테스트 돌려'): put back on 12/24 as it
was on 12/11 (the same values, cars and the cases without help), now over the 1.0 base, the Model Y L and the 12/22 pause.

While openpilot steers a Gen2 layout car that has the steering pause (panda param + 8, the cars carstate gen2_steer_pause_enabled is
True for), the driver's torsion bar torque (carState steeringTorque, + = left) moves openpilot's target angle toward the driver:
- only above COOP_MIN_SPEED (25 km/h),
- nothing up to COOP_TORQUE_DEADZONE (0.5 Nm),
- above it COOP_LAT_ACCEL (2.0 m/s^2) of lateral acceleration per COOP_LAT_ACCEL_TORQUE (2.0 Nm), i.e. 1.0 m/s^2 per Nm,
- the torque counts up to COOP_TORQUE_MAX (2.3 Nm, under 2.47 Nm where this car's EPS starts its hands-on level 3), so 1.8 m/s^2
  at most.
That lateral acceleration becomes a steering wheel angle with the Gen2 limits vehicle model (carcontroller get_gen2_safety_CP: steer
ratio 14, the same model panda tesla.h checks with). The moved target goes through the normal angle limits like any request
(lateral jerk rate, lateral accel, max angle), so the frames are within the panda limits and panda is unchanged. The help is
proportional, without memory: when the driver lets go it is 0 on that frame and the command comes back at the lateral jerk
limit (about 3.6 m/s^3), 1.8 m/s^2 in about 0.5 s.

No help (the pause wins) while steering is paused (also the 12/22 low speed pause) or waits to resume (carstate
GEN2_PAUSE_RESUME_TIME: 1.0 s on 12/11, 0.5 s since 12/22), while openpilot takes the wheel back after a pause (the
carcontroller resume rate limit), while carState.kovaSteerPause is set, and whenever openpilot does not steer.
Pushing on during a lane change moves the target the same way: toward the new lane helps, toward the old one brings it back.

KOVA kova_teslacoop_1224: 12/24 다시 넣음(janpoo 12/24 06:58:17 글 1585416284307464304) — 12/11 값·켜지는 차·도움 0 인 때 그대로, 1.0 바탕·Y L·12/22 쉼 위에.
KOVA kova_teslacoop_1211: 테슬라 Gen2 핸들 '도움'(잡으면 양보 2단계) — 핸들 쉼이 있는 Gen2 차(판다 +8, carstate gen2_steer_pause_enabled 와 같은
차)에서 콤마가 조향하는 동안 운전자 비틀림(carState steeringTorque, + = 왼쪽)만큼 콤마 목표 각을 그쪽으로 옮김:
시속 25 km 넘을 때만 · 0.5 Nm 까지 0 · 그 위 2.0 Nm 당 옆 가속 2.0 m/s²(1 Nm 당 1.0 m/s²) · 비틀림은 2.3 Nm 까지만 셈(이 차 EPS 손 감지 3 이
2.47 Nm 부터) → 가장 많이 1.8 m/s². 옆 가속을 Gen2 한계용 차 모델(조향비 14, 판다 tesla.h 와 같은 모델)로 핸들 각으로 바꿈. 옮긴 목표는 보통 요청처럼
각도 한계(옆 저크 빠르기·옆 가속·최대 각)를 거쳐 나가니 판다 한계 안 · 판다 고침 0. 기억 없이 힘에 비례 — 손을 놓으면 그 장에 0, 명령은 옆 저크
한계(약 3.6 m/s³)로 돌아옴(1.8 m/s² 면 약 0.5초).
도움 0(쉼이 이김): 쉼(12/22 저속 먼저 쉼 포함)·쉼 뒤 기다림(carstate GEN2_PAUSE_RESUME_TIME: 12/11 1.0초, 12/22 부터 0.5초) ·
쉼 뒤 되잡기(carcontroller 되돌림 빠르기 제한) · carState.kovaSteerPause 참 · 콤마가 조향하지 않을 때.
차선 변경 중 밀기도 같음: 새 차로 쪽 = 도움, 원래 차로 쪽 = 목표 각이 돌아옴.
"""
import math

from opendbc.car.kova_flags import kova_flags
from opendbc.car.tesla.values import TeslaKovaFlags, TeslaSafetyFlags

COOP_MIN_SPEED = 25.0 / 3.6  # m/s: help only above 25 km/h (도움은 시속 25 km 넘을 때만)
COOP_TORQUE_DEADZONE = 0.5  # Nm: no help up to this (여기까지 0)
COOP_TORQUE_MAX = 2.3  # Nm: torque above this adds nothing (이 위는 더 안 셈)
COOP_LAT_ACCEL = 2.0  # m/s^2 of lateral acceleration ... (옆 가속 …)
COOP_LAT_ACCEL_TORQUE = 2.0  # ... per this much torque above the dead zone, Nm (… 0.5 Nm 위 이만큼 당)


def coop_steer_enabled(CP) -> bool:
  """the Gen2 layout with the steering pause bit, the same cars as carstate gen2_steer_pause_enabled
  (Gen2 + 쉼 비트 = carstate gen2_steer_pause_enabled 와 같은 차)"""
  return bool(kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT) and \
    any(cfg.safetyParam & TeslaSafetyFlags.GEN2_STEER_PAUSE for cfg in CP.safetyConfigs)


def coop_lat_accel(torque: float) -> float:
  """lateral acceleration (m/s^2, the sign of the torque) for a driver torque (Nm); half a 0.01 Nm CAN step above the dead
  zone counts as in it, so 0.50 Nm on CAN gives exactly 0 (운전자 비틀림(Nm)에 맞는 옆 가속(m/s², 비틀림 부호) —
  0.01 Nm 반 칸까지는 0, CAN 0.50 Nm = 꼭 0)"""
  if abs(torque) < COOP_TORQUE_DEADZONE + 0.005:
    return 0.0
  excess = min(abs(torque), COOP_TORQUE_MAX) - COOP_TORQUE_DEADZONE
  return math.copysign(excess * COOP_LAT_ACCEL / COOP_LAT_ACCEL_TORQUE, torque)


def coop_angle_offset(torque: float, v_ego: float, VM) -> float:
  """steering wheel angle (deg, + = left) the target moves by, 0 at or below COOP_MIN_SPEED
  (목표 각을 옮길 핸들 각(°, + = 왼쪽), 시속 25 km 이하 0)"""
  if not v_ego > COOP_MIN_SPEED:
    return 0.0
  lat_accel = coop_lat_accel(torque)
  if lat_accel == 0.0:
    return 0.0
  return math.degrees(VM.get_steer_from_curvature(lat_accel / (v_ego * v_ego), v_ego, 0))


def coop_target_angle(CP, VM, CS, request_angle: float, lat_active: bool, resuming: bool) -> float | None:
  """the moved target angle for this frame, or None: no help, the frame is sent as before
  (이 장에 옮긴 목표 각, None = 도움 0 — 그 장은 전과 같이 나감)

  CS is the Tesla CarState (steer_pause, out); resuming = the carcontroller resume rate limit is on (CS 는 테슬라 CarState,
  resuming = 쉼 뒤 되돌림 빠르기 제한 중)."""
  if not lat_active or resuming or not coop_steer_enabled(CP):
    return None
  if getattr(CS, "steer_pause", False) or CS.out.kovaSteerPause:
    return None
  offset = coop_angle_offset(CS.out.steeringTorque, CS.out.vEgoRaw, VM)
  if offset == 0.0:
    return None
  return request_angle + offset
