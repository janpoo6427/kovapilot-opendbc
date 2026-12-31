"""KOVA kova_longsm4_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the
parent's decision 1588196963432529921 '정한 것' 3, 4, 7 and its change of 01/01 02:4x, the switch off by default - stage 4 of one
standstill / launch / follow state): the Hyundai / Kia CAN-FD SCC_CONTROL stop form, only with CarParams.kovaFlags CANFD_STOP_FORM
(kovapilot cruise.car_stop_form, off by default; card sets the bit once per start on the CAN-FD radar cars with openpilot
longitudinal, so it applies from the next start).
- 'stopping' slower than ENTRY_SPEED (0.7 m/s, 2.5 km/h): StopReq 1. A request of 0 or more (kovapilot stop_go.py asks 0 there) goes
  as 0 into aReqRaw and aReqValue in that frame, without the 0.1 step of aReqValue: the car stops and holds by itself, as the stock
  Ioniq SCC does. A negative request (stop_go's brake when the car rolls or stands on an uphill, a plan below stopAccel) is sent as
  before, with StopReq 1.
- 'stopping' at ENTRY_SPEED or faster (the end of an approach too): StopReq 0 and the request as it is.
- JerkUpperLimit: JERK_UPPER_GAIN times the plan's jerk now (CarControl.kovaPlanJerk), JERK_UPPER_MIN to JERK_UPPER_MAX, instead of
  the fixed 3.0, while openpilot is engaged without the accelerator; JerkLowerLimit and every other field as before.
- The car controller gives no form with the standstill hold frame (that frame as before).
The numbers are carrot-wip's meaning (b772ce0a1 opendbc_repo/opendbc/car/hyundai/stopping.py:11 ENTRY_SPEED 0.7 and :82-85 StopReq
with both requests 0; carcontroller.py:48-49 and :114 twice the plan's jerk within 1.0 and 5.0), written here on our own (ADR-0003).
The panda (opendbc/safety/modes/hyundai_canfd.h tx hook, 0x1A0) checks aReqRaw and aReqValue only: -3.5 to 2.0 m/s^2 while
longitudinal is allowed, 0 always; StopReq and the jerk limits are not checked - the safety code is not changed.
Not checked on a car: where the car stops, how the start feels and when its auto hold lets go are the car's (no model of its SCC
and brakes here).
KOVA: 현대·기아 CAN-FD SCC 정차 칸 꼴(kovaFlags CANFD_STOP_FORM — 설정 cruise.car_stop_form, 기본 끔, card 가 시동마다 한 번 →
다음 시동부터) · 서라 상태 시속 2.5 km(0.7 m/s) 밑: StopReq 1, 요청 0 이상이면 그 장에 aReqRaw·aReqValue 0(0.1 계단 없이 — 차가 스스로
서고 붙잡음, 순정 꼴), 음의 요청(구름·오르막 제동, stopAccel 밑 계획)은 지금처럼 · 그 위(다가감 끝 램프 포함): StopReq 0·요청 그대로 ·
JerkUpperLimit = 계획 jerk 의 2배(1.0~5.0, 3.0 고정 대신 — 콤마 종방향 켬·악셀 없음 때) · 붙잡기 장·그 밖 칸 그대로 · 숫자는 carrot
뜻만(우리 글) · 판다는 요청 값만 봄(safety 코드 바뀜 0) · 차량 미검증.
"""
import math
from dataclasses import dataclass

from opendbc.car.hyundai.values import HyundaiFlags, HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags

ENTRY_SPEED = 0.7      # m/s (2.5 km/h): slower than this 'stopping' sends StopReq. KOVA: 시속 2.5 km 밑 StopReq
JERK_UPPER_GAIN = 2.0  # JerkUpperLimit per m/s^3 of the plan's jerk. KOVA: 계획 jerk 의 2배
JERK_UPPER_MIN = 1.0   # m/s^3. KOVA: 1.0~5.0
JERK_UPPER_MAX = 5.0   # m/s^3


@dataclass(frozen=True)
class StopForm:
  """This frame's input of the form: the speed (carState.vEgo, m/s) and the plan's jerk now (CarControl.kovaPlanJerk, m/s^3)."""
  v_ego: float
  plan_jerk: float


def stop_form_enabled(CP) -> bool:
  """CarParams.kovaFlags CANFD_STOP_FORM on a Hyundai / Kia CAN-FD car (HyundaiFlags.CANFD). KOVA: 비트 ∧ CAN-FD."""
  return bool(kova_flags(CP) & HyundaiKovaFlags.CANFD_STOP_FORM) and bool(int(getattr(CP, "flags", 0) or 0) & HyundaiFlags.CANFD)


def jerk_upper(plan_jerk: float) -> float:
  """JERK_UPPER_GAIN times the plan's jerk within JERK_UPPER_MIN to JERK_UPPER_MAX (not a finite number: JERK_UPPER_MIN)."""
  j = float(plan_jerk)
  if not math.isfinite(j):
    return JERK_UPPER_MIN
  return min(max(JERK_UPPER_GAIN * j, JERK_UPPER_MIN), JERK_UPPER_MAX)


def stop_form_values(form: StopForm | None, enabled: bool, gas_override: bool, stopping: bool, accel_raw: float) -> dict:
  """The SCC_CONTROL fields the form sets (create_acc_control, create_acc_control_from_stock - before the hold frame); None: {}."""
  if form is None:
    return {}
  stop_req = bool(stopping) and float(form.v_ego) < ENTRY_SPEED
  values = {"StopReq": 1 if stop_req else 0}
  if enabled and not gas_override:
    if stop_req and accel_raw >= 0.0:
      values.update({"aReqRaw": 0.0, "aReqValue": 0.0})
    values["JerkUpperLimit"] = jerk_upper(form.plan_jerk)
  return values
