"""KOVA kova_lowspeedlead_1220 (janpoo 2026-12-20 16:48:27 글 1584115250754617357 'B로 하고 이부분은 현대기아에도 동일하게 적용해줘',
17:00:02 글 1584118165875458091 '시속 몇 이상부터 켤지는 사용자 설정으로 빼자 테슬라도 원래는 0 이상은 다 켤수 있는거잖아?', 17:16:39 글
1584122348532011172 'B 가 좋을것 같은데?', 17:26:50 글 1584124912447127553 '승인'): one rule for every moment comma turns the automatic
cruise on by itself, with the host setting engagement.auto_cruise_no_lead_speed ('앞차 없이 켜는 속도', km/h): at or above the setting as
before (the other conditions unchanged), below it only while comma sees a lead (also standing still). Setting 0: whatever the speed and
the lead. A value that is missing or not one of CHOICES_KPH (out of range, not a number, unreadable) runs DEFAULT_KPH, the product
default - the one that turns on less, never 0.
The callers: the Tesla HW4.5 automatic cruise at the accelerator release (tesla/stock_auto_cruise.py, before: above 25 km/h), the
Hyundai/Kia stock longitudinal automatic cruise at the accelerator press and release, CAN FD and CAN (hyundai/stock_auto_cruise.py,
before: above 10 km/h or a lead), and kovapilot pedal resume and first start with openpilot longitudinal at the accelerator, the first
start and the brake release while moving (before: at any speed); there the soft hold (standing in Drive with the brake held longer
than 0.6 s) and the standing brake release next to a close lead stay as they are. panda looks at the speed on none of them.
KOVA kova_lowspeedlead_1220: 콤마가 자동 크루즈를 스스로 켜는 모든 순간의 한 규칙 — 설정 속도 이상이면 지금처럼, 밑이면 콤마가 앞차를 볼 때만
(서 있어도). 0 이면 속도·앞차 상관없이. 값이 없거나 고를 값이 아니면 25(제품 기본, 덜 켜지는 쪽).
"""
import math

DEFAULT_KPH = 25.0
CHOICES_KPH = (0, 5, 10, 15, 20, 25, 30, 35, 40)


def no_lead_min_kph(value) -> float:
  """The setting as the rule takes it (km/h): one of CHOICES_KPH, else DEFAULT_KPH. KOVA: 고를 값이 아니면 25."""
  if type(value) is bool or not isinstance(value, (int, float)) or not math.isfinite(value) or value not in CHOICES_KPH:
    return DEFAULT_KPH
  return float(value)


def no_lead_start_allowed(speed_kph: float, lead_visible: bool, min_kph=DEFAULT_KPH) -> bool:
  """The speed part of a start comma makes by itself: setting 0, a lead seen by comma, or at or above the setting.
  KOVA: 설정 0 이거나 콤마가 앞차를 보거나 설정 속도 이상이면 True."""
  limit = no_lead_min_kph(min_kph)
  return limit <= 0 or bool(lead_visible) or speed_kph >= limit
