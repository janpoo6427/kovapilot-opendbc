"""KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags, the KOVA car flags.

The stock CarParams.flags field keeps only the stock brand flags (commaai/opendbc 5cb4ca34: HyundaiFlags, TeslaFlags, ...), so
an upstream merge never meets a KOVA bit there. Every car flag KOVA adds lives in CarParams.kovaFlags (UInt32):
- brand flags from the lowest bit up, in the brand's values.py (HyundaiKovaFlags, TeslaKovaFlags), meaningful only with that
  brand (brand code reads them, code for every car checks CP.brand first);
- brand-independent flags (KovaFlags below) from the highest bit down, set and read by code for every car.
The panda safety param bits stay in safetyConfigs (the panda firmware reads those), unchanged.
KOVA kova_adrvonly2_1210: 우리 차 표시칸 kovaFlags — 순정 flags 칸엔 순정 표시만. 브랜드 묶음은 아래 비트부터(그 브랜드 values.py,
그 브랜드에서만 뜻이 있음), 브랜드 공통 표시는 맨 위 비트부터(여기). 판다 설정값 비트는 그대로 safetyConfigs 에.
"""
from enum import IntFlag


class KovaFlags(IntFlag):
  # The always-on lateral setting (steering.always_on) is off on a car whose panda reads the LFA button (Hyundai CAN FD):
  # ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL is still set (the panda permission, as with the setting on) so the LFA button turns
  # comma steering on and off, but a cruise engagement does not engage always-on lateral (its steering ends with cruise).
  # Unset (every other car and the setting on): the panda flag means always-on lateral, as before. Set per session by kovapilot
  # card (kovapilot/vehicle/always_lateral.py); was CarParams.kovaAlwaysOnLateralLfaOnly (kova_lfabtn_1208).
  # KOVA kova_adrvonly2_1210: 항시 조향 설정 끔인 LFA 차(판다 비트는 켬, 크루즈로 켠 조향은 크루즈와 같이 꺼짐) — 앞 칸 @79.
  ALWAYS_ON_LATERAL_LFA_ONLY = 2 ** 31


def kova_flags(CP) -> int:
  """CarParams.kovaFlags as an int (0 on an object without the field, e.g. a test stand-in)."""
  return int(getattr(CP, "kovaFlags", 0) or 0)
