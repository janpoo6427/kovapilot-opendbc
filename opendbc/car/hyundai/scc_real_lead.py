"""KOVA kova_sorfixa_1230 (janpoo 2026-12-30 17:26:47 '가. A'): the real lead in SCC11 on a Hyundai/Kia CAN car whose radar was moved.

comma's create_acc_commands (hyundaican.py) tells the car a close lead in every SCC11 of openpilot longitudinal CAN (ObjValid 1,
ACC_ObjStatus 1, ACC_ObjDist 1 m, ACC_ObjRelSpd 0, ACC_ObjLatPos 0: "close lead makes controls tighter"). On the Sorento whose radar
was moved to bus 2 (radar_scc_moved.py) the stock radar never reports a lead in its own SCC11 (ObjValid 0, ACC_ObjDist 204.70 m in
all 12/30 frames), and at low speed the car's ESC braked again 1.0~1.3 s after each of 6 start commands (12/30 record; the fake
close lead is one possible cause, not checked in a car).

On the moved-radar path only (radar_scc_moved(CP.flags, CP.carFingerprint), the same test carstate.py uses for its radar watch)
SCC11 carries the lead controlsd put in hudControl (kovapilot/hud/scc_lead.py, from radarState leadOne):
- a lead (hudControl.leadDistance > 0): ObjValid 1, ACC_ObjStatus 1, ACC_ObjDist = leadDistance m and ACC_ObjRelSpd =
  hudControl.leadRelSpeed m/s (+ = the lead moves away, the sign comma's old SCC11 radar interface read it with), each clipped into
  its DBC range; ACC_ObjLatPos 0 (its sign is not known);
- no lead: ObjValid 0, ACC_ObjStatus 0, ACC_ObjDist 204.7 m (the stock radar's empty value), ACC_ObjRelSpd 0, ACC_ObjLatPos 0.
Every other car sends the close lead as before; SCC12, SCC14 and FCA11 are as before on every car.
KOVA: 레이더 옮긴 차 꼴에서만 SCC11 앞차 칸 = 실제 앞차(거리·상대속도, DBC 범위로 자름), 없으면 순정 빈 값(204.7 m). 옆 0.
다른 차는 지금처럼 가짜 1 m 앞차, SCC12·SCC14·FCA11 은 모든 차 그대로.
"""
from math import isfinite

# hyundai_can.dbc SCC11: ACC_ObjDist 11 bits x 0.1 m [0|204.7], ACC_ObjRelSpd 12 bits x 0.1 - 170 m/s [-170|239.5]
OBJ_DIST_MAX = 204.7  # m, also the stock radar's value without a lead (bus 2 SCC11, 12/30: median 204.70 m)
OBJ_REL_SPD_MIN = -170.0
OBJ_REL_SPD_MAX = 239.5

NO_LEAD = {"ObjValid": 0, "ACC_ObjStatus": 0, "ACC_ObjLatPos": 0, "ACC_ObjRelSpd": 0, "ACC_ObjDist": OBJ_DIST_MAX}


def _finite(value) -> float:
  try:
    value = float(value)
  except (TypeError, ValueError):
    return 0.
  return value if isfinite(value) else 0.


def scc11_lead_values(hud_control) -> dict:
  """The SCC11 lead signals for this hudControl (a lead = leadDistance > 0); never raises. KOVA: SCC11 앞차 칸 값."""
  distance = _finite(getattr(hud_control, "leadDistance", 0.))
  if distance <= 0.:
    return dict(NO_LEAD)
  rel_speed = _finite(getattr(hud_control, "leadRelSpeed", 0.))
  return {
    "ObjValid": 1,
    "ACC_ObjStatus": 1,
    "ACC_ObjLatPos": 0,
    "ACC_ObjRelSpd": min(max(rel_speed, OBJ_REL_SPD_MIN), OBJ_REL_SPD_MAX),
    "ACC_ObjDist": min(distance, OBJ_DIST_MAX),
  }
