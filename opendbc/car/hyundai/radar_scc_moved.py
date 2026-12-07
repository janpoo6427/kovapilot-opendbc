"""KOVA kova_sorentolongimpl_1207: a Hyundai/Kia CAN car whose radar was rewired to the camera side of the harness.

janpoo 2026-12-07 12:08:32 (the Sorento is rewired so the radar cruise messages come into the comma and openpilot can send
its own), 12:59:21 (a car whose radar cruise messages come on bus 2 can take openpilot longitudinal; the user turns it on
in KovaLink), 14:04:50 '1. A 2. A 3. A' (only the cars comma keeps from longitudinal; a radar signal lost for more than
0.5 s ends openpilot longitudinal with a warning; the first drive with longitudinal off), 15:11:13 '나' (no panda change
now, the automatic cruise after the first logs of a rewired car).

kovapilot checks the wiring once per start (kovapilot/vehicle/radar_scc_check.py: the radar SCC11, SCC12 and FCA11
received on bus 2 and not on bus 0 in the first 10 s after panda took the car safety mode) and keeps the result; card
passes it to get_car (kova_radar_scc_moved). On such a car the interface turns on the existing camera SCC path (CAMERA_SCC:
panda safety param 8, the cruise read on bus 2, the stock FCA11/FCA12 forwarded to the car, the radar not disabled) and
offers openpilot longitudinal (alphaLongitudinalAvailable), which the user turns on with the existing setting. Every other
car, and this one without the check result, gets the same CarParams as before.

KOVA: 레이더 선을 카메라 쪽으로 옮긴 현대·기아 CAN 차. kovapilot이 시동마다 확인(판다가 차 모드로 바뀐 뒤 10초, 버스 2에만
SCC11·SCC12·FCA11)해 저장하고, card가 그 값을 get_car에 넘김. 그런 차에만 기존 카메라 SCC 길(판다 param 8·크루즈를 버스 2에서
읽음·순정 FCA11/FCA12 넘김·레이더 끄기 안 함)을 켜고 openpilot 종방향을 내놓음(켜기는 기존 설정). 다른 차·확인값 없는 차는
CarParams가 지금과 같음.
"""
from opendbc.car.hyundai.values import HyundaiFlags

SCC11_ADDR = 0x420
SCC12_ADDR = 0x421
FCA11_ADDR = 0x38D
# decision 2 A: with openpilot longitudinal on a moved-radar car, SCC11 or FCA11 on bus 2 older than this ends it
RADAR_SIGNAL_LOST_NS = 500_000_000
# what the watch reads of each message (any signal: the parser stamps all signals of a frame at once)
RADAR_WATCH_SIGNALS = (("SCC11", "MainMode_ACC"), ("FCA11", "FCA_CmdAct"))


def radar_scc_move_candidate(flags) -> bool:
  """Decision 1 A: a CAN (not CAN-FD) car comma keeps from longitudinal (UNSUPPORTED_LONGITUDINAL), not LEGACY (its panda
  mode has no camera SCC), with the radar AEB in FCA11 (USE_FCA: without it openpilot's SCC12 replaces the stock AEB,
  RESULT2 3-1), and not camera SCC already."""
  flags = int(flags)
  return bool(flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL and flags & HyundaiFlags.USE_FCA and
              not flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY | HyundaiFlags.CAMERA_SCC))


def radar_scc_moved(flags) -> bool:
  """The moved-radar path is on: CAMERA_SCC on an UNSUPPORTED_LONGITUDINAL CAN car with FCA11. Only the interface sets
  that (no platform has CAMERA_SCC and UNSUPPORTED_LONGITUDINAL together, test_radar_scc_moved_1207)."""
  flags = int(flags)
  return bool(flags & HyundaiFlags.CAMERA_SCC and flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL and
              flags & HyundaiFlags.USE_FCA and not flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY))


def radar_scc_check_candidate(flags) -> bool:
  """The cars kovapilot checks the wiring of at each start: a candidate, or a car already on the moved path (a radar back
  on bus 0 turns it off at the next start)."""
  return radar_scc_move_candidate(flags) or radar_scc_moved(flags)


def apply_radar_scc_moved(ret, kova_radar_scc_moved: bool) -> bool:
  """interface.py, CAN branch, before the safety config: the camera SCC path and openpilot longitudinal offered (LEGACY
  stays out). The rest is comma's camera SCC path as it is."""
  if not (kova_radar_scc_moved and radar_scc_move_candidate(ret.flags)):
    return False
  ret.flags |= HyundaiFlags.CAMERA_SCC.value
  ret.alphaLongitudinalAvailable = True
  return True


class RadarSignalWatch:
  """Decision 2 A, carstate (CAN): openpilot longitudinal on a moved-radar car needs the radar SCC11 and FCA11 (50 Hz on
  bus 2). One of them not received for more than 0.5 s (from the first update when never seen) sets accFaulted, so
  openpilot longitudinal ends with the existing cruise fault (selfdrive car_events accFaulted: IMMEDIATE_DISABLE). With
  the CAN parser timeouts the CAN error usually comes first (10 frames, then 5 steps); this one also covers the first
  second, before the parser learned the 50 Hz (a 10 s timeout until then)."""

  def __init__(self):
    self.start_nanos: int | None = None

  def lost(self, cp_cam) -> bool:
    now = cp_cam._last_update_nanos
    if self.start_nanos is None:
      self.start_nanos = now
    lost = False
    for msg, sig in RADAR_WATCH_SIGNALS:
      _ = cp_cam.vl[msg]  # adds the message to the parser on the first step (the parser parses only the messages it has)
      seen = max(cp_cam.ts_nanos[msg][sig], self.start_nanos)
      lost = lost or now - seen > RADAR_SIGNAL_LOST_NS
    return lost
