import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# CAN-FD front radar object list ("group 3"): 30 slots of 24 bytes on the A-CAN at 20 Hz.
# Detected from the fingerprint only (all slots present with length 24, see interface.py).
GROUP3_DBC = "hyundai_canfd_radar_group3_generated"
GROUP3_START_ADDR = 0x400
GROUP3_MSG_COUNT = 30
GROUP3_MSG_LEN = 24
GROUP3_EMPTY_DIST = 204.7  # LONG_DIST raw 0x7ff marks an empty slot
GROUP3_DT = 0.05

# The same OBJECT_ID in the next cycle is the same track unless it moved more than this
# (logged Ioniq 9 continuations: 99.99% under 1.9 m lateral and 1.3 m/s).
GROUP3_MAX_DIST_JUMP = 5.0  # m, from the position predicted with the previous speed
GROUP3_MAX_LAT_JUMP = 2.5  # m
GROUP3_MAX_SPEED_JUMP = 3.0  # m/s

# LONG_DIST is the object center; dRel is to its rear. On logged Ioniq 9 drives (7 segments)
# LONG_DIST - OBJECT_LENGTH / 2 was 0.2-0.3 m (median, mean 0.23 m) longer than the stock SCC lead distance.
GROUP3_REAR_OFFSET = 0.2  # m

# Right after the car starts, the radar was logged to pause for up to 0.61 s (twice, 1-3.4 s
# after logging starts, before card is up). During the first seconds a pause is not a fault:
# keep publishing empty radar data and no CAN error. Afterwards a missing radar is handled as usual.
GROUP3_STARTUP_GRACE_S = 5.0
GROUP3_STARTUP_IDLE_FRAMES = 6  # card loop frames (100 Hz) without a radar cycle before an empty update

# KOVA kova_stopaeb2_1206 (janpoo 12/05 23:49:19 '그래 그렇게 하자', A): the stock camera SCC object, SCC_CONTROL on the camera bus
# (ACC_ObjDist and ACC_ObjRelSpd, read with 12 bits), is one more radar point with this fixed trackId on the cars whose
# SCC_CONTROL kovapilot builds from that camera frame (CANFD_LONGITUDINAL_CANDIDATE) with the group 3 radar. Group 3 track ids
# count up from 0 in a drive, far below it. Ioniq 9 drive 000007df (2026-12-05 20:23:35.65): the camera SCC object had a
# standing car 77.5 m ahead (-17.5 m/s) that group 3 did not report. radard leads with it only while it stands or is slow and
# the driving model sees a lead near it (kovapilot/longitudinal/stopped_scc_lead.py); radard's other lead paths, the side lane
# checks and the app objects leave it out. As carrot _update_scc (carrot-wip b32b2dc4 radar_interface.py:1349-1370): only
# 0 < ACC_ObjDist < SCC_MAX_DIST, and the first cycle of a jump of more than SCC_MAX_DIST_JUMP or SCC_MAX_SPEED_JUMP from the last
# cycle is left out. ObjValid and OBJ_STATUS are not used (that standing car came with both 0).
# KOVA: 순정 카메라 SCC 물체(거리·12비트 상대속도)를 고정 trackId 레이더 점 하나로 더 낸다(카메라 SCC 프레임을 쓰는 group 3 차만).
SCC_TRACK_ID = 0x7F0001A0
SCC_CONTROL_ADDR = 0x1A0
SCC_MAX_DIST = 150.0  # m
SCC_MAX_DIST_JUMP = 3.0  # m
SCC_MAX_SPEED_JUMP = 1.0  # m/s

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


def get_group3_can_parser(CP):
  messages = [(f"RADAR_GROUP3_{addr:x}", 20) for addr in range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT)]
  return CANParser(GROUP3_DBC, messages, CanBus(CP).ACAN)


def group3_present(fingerprint_bus: dict[int, int]) -> bool:
  return all(fingerprint_bus.get(addr) == GROUP3_MSG_LEN for addr in range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT))


def get_scc_can_parser(CP):
  return CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC_CONTROL", 50)], CanBus(CP).CAM)


class SccObject:
  """kova_stopaeb2_1206: the stock camera SCC object of the newest frame since the last radar cycle as a radar point
  (SCC_TRACK_ID). No frame since the last cycle: no point."""

  def __init__(self):
    self.last = (0.0, 0.0)  # (ACC_ObjDist, ACC_ObjRelSpd) of the last cycle, as carrot's dRel_last / vRel_last
    self.fresh: tuple[float, float] | None = None

  def receive(self, vl) -> None:
    self.fresh = (float(vl["ACC_ObjDist"]), float(vl["ACC_ObjRelSpd"]))

  def point(self):
    """structs.RadarData.RadarPoint or None"""
    current, self.fresh = self.fresh, None
    if current is None:
      return None
    d_rel, v_rel = current
    last, self.last = self.last, current
    if not (math.isfinite(d_rel) and math.isfinite(v_rel) and 0.0 < d_rel < SCC_MAX_DIST):
      return None
    if abs(d_rel - last[0]) > SCC_MAX_DIST_JUMP or abs(v_rel - last[1]) > SCC_MAX_SPEED_JUMP:
      return None
    pt = structs.RadarData.RadarPoint()
    pt.trackId = SCC_TRACK_ID
    pt.dRel = d_rel
    pt.yRel = 0.0
    pt.vRel = v_rel
    return pt


class Group3Tracker:
  """Joins group 3 objects across cycles by OBJECT_ID. Slots are only transport positions."""

  def __init__(self):
    self.next_track_id = 0
    self.tracks: dict[int, tuple[int, float, float, float]] = {}  # OBJECT_ID -> (trackId, x, y, v)

  def update(self, objects: list[tuple[int, float, float, float, float]]) -> list[structs.RadarData.RadarPoint]:
    """objects: (OBJECT_ID, LONG_DIST, LAT_DIST, REL_SPEED, OBJECT_LENGTH) from one cycle."""
    counts: dict[int, int] = {}
    for obj in objects:
      counts[obj[0]] = counts.get(obj[0], 0) + 1

    points = []
    tracks = {}
    for object_id, x, y, v, length in objects:
      # an OBJECT_ID seen twice in one cycle is ambiguous: drop both
      if object_id == 0 or counts[object_id] != 1 or not (0.0 <= x < GROUP3_EMPTY_DIST):
        continue
      if not all(math.isfinite(val) for val in (x, y, v, length)):
        continue

      prev = self.tracks.get(object_id)
      if prev is not None and (abs(x - (prev[1] + prev[3] * GROUP3_DT)) <= GROUP3_MAX_DIST_JUMP and
                               abs(y - prev[2]) <= GROUP3_MAX_LAT_JUMP and abs(v - prev[3]) <= GROUP3_MAX_SPEED_JUMP):
        track_id = prev[0]
      else:
        track_id = self.next_track_id
        self.next_track_id += 1
      tracks[object_id] = (track_id, x, y, v)

      pt = structs.RadarData.RadarPoint()
      pt.trackId = track_id
      pt.dRel = max(0.0, x - length / 2 - GROUP3_REAR_OFFSET)
      pt.yRel = y
      pt.vRel = v
      points.append(pt)

    self.tracks = tracks
    return points


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.group3 = bool(kova_flags(CP) & HyundaiKovaFlags.CANFD_RADAR_GROUP3) and not CP.radarUnavailable
    # KOVA kova_stopaeb2_1206: the stock camera SCC object as one more group 3 point (SCC_TRACK_ID)
    self.scc = SccObject() if self.group3 and kova_flags(CP) & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE else None
    self.rcp_scc = get_scc_can_parser(CP) if self.scc is not None else None
    if self.group3:
      self.rcp = get_group3_can_parser(CP)
      self.trigger_msg = GROUP3_START_ADDR + GROUP3_MSG_COUNT - 1
      self.tracker = Group3Tracker()
      self.start_nanos: int | None = None
      self.last_nanos = 0
      self.idle_frames = 0
    else:
      self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

  def update(self, can_strings):
    if not self.group3:
      return super().update(can_strings)

    # card passes a list of (nanos, frames); a single (nanos, frames) is accepted too, as CANParser does
    if len(can_strings) and not isinstance(can_strings[0], list | tuple):
      can_strings = [can_strings]
    if len(can_strings):
      self.last_nanos = can_strings[-1][0]
      if self.start_nanos is None:
        self.start_nanos = can_strings[0][0]
    if self.rcp_scc is not None and len(can_strings) and SCC_CONTROL_ADDR in self.rcp_scc.update(can_strings):
      self.scc.receive(self.rcp_scc.vl["SCC_CONTROL"])
    ret = super().update(can_strings)

    if self.start_nanos is not None and self.last_nanos - self.start_nanos >= GROUP3_STARTUP_GRACE_S * 1e9:
      return ret

    if ret is None:
      self.idle_frames += 1
      if self.idle_frames < GROUP3_STARTUP_IDLE_FRAMES:
        return None
      ret = structs.RadarData()
    self.idle_frames = 0
    ret.errors.canError = False
    return ret

  def _update(self, rcp, updated_messages):
    if self.group3:
      return self._update_group3(rcp, updated_messages)

    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret

  def _update_group3(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    objects = []
    for addr in range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT):
      # only slots refreshed in this cycle; a stale slot must not keep an old object alive
      if addr not in updated_messages:
        continue
      msg = rcp.vl[addr]
      objects.append((int(msg["OBJECT_ID"]), msg["LONG_DIST"], msg["LAT_DIST"], msg["REL_SPEED"], msg["OBJECT_LENGTH"]))

    points = self.tracker.update(objects)
    if self.scc is not None and (scc := self.scc.point()) is not None:
      points.append(scc)
    ret.points = points
    return ret
