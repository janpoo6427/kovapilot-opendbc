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

KOVA kova_seltos_engage_1220 (janpoo 2026-12-20 14:25 A, 14:41 A): the same check and the same moved path on the Kia Seltos
(BOUND_CARS), a CAN car comma takes longitudinal on by disabling its radar. Its kept result is bound to the vehicle it was
measured on (RadarSccKept: the car and that start's ECU answer table, kova_seltosfw_1224 below); get_car keeps it only at a
start of that car whose ECU answers make the same table (car_helpers.get_car), so a record of another car or vehicle, of
unknown or other ECU answers, of the 12/07 form (True) or none is not a check of this Seltos. Until this vehicle's check
decided its wiring the Seltos rests openpilot longitudinal at the start: no
accel commands (no LONG in the panda param, so panda blocks them too) and no radar disable (CarInterface.init), the stock
cruise as before; alphaLongitudinalAvailable stays as before, so the saved setting stays (selfdrived removes it otherwise).
Decided stock: as before (openpilot longitudinal with the setting, the radar disabled). Decided moved: the Sorento's camera
SCC path above (with the 0.5 s radar watch under openpilot longitudinal). The Sorento path and every other car are as before.
(12/20 the vehicle was the VIN read from the car; kova_seltosfw_1224 replaced it with the ECU answers.)

KOVA: 레이더 선을 카메라 쪽으로 옮긴 현대·기아 CAN 차. kovapilot이 시동마다 확인(판다가 차 모드로 바뀐 뒤 10초, 버스 2에만
SCC11·SCC12·FCA11)해 저장하고, card가 그 값을 get_car에 넘김. 그런 차에만 기존 카메라 SCC 길(판다 param 8·크루즈를 버스 2에서
읽음·순정 FCA11/FCA12 넘김·레이더 끄기 안 함)을 켜고 openpilot 종방향을 내놓음(켜기는 기존 설정). 다른 차·확인값 없는 차는
CarParams가 지금과 같음.
KOVA kova_seltos_engage_1220: 셀토스도 같은 확인·같은 길. 셀토스 확인값은 잰 차(차종·그 시동 ECU 답 묶음)에 묶어 같은 차종·같은 묶음
시동에만 씀(다른 차·다른 묶음·묶음 모름·옛 꼴·없음 = 미확인). 미확인이면 그 시동 콤마 종방향 쉼(가감속 송신·레이더 끄기 0,
순정 크루즈, 설정 칸은 그대로). 순정 확인 = 지금처럼, 개조 확인 = 쏘렌토와 같은 카메라 SCC 길. 쏘렌토 길·다른 차는 그대로.
(12/20 엔 같은 차 = VIN, kova_seltosfw_1224 가 ECU 답 묶음으로 바꿈.)

KOVA kova_seltos_buscache_1220 (janpoo 2026-12-20 17:22 '설정이나 vin 없이 각 버스를 읽어', 17:54 '확인되면 저장하고 다음 시동때도
써서 오류없이 시동되게 해야지. 만약 차량이 바꼈거나 재설치해서 CAN 오류가 난다면 다시 체크하면되고'): a Seltos (RX_HINT_CARS)
whose kept moved result is not this start's vehicle's (its ECU answer table differs from this start's, or one of them is
unknown) reads its radar cruise messages where that check found them:
kept_for_start gives SccRxHint, the camera SCC receive path only (CAMERA_SCC: SCC11/SCC12/FCA11 read on bus 2, panda param 8,
the cruise button copies comma sends on bus 2 where the moved SCC is). Nothing else: openpilot longitudinal rests as without it
(no LONG, no accel commands, no radar disable) and alphaLongitudinalAvailable stays as without it. Only a moved record whose own
2 s decision window was a clean bus 2 pattern goes on (RadarSccKept.rx_clean, kovapilot reads it from the record). A wrong one
(another vehicle, a reinstall, other wiring) shows as the CAN error of the parser and panda's RX checks; the check of that start
writes the new result and the next start is right. Nothing is retried within a start.
(12/20 only while a VIN was unknown, two known VINs that differed stayed another vehicle; kova_seltosfw_1224 has no VIN.)
KOVA kova_seltos_buscache_1220: 이 시동 차량에 못 묶는(ECU 답 묶음이 다르거나 모름) 셀토스 '개조' 확인값(그 2초 창이 깨끗한 버스 2
꼴)은 수신 경로만 씀(카메라 SCC 읽기·판다 param 8). 종방향·alphaLongitudinalAvailable·레이더 끄기는 없을 때와 같음(쉼).
틀리면 CAN 오류가 보이고 그 시동 확인이 새 값을 써 다음 시동에 맞음, 한 시동 안 다시 하기 0. (12/20 엔 VIN 모를 때만.)

KOVA kova_seltosfw_1224 (janpoo 2026-12-24 20:48:22 'C안으로해', 20:26:18 'VIN 앞으로도 쓰지마'): the same vehicle is told by
its ECU answers, not by the VIN (a Seltos answered none of 16 VIN queries at a start, while its 10 ECU answers were the same
bytes at 4 starts, 12/24). car_fw_table turns a start's CarParams.carFw into a table (each entry's ECU name, address,
subAddress, bus, request bytes, obdMultiplexing and fwVersion, the logging answers too, in any order), kept as the sha256 of its
normalized JSON and its entry count; kovapilot writes it in the record (fw, fwCount) and get_car passes this start's table to
kept_for_start. No ECU answers = unknown: no match, the start rests. The VIN is not read, compared or kept here.
KOVA kova_seltosfw_1224: 같은 차 = VIN 대신 ECU 답 묶음(carFw → 표: 항목마다 ecu·주소·subAddress·버스·요청·OBD 다중화·답, logging
답 포함, 순서 무관 → 정규화 JSON sha256 + 항목 수). kovapilot 이 기록에 쓰고 get_car 가 이 시동 표를 넘김. 빈 carFw = 모름(쉼). VIN 안 씀.
"""
import hashlib
import json
from dataclasses import dataclass, field

from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.vin import VIN_UNKNOWN, is_valid_vin

SCC11_ADDR = 0x420
SCC12_ADDR = 0x421
FCA11_ADDR = 0x38D
# decision 2 A: with openpilot longitudinal on a moved-radar car, SCC11 or FCA11 on bus 2 older than this ends it
RADAR_SIGNAL_LOST_NS = 500_000_000
# what the watch reads of each message (any signal: the parser stamps all signals of a frame at once)
RADAR_WATCH_SIGNALS = (("SCC11", "MainMode_ACC"), ("FCA11", "FCA_CmdAct"))
# KOVA kova_seltos_engage_1220: the cars checked and moved like the 12/07 cars although comma takes longitudinal on them (no
# UNSUPPORTED_LONGITUDINAL), whose kept result is bound to the vehicle and which rest openpilot longitudinal until it decided.
# KOVA: 12/07 차처럼 확인·옮김 길을 쓰되 확인값을 차량에 묶고 확인 전엔 콤마 종방향을 쉬는 차(셀토스만).
BOUND_CARS = frozenset({str(CAR.KIA_SELTOS)})
# KOVA kova_seltos_buscache_1220: the cars whose kept moved result may go on as the receive path only when it is not this start's
# vehicle's (kova_seltosfw_1224: its ECU answer table differs or is unknown; 12/20: while a VIN was unknown).
# KOVA: 이 시동 차량 것이 아닌(묶음 다름·모름) 확인값을 수신 경로로만 쓰는 차(셀토스만).
RX_HINT_CARS = frozenset({str(CAR.KIA_SELTOS)})


def _bound(car) -> bool:
  return car is not None and str(car) in BOUND_CARS


def known_vin(vin) -> bool:
  """KOVA kova_seltos_engage_1220: a VIN read from the car (not the unknown one, not malformed). KOVA kova_seltosfw_1224: no
  longer part of the binding (the ECU answers are); kept as it was for its 12/20 test. KOVA: 묶음에선 안 씀(12/20 시험이 봄)."""
  return isinstance(vin, str) and vin != VIN_UNKNOWN and is_valid_vin(vin)


@dataclass(frozen=True)
class FwTable:
  """KOVA kova_seltosfw_1224: one start's ECU answers (car_fw_table): the sha256 hex of their normalized JSON and their count.
  KOVA: 한 시동 ECU 답 묶음(정규화 JSON 의 sha256 hex + 항목 수)."""
  sha256: str
  count: int


def car_fw_table(car_fw) -> FwTable | None:
  """KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해', 20:26:18 'VIN 앞으로도 쓰지마'): the table a Seltos check result
  is bound to, the one function kovapilot (the record) and get_car (this start) both use: per CarParams.carFw entry the ECU name
  (str()), address, subAddress, bus, request bytes (hex), obdMultiplexing and fwVersion (hex), the logging answers (F18B dates)
  too, sorted (any order), as JSON; a capnp log reader and opendbc's CarFw alike. No answers: None (unknown).
  KOVA: carFw → 표(항목마다 ecu·주소·subAddress·버스·요청 hex·OBD 다중화·답 hex, logging 포함, 정렬), 빈 carFw = 모름(None)."""
  items = sorted([str(f.ecu), int(f.address), int(f.subAddress), int(f.bus), [bytes(r).hex() for r in f.request],
                  bool(f.obdMultiplexing), bytes(f.fwVersion).hex()] for f in (car_fw or ()))
  if not items:
    return None
  text = json.dumps(items, separators=(",", ":"))
  return FwTable(hashlib.sha256(text.encode()).hexdigest(), len(items))


@dataclass(frozen=True)
class RadarSccKept:
  """KOVA kova_seltos_engage_1220: a bound car's kept check result (kovapilot KovaRadarSccCheck) with the car and the vehicle
  it was measured on; kovapilot passes it to get_car as kova_radar_scc_moved. moved False is a decided stock wiring.
  KOVA kova_seltosfw_1224: the vehicle = that start's ECU answer table (fw, car_fw_table; None = unknown, a record without
  one) instead of the VIN. KOVA: 그 시동 차량 = ECU 답 묶음(VIN 자리).
  KOVA kova_seltos_buscache_1220: rx_clean = the record's own 2 s decision window was a clean bus 2 pattern (kovapilot
  radar_scc_check.clean_moved_window); not part of the value (equality as before), only the receive hint reads it."""
  car: str
  fw: FwTable | None
  moved: bool
  rx_clean: bool = field(default=False, compare=False)

  def of_vehicle(self, candidate, fw) -> bool:
    """This start's candidate is its car and this start's ECU answer table is the one it was measured on (both known).
    KOVA kova_seltosfw_1224: the table, not the VIN. KOVA: 같은 차종 ∧ 이 시동 표 앎 ∧ 저장 표와 같음."""
    return _bound(self.car) and str(candidate) == self.car and bool(fw) and fw == self.fw

  def rx_hint_for(self, candidate) -> bool:
    """KOVA kova_seltos_buscache_1220: not of this vehicle but maybe: a moved result of this start's car (RX_HINT_CARS) with a
    clean decision window goes on as the receive path only. KOVA kova_seltosfw_1224: no VIN or table condition (as the
    receive path of the Seltos whose VIN is never read). KOVA: 같은 차종 개조 확인값(깨끗한 창)을 수신만, VIN·표 조건 없음."""
    return self.moved and self.rx_clean and str(self.car) in RX_HINT_CARS and str(candidate) == self.car


@dataclass(frozen=True)
class SccRxHint:
  """KOVA kova_seltos_buscache_1220: read the radar cruise messages (SCC11, SCC12, FCA11) on bus 2 at this start, the camera
  SCC receive path (apply_scc_rx_hint). A receive path, no decision of this vehicle: no openpilot longitudinal, no
  alphaLongitudinalAvailable, no radar disable, no send or engage of its own. KOVA: 수신 경로만(버스 2 읽기), 권한 0."""
  car: str


def kept_for_start(kova_radar_scc_moved, candidate, fw):
  """KOVA kova_seltos_engage_1220, car_helpers.get_car after the fingerprint: a RadarSccKept goes on only at a start of its
  vehicle, else False (not this vehicle's check: the bound car then rests, every other car is as without it). The 12/07
  True / False goes on as it was. KOVA kova_seltos_buscache_1220: else, when RadarSccKept.rx_hint_for allows it, the
  receive path only (SccRxHint); the bound car still rests openpilot longitudinal.
  KOVA kova_seltosfw_1224: fw = this start's ECU answer table (car_fw_table of its carFw), not the VIN.
  KOVA: 넘기는 값 = 이 시동 ECU 답 표(VIN 아님)."""
  if isinstance(kova_radar_scc_moved, RadarSccKept):
    if kova_radar_scc_moved.of_vehicle(candidate, fw):
      return kova_radar_scc_moved
    return SccRxHint(kova_radar_scc_moved.car) if kova_radar_scc_moved.rx_hint_for(candidate) else False
  return kova_radar_scc_moved


def radar_scc_move_candidate(flags, car=None) -> bool:
  """Decision 1 A: a CAN (not CAN-FD) car comma keeps from longitudinal (UNSUPPORTED_LONGITUDINAL), not LEGACY (its panda
  mode has no camera SCC), with the radar AEB in FCA11 (USE_FCA: without it openpilot's SCC12 replaces the stock AEB,
  RESULT2 3-1), and not camera SCC already. KOVA kova_seltos_engage_1220: with car a bound car (KIA_SELTOS), the same
  without UNSUPPORTED_LONGITUDINAL; without car as on 12/07."""
  flags = int(flags)
  if _bound(car):
    return bool(flags & HyundaiFlags.USE_FCA and not flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY | HyundaiFlags.CAMERA_SCC))
  return bool(flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL and flags & HyundaiFlags.USE_FCA and
              not flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY | HyundaiFlags.CAMERA_SCC))


def radar_scc_moved(flags, car=None) -> bool:
  """The moved-radar path is on: CAMERA_SCC on an UNSUPPORTED_LONGITUDINAL CAN car with FCA11. Only the interface sets
  that (no platform has CAMERA_SCC and UNSUPPORTED_LONGITUDINAL together, test_radar_scc_moved_1207). KOVA
  kova_seltos_engage_1220: with car a bound car, CAMERA_SCC on that CAN car with FCA11 (no bound platform has CAMERA_SCC,
  only apply_radar_scc_moved sets it there, test_radar_scc_seltos_1220); without car as on 12/07."""
  flags = int(flags)
  if _bound(car):
    return bool(flags & HyundaiFlags.CAMERA_SCC and flags & HyundaiFlags.USE_FCA and
                not flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY))
  return bool(flags & HyundaiFlags.CAMERA_SCC and flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL and
              flags & HyundaiFlags.USE_FCA and not flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY))


def radar_scc_check_candidate(flags, car=None) -> bool:
  """The cars kovapilot checks the wiring of at each start: a candidate, or a car already on the moved path (a radar back
  on bus 0 turns it off at the next start). KOVA kova_seltos_engage_1220: with car a bound car, every CAN start of it (not
  LEGACY): its check also decides a stock wiring, which openpilot longitudinal waits for (an FCA11-less one is never moved)."""
  if _bound(car):
    return not int(flags) & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY)
  return radar_scc_move_candidate(flags) or radar_scc_moved(flags)


def apply_radar_scc_moved(ret, kova_radar_scc_moved) -> bool:
  """interface.py, CAN branch, before the safety config: the camera SCC path and openpilot longitudinal offered (LEGACY
  stays out). The rest is comma's camera SCC path as it is. KOVA kova_seltos_engage_1220: a bound car takes only its own
  RadarSccKept (moved), the 12/07 cars only the 12/07 True."""
  if isinstance(kova_radar_scc_moved, RadarSccKept):
    applies = (kova_radar_scc_moved.moved and kova_radar_scc_moved.car == str(ret.carFingerprint) and
               radar_scc_move_candidate(ret.flags, ret.carFingerprint))
  else:
    applies = kova_radar_scc_moved is True and radar_scc_move_candidate(ret.flags)
  if not applies:
    return False
  ret.flags |= HyundaiFlags.CAMERA_SCC.value
  ret.alphaLongitudinalAvailable = True
  return True


def apply_scc_rx_hint(ret, kova_radar_scc_moved) -> bool:
  """KOVA kova_seltos_buscache_1220, interface.py CAN branch right after apply_radar_scc_moved: an SccRxHint of this car turns on
  the camera SCC receive path (CAMERA_SCC; the safety config below takes panda param 8 from it) on a car the moved path is for
  (CAN, FCA11, not LEGACY, not camera SCC already). Nothing else: alphaLongitudinalAvailable was set above and stays,
  openpilot longitudinal rests (radar_scc_longitudinal_rests). KOVA: 수신 힌트는 CAMERA_SCC 비트만(판다 param 8 은 따라옴)."""
  hint = kova_radar_scc_moved
  if not (isinstance(hint, SccRxHint) and hint.car in RX_HINT_CARS and hint.car == str(ret.carFingerprint) and
          radar_scc_move_candidate(ret.flags, ret.carFingerprint)):
    return False
  ret.flags |= HyundaiFlags.CAMERA_SCC.value
  return True


def radar_scc_longitudinal_rests(ret, kova_radar_scc_moved) -> bool:
  """KOVA kova_seltos_engage_1220 (janpoo 12/20 14:41 A), interface.py after openpilotLongitudinalControl: a bound car (CAN)
  without its own decided check (a RadarSccKept of this car: get_car kept it only for this vehicle) whose path this start
  took (the camera SCC path for moved, the stock one for stock) rests openpilot longitudinal at this start.
  KOVA: 확인 안 된(또는 확인과 다른 길인) 셀토스는 이 시동 콤마 종방향 쉼.
  KOVA kova_seltos_buscache_1220: a receive hint of this car is no decision of this vehicle: it rests too (another car's hint
  changes nothing). KOVA: 수신 힌트도 쉼."""
  if isinstance(kova_radar_scc_moved, SccRxHint):
    if kova_radar_scc_moved.car == str(ret.carFingerprint) and kova_radar_scc_moved.car in RX_HINT_CARS:
      return True
    kova_radar_scc_moved = False
  if not _bound(ret.carFingerprint) or int(ret.flags) & HyundaiFlags.CANFD:
    return False
  kept = kova_radar_scc_moved
  if not (isinstance(kept, RadarSccKept) and kept.car == str(ret.carFingerprint)):
    return True
  # a moved result this start cannot take (no FCA11 in its fingerprint, so no camera SCC path) is no decision for this start
  return kept.moved != radar_scc_moved(ret.flags, ret.carFingerprint)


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
