"""KOVA steering.auto_blinker on Hyundai CAN-FD camera-SCC cars: openpilot lights the car's turn signal.

The car's lamp follows SPAS2 (0x16A, 32 bytes) BLINKER_CONTROL (3 left, 4 right) on the car bus (ECAN). The parking ECU
sends SPAS1 (0x165, 24 bytes) and SPAS2 itself every 20 ms with BLINKER_CONTROL 0 (IONIQ 9 rlogs 2026-11-27/28, bus 0,
50 Hz, the field always 0), so a second sender with the same id must not start together with it: carrot logged error
frames in 78 and bus-off in 33 of 111 attempts that sent at any moment (IONIQ 5 PE, 2026-10-30..11-02). So, as in carrot,
panda (kovapilot-panda firmware with opendbc safety/modes/hyundai_canfd.h, flag CANFD_SPAS_BLINKER) never sends our frame
when it arrives: it keeps the newest one and sends it right behind the next stock frame of the same id, with the stock
counter + 1 and the CRC16 redone (the receiver then takes ours as the next frame and the following stock frame as a
repeat), one per stock frame. It keeps a frame only while a stock frame came within 100 ms, zero apart from checksum,
counter and BLINKER_CONTROL 0 / 3 / 4, and drops one kept longer than 50 ms. openpilot therefore sends SPAS1 and SPAS2
every frame (100 Hz, carrot carcontroller) while it asks for a side and the stock frames are fresh. No diagnostic
request (0x7B1) is ever sent: the parking ECU keeps running. Without the stock stream nothing is sent.

Cars: camera SCC CAN-FD with SPAS1 24 bytes, SPAS2 32 bytes and BLINKER_STALKS (0x3C1) 8 bytes on the car bus in the
fingerprint (carrot spas.py kick_compatible), CarParams.kovaSpasBlinker. The stalk frame gives the driver priority
(carState.leftBlinkerStalk / rightBlinkerStalk). The panda flag is set per session by kovapilot from steering.auto_blinker;
without it nothing is sent and panda allows nothing.
"""
from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiSafetyFlags

SPAS1_ADDR, SPAS2_ADDR = 0x165, 0x16A
SPAS_MSGS = {SPAS1_ADDR: ("SPAS1", 24), SPAS2_ADDR: ("SPAS2", 32)}
STALK_ADDR, STALK_LEN = 0x3C1, 8
BLINKER_OFF, BLINKER_LEFT, BLINKER_RIGHT = 0, 3, 4
STALK_FRESH_NS = 500_000_000  # BLINKER_STALKS comes every 200 ms on the IONIQ 9 car bus (7b5 rlog: no gap over 0.2 s)
STOCK_FRESH_NS = 100_000_000  # panda keeps our frame only while the stock frame came within 100 ms (hyundai_canfd.h)

GearShifter = structs.CarState.GearShifter


def spas_blinker_present(flags: int, ecan_fingerprint) -> bool:
  """Camera SCC CAN-FD (not the LKA steering harness, where the car bus is bus 1) with SPAS1, SPAS2 and the stalk frame
  at their lengths on the car bus."""
  if not (flags & HyundaiFlags.CANFD and flags & HyundaiFlags.CANFD_CAMERA_SCC) or flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    return False
  if not isinstance(ecan_fingerprint, dict):
    return False
  return (all(ecan_fingerprint.get(addr) == size for addr, (_, size) in SPAS_MSGS.items()) and
          ecan_fingerprint.get(STALK_ADDR) == STALK_LEN)


def spas_blinker_enabled(CP) -> bool:
  """The car can and this session's panda flag is set (kovapilot, steering.auto_blinker)."""
  if not CP.kovaSpasBlinker or len(CP.safetyConfigs) == 0:
    return False
  config = CP.safetyConfigs[-1]
  return config.safetyModel == "hyundaiCanfd" and bool(config.safetyParam & HyundaiSafetyFlags.CANFD_SPAS_BLINKER)


class SpasStock:
  """The parking ECU's last SPAS1 / SPAS2 on the car bus: counter, BLINKER_CONTROL, and whether it came within
  STOCK_FRESH_NS."""

  def __init__(self):
    self.seen_nanos = {addr: 0 for addr in SPAS_MSGS}
    self.counter = {addr: 0 for addr in SPAS_MSGS}
    self.fresh = {addr: False for addr in SPAS_MSGS}
    self.blinker = BLINKER_OFF

  def update(self, cp) -> None:
    for addr, (name, _) in SPAS_MSGS.items():
      seen = cp.ts_nanos[name]["COUNTER"]
      self.fresh[addr] = seen > 0 and 0 <= cp._last_update_nanos - seen < STOCK_FRESH_NS
      self.seen_nanos[addr] = seen
      self.counter[addr] = int(cp.vl[name]["COUNTER"])
    self.blinker = int(cp.vl["SPAS2"]["BLINKER_CONTROL"])


def stalk_state(cp) -> tuple[bool, bool, bool]:
  """(left, right, fresh) of the driver's turn signal stalk."""
  seen = cp.ts_nanos["BLINKER_STALKS"]["LEFT_BLINKER"]
  fresh = seen > 0 and 0 <= cp._last_update_nanos - seen <= STALK_FRESH_NS
  stalk = cp.vl["BLINKER_STALKS"]
  return bool(stalk["LEFT_BLINKER"]), bool(stalk["RIGHT_BLINKER"]), fresh


def turn_signal_request(CC, CS_out) -> int:
  """BLINKER_LEFT / BLINKER_RIGHT while openpilot asks for one side in Drive and the driver's stalk is known and at rest;
  BLINKER_OFF otherwise (the stalk always wins)."""
  left, right = bool(CC.kovaLeftTurnSignal), bool(CC.kovaRightTurnSignal)
  if left == right or CS_out.gearShifter != GearShifter.drive:
    return BLINKER_OFF
  if not CS_out.blinkerStalkFresh or CS_out.leftBlinkerStalk or CS_out.rightBlinkerStalk:
    return BLINKER_OFF
  return BLINKER_LEFT if left else BLINKER_RIGHT


def create_spas_blinker_messages(packer, CAN, stock: SpasStock, blinker: int) -> list:
  """Every frame (100 Hz) while openpilot asks for a side: SPAS1 / SPAS2 for each stock frame seen within STOCK_FRESH_NS,
  with the last stock counter + 1 (panda writes the counter again when it sends). Nothing without a request, without a
  fresh stock frame, or while the stock SPAS2 uses BLINKER_CONTROL itself (parking assist)."""
  if blinker not in (BLINKER_LEFT, BLINKER_RIGHT) or stock.blinker != BLINKER_OFF:
    return []
  ret = []
  for addr, (name, _) in SPAS_MSGS.items():
    if not stock.fresh[addr]:
      continue
    values = {"COUNTER": (stock.counter[addr] + 1) % 256}
    if addr == SPAS2_ADDR:
      values["BLINKER_CONTROL"] = blinker
    ret.append(packer.make_can_msg(name, CAN.ECAN, values))
  return ret
