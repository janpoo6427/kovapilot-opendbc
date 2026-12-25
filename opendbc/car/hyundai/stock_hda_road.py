"""KOVA: stock HDA on every road and no stock hands-off warning while openpilot steers (Hyundai/Kia CAN-FD angle steering).

Road class (ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD, setting steering.stock_hda_road_override, default off): the stock camera
shows its highway driving assist only while the car's navigation road info NAV_0x4A3 (from the car, 5 Hz, no counter or
checksum) says LINK_CLASS 1. Measured in Ioniq 9 rlogs (worker 108 segments and comma 228 segments, 2026-11-29): with the
camera MAIN and LFA on, stock HDA was on in 99.8% and 99.7% of LINK_CLASS 1 frames (accelerator override left out), 0.9% and
0.3% of LINK_CLASS 2 and never with 0 or 5. With openpilot longitudinal the camera's steering (LFA_ALT) and cruise
(SCC_CONTROL) never reach the car, so a copy of each new NAV_0x4A3 frame goes to the camera with only LINK_CLASS set to 1;
speed limit, country, map source, tunnel and every other bit stay as the car sent them. LINK_CLASS 7 (all bits set, no road
info, seen only at ignition) is copied unchanged. Only when the car sends NAV_0x4A3 (the copy follows each received frame),
only on the stock_hda_sync configuration (camera SCC, angle steering, openpilot longitudinal), never with stock longitudinal:
there the camera SCC_CONTROL reaches the car and a highway class could change the stock cruise.

Hands-off warning (ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR, setting steering.stock_hands_off_clear, default on): the
stock camera keeps its own hands-off timer while openpilot steers and asks the cluster for the warning in LFA 0x12A
(LKA_SysWrn 4/5, LKA_HndsoffSnd 1) about 0.07-0.09 s before CCNC_0x161 ALERTS_2 1/2 (rlogs: 8 of 8 warnings, all while
openpilot steered). While CC.latActive a copy of each new stock LFA frame goes to the car with only LKA_HndsoffSnd cleared and
LKA_SysWrn 4-6 cleared; COUNTER, StrTqReqVal, lane, FCA and ELK signals stay stock, the checksum is recomputed. Every stock
frame read in this controller frame gets its copy, in the stock order: in 1.9% of the reads two LFA frames came together
and before only the newest was copied, so the older one reached the car with the warning (111 of 2,087 warning frames). The CCNC_0x161
ALERTS_2 removal (create_ccnc_hands_on_cleared) stays as it is. openpilot's own driver monitoring alerts are not touched.

panda (hyundai_canfd.h) holds a stock frame back only while a fresh valid host copy replaces it and forwards stock otherwise.
For LFA it holds up to the three newest stock frames, each copy must match the oldest held frame; a copy of one of the three
newest stock frames keeps the host alive, so the holding starts again at the next frame after the host fell behind once.

Hands-off chime (kova_handsnd_fix_1201, janpoo 12/01 07:45 and 08:26): the stock camera kept CCNC_0x161 SOUNDS_2 3 (constant
chime) for 5.6 s after it took ALERTS_2 down to 0, while its LFA frames still asked for the hands-off sound (rlog 000007c0
segments 4-5, 2026-12-01 07:44:53.6-59.2: 112 frames). While openpilot steers and a stock LFA frame read in the last
LFA_HANDS_OFF_MAX_AGE_NS asks for the hands-off warning (lfa_hands_off), the CCNC_0x161 copy without a text (ALERTS_2 0) also
clears SOUNDS_2, unless a collision warning (ALERTS_1) is shown. panda checks only the CCNC_0x161 copy checksum while it
allows controls, so this needs no panda change.

Chime without a text (kova_beepfix_1204, janpoo 12/04 08:31 "A"): the copy looks at the chime after every text removal
(hyundaicanfd.create_ccnc_hands_on_cleared), and the hands-off warning counts as going on until LFA_HANDS_OFF_HOLD_NS after
the newest stock LFA frame that asked for it (LfaHandsOffHold, for the CCNC_0x161 copy only). rlog 000007d4 (2026-12-04):
the chime went to the cluster without a text at 07:46:21.56-22.71 (24 frames: the camera turned its text 2 into 6 'press OK'
with the chime on, while its LFA still asked), 07:46:28.56 (1 frame) and 07:49:05.58-.63 (2 frames): there the stock LFA
took its request down 0.05 s and 0.12 s before the camera chime ended (the chime copies 14 ms and 27-77 ms after the last
asking LFA frame). No panda change either.
"""
from typing import NamedTuple

from opendbc.car.hyundai.stock_hda_sync import stock_hda_sync_supported
from opendbc.car.hyundai.values import HyundaiFlags
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

COPY_MAX_AGE_NS = 20_000_000  # copy only frames read in this controller frame (same as CCNC_0x161)

NAV_MSG = "NAV_0x4A3"
NAV_SIGNALS = ("LINK_CLASS", "BYTE0_REST", "BYTE1", "BYTE2", "BYTE3", "BYTE4", "BYTE5", "BYTE6", "BYTE7")
NAV_LINK_CLASS_HIGHWAY = 1
NAV_LINK_CLASS_NONE = 7

LFA_HANDS_OFF_WARNINGS = (4, 5, 6)  # DBC VAL_ 298 LKA_SysWrn: Hands-Off Warning 1-3
LFA_HANDS_OFF_MAX_AGE_NS = 100_000_000  # the stock camera sends LFA at 100 Hz: older values no longer tell its warning
# KOVA kova_beepfix_1204: the CCNC_0x161 copy still clears the chime this long after the newest LFA frame that asked
LFA_HANDS_OFF_HOLD_NS = 300_000_000


def stock_hda_road_supported(CP) -> bool:
  return stock_hda_sync_supported(CP)


def stock_hda_road_enabled(CP) -> bool:
  return stock_hda_road_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)


# KOVA kova_cpu50_1202: asked in every carcontroller step and fixed once the interface is made (CarParams brand and flags):
# worked out once per combination, like stock_hda_sync_supported
_HANDS_OFF_SUPPORTED: dict[tuple, bool] = {}


def stock_hands_off_clear_supported(CP) -> bool:
  key = (CP.brand, CP.flags, kova_flags(CP))  # KOVA kova_adrvonly2_1210: + CarParams.kovaFlags
  supported = _HANDS_OFF_SUPPORTED.get(key)
  if supported is None:
    supported = _HANDS_OFF_SUPPORTED[key] = _stock_hands_off_clear_supported(CP)
  return supported


def _stock_hands_off_clear_supported(CP) -> bool:
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING and
              not flags & HyundaiFlags.CANFD_LKA_STEER_MSG)


def stock_hands_off_clear_enabled(CP) -> bool:
  return stock_hands_off_clear_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR)


# KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): card asked the three answers below in every 100 Hz step, each with its own key of
# the CarParams fields (carstate once, carcontroller two or three times: 2.5 to 3.2 keys a step, about 11 us of the 0.57 ms step on the
# worker replay). CarState now works them out once a step from one key of the five fields they depend on (step_judged) and the controller
# of that step takes them from it: the same answers as the three functions, and a CarParams field changed between steps is followed at
# the next step, as before.
# KOVA kova_cardlight_1225: 판정 셋을 한 걸음 한 번, 다섯 칸 한 키로(값은 세 함수와 같음) — 걸음 사이 CarParams 바뀜은 다음 걸음에 따라감.
class StepJudged(NamedTuple):
  sync_supported: bool  # stock_hda_sync_supported (= driver_main_off_supported)
  road_enabled: bool  # stock_hda_road_enabled
  hands_off_clear_enabled: bool  # stock_hands_off_clear_enabled


_STEP_JUDGED: dict[tuple, StepJudged] = {}


def step_judged(CP) -> StepJudged:
  """The three answers for these CarParams, worked out once per combination of the fields they depend on."""
  key = (CP.brand, CP.flags, kova_flags(CP), CP.openpilotLongitudinalControl, CP.alternativeExperience)
  judged = _STEP_JUDGED.get(key)
  if judged is None:
    judged = _STEP_JUDGED[key] = StepJudged(stock_hda_sync_supported(CP), stock_hda_road_enabled(CP), stock_hands_off_clear_enabled(CP))
  return judged


def new_frame(nanos, nanos_last, now_nanos) -> bool:
  return nanos > 0 and nanos != nanos_last and now_nanos is not None and 0 <= now_nanos - nanos <= COPY_MAX_AGE_NS


def create_nav_road_highway(packer, CAN, nav):
  values = {name: nav[name] for name in NAV_SIGNALS}
  if values["LINK_CLASS"] != NAV_LINK_CLASS_NONE:
    values["LINK_CLASS"] = NAV_LINK_CLASS_HIGHWAY
  return packer.make_can_msg(NAV_MSG, CAN.CAM, values)


def lfa_frames(vl_all_lfa, vl_lfa) -> list[dict]:
  """Every LFA frame read in the last CANParser update, oldest first (the newest values if none were read)."""
  n = len(vl_all_lfa.get("COUNTER", ()))
  if n == 0:
    return [dict(vl_lfa)]
  return [{name: vals[i] for name, vals in vl_all_lfa.items() if len(vals) == n} for i in range(n)]


def lfa_hands_off(frames) -> bool:
  """A stock LFA frame asks the cluster for the hands-off sound or warning."""
  return any(f.get("LKA_HndsoffSnd", 0) != 0 or f.get("LKA_SysWrn", 0) in LFA_HANDS_OFF_WARNINGS for f in frames)


class LfaHandsOffHold:
  """KOVA kova_beepfix_1204: CAN time of the newest stock LFA frame that asked for the hands-off warning (lfa_hands_off).
  update() takes the LFA frames read in each controller frame; held() is true up to LFA_HANDS_OFF_HOLD_NS after that frame."""
  def __init__(self):
    self.read_nanos = 0  # the newest stock LFA frame looked at
    self.asked_nanos = 0  # the newest stock LFA frame that asked

  def update(self, lfa_nanos, frames):
    if lfa_nanos != self.read_nanos:
      self.read_nanos = lfa_nanos
      if lfa_nanos > 0 and lfa_hands_off(frames):
        self.asked_nanos = lfa_nanos

  def held(self, now_nanos) -> bool:
    return self.asked_nanos > 0 and now_nanos is not None and 0 <= now_nanos - self.asked_nanos <= LFA_HANDS_OFF_HOLD_NS


def create_lfa_hands_off_cleared(packer, CAN, lfa):
  values = dict(lfa)
  values["LKA_HndsoffSnd"] = 0
  if values["LKA_SysWrn"] in LFA_HANDS_OFF_WARNINGS:
    values["LKA_SysWrn"] = 0
  return packer.make_can_msg("LFA", CAN.ECAN, values)
