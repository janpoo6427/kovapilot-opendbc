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
For LFA it holds up to the two newest stock frames, each copy must match the oldest held frame.
"""
from opendbc.car.hyundai.stock_hda_sync import stock_hda_sync_supported
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

COPY_MAX_AGE_NS = 20_000_000  # copy only frames read in this controller frame (same as CCNC_0x161)

NAV_MSG = "NAV_0x4A3"
NAV_SIGNALS = ("LINK_CLASS", "BYTE0_REST", "BYTE1", "BYTE2", "BYTE3", "BYTE4", "BYTE5", "BYTE6", "BYTE7")
NAV_LINK_CLASS_HIGHWAY = 1
NAV_LINK_CLASS_NONE = 7

LFA_HANDS_OFF_WARNINGS = (4, 5, 6)  # DBC VAL_ 298 LKA_SysWrn: Hands-Off Warning 1-3


def stock_hda_road_supported(CP) -> bool:
  return stock_hda_sync_supported(CP)


def stock_hda_road_enabled(CP) -> bool:
  return stock_hda_road_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)


def stock_hands_off_clear_supported(CP) -> bool:
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and flags & HyundaiFlags.CANFD_ANGLE_STEERING and
              not flags & HyundaiFlags.CANFD_LKA_STEER_MSG)


def stock_hands_off_clear_enabled(CP) -> bool:
  return stock_hands_off_clear_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR)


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


def create_lfa_hands_off_cleared(packer, CAN, lfa):
  values = dict(lfa)
  values["LKA_HndsoffSnd"] = 0
  if values["LKA_SysWrn"] in LFA_HANDS_OFF_WARNINGS:
    values["LKA_SysWrn"] = 0
  return packer.make_can_msg("LFA", CAN.ECAN, values)
