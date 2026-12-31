import numpy as np
from opendbc.car import CanBusBase
from opendbc.car.can_definitions import CanData  # KOVA kova_lfagreen3_1208: create_touch_copy (bytes, no DBC fields)
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.values import HyundaiFlags
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.car.hyundai.canfd_stop_form import stop_form_values  # KOVA kova_longsm4_1231: the CAN-FD SCC stop form

# MDPS_ADAS_AciFltSig_Lv2 (DBC VAL_ 234): 2 "Fault Except MDPS", the external-only fault
MDPS_LV2_EXTERNAL_FAULT = 2


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_torque):
  values = {
    "LKA_OptUsmSta": 2,
    "LKA_SysIndReq": 2 if enabled else 1,
    "StrTqReqVal": apply_torque,
    "LKA_SysWrn": 0,
    "ActToiSta": 1 if lat_active else 0,
    "LKA_UsmMod": 0,  # hide LKAS settings
    "LKA_RcgSta": 0,
    "Damping_Gain": 100,  # can potentially tuned for better perf [3, 200]
  }

  ret = []
  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))
    ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, values))
  else:
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret


def create_angle_steering(packer, CAN, frame, lat_active, apply_angle, torque_reduction_gain, lfa_alt):
  values = dict(lfa_alt)
  values.update({
    "COUNTER": frame % 0x100,
    "ADAS_ActvACISta": 0,
    "ADAS_ActvACILvl2Sta": 2 if lat_active else 1,
    "ADAS_StrAnglReqVal": apply_angle,
    "ADAS_ACIAnglTqRedcGainVal": torque_reduction_gain if lat_active else 0.0,
  })
  # Preserve the stock camera's FCA emergency-steering payload verbatim.
  # Angle authority fields above and the checksum/counter are the only edits.
  return packer.make_can_msg("LFA_ALT", CAN.ECAN, values)


def create_angle_camera_mdps(packer, CAN, mdps, lfa_alt, hide_external_fault=False, stock_lfa_green=False, frame=0):
  values = {key: value for key, value in mdps.items() if key != "COUNTER"}
  # KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21, 13:33, 14:27 decision 2 A): with stock_lfa_green (ALTERNATIVE_EXPERIENCE
  # STOCK_LFA_GREEN) the LKA torque fields stay the car's, also while openpilot rests (carrot 2c380c9be hyundaicanfd.py 165-178).
  # KOVA kova_lfagreen3_1208: 비트 켬이면 LKA 토크 칸은 차 값 그대로(콤마가 쉴 때도, carrot 꼴).
  if not stock_lfa_green:
    values.update({
      "MDPS_LkaToiActvSta": 0,
      "MDPS_LkaToiUnblSta": 1,
    })

  # The isolated camera compares this reply with its own LFA request.
  requested_state = lfa_alt.get("ADAS_ActvACILvl2Sta")
  if requested_state in (1, 2) and values.get("MDPS_ADASAciActvSta_Lv2") in (1, 2):
    values["MDPS_ADASAciActvSta_Lv2"] = requested_state
  # KOVA kova_mdpsrel_1130: a short MDPS external-only fault (2) that began while openpilot steered goes to the camera
  # as no fault, so it does not show the ADAS check message (carcontroller.HyundaiAngleRelease.hide_fault, panda
  # HYUNDAI_CANFD_EXT_FAULT_HIDE_US). Every other fault value goes unchanged.
  fault = values.get("MDPS_ADAS_AciFltSig_Lv2")
  if stock_lfa_green:
    # KOVA kova_lfagreen3_1208 (decision 3 A): the stock fault as it is, the short external-only fault as 0 (no fault), and
    # the driver torque + 220 in the carrot window (stock_lfa_green_window) while it stays in the valid range (panda
    # hyundai_canfd_camera_mdps_torque_ok). KOVA kova_lfagreen3_1208: 고장은 차 값, 짧은 밖 고장은 0, 창에서 토크 +220.
    if hide_external_fault and fault == MDPS_LV2_EXTERNAL_FAULT:
      values["MDPS_ADAS_AciFltSig_Lv2"] = 0
    torque = values.get("MDPS_StrTqSnsrVal")
    if stock_lfa_green_window(frame) and torque is not None and torque + STOCK_LFA_GREEN_TORQUE <= STOCK_LFA_GREEN_TORQUE_MAX:
      values["MDPS_StrTqSnsrVal"] = torque + STOCK_LFA_GREEN_TORQUE
  elif fault == 0 or (hide_external_fault and fault == MDPS_LV2_EXTERNAL_FAULT):
    # The isolated camera must not start its own LFA while openpilot owns the
    # LFA_ALT path. Preserve every real MDPS/external fault unchanged.
    values["MDPS_ADAS_AciFltSig_Lv2"] = 4

  return packer.make_can_msg("MDPS", CAN.CAM, values)


# KOVA kova_lfagreen3_1208 (janpoo 12/08 13:10 'send the value we steer like the MDPS does, stock LFA green', 13:21 'no stock
# disengage chime or system warning', 13:22 'the carrot way', 13:33 'we keep sending it', 13:37 'send it while openpilot steers',
# 14:27 '해', decisions 1-3 A): ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN, the carrot form (carrot 2c380c9be hyundaicanfd.py
# 156-191). The camera MDPS mirror keeps the stock fault and LKA torque fields, so the camera keeps its LFA green (it believes
# it steers; panda still never passes the camera's own 0xCB), and every 10 s for 0.4 s (frame % 1000 < 40, 100 Hz frames)
# the camera sees the driver torque + 220 (MDPS_StrTqSnsrVal, the same field and unit as carrot STEERING_COL_TORQUE) and a
# hands-on frame 0x2AF (TOUCH_DETECT 3, TOUCH1 50, TOUCH2 50), always, so its hands-off warning does not come (also while
# openpilot rests: the driver is not warned by the camera then). The cluster LFA icons are green only while openpilot steers
# (create_ccnc_hands_on_cleared, create_lfahda_cluster_copy). Off: every frame as before.
# KOVA kova_lfagreen3_1208: 순정 LFA 초록(carrot 꼴). 카메라로 가는 MDPS 사본은 차 고장·LKA 토크 칸 그대로, 10초마다 0.4초
# 토크 +220·손 닿음 0x2AF(늘, 콤마가 쉴 때도 — 순정 손 놓음 경고 안 뛸). 계기판 LFA 는 콤마 조향 때만 초록. 꺼짐 = 지금 그대로.
STOCK_LFA_GREEN_TORQUE = 220
# MDPS_StrTqSnsrVal (80|13, offset -4095): the valid raw range ends at 0x1FFD (DBC VAL_ 234), so + 220 only while it stays below
STOCK_LFA_GREEN_TORQUE_MAX = 0x1FFD - 4095
TOUCH_2AF_ADDR = 0x2AF  # HOD_FD_01_100ms (carrot DBC STEER_TOUCH_2AF), 8 bytes, 10 Hz on the car bus


def stock_lfa_green_supported(CP) -> bool:
  """The cars that send the camera MDPS mirror: Hyundai/Kia CAN FD angle steering (like stock_hands_off_clear_supported).
  KOVA kova_lfagreen3_1208: 카메라 쪽 MDPS 사본을 보내는 차(현대·기아 CAN FD 각도 조향)."""
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING and
              not flags & HyundaiFlags.CANFD_LKA_STEER_MSG)


def stock_lfa_green_window(frame):
  """The carrot window: 0.4 s every 10 s of 100 Hz controller frames."""
  return frame % 1000 < 40


def touch_crc8(data):
  """carrot hyundai_crc8 (hyundaicanfd.py 81-93): poly 0x2F, init 0xFF, out xor 0xFF."""
  crc = 0xFF
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x2F) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


def create_touch_copy(CAN, dat, frame):
  """The car's 0x2AF bytes towards the camera; in the carrot window TOUCH_DETECT (byte 2) 3, TOUCH1 (byte 4) 50, TOUCH2
  (byte 5) 50 and CHECKSUM_ (byte 0) = crc8 of bytes 1-7. The kova DBC has no such fields, so it is made from the bytes."""
  out = bytearray(dat)
  if stock_lfa_green_window(frame):
    out[2] = 3
    out[4] = 50
    out[5] = 50
    out[0] = touch_crc8(out[1:8])
  return CanData(TOUCH_2AF_ADDR, bytes(out), CAN.CAM)


# KOVA kova_handsoffpop_1213 (janpoo 12/13 23:46:07 'ㄱ만 적용해도 될것같은데?', 12/14 00:02:27 '좋아', 00:40:51 '추천대로하자' = decision 3 B):
# the camera hands-off popup HDA_InfoPUDis (32|3, our DBC NEW_SIGNAL_1; carrot DBC names 5 'Hands-off pop up', 6 '... w/ sound') goes
# as 0 while openpilot steers (clear_hands_off = CC.latActive, the CCNC_0x161 ALERTS_2 condition), and the additional chime
# HDA_LFA_WrnSnd (49|2; our DBC has its bit 49 as NEW_SIGNAL_3, bit 50 has no field) always as 0, with or without the popup. panda
# does the same in the camera frames it forwards (hyundai_canfd_lfahda_hands_off_popup).
# KOVA kova_handsoffpop_1213: 코바 조향 중 팝업 5·6 → 0, 추가 경고음은 늘 0(정할 것 3 B).
LFAHDA_HANDS_OFF_POPUPS = (5, 6)


def create_lfahda_cluster_copy(packer, CAN, lfahda, lateral_active, clear_hands_off=False):
  """The camera LFAHDA_CLUSTER (0x1E0) towards the cluster with only LFA_ICON (47|2, carrot DBC HDA_LFA_SymSta) drawn: green
  while openpilot steers, else the camera's value with green (2) shown gray (1). panda keeps the copy and puts only this field
  into the camera frames it forwards (hyundai_canfd_lfahda_fwd_replace). KOVA kova_handsoffpop_1213: with clear_hands_off the
  hands-off popup (LFAHDA_HANDS_OFF_POPUPS) as 0, and the chime always as 0 (decision 3 B)."""
  values = dict(lfahda)
  if lateral_active:
    values["LFA_ICON"] = CCNC_LFA_ICON_ACTIVE
  elif values.get("LFA_ICON") == CCNC_LFA_ICON_ACTIVE:
    values["LFA_ICON"] = CCNC_LFA_ICON_READY
  if clear_hands_off:  # KOVA kova_handsoffpop_1213
    if values.get("NEW_SIGNAL_1") in LFAHDA_HANDS_OFF_POPUPS:
      values["NEW_SIGNAL_1"] = 0
    values["NEW_SIGNAL_3"] = 0
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


# KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): lane departure haptic
# (ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC). The stock camera cluster frame CCNC_0x162 (camera bus, 20 Hz) with VIBRATE
# (DBC 52|3, byte 6 bits 4-6) at 1 shakes the wheel (carrot 40d6e529a hyundaicanfd.py 1574-1575, the same bit). Only on CAN FD angle
# steering cars whose camera sends CCNC_0x162 (flag CANFD_SIDE_CELLS, carstate reads it already): while kovapilot warns a lane
# departure, one copy of each new camera frame towards the car from its raw bytes (carcontroller.py vibrate_copies), and panda
# keeps it and only sets that bit in the camera frames it forwards (hyundai_canfd_ldw_fwd_replace).
# KOVA kova_ldwvib_1209: 차선 이탈 진동 — 0x162 진동 칸 1 이면 핸들이 떪(carrot 같은 비트). 각도 조향 + 카메라 0x162 차만, 경고 때
# 카메라 새 장마다 원 바이트 사본 하나(진동 1·체크섬 다시), 판다는 들고 있다가 넘기는 장에 그 비트만.
CCNC_162_ADDR = 0x162
CCNC_162_LEN = 32
CCNC_162_VIBRATE_BIT = 0x10  # byte 6 bit 4 = VIBRATE 1


def lane_departure_haptic_supported(CP) -> bool:
  """Hyundai/Kia CAN FD angle steering with the stock camera's CCNC_0x162 seen (flag CANFD_SIDE_CELLS).
  KOVA kova_ldwvib_1209: 현대·기아 CAN FD 각도 조향 + 카메라 0x162 를 받는 차."""
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING and
              kova_flags(CP) & HyundaiKovaFlags.CANFD_SIDE_CELLS)


def ccnc_162_vibrate(dat) -> int:
  """CCNC_0x162 VIBRATE (52|3)."""
  return (dat[6] >> 4) & 0x7


def create_ccnc_vibrate_copy(CAN, dat):
  """The camera CCNC_0x162 bytes with VIBRATE 1 (byte 6 bit 4) and the checksum redone, the camera counter and every other byte
  kept, towards the car (panda keeps it, it never goes out itself)."""
  out = bytearray(dat)
  out[6] |= CCNC_162_VIBRATE_BIT
  chksum = hkg_can_fd_checksum(CCNC_162_ADDR, None, out)
  out[0] = chksum & 0xFF
  out[1] = (chksum >> 8) & 0xFF
  return CanData(CCNC_162_ADDR, bytes(out), CAN.ECAN)


# CCNC_0x161 ALERTS_2 values that ask the driver to hold the wheel (DBC VAL_ 353 ALERTS_2):
# 1 KEEP_HANDS_ON_STEERING_WHEEL, 2 KEEP_HANDS_ON_STEERING_WHEEL_RED. The stock camera keeps running its own
# hands-off timer while openpilot steers (IONIQ 9, 2026-11-27: 6 warnings in 46 min, red one with SOUNDS_2=3).
CCNC_HANDS_ON_ALERTS = (1, 2)
# KOVA kova_hands26_1214 (janpoo 12/14 09:23:06 'A'): CCNC_0x161 ALERTS_3 26 KEEP_HANDS_ON_STEERING_WHEEL (DBC VAL_ 353 ALERTS_3),
# shown by the stock camera with the double chime at a lane change start while openpilot steered (rlog 00000819 seg66 08:30:40).
# KOVA kova_hands26_1214: 카메라 ALERTS_3 26 '핸들을 잡으세요'(코바 조향 중 차선 변경 시작 때 두 번 울림과 함께 나옴).
CCNC_KEEP_HANDS_ON_ALERT = 26
# KOVA kova_stocklfachime_1209 (janpoo 12/09 00:39·01:26 'A'): CCNC_0x161 SOUNDS_4 2 DOUBLE CHIME (DBC VAL_ 353 SOUNDS_4). With
# the stock LFA green flag (ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN) the stock camera believes it steers itself and sometimes
# chimes twice with no text on the cluster (IONIQ 9 rlogs 2026-12-08: all 8 double chimes of 14 segments with the flag on;
# 2026-12-07 with the flag off: none in 16 segments; kova_chime2_1209). Why the camera chimes is not known, so only that chime
# goes, while openpilot steers and no text is shown (create_ccnc_hands_on_cleared; panda hyundai_canfd_ccnc_fwd_replace).
# KOVA kova_stocklfachime_1209: 순정 LFA 초록 때 카메라가 자기가 조향한다고 믿고 글 없이 내는 '두 번 울림'(12/08 rlog 14조각 8번
# 모두 초록 켬 때·12/07 초록 꺼짐 16조각 0번, 까닭 미확인) — 콤마 조향 중·계기판에 글이 없을 때 그 소리만 0.
CCNC_DOUBLE_CHIME = 2
# KOVA kova_stocklfachime_1209: the CCNC_0x161 text fields (DBC 128|6, 134|5, 139|5, 144|8, 152|5); all 0 = no text on the cluster
# KOVA kova_stocklfachime_1209: 계기판 글 칸 다섯(모두 0 = 계기판에 글 없음).
CCNC_ALERT_FIELDS = ("ALERTS_1", "ALERTS_2", "ALERTS_3", "ALERTS_4", "ALERTS_5")
# CCNC_0x161 ALERTS_1 0 HIDDEN: no forward collision or emergency steering warning (DBC VAL_ 353 ALERTS_1)
CCNC_NO_COLLISION_ALERT = 0
# KOVA kova_lfapress2_1202 (janpoo 12/02 08:01 "ok를 누르면 차로 변경 기능이 켜진다는 알림은 나오지 않게 제거했으면해"): CCNC_0x161
# ALERTS_2 6 PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST (DBC VAL_ 353 ALERTS_2), a text without a chime (SOUNDS_2 stays 0) the
# stock camera shows for up to 10 s each time its HDA comes on (rlog 000007cb 2026-12-02: 12 times, 11 of them 0.05 s after the
# camera LFAHDA_CLUSTER HDA_ICON went on; 000007ca: 2 of 2). Only this text is removed, only while openpilot steers (panda takes
# the ALERTS_2 bits of the copy only with lateral control, hyundai_canfd_ccnc_host_bits); the lane change assist itself and
# every other text and sound stay stock. Switch: CLEAR_LANE_CHANGE_OK_PROMPT.
CCNC_LANE_CHANGE_OK_PROMPT = 6
CLEAR_LANE_CHANGE_OK_PROMPT = True
# KOVA kova_advmsg_1203 (janpoo 12/03 10:31 "크루즈 , 차선 변경 등의 종방향 제어 안내는 모두 종방향 제어가 켜져있을 때는 제거하면되",
# "경고들말이야", 10:52 plan A): with openpilot longitudinal (CP.openpilotLongitudinalControl) the stock camera's own cruise, lane
# change assist and HDA/LFA off texts are dropped from the cluster copy of CCNC_0x161, with or without openpilot steering
# (create_ccnc_hands_on_cleared clear_adas_texts). panda writes the same values as 0 in every camera CCNC_0x161 it forwards
# (safety/modes/hyundai_canfd.h hyundai_canfd_ccnc_text_listed, test_hyundai_canfd.py test_ccnc_texts_every_value checks
# both lists are equal), so the copy without control authority stays display only. Values (DBC VAL_ 353):
#   ALERTS_2: 3 LANE_FOLLOWING_ASSIST_DEACTIVATED, 4 HIGHWAY_DRIVING_ASSIST_DEACTIVATED, 6 PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST
#   ALERTS_3: 1/3 AUTOMATICALLY_ADJUSTING_TO_THE_POSTED_SPEED_LIMIT, 2/4 SET_SPEED_CHANGED, 7-10 DISTANCE_1-4, 19 CONDITIONS_NOT_MET,
#             20 LANES_NOT_DETECTED, 21 CURVE_TOO_SHARP, 22 LANE_TOO_NARROW, 23 ROAD_TYPE_NOT_SUPPORTED,
#             24 UNAVAILABLE_WITH_HAZARD_LIGHTS_ON, 25 VEHICLE_SPEED_IS_TOO_LOW, 27 LANE_TYPE_NOT_SUPPORTED,
#             28 LANE_ASSIST_CANCELED_STEERING_INPUT_DETECTED
#   ALERTS_4: 1 TAKE_FOOT_OFF_THE_ACCELERATOR_PEDAL, 2 TAKE_FOOT_OFF_THE_BRAKE_PEDAL, 16 SET_SPEED_CHANGED,
#             KOVA kova_advmsg2_1203 (janpoo 12/03 12:37 "2. A", the stock cruise's speed reduced or limited texts, not seen in
#             these rlogs): 19 VEHICLE_SPEED_REDUCED_FOR_SAFETY_MERGING_LANES_AHEAD,
#             20 SPEED_REDUCED_FOR_SAFETY_CONSTRUCTION_ZONE_DETECTED, 21 VEHICLE_SPEED_LIMITED_SENSOR_DETECTION_RANGE_LIMITED,
#             29 VEHICLE_SPEED_LIMITED_MERGING_LANES_AHEAD, 30 VEHICLE_SPEED_LIMITED_CONSTRUCTION_ZONE_DETECTED,
#             31 VEHICLE_SPEED_TEMPORARILY_LIMITED_FOR_SAFETY
#   ALERTS_5: 3 SMART_CRUISE_CONTROL_DEACTIVATED, 4 SMART_CRUISE_CONTROL_CONDITIONS_NOT_MET, 5 USE_SWITCH_OR_PEDAL_TO_ACCELERATE,
#             KOVA kova_trailerwarnfix_1211 (janpoo 12/11 14:29 "1. A", "3. A"): 6 DRIVER_ASSISTNCE_SYSTEM_LIMITED_TRAILER_ATTACHED
#             (IONIQ 9 rlog 00000808 segments 16 to 27 with a trailer: 8 times, no sound value; like carrot
#             _suppress_trailer_mode_warning, here with openpilot longitudinal like the rest of this list)
#             KOVA kova_trailerwarnfix_1211: 트레일러 연결 '주행보조 제한' 글(6)도 콤마 종방향일 때 지움.
# Every other value (ALERTS_1 collision and emergency warnings, take control, hands on, faults; ALERTS_3 17 and 18 and ALERTS_5
# 2, 11 and 12 by decision, janpoo 12/03 12:37 "3. A") and the sounds stay stock.
# rlogs 000007cf, 000007cb and 000007c8: ALERTS_2 6 37 times, ALERTS_3 8/9/10 33 times, 19 4 times (about 0.1 s after the turn
# signal came on), ALERTS_5 3 twice, none of them with a sound.
CCNC_ADAS_TEXTS = {
  "ALERTS_2": (3, 4, 6),
  "ALERTS_3": (1, 2, 3, 4, 7, 8, 9, 10, 19, 20, 21, 22, 23, 24, 25, 27, 28),
  "ALERTS_4": (1, 2, 16, 19, 20, 21, 29, 30, 31),
  "ALERTS_5": (3, 4, 5, 6),  # KOVA kova_trailerwarnfix_1211: + 6 trailer attached
}

# CCNC_0x161 LFA_ICON (DBC VAL_ 353 LFA_ICON): 1 GRAY, 2 GREEN. The stock camera keeps the cluster LFA icon gray
# while openpilot steers (IONIQ 9 rlog 0000079c, 2026-11-27: LFA_ICON 1 in 4604 of 4611 frames with latActive, never 2).
CCNC_LFA_ICON_ACTIVE = 2
CCNC_LFA_ICON_READY = 1
# KOVA: steering turned off by the driver with the LFA button (hudControl.lateralOff): no LFA icon, like the stock camera
# with its LFA off (janpoo 11/29 22:06; sunnypilot create_lfa_icon 0 with MADS off, 1 paused, 2 active)
CCNC_LFA_ICON_HIDDEN = 0

# KOVA kova_lanemode2_1202 (janpoo 12/02 10:47, decision 2 A): CCNC_0x161 LKA_ICON (bits 30-32, DBC VAL_ 353 LKA_ICON: 0 HIDDEN,
# 1 ORANGE, 3 GRAY, 4 GREEN). While openpilot steers it shows the kovapilot lane centering (steering.lane_centering,
# hudControl.laneCentering): green after the correction acted for more than 1 s, gray after it rested for more than 1 s and
# always gray with the setting off. Without openpilot steering the camera's value stays. The stock camera drew it green in 26%
# of the steering frames (rlog 000007cb, its own LKA above about 60 km/h with lane lines seen, kova_lanemode_1202), gray
# otherwise; carrot draws 4 while steering, 3 while ready. panda takes these bits of the copy only with lateral control
# (hyundai_canfd_ccnc_host_bits). Switch: DRAW_LKA_ICON.
CCNC_LKA_ICON_GREEN = 4
CCNC_LKA_ICON_GRAY = 3
DRAW_LKA_ICON = True


def ccnc_lka_icon(lane_centering):
  """CCNC_0x161 LKA_ICON while openpilot steers, from hudControl.laneCentering."""
  return CCNC_LKA_ICON_GREEN if lane_centering else CCNC_LKA_ICON_GRAY


# KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B', 16:13): while openpilot steers the cluster shows the lane change.
# CCNC_0x161 LCA_LEFT_ARROW / LCA_RIGHT_ARROW (57|3 and 60|3, byte 7 bits 1-3 and 4-6) show the arrow on the side of the
# driver's turn signal (hudControl.left/rightLaneChangeArrow, both with the hazard lights) and LANE_LEFT / LANE_RIGHT
# (120|3 and 123|3, byte 15 bits 0-2 and 3-5, DBC VAL_ 353: 0 HIDDEN, 1 GREEN) the target lane green while the lane change
# has started (hudControl.left/rightLaneChangeTarget: laneChangeStarting, its direction only). kovapilot decides them once
# (kovapilot/hud/lane_change_display.py, the same values go to KovaLink); here they are only drawn. A field that is false
# keeps the camera's value, it is never written as 0: the IONIQ 9 stock camera sent 0 in all four while openpilot steered
# (2 h 25 min of rlogs, 98 turn signal and 65 lane change scenes, kova_ccnchud2_1205). The arrow value 2 is the one carrot-wip
# a3f3ba9f (hyundaicanfd.py 1516-1517) and sunnypilot send (the DBC lists 0 HIDDEN and 1 VISIBLE only); whether the IONIQ 9
# cluster draws the arrow 2 and the green target lane is not checked in the car yet. panda takes these bits of the copy only
# with lateral control (hyundai_canfd_ccnc_host_bits, not display bits). Switch: DRAW_LANE_CHANGE_DISPLAY.
CCNC_LANE_CHANGE_ARROW = 2
CCNC_LANE_CHANGE_TARGET = 1  # GREEN
DRAW_LANE_CHANGE_DISPLAY = True


def ccnc_lane_change_display(hud_control):
  """((left arrow, right arrow), (left target lane, right target lane)) from the hudControl fields (kova_lcdisplay_1205),
  True to draw it; create_ccnc_hands_on_cleared keeps the camera's value where it is False."""
  return ((bool(getattr(hud_control, "leftLaneChangeArrow", False)), bool(getattr(hud_control, "rightLaneChangeArrow", False))),
          (bool(getattr(hud_control, "leftLaneChangeTarget", False)), bool(getattr(hud_control, "rightLaneChangeTarget", False))))

# Cluster cruise icons (CCNC_0x161 SETSPEED, SETSPEED_HUD, DISTANCE_CAR) as the stock camera draws them for its
# own cruise state (CAN-FD angle steering car, rlog 0000079b/0000079c 2026-11-27): main off 0/0/0 with set speed 255,
# main on and not engaged 1/1/1 (gray), engaged 3/2/2. The stock camera only follows its own MAIN button, so with
# openpilot longitudinal the cluster showed no cruise or LFA icon at all, also while openpilot drove (0000079d/0000079e).
# Engaged, the stock camera also draws the gap spacing (DISTANCE_SPACING 1 in every engaged frame, 0 when ready;
# rlog 00000798/0000079c/0000079f 2026-11-27/28). The stock camera enters its own engaged state only after its own
# buttons (MAIN), so after an engage without them (0000079f: automatic engage, pedal resume) the copy kept spacing 0
# and the cluster showed no gap while it did after a MAIN press.
CCNC_CRUISE_READY = {"SETSPEED": 1, "SETSPEED_HUD": 1, "DISTANCE_CAR": 1}
CCNC_CRUISE_ENGAGED = {"SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "DISTANCE_SPACING": 1}
# KOVA: the openpilot cruise MAIN off while the camera is kept in HDA (stock_hda_sync KEEP_CAMERA_HDA): no cruise icons
CCNC_CRUISE_OFF = {"SETSPEED": 0, "SETSPEED_HUD": 0, "DISTANCE_CAR": 0}
# KOVA: CCNC_0x161 HDA_ICON (DBC VAL_ 353 HDA_ICON: 0 HIDDEN, 1 GRAY, 2 GREEN) drawn from the openpilot cruise state while
# the camera is kept in HDA (janpoo 11/29 22:17: the cluster HDA icon follows the MAIN: off, ready gray, engaged green)
CCNC_HDA_ICON_OFF = 0
CCNC_HDA_ICON_READY = 1
CCNC_HDA_ICON_ACTIVE = 2

# CCNC_0x161 DISTANCE_LEAD (DBC VAL_ 353 DISTANCE_LEAD): 1 GRAY, 2 WHITE. With its own cruise engaged the stock camera
# shows the lead it follows white (2); when ready it shows a seen lead at most gray (1) (same rlogs).
CCNC_DISTANCE_LEAD_FOLLOWED = 2

# CCNC_0x161 NAV_ICON (DBC VAL_ 353 NAV_ICON): 0 HIDDEN, 1 GRAY, 2 GREEN, 4 WHITE. The stock camera shows it only on
# roads the car navigation reports as controlled access (HDA_INFO 0x4A3 LinkClass 1 or 2): gray with its own cruise
# ready, green (white with HDA white) when engaged, hidden elsewhere and with its cruise off (IONIQ 9 rlogs
# 00000798~0000079e 2026-11-27, 108 segments: ready 27492 of 27493 frames gray on LinkClass 1/2, 16167 hidden on
# other roads; engaged 30953 of 31002 green or white on LinkClass 1/2, 21812 hidden elsewhere). With openpilot
# longitudinal the copy shows it green while openpilot longitudinal is engaged and navigation info is received
# (car navigation or a navigation app, hudControl.navigationActive), gray otherwise, like the cruise icons.
CCNC_NAV_ICON_ACTIVE = 2
CCNC_NAV_ICON_READY = 1

# CCNC_0x161 LANELINE_LEFT / LANELINE_RIGHT (DBC VAL_ 353: 0 GRAY, 1 HIDDEN, 2 WHITE, 4 ORANGE, 6 GREEN) and
# LCA_LEFT_ICON / LCA_RIGHT_ICON (0 HIDDEN, 1 GRAY, 2 GREEN, 4 WHITE). The IONIQ 9 stock camera drew the lane lines gray (0)
# or white (2) and the LCA icons gray (1) with its HDA on, never green (rlog 000007ab 2026-11-29, 10 segments: lane lines
# 0 or 2 only, LCA icons 0 or 1 only; the left line gray in 11,005 frames with the model seeing it at 0.9 or more).
# carrot-wip befd9965 (hyundaicanfd.py create_ccnc_messages) sends the same codes to the IONIQ 9: line 2 white when the
# line is seen, 6 green when the model allows a lane change there, 0 when not seen; LCA icon 2 green, 1 gray with a car in
# the blind spot. While openpilot steers the copy shows openpilot's view (janpoo 11/29 17:44): not seen gray, seen white,
# lane change allowed to that side green; LCA icon green when a lane change to that side is allowed, else white with the
# line seen and gray without it (KOVA 12/01, below).
# Green only for a seen line: the side-lane check looks at the lane width, not the line probability, and allowed a lane
# change with the line next to the car below 0.4 in 701 of 55,196 steering frames (left, rlog 000007ab replay); such a
# line stays gray, the LCA icon still shows the lane change.
# KOVA 12/01 (janpoo 11/30 00:42, 00:52): the LCA icon has three colors per side while openpilot steers: gray (1) the lane line
# on that side is not seen, white (4) seen but no lane change to that side now, green (2) a lane change to that side is
# allowed now (the same hudControl.left/rightLaneChangeAvailable the lane change itself uses, kovapilot lane_display.py; with
# the cruise MAIN off it is never allowed, so the icon is white or gray then). Before, gray meant both 'not seen' and
# 'seen but not allowed'.
CCNC_LANE_LINE_UNSEEN = 0
CCNC_LANE_LINE_SEEN = 2
CCNC_LANE_LINE_CHANGE = 6
CCNC_LCA_ICON_UNSEEN = 1  # GRAY
CCNC_LCA_ICON_BLOCKED = 4  # WHITE
CCNC_LCA_ICON_AVAILABLE = 2  # GREEN


def ccnc_lane_line(seen, change_available):
  if not seen:
    return CCNC_LANE_LINE_UNSEEN
  return CCNC_LANE_LINE_CHANGE if change_available else CCNC_LANE_LINE_SEEN


def ccnc_lca_icon(seen, change_available):
  if change_available:
    return CCNC_LCA_ICON_AVAILABLE
  return CCNC_LCA_ICON_BLOCKED if seen else CCNC_LCA_ICON_UNSEEN


# KOVA kova_ev9hud_1231 (janpoo 12/31 16:42:23 '3. A' 1588099993711943712, 17:02:52 '승인' 1588105144787140650; carrot 26975661
# hyundaicanfd.py:1505-1535): on the KIA_EV9 and the HYUNDAI_IONIQ_9 only (LANE_LINE_WARNING_CARS, written out: every other car sends
# the same bytes) and only while openpilot steers (lateral_hud, as the lane lines above), the cluster lane line of a side
#   1. blinks orange (4) and hidden (1), 0.5 s each, while kovapilot warns a lane departure on that side (hudControl.left/
#      rightLaneDepart; while openpilot steers only with the lane departure haptic on and the driver turning the wheel towards the
#      line, kovapilot lateral/lane_departure_haptic.py), carrot's (frame // 50) % 2 on the 100 Hz controller frame,
#   2. else is orange (4) with a car in the blind spot on that side (CarState.left/rightBlindspot while its frame is fresh,
#      blindspotFresh), over gray, white and green,
#   3. else as before (gray 0, white 2, green 6 after the 1 s LcaIconHold, kova_lfapress2_1202).
# 1 and 2 show at once over the held lines; the hold itself, the LCA icons and the lane change decision stay as they are. panda
# passes 4 and 1 like 0, 2 and 6 (hyundai_canfd.h HYUNDAI_CANFD_CCNC_HOST_BITS byte 10 0x0F, byte 11 0x3C, lateral control only).
# Yellow lines (janpoo 'A' = yellow only, carrot LaneLineCheck 0: lane color 2 of CAM_0x2a4 or CAM_0x362) are not drawn: the
# IONIQ 9 rlog 00000874 (12/31, 12 segments) has neither frame on any bus and no EV9 drive has been seen, so no color was checked.
# rlog 00000874: the right blind spot was on 12 times (63.0 s), each while openpilot steered; the camera and our copies drew only
# 0, 2 or 6 then (14,400 frames a side); no lane departure warning in 71,979 carControl frames.
# KOVA kova_ev9hud_1231: EV9·아이오닉 9 만 · 콤마 조향 중 쪽마다 ① 이탈 경고 = 주황(4)·꺼짐(1) 0.5초씩 깜빡 ② 아니면 그쪽 사각지대
# 차 = 주황(4) ③ 아니면 지금대로(0·2·6, 1초 기다린 값). ①② 는 바로(기다린 값 위에 덮음) · LCA 아이콘·차로 변경 판단 손 0 · 노란 선 뺌.
CCNC_LANE_LINE_HIDDEN = 1
CCNC_LANE_LINE_ORANGE = 4
LANE_LINE_BLINK_FRAMES = 50  # 0.5 s of 100 Hz controller frames (DT_CTRL)
LANE_LINE_WARNING_CARS = frozenset({"KIA_EV9", "HYUNDAI_IONIQ_9"})


def ccnc_lane_line_warned(line, depart, blindspot, frame):
  """KOVA kova_ev9hud_1231: one side's cluster lane line; a departure blinks orange and hidden, else a blind spot car is orange."""
  if depart:
    return CCNC_LANE_LINE_ORANGE if (frame // LANE_LINE_BLINK_FRAMES) % 2 == 0 else CCNC_LANE_LINE_HIDDEN
  if blindspot:
    return CCNC_LANE_LINE_ORANGE
  return line


# KOVA kova_txfix_1202 (janpoo 12/02 05:16, decision 1 = B): a cluster LCA icon changes only after its new value has held for
# LCA_ICON_HOLD_NS, so the icon no longer flickers and shows a change 1 s late. The model's lane change availability behind it
# flickered: in rlog 000007c8 (14 segments) our copies switched the LCA icons 602 times (green and white 294, gray and white 160).
# The lane change itself still uses the live value (kovapilot); only the cluster icon waits.
LCA_ICON_HOLD_NS = 1_000_000_000
# no copy for this long (steering off, no stock frame): start again from the live value
LCA_ICON_RESET_NS = 500_000_000
# KOVA kova_lfapress2_1202 (janpoo 12/02 07:35 "NAV LCA LFA 아이콘이 자주 깜빡이고 있어 ... 해당 아이콘이 깜빡일 때 차선 표시도 같이
# 깜빡여"): the cluster lane lines (LANELINE_LEFT/RIGHT) drawn by the copy also change only after LCA_ICON_HOLD_NS (LcaIconHold).
# rlog 000007cb (2026-12-02, f64af162d, segments 0-15): lane line changes on the cluster that came back within 0.3 s, 261 from
# stock camera frames let through (fixed by the panda copy insertion of kova_txfix_1202) and 71 from our own copy (live
# leftLaneLineSeen/leftLaneChangeAvailable toggling); with the kova_txfix_1202 panda (emulated) 71 in segments 0-15 remained,
# all from our copy. Switch: HOLD_LANE_LINES.
HOLD_LANE_LINES = True

# KOVA kova_hdaset_1202 (janpoo 12/02 10:27, plan B): while openpilot steers, the cluster lane curvature (CCNC_0x161
# LANELINE_CURVATURE bits 100-104, panda puts the same 5 bits into ADRV_0x1ea byte 26 bits 0-4) is drawn from the openpilot
# curvature instead of the camera, so the cluster lanes bend also while the camera HDA is off (kova_hdakeep_1202: camera HDA 0
# = curvature in 0 to 5% of the curved road frames). The field is 4 bits size and 1 bit direction (bit 104: 0 left, 1 right).
# Scale measured on the camera (rlogs 00000798 50-81 and 0000079c 1-5, 28-38, 54-60 of 2026-11-27, 59,631 camera frames,
# hdaset_1202 lanean.py): with k = -carControl.actuators.curvature (1/m, left positive) the left
# size n had a median |k| of 0.00039 (1), 0.00068 (2), 0.0011 (3), 0.00153 (6), 0.00202 (7), 0.00232 (10), 0.00337 (13),
# 0.00407 (14), about n = |k| / CCNC_CURVATURE_STEP; the right side one less for the same |k| (0.00076 for 1, 0.00101 for 2,
# 0.00121 for 3) and the camera sends size 0 with the right bit (1,208 frames), like carrot (hyundaicanfd.py
# _apply_cluster_lane_lines: size - 1 to the right, at most 15). Direction: the camera bit matched the sign of k in 9,109 of
# 9,375 nonzero frames (camera HDA 2, openpilot steering, above 3 m/s). Both frames carry the same bits (the ADRV_0x1ea bits
# 208-212 equal the CCNC_0x161 bits 100-104 in 59,169 of 59,582 frame pairs).
# The camera draws no curvature slower than about 6.5 m/s (frames with |k| > 0.0006: camera size 0 in 2,553 of 2,586 below
# 6.25 m/s, 123 of 570 at 6.75 to 7.25 m/s), so neither do we (CCNC_CURVATURE_MIN_SPEED). Agreement with the camera on the same
# rlogs (hdaset_1202 stepscan.py, camera HDA 2, openpilot steering, above 3 m/s, 26,197 frames; the scale is fitted on these
# frames): within one size step 88.6% (step 0.00031, best 88.8% at 0.00033; the smaller step so the lanes do not bend less than
# the camera), without the speed gate 80.6%; carrot's steering angle / 3 74.1%.
CCNC_CURVATURE_STEP = 0.00031  # 1/m per size step
CCNC_CURVATURE_MAX = 15
CCNC_CURVATURE_MIN_SPEED = 6.5  # m/s
DRAW_LANE_CURVATURE = True  # switch (carcontroller.py)


def ccnc_curvature(curvature, v_ego):
  """(size, direction) of the cluster lane curvature for the openpilot curvature (1/m, carControl.actuators.curvature: the
  kovapilot sign, negative to the left) at v_ego (m/s)."""
  if v_ego < CCNC_CURVATURE_MIN_SPEED:
    return 0, 0
  k = -float(curvature)
  size = min(int(round(abs(k) / CCNC_CURVATURE_STEP)), CCNC_CURVATURE_MAX)
  if size == 0:
    return 0, 0
  if k > 0:
    return size, 0
  return size - 1, 1


def ccnc_curvature_value(size, direction):
  """The DBC value of CCNC_0x161 LANELINE_CURVATURE (100|5@1- (1,15)) whose raw 5 bits are size + 16 * direction."""
  raw = (int(size) & 0xF) | ((int(direction) & 1) << 4)
  return (raw - 32 if raw >= 16 else raw) + 15


# KOVA kova_hudcurve_1222 (janpoo 12/22 09:28 'A', 09:52 approved): while openpilot steers, the cluster lane curvature is the
# camera's again whenever the camera draws one (CCNC_0x161 LANELINE_CURVATURE size, byte 12 bits 4-7, not 0) or drew one within
# LANE_CURVATURE_CAMERA_HOLD seconds; only when the camera size has been 0 for longer (or was never other than 0 since the
# controller started) the openpilot curvature (ccnc_curvature, kova_hdaset_1202 plan B: the camera draws none while its HDA is
# off). The openpilot curvature (carControl.actuators.curvature, the curvature the car turns about 0.2 s ahead) bent the lanes
# about 0.8 s after the camera, which looks about 0.9 s ahead (hudcurve_1222, rlogs 0000084e--25262d68b6 14 and 16: 0.84 s and
# 0.40 s later). The hold keeps short camera zeros (a straight bit between bends, a lane lost for a moment) on the camera's.
# The record is kept with every new camera frame, steering or not, on the controller frame clock. Panda is unchanged (it puts the
# 5 bits of our copy into the camera frames it forwards, CCNC_0x161 and ADRV_0x1ea).
# KOVA kova_hudcurve_1222: 콤마 조향 중 계기판 차선 굽음 = 카메라 굽음 크기(0x161 바이트 12 비트 4~7)가 0 아니면 카메라 값,
# 0 이어도 마지막으로 0 아니었던 때부터 LANE_CURVATURE_CAMERA_HOLD 초 안이면 카메라 값(0), 그보다 오래 0 이거나 켠 뒤 한 번도
# 0 아닌 적 없으면 그때만 콤마 값(ccnc_curvature — 12/02 B안: 카메라 HDA 가 꺼지면 카메라가 굽음을 안 줌). 콤마 값은 차가
# 약 0.2초 앞에 돌 곡률이라 카메라(약 0.9초 앞)보다 약 0.8초 늦게 휨(장푸 콤마 기록 조각 14·16: 0.84·0.40초). '마지막 0 아님'은
# 조향 여부와 상관없이 카메라 새 장마다 컨트롤러 frame 으로 고침. 판다 그대로.
# KOVA kova_hudcurve_1222_lc (janpoo 12/22 16:04 '모든 상황에서 순정 카메라 값을 쓰는데 정보가 안들어올때만 콤마 값', plan B): the hold is
# now for ever (LANE_CURVATURE_CAMERA_HOLD None): once the camera drew a curvature since the controller started (after ignition),
# the copy keeps the camera's in every case, its 0 as well however long (a lane change, a straight road), and the openpilot
# curvature only while the camera never drew one (its HDA off since the start, the kova_hdaset_1202 reason). The 2 s hold put the
# openpilot S of a lane change on the cluster (rlog 0000084e--25262d68b6 16, about 5 s of left 7 then right 7, camera straight).
# Replay of rlogs 14 and 16 (open loop): the same as the camera in 1,194 and 1,193 of 1,200 copies (f0c630bbe 1,074 and 937),
# in the two lane change windows of 16 (1 s before to 10 s after the blinker) 262 + 259 of 269 + 259 (f0c630bbe 209 + 84).
# KOVA kova_hudcurve_1222_lc: 시동 뒤(컨트롤러 시작 뒤) 카메라가 굽음을 한 번이라도 줬으면 그 뒤로는 모든 상황에서 카메라 값(0 이 몇 초든
# 0 그대로 — 차로 변경·직선 포함), 한 번도 안 줬을 때만 콤마 값(카메라 HDA 가 처음부터 꺼짐 — 12/02 까닭). 2초 유지는 차로 변경
# 때 콤마 S자(조각 16 약 5초 왼 7 → 오른 7)를 그렸음. 장푸님 12/22 16:04 B. 판다 그대로.
LANE_CURVATURE_CAMERA_HOLD = None  # s, None = for ever (kova_hudcurve_1222_lc B; f0c630bbe 2.0)


def ccnc_curvature_size(value):
  """The size (0-15, byte 12 bits 4-7) in the DBC value of CCNC_0x161 LANELINE_CURVATURE (ccnc_curvature_value reversed)."""
  return ((int(round(value)) - 15) & 0x1F) & 0xF


class LaneCurvatureSource:
  """Which cluster lane curvature our CCNC_0x161 copy draws while openpilot steers (kova_hudcurve_1222): the camera's while its
  size is not 0 or was not 0 within hold seconds, else the openpilot curvature (ccnc_curvature). update() with every new camera
  frame (steering or not); lane_curvature() gives (size, direction) for the copy, or None to keep the camera's.
  kova_hudcurve_1222_lc (B): hold None, the default, = once the camera drew one, always the camera's (hold 2.0 = f0c630bbe).
  KOVA kova_hudcurve_1222: 카메라 새 장마다 update(조향 여부 상관없음), 사본엔 lane_curvature()(None = 카메라 값 그대로).
  KOVA kova_hudcurve_1222_lc: 기본 hold None = 한 번이라도 본 뒤로는 늘 카메라 값."""

  def __init__(self, dt, hold=LANE_CURVATURE_CAMERA_HOLD):
    self.hold_frames = None if hold is None else int(round(hold / dt))  # kova_hudcurve_1222_lc: None = for ever
    self.camera_frame = None  # the controller frame of the newest camera frame whose curvature size was not 0

  def update(self, frame, camera_size):
    if camera_size:
      self.camera_frame = frame

  def camera(self, frame):
    if self.camera_frame is None:
      return False
    return self.hold_frames is None or frame - self.camera_frame <= self.hold_frames

  def lane_curvature(self, frame, curvature, v_ego):
    if self.camera(frame):
      return None
    return ccnc_curvature(curvature, v_ego)


class LcaIconHold:
  """The (left, right) LCA icons shown: a side takes a new value once it has been the live value for LCA_ICON_HOLD_NS."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.shown = [None, None]
    self.pending = [None, None]
    self.pending_since = [0, 0]
    self.last_nanos = None

  def update(self, now_nanos, live):
    if self.last_nanos is not None and not 0 <= now_nanos - self.last_nanos <= LCA_ICON_RESET_NS:
      self.reset()
    self.last_nanos = now_nanos
    for i, value in enumerate(live):
      if self.shown[i] is None or value == self.shown[i]:
        self.shown[i] = value
        self.pending[i] = None
      elif value != self.pending[i]:
        self.pending[i] = value
        self.pending_since[i] = now_nanos
      elif now_nanos - self.pending_since[i] >= LCA_ICON_HOLD_NS:
        self.shown[i] = value
        self.pending[i] = None
    return tuple(self.shown)


def create_ccnc_hands_on_cleared(packer, CAN, ccnc, lateral_active=False, clear_hands_on=True, set_speed=None,
                                 cruise_icons=None, distance_bars=0, lead_followed=False, navigation_active=False,
                                 lanes=None, lateral_off=False, hda_icon=None, lfa_ready=True, hide_lead=False,
                                 stock_hands_off=False, lca_icons=None, clear_lane_change_prompt=False,
                                 lane_lines=None, lane_curvature=None, lka_icon=None, clear_adas_texts=False,
                                 lane_change_arrows=None, lane_change_targets=None, stock_lfa_green=False):
  # Copy of the stock camera frame with only the hands-on warning and its chime removed, the LFA icon
  # shown green while openpilot steers, and, with openpilot longitudinal, the cluster set speed
  # (SETSPEED_SPEED) replaced by the openpilot set speed in display units, packed like SCC_CONTROL VSetDis.
  # The stock camera keeps its own set speed there (CAN-FD angle steering car, rlog 0000079c 2026-11-27: cluster
  # 30 km/h while openpilot and SCC_CONTROL VSetDis were 40 km/h).
  # cruise_icons (CCNC_CRUISE_READY or CCNC_CRUISE_ENGAGED) shows the openpilot longitudinal state instead of the
  # stock camera cruise state, with the openpilot gap bars (DISTANCE) and, unless openpilot steers, a gray LFA icon.
  # lead_followed (openpilot longitudinal engaged with a lead) shows that lead white, as the engaged stock camera does.
  # With cruise_icons the NAV icon is green with navigation_active (openpilot longitudinal engaged and navigation
  # info received), else gray. lateral_off (the driver turned the steering off with the LFA button) hides the LFA icon
  # there instead of the gray one.
  # Every other signal, including the stock COUNTER, is copied verbatim; the packer recomputes the checksum.
  values = dict(ccnc)
  if clear_hands_on and values.get("ALERTS_2") in CCNC_HANDS_ON_ALERTS:
    values["ALERTS_2"] = 0
    values["SOUNDS_2"] = 0
  # KOVA kova_hands26_1214 (janpoo 12/14 09:23:06 'A'): with stock_lfa_green and while openpilot steers (clear_hands_on) the ALERTS_3
  # 26 hands-on text goes 0 too; the double chime check below then sees no text left. Panda never takes ALERTS_3 from this frame: it
  # takes the camera's 26 to 0 itself only while this frame's LFA icon is green (lateral_active, the carcontroller.py lateral_hud;
  # hyundai_canfd_ccnc_fwd_replace), otherwise the cluster keeps the camera text and so its chime. Other ALERTS_3 values, and every
  # frame without the flag or while openpilot does not steer, stay.
  # KOVA kova_hands26_1214: 초록 켬 ∧ 콤마 조향 중엔 사본도 ALERTS_3 26 → 0, 판다는 사본 LFA 초록일 때만 같은 장을 0(그 밖엔 카메라 글 그대로).
  if stock_lfa_green and clear_hands_on and values.get("ALERTS_3") == CCNC_KEEP_HANDS_ON_ALERT:
    values["ALERTS_3"] = 0
  # KOVA kova_lfapress2_1202: the 'press OK to enable lane change assist' text only (CCNC_LANE_CHANGE_OK_PROMPT)
  if (CLEAR_LANE_CHANGE_OK_PROMPT and clear_lane_change_prompt and
      values.get("ALERTS_2") == CCNC_LANE_CHANGE_OK_PROMPT):
    values["ALERTS_2"] = 0
  # KOVA kova_advmsg_1203: with openpilot longitudinal no stock cruise, lane change assist or HDA/LFA off text (CCNC_ADAS_TEXTS),
  # also without openpilot steering; the sounds stay
  if clear_adas_texts:
    for name, listed in CCNC_ADAS_TEXTS.items():
      if values.get(name) in listed:
        values[name] = 0
  # KOVA kova_handsnd_fix_1201: stock_hands_off (the stock LFA frame asks for the hands-off warning, stock_hda_road.lfa_hands_off)
  # also clears the chime the stock camera keeps after its text went down (ALERTS_2 0), unless a collision warning is shown.
  # KOVA kova_beepfix_1204 (janpoo 12/04 08:31 "A"): looked at after every text removal above, not before them. Before, the
  # stock camera turned its red hands-on text into 6 'press OK' with the chime still on (rlog 000007d4 2026-12-04
  # 07:46:21.56-22.71, 24 frames): the chime check saw text 6, then only the text went, a chime without a text on the cluster.
  # stock_hands_off now also lasts 0.3 s after the stock LFA last asked (carcontroller.py, stock_hda_road.LfaHandsOffHold).
  if (clear_hands_on and stock_hands_off and values.get("ALERTS_2") == 0 and
      values.get("ALERTS_1") == CCNC_NO_COLLISION_ALERT):
    values["SOUNDS_2"] = 0
  # KOVA kova_stocklfachime_1209 (janpoo 12/09 00:39·01:26 'A'): with stock_lfa_green, while openpilot steers (clear_hands_on)
  # and with no text left on the cluster after every removal above (CCNC_ALERT_FIELDS all 0), the camera's double chime
  # (SOUNDS_4 2) goes 0. Every other sound, every other SOUNDS_4 value and a chime with a text stay stock; panda takes only
  # this 2 to 0 (hyundai_canfd_ccnc_fwd_replace).
  # KOVA kova_stocklfachime_1209: 초록 켬 ∧ 콤마 조향 ∧ 위 글 지우기 뒤 계기판에 남는 글 없음이면 카메라 '두 번 울림'(SOUNDS_4 2)만 0.
  if (stock_lfa_green and clear_hands_on and values.get("SOUNDS_4") == CCNC_DOUBLE_CHIME and
      all(values.get(name, 0) == 0 for name in CCNC_ALERT_FIELDS)):
    values["SOUNDS_4"] = 0
  if cruise_icons is not None:
    values.update(cruise_icons)
    values["LFA_ICON"] = CCNC_LFA_ICON_HIDDEN if (lateral_off or not lfa_ready) else CCNC_LFA_ICON_READY
    if distance_bars > 0 and cruise_icons is not CCNC_CRUISE_OFF:
      values["DISTANCE"] = distance_bars
    if lead_followed:
      values["DISTANCE_LEAD"] = CCNC_DISTANCE_LEAD_FOLLOWED
    values["NAV_ICON"] = CCNC_NAV_ICON_ACTIVE if navigation_active else CCNC_NAV_ICON_READY
    if cruise_icons is CCNC_CRUISE_OFF:
      values["NAV_ICON"] = 0
  # KOVA: hda_icon and hide_lead change bits outside the cruise display: only with control authority (panda passes them
  # only while it allows controls)
  if hda_icon is not None:
    values["HDA_ICON"] = hda_icon
  if hide_lead:
    values["DISTANCE_LEAD"] = 0
    values["DISTANCE_SPACING"] = 0
  if lateral_active:
    values["LFA_ICON"] = CCNC_LFA_ICON_ACTIVE
    # lanes: (left seen, right seen, left lane change allowed, right lane change allowed), see CCNC_LANE_LINE_*
    if lanes is not None:
      left_seen, right_seen, left_change, right_change = lanes
      values["LANELINE_LEFT"] = ccnc_lane_line(left_seen, left_change)
      values["LANELINE_RIGHT"] = ccnc_lane_line(right_seen, right_change)
      values["LCA_LEFT_ICON"] = ccnc_lca_icon(left_seen, left_change)
      values["LCA_RIGHT_ICON"] = ccnc_lca_icon(right_seen, right_change)
      # lca_icons: the held icons (LcaIconHold, kova_txfix_1202) instead of the live ones
      if lca_icons is not None:
        values["LCA_LEFT_ICON"], values["LCA_RIGHT_ICON"] = lca_icons
      # lane_lines: the held lane lines (LcaIconHold, kova_lfapress2_1202) instead of the live ones
      if lane_lines is not None:
        values["LANELINE_LEFT"], values["LANELINE_RIGHT"] = lane_lines
  # lane_curvature: (size, direction) from ccnc_curvature (kova_hdaset_1202), only while openpilot steers; else the camera's
  if lane_curvature is not None:
    values["LANELINE_CURVATURE"] = ccnc_curvature_value(*lane_curvature)
  # lka_icon: ccnc_lka_icon (kova_lanemode2_1202), only while openpilot steers; else the camera's
  if lka_icon is not None:
    values["LKA_ICON"] = lka_icon
  # lane_change_arrows / lane_change_targets: (left, right) from ccnc_lane_change_display (kova_lcdisplay_1205), only while
  # openpilot steers; a side that is False keeps the camera's value
  if lane_change_arrows is not None:
    for name, draw in zip(("LCA_LEFT_ARROW", "LCA_RIGHT_ARROW"), lane_change_arrows, strict=True):
      if draw:
        values[name] = CCNC_LANE_CHANGE_ARROW
  if lane_change_targets is not None:
    for name, draw in zip(("LANE_LEFT", "LANE_RIGHT"), lane_change_targets, strict=True):
      if draw:
        values[name] = CCNC_LANE_CHANGE_TARGET
  if set_speed is not None:
    values["SETSPEED_SPEED"] = set_speed
  # KOVA kova_lfagreen3_1208 (janpoo 12/08 13:37): with stock_lfa_green (ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN) the camera keeps its
  # own LFA green also while openpilot rests, so the cluster shows green only while openpilot steers (lateral_active above):
  # otherwise a green (2) goes gray (1), 0 and every other value stay (panda does the same, hyundai_canfd_ccnc_fwd_replace).
  # KOVA kova_lfagreen3_1208: 비트 켬이면 콤마가 조향 안 할 때 카메라 LFA 초록(2)만 회색(1)으로.
  if stock_lfa_green and not lateral_active and values.get("LFA_ICON") == CCNC_LFA_ICON_ACTIVE:
    values["LFA_ICON"] = CCNC_LFA_ICON_READY
  return packer.make_can_msg("CCNC_0x161", CAN.ECAN, values)


def create_suppress_lfa(packer, CAN, lfa_block_msg, lka_steering_alt):
  suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  msg_bytes = 32 if lka_steering_alt else 24

  values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0
  values["RIGHT_LANE_LINE"] = 0
  return packer.make_can_msg(suppress_msg, CAN.ACAN, values)


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # CAN FD camera-based SCC requires additional signals to be preserved
  # verbatim from the previous SCC_CONTROL frame to avoid checksum or
  # state validation faults. Classic CAN SCC only validates a subset.
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_cluster(packer, CAN, enabled):
  values = {
    "HDA_ICON": 1 if enabled else 0,
    "LFA_ICON": 2 if enabled else 0,
  }
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control, hold=None,
                       stop_form=None):
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk if enabled else 1,
    "JerkUpperLimit": 3.0,

    "ACC_ObjDist": 1,
    "ObjValid": 0,
    "OBJ_STATUS": 2,
    "SET_ME_2": 0x4,
    "SET_ME_3": 0x3,
    "SET_ME_TMP_64": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
  }
  # KOVA kova_longsm4_1231: the stop form's fields (canfd_stop_form.py), None: nothing. KOVA: 정차 칸 꼴(없으면 그대로)
  values.update(stop_form_values(stop_form, enabled, gas_override, stopping, a_raw))
  values.update(hold_frame_values(hold, jerk))

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def hold_frame_values(hold, jerk):
  """KOVA kova_hillhold_fix_1201: the standstill hold (standstill_hold.HoldFrame) replaces the actuation fields, also with
  openpilot cruise off or in standby (ACCMode 1 while held). None: no change."""
  if hold is None:
    return {}
  return {
    "ACCMode": 1,
    "StopReq": 1 if hold.stop_req else 0,
    "aReqValue": hold.accel,
    "aReqRaw": hold.accel_raw,
    "JerkLowerLimit": jerk,
  }


# KOVA kova_stopaeb2_1206 (janpoo 12/05 23:49:19, E1): the down jerk while openpilot brakes for a standing lead it may hit
# (CarControl.kovaStoppedLeadBrake): the request goes down 0.2 m/s^2 a frame (20 ms) and JerkLowerLimit is 10 m/s^3 (DBC up to
# 12.7); up, JerkUpperLimit, the hold frame and every other field as before. Panda checks the request values only.
STOPPED_LEAD_JERK = 10.0  # m/s^3


def create_acc_control_from_stock(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control,
                                  stock_scc_control, counter=None, hold=None, emergency=False, stop_form=None):
  """Replace only longitudinal actuation fields in a stock camera SCC frame.

  Reconstructing the complete decoded template preserves every DBC-defined
  object, warning, fault, and reserved field. CANPacker regenerates checksum.
  emergency (CarControl.kovaStoppedLeadBrake): down at STOPPED_LEAD_JERK.
  stop_form (KOVA kova_longsm4_1231, canfd_stop_form.StopForm): the CAN-FD SCC stop form's fields, None: nothing.
  """
  jerk = 5
  jerk_step = jerk / 50
  jerk_lower = STOPPED_LEAD_JERK if emergency else jerk
  if not enabled or gas_override:
    accel_value, accel_raw = 0, 0
  else:
    accel_raw = accel
    accel_value = np.clip(accel, accel_last - jerk_lower / 50, accel_last + jerk_step)

  values = dict(stock_scc_control)
  values.pop("CHECKSUM", None)
  if counter is None:
    counter = (int(stock_scc_control.get("COUNTER", 0)) + 1) % 0x100
  values.update({
    "COUNTER": counter,
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping else 0,
    "aReqValue": accel_value,
    "aReqRaw": accel_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk_lower if enabled else 1,
    "JerkUpperLimit": 3.0,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
    # KOVA: the acceleration limit band is a longitudinal field too, not a camera field to keep: NEW_SIGNAL_2 (bits 168-169)
    # and NEW_SIGNAL_8 (bits 170-173) together are AccelLimitBandUpper in carrot (SCC_CONTROL 173|6@0+, 0.02 m/s^2).
    # While the camera's own cruise slows to its lower set speed it sends 63 (1.26) there, and with that copied the car
    # follows the camera, not our aReqValue (Ioniq 9 rlogs 2026-11-29, engaged camera cruise asking -0.7 m/s^2:
    # band 0 -> car on our request in 5,122 frames, on the camera in 12 (000007ab seg 12); band 63 -> ours 34 and 21,
    # camera 1,172 and 927 (000007ab seg 20, 000007b1 seg 19); after an accelerator raise of our set speed the car slowed
    # 64 -> 53 km/h in 5.5 s with our request 0 to +0.4). carrot-wip befd9965 create_acc_control_scc2 sends 0
    # ("1.26 = no acceleration"); upstream and sunnypilot build a fresh frame, also 0.
    "NEW_SIGNAL_2": 0,
    "NEW_SIGNAL_8": 0,
  })
  # KOVA kova_longsm4_1231: the stop form's fields (canfd_stop_form.py), None: nothing. KOVA: 정차 칸 꼴(없으면 그대로)
  values.update(stop_form_values(stop_form, enabled, gas_override, stopping, accel_raw))
  values.update(hold_frame_values(hold, jerk))
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CAN, left_blink, right_blink):
  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, values))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  values = {
    "BLINKER_CONTROL": blink,
  }
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, values))

  return ret


# KOVA kova_fcaicon_1229 (janpoo 12/29 10:08:44 글 1587276150751756449 '3. 콤마가 종방향제어를 한다면 경고 아이콘을 끄면되겠어',
# 10:14:20 글 1587277559333396552 '승인 A'): AEB_SETTING of ADRV_0x160 is DBC VAL 1 "off" (the AEB disabled icon, the orange FCA
# lamp on the cluster), 2 "warning only", 3 "active assist". The stock camera sends 3 (measured on the IONIQ 5 drives 12/28 a, b and
# 12/29); carcontroller passes it on every car of the non-HDA2, non-angle CAN-FD path - the camera SCC cars (kova_fcaicon_1229) and,
# since KOVA kova_fcaicon2_1229 (janpoo 12/29 12:11:38 글 1587307078060605683 '1. B', 13:33:43 글 1587327735221588102 '진행해'), the
# radar SCC cars too. The default 0x1 is the stock value, kept by HDA2.
# KOVA kova_fcaicon_1229·kova_fcaicon2_1229: 카메라 평소 값 3('active assist')을 비 HDA2·비 각도 CAN-FD 길의 모든 차(카메라 SCC·레이더
# SCC)에 넘김 — 기본값 1(꺼짐 표시)은 순정 그대로(HDA2).
AEB_SETTING_ACTIVE_ASSIST = 3  # KOVA kova_fcaicon_1229


def create_fca_warning_light(packer, CAN, frame, aeb_setting=0x1):  # KOVA kova_fcaicon_1229: aeb_setting, default = stock 0x1
  ret = []

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': aeb_setting,  # show AEB disabled icon  # KOVA kova_fcaicon_1229: was 0x1 (still the default)
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def create_adrv_messages(packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("ADRV_0x51", CAN.ACAN, values))

  ret.extend(create_fca_warning_light(packer, CAN, frame))

  if frame % 5 == 0:
    values = {
      'SET_ME_1C': 0x1c,
      'SET_ME_FF': 0xff,
      'SET_ME_TMP_F': 0xf,
      'SET_ME_TMP_F_2': 0xf,
    }
    ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    values = {
      'SET_ME_E1': 0xe1,
      'SET_ME_3A': 0x3a,
    }
    ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  if frame % 20 == 0:
    values = {
      'SET_ME_15': 0x15,
    }
    ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

  if frame % 100 == 0:
    values = {
      'SET_ME_22': 0x22,
      'SET_ME_41': 0x41,
    }
    ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret


def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc
