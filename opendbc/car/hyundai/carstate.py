from collections import deque
import copy
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.can_oplong_main import CanOplongMain, can_oplong_main_enabled  # KOVA kova_canmain2_1210
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_scc_moved import RadarSignalWatch, radar_scc_moved
from opendbc.car.hyundai.spas_blinker import SPAS1_ADDR, SPAS2_ADDR, STALK_ADDR, SpasStock, stalk_state
from opendbc.car.hyundai.stock_hda_road import lfa_frames
from opendbc.car.hyundai.stock_hda_road import step_judged  # KOVA kova_cardlight_1225: was stock_hda_sync driver_main_off_supported
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
# Blind-spot frames older than this are stale (carState.blindspotFresh false): LCA11 comes every 20 ms; 0x1BA every
# 50 ms on the IONIQ 9 camera bus (largest gap 62 ms in two 60 s drive segments, 2026-11-27).
BLINDSPOT_FRESH_NS = 500_000_000
AVH_LAMP_ACTIVE = 2  # ESP_STATUS AVH_LAMP: the stock AUTO HOLD holds (carrot CANFD_AVH_LAMP_ACTIVE)
CLUSTER_SAMPLE_RATE = 20  # frames
# KOVA: the stock camera's surrounding-vehicle cells (CCNC_0x162, camera bus, 20 Hz; flag CANFD_SIDE_CELLS) with the
# stock HDA state they depend on (CCNC_0x161 HDA_ICON). Read only. carState.sideCells.fresh: both frames arrived
# within SIDE_CELLS_FRESH_NS (4 frames). Status 1 is a vehicle in the cell (IONIQ 9 rlogs 2026-11-27/28).
SIDE_CELLS_FRESH_NS = 200_000_000
SIDE_CELL_DETECTED = 1
SIDE_CELL_SIGNALS = (  # carState.sideCells field, CCNC_0x162 status, distance, lateral
  ("leftFront", "LEAD_LEFT", "LEAD_LEFT_DISTANCE", "LEAD_LEFT_LATERAL"),
  ("rightFront", "LEAD_RIGHT", "LEAD_RIGHT_DISTANCE", "LEAD_RIGHT_LATERAL"),
  ("leftRear", "LEAD_LEFT_REAR_STATUS", "LEAD_LEFT_REAR_DISTANCE", "LEAD_LEFT_REAR_LATERAL"),
  ("rightRear", "LEAD_RIGHT_REAR_STATUS", "LEAD_RIGHT_REAR_DISTANCE", "LEAD_RIGHT_REAR_LATERAL"),
)
# KOVA: the car's navigation road class (NAV_0x4A3 LINK_CLASS, car bus, 5 Hz) with the cells. Comma rlogs 2026-11-29
# (000007aa~000007af, 108 segments, moving): with the camera MAIN and LFA on, the stock HDA icon was on in 91% of
# LINK_CLASS 1 frames and the rear cells matched the blind-spot monitor (99.6% / 98.7% of warning frames had the cell
# filled); on LINK_CLASS 0 / 2 / 5 the icon was off in 99.5% or more and the rear cells were empty in every frame, also
# with the blind-spot warning on (33,249 side frames).
SIDE_CELLS_NAV_FRESH_NS = 1_000_000_000
# KOVA kova_fcabeep_1230 (janpoo 12/30 18:08:22 '계기판에 전방 추돌 경보는 뜬것 같은데 경고음이 없었어', 21:24:43 'A'): on the IONIQ 9 only the stock
# front camera's collision warning is carState.stockFcw: CCNC_0x161 ALERTS_1 1 (WARNING_ONLY_CAR_CENTER), from the cluster frame the camera
# sends every 50 ms and this parser already reads (never part of CAN validity), fresh within 4 frames. IONIQ 9 rlogs 2026-12-28/29/30
# (23 segments): ALERTS_1 was not 0 only at 18:07:28.52~29.47 on 12/30, that warning (20 frames, SOUNDS_1 3 FAST BEEP with it).
# The braking values (EMERGENCY_BRAKING_*) leave stockAeb as it is. Every other car: stockFcw as before.
# KOVA: 아이오닉 9 만 — 차 앞 카메라 충돌 '경고만'(CCNC_0x161 ALERTS_1 1)을 stockFcw 로. 이미 읽는 장(CAN 유효성에 안 듦), 4장(0.2 s) 안 새것만.
STOCK_FCA_WARNING_ONLY_CAR_CENTER = 1
STOCK_FCA_FRESH_NS = 200_000_000
# KOVA: CAN-FD cluster speed. CRUISE_BUTTONS_ALT CLUSTER_SPEED is the integer km/h shown on the instrument cluster
# (IONIQ 9 rlogs 2026-11-27/28, ECAN every 20 ms: 3.0 km/h over the wheel speed at 70 km/h, 3.35 at 80-89, 3.6 at 90).
# It is trusted only after it matched the wheel speed while moving, and dropped (wheel speed again) when it is
# missing, stale, outside the plausible window, or the cluster is not in km/h.
CLUSTER_SPEED_FRESH_NS = 500_000_000
CLUSTER_SPEED_CONFIRM_FRAMES = 100
CLUSTER_SPEED_CONFIRM_KPH = 10.
CLUSTER_SPEED_MIN_DIFF_KPH = -3.
CLUSTER_SPEED_MAX_DIFF_KPH = 7.
CLUSTER_SPEED_MAX_DIFF_RATIO = 0.1
STANDSTILL_THRESHOLD = 12 * 0.03125

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0
    # KOVA steering.auto_blinker: the parking ECU's SPAS1 / SPAS2 (spas_blinker.py), on cars with CarParams.kovaFlags SPAS_BLINKER
    self.spas_stock = SpasStock()

    self.cruise_info = {}
    # KOVA: the driver turned the cruise MAIN off (driver_main_off_supported): cruise unavailable until the next MAIN press
    self.driver_main_off = False
    # KOVA kova_cardlight_1225: this step's stock HDA answers (stock_hda_road.step_judged, update_canfd) and how many steps made them;
    # the controller takes them only from a step it has not used yet (carcontroller.py). KOVA: 이 걸음 판정·걸음 수(컨트롤러가 읽음)
    self.kova_hda_judged = None
    self.kova_hda_step = 0
    # KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
    # the openpilot MAIN of openpilot longitudinal CAN with HYUNDAI_CAN_MAIN_STEER (can_oplong_main.py), made at the first frame
    # (card sets the flag after the interface is made). KOVA kova_canmain2_1210: openpilot 종방향 CAN MAIN 상태(첫 장에서 만듦).
    self.can_oplong_main = None
    self.can_oplong_main_checked = False
    self.lfa_alt = {}
    self.mdps = {}
    # KOVA kova_mdpsrel_1130: MDPS angle control fault (MDPS_ADAS_AciFltSig_Lv2) and state (MDPS_ADASAciActvSta_Lv2),
    # read by the angle controller to let go of the wheel (carcontroller.HyundaiAngleRelease)
    self.mdps_lv2_fault = 0
    self.mdps_lv2_state = 0
    self.ccnc_161 = {}
    self.lfahda_cam_mode = 0
    self.lfahda_cam_nanos = 0
    # KOVA kova_lfagreen3_1208: the camera LFAHDA_CLUSTER signals (the parser's dict, no copy), copied by the controller only with
    # ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN (hyundaicanfd.create_lfahda_cluster_copy). KOVA kova_lfagreen3_1208: 카메라 0x1E0 값(참조만).
    self.lfahda_cam = {}
    self.car_4b9_nanos = 0
    self.ccnc_161_nanos = 0
    self.lfa_stock = {}
    self.lfa_stock_nanos = 0
    self.nav_road = {}
    self.nav_road_nanos = 0

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE
    self.canfd_cluster_speed_frames = 0

    self.params = CarControllerParams(CP)
    # KOVA kova_sorentolongimpl_1207 (decision 2 A): the moved radar's SCC11 / FCA11 watch, with openpilot longitudinal only
    # KOVA kova_seltos_engage_1220: with the car, so the Seltos's moved path has it too. KOVA: 셀토스 옮김 길도 감시.
    self.radar_signal_watch = (RadarSignalWatch() if CP.openpilotLongitudinalControl and
                               radar_scc_moved(CP.flags, CP.carFingerprint) else None)
    # KOVA kova_fcabeep_1230: the stock camera collision warning as stockFcw on the IONIQ 9 only (STOCK_FCA_WARNING_ONLY_CAR_CENTER)
    self.stock_fca_warning_car = CP.carFingerprint == CAR.HYUNDAI_IONIQ_9

    # KOVA kova_cpu50_1202: the flags update() and update_canfd() test in every 100 Hz step are tested once and again only
    # when CP.flags changed (card never changes them after the interface is made; some tests do). An IntFlag & costs an
    # enum call, this is one integer compare.
    self.flags_seen = None
    self.read_flags()

  def read_flags(self):
    flags = self.CP.flags
    # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the KOVA flags are in CarParams.kovaFlags, read again
    # when either field changed. KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸 — 두 칸 중 하나라도 바뀌면 다시 읽음.
    kova = kova_flags(self.CP)
    if (flags, kova) == self.flags_seen:
      return
    self.flags_seen = (flags, kova)
    flags = int(flags)
    self.flag_canfd = bool(flags & HyundaiFlags.CANFD)
    self.flag_ev = bool(flags & HyundaiFlags.EV)
    self.flag_ev_or_hybrid = bool(flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID))
    self.flag_angle_steering = bool(kova & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.flag_has_bsm = bool(flags & HyundaiFlags.HAS_BSM)
    self.flag_canfd_camera_scc = bool(flags & HyundaiFlags.CANFD_CAMERA_SCC)
    self.flag_long_candidate = bool(kova & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE)
    self.flag_lka_steer_msg = bool(flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.flag_lka_steer_msg_alt = bool(flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT)
    self.flag_side_cells = bool(kova & HyundaiKovaFlags.CANFD_SIDE_CELLS)

  @staticmethod
  def blindspot_fresh(cp, msg: str, sig: str) -> bool:
    seen = cp.ts_nanos[msg][sig]
    return seen > 0 and 0 <= cp._last_update_nanos - seen <= BLINDSPOT_FRESH_NS

  @staticmethod
  def update_canfd_hold_state(cp, ret) -> None:
    """KOVA kova_hillhold_fix_1201 (angle steering cars): the car's own AUTO HOLD, its electric parking brake and rolling
    backward, for the standstill hold (kovapilot/longitudinal/standstill_hold.py) and the existing hold checks.

    Ioniq 9 rlogs 2026-11-30 (000007b5 segments 19/47/50~53/68, 000007ba segments 0~2):
    - ESP_STATUS AVH_LAMP is 2 only while the stock AUTO HOLD holds after a brake stop with openpilot not engaged (AVH_Sta 1);
      the hydraulic hold openpilot's StopReq makes while engaged also sets AVH_Sta 1/2, with AVH_LAMP 3 all along
      (carrot carstate.py update_canfd_auto_hold_interlock_state: only the active lamp is the stock AUTO HOLD),
    - TCS ESC_PrkBrkActvSta is 1 in P after ignition and turns 0 when the parking brake lets go in Drive
      (000007b5 segment 0 22.66 s, 000007ba segment 0 11.34 s), carrot uses the same signal,
    - WHEEL_SPEEDS MOVING_BACKWARD / MOVING_BACKWARD2 set while the car rolled back in Drive (000007ba segment 2).
    ESP_STATUS is not part of CAN validity; a frame older than BLINDSPOT_FRESH_NS reads as no AUTO HOLD."""
    esp = cp.vl["ESP_STATUS"]
    esp_fresh = CarState.blindspot_fresh(cp, "ESP_STATUS", "AVH_LAMP")
    ret.brakeHoldActive = bool(esp_fresh and esp["AVH_LAMP"] == AVH_LAMP_ACTIVE)
    ret.parkingBrake = cp.vl["TCS"]["ESC_PrkBrkActvSta"] == 1
    wheels = cp.vl["WHEEL_SPEEDS"]
    forward = wheels["MOVING_FORWARD"] or wheels["MOVING_FORWARD2"]
    ret.kovaRollingBackward = bool((wheels["MOVING_BACKWARD"] or wheels["MOVING_BACKWARD2"]) and not forward)

  @staticmethod
  def update_side_cells(cp_cam, ret, cp=None) -> None:
    """KOVA: carState.sideCells from CCNC_0x162 and CCNC_0x161 HDA_ICON on the camera bus (flag CANFD_SIDE_CELLS), with
    the car's navigation road class from NAV_0x4A3 on the car bus when it is parsed (angle steering)."""
    cells = ret.sideCells
    cells.available = True
    now = cp_cam._last_update_nanos
    seen = (cp_cam.ts_nanos["CCNC_0x161"]["COUNTER"], cp_cam.ts_nanos["CCNC_0x162"]["COUNTER"])
    cells.fresh = all(t > 0 and 0 <= now - t <= SIDE_CELLS_FRESH_NS for t in seen)
    if cp is not None and "NAV_0x4A3" in cp.vl:
      nav_seen = cp.ts_nanos["NAV_0x4A3"]["LINK_CLASS"]
      cells.navValid = nav_seen > 0 and 0 <= cp._last_update_nanos - nav_seen <= SIDE_CELLS_NAV_FRESH_NS
      cells.navLinkClass = int(cp.vl["NAV_0x4A3"]["LINK_CLASS"]) if cells.navValid else 0
    cells.hdaIcon = int(cp_cam.vl["CCNC_0x161"]["HDA_ICON"])
    frame = cp_cam.vl["CCNC_0x162"]
    for field, status, distance, lateral in SIDE_CELL_SIGNALS:
      cell = getattr(cells, field)
      cell.status = int(frame[status])
      cell.detected = cell.status == SIDE_CELL_DETECTED
      cell.distance = float(frame[distance])
      cell.lateral = float(frame[lateral])

  @staticmethod
  def stock_fca_warning(cp_cam) -> bool:
    """KOVA kova_fcabeep_1230: the stock camera's collision warning only (CCNC_0x161 ALERTS_1 STOCK_FCA_WARNING_ONLY_CAR_CENTER) from
    the frame this parser already reads; false when the parser has no CCNC_0x161 (it is never added here - reading vl would add it to
    the CAN checks) or the frame is older than STOCK_FCA_FRESH_NS."""
    if "CCNC_0x161" not in cp_cam.vl:
      return False
    seen = cp_cam.ts_nanos["CCNC_0x161"]["ALERTS_1"]
    if not (seen > 0 and 0 <= cp_cam._last_update_nanos - seen <= STOCK_FCA_FRESH_NS):
      return False
    return int(cp_cam.vl["CCNC_0x161"]["ALERTS_1"]) == STOCK_FCA_WARNING_ONLY_CAR_CENTER

  def canfd_cluster_speed(self, cp, ret) -> float:
    """KOVA: vEgoCluster on CAN-FD from CRUISE_BUTTONS_ALT CLUSTER_SPEED, else the wheel speed (as before)."""
    cluster_kph = cp.vl["CRUISE_BUTTONS_ALT"]["CLUSTER_SPEED"]
    seen = cp.ts_nanos["CRUISE_BUTTONS_ALT"]["CLUSTER_SPEED"]
    fresh = seen > 0 and 0 <= cp._last_update_nanos - seen <= CLUSTER_SPEED_FRESH_NS
    wheel_kph = ret.vEgoRaw * CV.MS_TO_KPH
    diff_kph = cluster_kph - wheel_kph
    plausible = CLUSTER_SPEED_MIN_DIFF_KPH <= diff_kph <= max(CLUSTER_SPEED_MAX_DIFF_KPH, CLUSTER_SPEED_MAX_DIFF_RATIO * wheel_kph)
    if not (self.is_metric and fresh and plausible):
      self.canfd_cluster_speed_frames = 0
    elif wheel_kph >= CLUSTER_SPEED_CONFIRM_KPH:
      self.canfd_cluster_speed_frames = min(self.canfd_cluster_speed_frames + 1, CLUSTER_SPEED_CONFIRM_FRAMES)
    if self.canfd_cluster_speed_frames >= CLUSTER_SPEED_CONFIRM_FRAMES:
      return cluster_kph * CV.KPH_TO_MS
    return ret.vEgo

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.read_flags()
    if self.flag_canfd:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED
    # KOVA kova_sorentolongimpl_1207 (janpoo 12/07 14:04:50 decision 2 A, radar_scc_moved.py): on a moved-radar car with
    # openpilot longitudinal, SCC11 or FCA11 on bus 2 gone for more than 0.5 s is a cruise fault: openpilot longitudinal ends
    # with a warning. KOVA: 옮긴 레이더의 SCC11·FCA11이 0.5초 넘게 없으면 크루즈 고장(종방향 내려놓고 경고).
    if self.radar_signal_watch is not None and self.radar_signal_watch.lost(cp_cam):
      ret.accFaulted = True

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0
      ret.blindspotFresh = self.blindspot_fresh(cp, "LCA11", "CF_Lca_IndLeft")

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    # KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
    # on openpilot longitudinal CAN with HYUNDAI_CAN_MAIN_STEER cruiseState.available is the openpilot MAIN (a driver MAIN press
    # toggles it, the settings start it and turn it on again in Park); TCS13 ACCEnable stays accFaulted. Without the flag: as before.
    # KOVA kova_canmain2_1210: openpilot 종방향 CAN(비트 32) cruiseState.available = MAIN 상태, ACCEnable 은 accFaulted 그대로.
    if not self.can_oplong_main_checked:
      self.can_oplong_main_checked = True
      if can_oplong_main_enabled(self.CP):
        self.can_oplong_main = CanOplongMain(self.CP)
    if self.can_oplong_main is not None:
      ret.cruiseState.available = self.can_oplong_main.update(ret)

    return ret

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.read_flags()
    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.flag_ev_or_hybrid:
      pedal = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"]
      ret.gasPressed = pedal > 1e-5
      # KOVA kova_holdrel_1202: the pedal depth for the standstill hold release (kovapilot standstill_hold.py, janpoo 12/02
      # 14:40 decision 1 B). EV only: ACCELERATOR (0x35) ACCELERATOR_PEDAL byte 5, 0..255 = 0..100 % (Ioniq 9 rlogs 12/02).
      # Hybrid ACCELERATOR_ALT is not measured: kovaGasDepth stays 0 there (the hold then waits its full time).
      if self.flag_ev:
        ret.kovaGasDepth = float(pedal) / 255.0
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
    ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD

    ret.vEgoCluster = self.canfd_cluster_speed(cp, ret)

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]
    ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    if self.flag_angle_steering:
      # LFA_ALT is consumed by MDPS, and panda safety validates against the
      # same compensated MDPS angle. Keep controller and safety in one domain.
      ret.steeringAngleDeg = cp.vl["MDPS"]["MDPS_EstStrAnglVal"]
    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0
    if self.flag_angle_steering:
      self.update_canfd_hold_state(cp, ret)

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    left_blinker_sig, right_blinker_sig = "LEFT_LAMP", "RIGHT_LAMP"
    if self.CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN:
      left_blinker_sig, right_blinker_sig = "LEFT_LAMP_ALT", "RIGHT_LAMP_ALT"
    blinkers = cp.vl["BLINKERS"]
    left_lamp, right_lamp = blinkers[left_blinker_sig], blinkers[right_blinker_sig]
    if blinkers["USE_ALT_LAMP"]:
      # IONIQ 9: USE_ALT_LAMP is 1 and only the ALT lamps flash (2026-11-27 drive, LEFT/RIGHT_LAMP stay 0)
      left_lamp, right_lamp = left_lamp or blinkers["LEFT_LAMP_ALT"], right_lamp or blinkers["RIGHT_LAMP_ALT"]
    elif self.CP.carFingerprint == CAR.KIA_EV9:
      # KOVA kova_ev9impl_1205 (decision 5A): on the EV9 only, LAMP or LAMP_ALT even when USE_ALT_LAMP is 0, as carrot reads
      # every car (66a728ae carstate.py:2384; sunnypilot's EV9 branch reads the ALT lamps). No EV9 drive has been seen.
      # KOVA: EV9에서만 USE_ALT_LAMP가 0이어도 LAMP 또는 LAMP_ALT로 읽는다(carrot 방식). 다른 차는 그대로.
      left_lamp, right_lamp = left_lamp or blinkers["LEFT_LAMP_ALT"], right_lamp or blinkers["RIGHT_LAMP_ALT"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, left_lamp, right_lamp)
    if kova_flags(self.CP) & HyundaiKovaFlags.SPAS_BLINKER:
      # KOVA: the driver's stalk (driver priority over the turn signal openpilot lights) and the stock SPAS frames
      ret.leftBlinkerStalk, ret.rightBlinkerStalk, ret.blinkerStalkFresh = stalk_state(cp)
      self.spas_stock.update(cp)
    if self.flag_has_bsm:
      # 0x1BA is on the ECAN behind some harnesses and only on the camera bus behind others (IONIQ 9 camera-SCC
      # harness: bus 2 every 50 ms, the ECAN only carries the comma's own copy). Read whichever bus has it newest.
      bsm_cp = cp if cp.ts_nanos["ADAS_CMD_50_50ms"]["BCW_LtIndSta"] >= cp_cam.ts_nanos["ADAS_CMD_50_50ms"]["BCW_LtIndSta"] else cp_cam
      ret.leftBlindspot = bool(bsm_cp.vl["ADAS_CMD_50_50ms"]["BCW_LtIndSta"])
      ret.rightBlindspot = bool(bsm_cp.vl["ADAS_CMD_50_50ms"]["BCW_RtIndSta"])
      ret.blindspotFresh = self.blindspot_fresh(bsm_cp, "ADAS_CMD_50_50ms", "BCW_LtIndSta")

    # Preserve the full stock camera SCC frame before openpilot replaces it.
    # The capability-qualified ADAS-harness path uses this as a template so
    # non-actuation and warning/fault fields survive byte-for-byte.
    cp_cruise_info = cp_cam if self.flag_canfd_camera_scc else cp
    if self.flag_long_candidate:
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])

    # The car's own cruise gap level (1 = closest, 0 = stock SCC off). Read only where this SCC_CONTROL frame is
    # already parsed above, so CAN validity is unchanged. CAN-FD camera SCC, rlog 0000079c segment 49 (2026-11-27):
    # every gap button press stepped the camera SCC_CONTROL DISTANCE_SETTING 4 -> 3 -> 2 -> 1 -> 4, also while
    # openpilot longitudinal was engaged, and CCNC_0x161 DISTANCE (the cluster) followed it.
    if self.flag_long_candidate or not self.CP.openpilotLongitudinalControl:
      ret.pcmCruiseGap = int(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"])

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.flag_ev:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
    self.main_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"])
    self.lda_button = cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"]
    self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if self.flag_lka_steer_msg:
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.flag_lka_steer_msg_alt
                                          else cp_cam.vl["CAM_0x2a4"])
    if self.flag_angle_steering:
      self.lfa_alt = copy.copy(cp_cam.vl["LFA_ALT"])
      self.mdps = copy.copy(cp.vl["MDPS"])
      self.mdps_lv2_fault = int(self.mdps["MDPS_ADAS_AciFltSig_Lv2"])
      self.mdps_lv2_state = int(self.mdps["MDPS_ADASAciActvSta_Lv2"])
      self.ccnc_161 = copy.copy(cp_cam.vl["CCNC_0x161"])
      self.ccnc_161_nanos = cp_cam.ts_nanos["CCNC_0x161"]["COUNTER"]
      # KOVA: stock camera LFA (hands-off warning) and the car's navigation road info, copied (stock_hda_road.py)
      self.lfa_stock = copy.copy(cp_cam.vl["LFA"])
      self.lfa_stock_frames = lfa_frames(cp_cam.vl_all["LFA"], cp_cam.vl["LFA"])
      self.lfa_stock_nanos = cp_cam.ts_nanos["LFA"]["COUNTER"]
      self.nav_road = copy.copy(cp.vl["NAV_0x4A3"])
      self.nav_road_nanos = cp.ts_nanos["NAV_0x4A3"]["LINK_CLASS"]
      # KOVA kova_hdasync_1201: the camera HDA_CntrlModSta (LFAHDA_CLUSTER bits 30-31, NEW_SIGNAL_2 + 2 * HDA_ICON here) and
      # the car's own 0x4B9, for the 0x4B9 wake up frames (stock_hda_sync.py camera_4b9)
      lfahda = cp_cam.vl["LFAHDA_CLUSTER"]
      self.lfahda_cam = lfahda  # KOVA kova_lfagreen3_1208 (reference only)
      self.lfahda_cam_mode = int(lfahda["NEW_SIGNAL_2"]) + 2 * int(lfahda["HDA_ICON"])
      self.lfahda_cam_nanos = cp_cam.ts_nanos["LFAHDA_CLUSTER"]["COUNTER"]
      self.car_4b9_nanos = cp.ts_nanos["NEW_MSG_4B9"]["BYTE_1"]

    if self.flag_side_cells:
      self.update_side_cells(cp_cam, ret, cp)
    if self.stock_fca_warning_car:  # KOVA kova_fcabeep_1230: IONIQ 9 only - the stock camera collision warning (stock_fca_warning)
      ret.stockFcw = self.stock_fca_warning(cp_cam)

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas})]

    ret.blockPcmEnable = not self.recent_button_interaction()

    # KOVA: with openpilot longitudinal the driver MAIN press does not end openpilot cruise by itself (TCS ACCEnable stays 0),
    # so the stock camera MAIN went off while openpilot kept driving and pedal resume and the MAIN sync turned it on again
    # (IONIQ 9 rlog 000007ab 2026-11-29: 9 driver MAIN presses turned the camera MAIN off with openpilot engaged, none
    # disengaged it; after one a brake and pedal resume engaged again and the camera MAIN was pressed on 1.5 s later).
    # A driver MAIN press turns the openpilot cruise MAIN off: cruise is unavailable (openpilot disengages, pedal resume and
    # the automatic cruise wait, the cluster hides the cruise icons) until the driver presses MAIN again, which turns it on
    # (vault 10-Rules/FEATURE_DEFINITIONS.md: the driver MAIN off always wins). The openpilot MAIN toggles whatever the
    # camera MAIN shows, like carrot (carstate.py _update_canfd_main_enabled: main_enabled = not main_enabled, carrot-wip
    # befd9965) and sunnypilot (LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE main_cruise_enabled): the cluster draws the openpilot MAIN
    # (gray icons while it is on and cruise is not engaged, janpoo 11/29 22:06), so a press with the camera MAIN still off
    # (after ignition) also turns it off; before, that press kept openpilot cruise available while the cluster showed nothing.
    # KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): the stock HDA answers of this step, once (step_judged: the same values as
    # driver_main_off_supported, stock_hda_road_enabled and stock_hands_off_clear_enabled); the controller of this step takes them from here.
    # KOVA kova_cardlight_1225: 이 걸음 판정 셋을 한 번(같은 값) — 이 걸음 컨트롤러도 이 값.
    self.kova_hda_judged = step_judged(self.CP)
    self.kova_hda_step += 1
    if self.kova_hda_judged.sync_supported:  # driver_main_off_supported(self.CP)
      if any(be.type == ButtonType.mainCruise and be.pressed for be in ret.buttonEvents):
        self.driver_main_off = not self.driver_main_off
      if self.driver_main_off:
        ret.cruiseState.available = False
    else:
      self.driver_main_off = False

    return ret

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    if CP.flags & HyundaiFlags.HAS_BSM:
      # This frame is bursty on the observed HDA2 topology. Decode blind-spot
      # state without making the entire powertrain parser invalid while quiet.
      msgs.append(("ADAS_CMD_50_50ms", math.nan))
    if kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
      # KOVA: navigation road info, copied towards the camera (stock_hda_road.py). Never part of CAN validity.
      msgs.append(("NAV_0x4A3", math.nan))
      # KOVA kova_hillhold_fix_1201: the stock AUTO HOLD state (update_canfd_hold_state). Never part of CAN validity.
      msgs.append(("ESP_STATUS", math.nan))
      # KOVA kova_hdasync_1201: the car's own 0x4B9 bursts (stock_hda_sync.py camera_4b9). Never part of CAN validity.
      msgs.append(("NEW_MSG_4B9", math.nan))
    if kova_flags(CP) & HyundaiKovaFlags.SPAS_BLINKER:
      # KOVA steering.auto_blinker: the parking ECU's SPAS frames and the driver's stalk, read only. Never part of CAN validity.
      msgs += [("SPAS1", math.nan), ("SPAS2", math.nan), ("BLINKER_STALKS", math.nan)]
    cam_msgs = []
    if CP.flags & HyundaiFlags.HAS_BSM:
      cam_msgs.append(("ADAS_CMD_50_50ms", math.nan))
    if kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
      cam_msgs.append(("LFA_ALT", 100))
      # Stock cluster frame, copied while openpilot steers. Never part of CAN validity.
      cam_msgs.append(("CCNC_0x161", math.nan))
      # KOVA: stock LFA frame, copied without the hands-off warning while openpilot steers. Never part of CAN validity.
      cam_msgs.append(("LFA", math.nan))
      # KOVA kova_hdasync_1201: the camera HDA state (HDA_CntrlModSta), read only. Never part of CAN validity.
      cam_msgs.append(("LFAHDA_CLUSTER", math.nan))
    if kova_flags(CP) & HyundaiKovaFlags.CANFD_SIDE_CELLS:
      # Stock surrounding-vehicle cells and the HDA state, read only. Never part of CAN validity.
      if not kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
        cam_msgs.append(("CCNC_0x161", math.nan))
      cam_msgs.append(("CCNC_0x162", math.nan))
    if kova_flags(CP) & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE:
      # The replacement SCC_CONTROL is built from the live stock camera frame.
      # Make loss of that template invalidate CAN instead of silently emitting
      # a zero-filled longitudinal command.
      cam_msgs.append(("SCC_CONTROL", 50))
    parsers = {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_msgs, CanBus(CP).CAM),
    }
    if kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
      # A counter gap in this display frame must not invalidate the camera bus either. Checksum failures still
      # keep a corrupt frame from being copied.
      parsers[Bus.cam].message_states[0x161].ignore_counter = True
      parsers[Bus.cam].message_states[0x12A].ignore_counter = True
      parsers[Bus.cam].message_states[0x1E0].ignore_counter = True
    if kova_flags(CP) & HyundaiKovaFlags.CANFD_SIDE_CELLS:
      # A counter gap in these read only frames must not invalidate the camera bus. Checksum failures still drop the frame.
      for addr in (0x161, 0x162):
        parsers[Bus.cam].message_states[addr].ignore_counter = True
    if kova_flags(CP) & HyundaiKovaFlags.SPAS_BLINKER:
      # A counter gap in these read only frames must not invalidate the car bus. Checksum failures still drop the frame.
      for addr in (SPAS1_ADDR, SPAS2_ADDR, STALK_ADDR):
        parsers[Bus.pt].message_states[addr].ignore_counter = True
    return parsers

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
