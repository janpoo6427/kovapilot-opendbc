import math
import numpy as np
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car import rate_limit  # KOVA kova_curvefix_1223: the step of apply_hyundai_angle_step_limits_vm
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import (AngleSteeringLimitsVM, apply_driver_steer_torque_limits, apply_std_steer_angle_limits,
                                 get_max_angle_delta_vm, common_fault_avoidance, MAX_LATERAL_ACCEL, MAX_LATERAL_JERK)
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.spas_blinker import create_spas_blinker_messages, spas_blinker_enabled, turn_signal_request
from opendbc.car.hyundai.spas_blinker import (ADRV_CAM_FRESH_NS, BLINKER_OFF, adrv_blinker_hold_enabled,  # KOVA kova_adrvhold2_1209
                                              adrv_hold_request, create_adrv_hold_copy)
from opendbc.car.hyundai.standstill_hold import StandstillHold, slope_accel
from opendbc.car.hyundai.stock_auto_cruise import StockAutoCruise, stock_auto_cruise_enabled
from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH as AUTO_CRUISE_NO_LEAD_KPH  # KOVA kova_lowspeedlead_1220
from opendbc.car.hyundai.can_main_steer import (CanStockAutoCruise, can_auto_main_enabled, can_main_steer_enabled,  # KOVA kova_canmain_1209
                                               create_clu11_press)
from opendbc.car.hyundai.can_oplong_main import can_oplong_main_enabled  # KOVA kova_canmain2_1210
from opendbc.car.hyundai.stock_hda_sync import (IDLE, StockHdaSync, camera_4b9, create_button_copy, create_stock_hda_button,
                                                next_button_counter, stock_hda_sync_enabled)
from opendbc.car.hyundai.stock_hda_sync import ADRV_1EA_ADDR, ADRV_1EA_LEN  # KOVA kova_stockinfo_1209: the camera 0x1EA for the restart
from opendbc.car.hyundai.stock_hda_road import (LFA_HANDS_OFF_MAX_AGE_NS, LfaHandsOffHold, create_lfa_hands_off_cleared,
                                                create_nav_road_highway, lfa_hands_off, new_frame,
                                                step_judged)  # KOVA kova_cardlight_1225: was the two *_enabled
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import KovaFlags, kova_flags
from opendbc.car.hyundai.kova_steer_limit import raised_torque_limits, torque_limit  # KOVA kova_latdelay_1219
from opendbc.car.hyundai.kova_steer_limit import low_allowance_params, low_allowance_torque  # KOVA kova_sorfixa_1230
from opendbc.car.hyundai.radar_scc_moved import radar_scc_moved  # KOVA kova_sorfixa_1230: the real lead in SCC11
from opendbc.car.hyundai.canfd_stop_form import StopForm, stop_form_enabled  # KOVA kova_longsm4_1231: the CAN-FD SCC stop form
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.vehicle_model import VehicleModel

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState


# KOVA kova_cpu50_1202: np.clip and np.interp on one number cost several microseconds each (array conversion), and card calls
# them about 16 times in every 100 Hz step in this file. These two give the same float as float(np.clip(...)) and float(np.interp(...)):
# a value strictly inside, below or above the limits (clip) and a value below the first or from the last breakpoint on
# (interp, xp increasing) are answered here, everything else (equal to a limit, NaN, crossed limits, between breakpoints)
# still goes through numpy.
def clip_one(x, lo, hi) -> float:
  if lo < x < hi:
    return float(x)
  if x < lo < hi:
    return float(lo)
  if lo < hi < x:
    return float(hi)
  return float(np.clip(x, lo, hi))


def interp_one(x, xp, fp) -> float:
  if x < xp[0]:
    return float(fp[0])
  if x >= xp[-1]:
    return float(fp[-1])
  return float(np.interp(x, xp, fp))

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# On some HKG CAN and CAN FD non-CANFD_ALT_BUTTONS, the cancel button (CF_Clu_CruiseSwState / CRUISE_BUTTONS = 4) is
# a pause/resume toggle, not a dedicated cancel. Firing it mid-brake inadvertently can cause a re-enable attempt
# and triggers the "SCC Conditions Not Met" alert. Delaying the button send lets factory SCC disengage
# naturally on brake press. We send ~100 ms later if it fails to do so, or if we want to cancel for another reason.
CANCEL_BUTTON_DELAY_FRAMES = 10
# Active angle control holds the command at the 175 degree command limit instead of releasing.
ANGLE_ACTIVE_COMMAND_MAX = CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
ANGLE_MAX_MEASURED_ERROR = 8.0
# When the wheel is handed over to the driver (get_hyundai_angle_handover 1), the command follows the measured angle this
# closely instead, about the tracking error without the driver (79f-54, 57, 58, 85, 86, 87 rlog, active frames without
# steeringPressed: 99th percentile 0.9 to 2.6 degrees). Angle control also starts again from this close to the wheel.
ANGLE_DRIVER_MEASURED_ERROR = 2.0
# KOVA kova_sharpturn_1202 (janpoo 12/02 07:04 "진짜 급한 굽은길도 콤마가 돌 수 있었으면해"): the MDPS turns the wheel about
# 10 deg/s per degree the command leads it, at any gain (000007ca, 000007c8, 000007c4 and 000007c2, 000007c3 rlog, steering
# without driver torque: 2 to 3 degrees 19 to 24 deg/s, 5 to 6 degrees 45 to 55, 7 to 8 degrees 71 to 73), so this lead caps
# how fast openpilot can turn the wheel. Up to 30 km/h the command may lead by 9 degrees, back to 8 from 50 km/h. Panda
# allows 10 (hyundai_canfd.h, the measured error check against its last 6 MDPS angle samples), 1 degree is left over.
ANGLE_LOW_SPEED_MEASURED_ERROR = 9.0
ANGLE_MEASURED_ERROR_BP = (30.0 * CV.KPH_TO_MS, 50.0 * CV.KPH_TO_MS)
ANGLE_MEASURED_ERROR_EPS = 1e-6  # deg, see apply_hyundai_angle_limits
# KOVA kova_sharpturn_1202: the driver torque signal jumps by 100 to 300 from one frame to the next while openpilot turns the
# wheel, without the driver holding it (000007ca 05:49:31 to 05:49:33.8, 27 km/h, no steeringPressed: 38 sign changes in
# 2.9 s, 90th percentile 219). Each jump narrowed the measured error at once to 2 to 4 degrees and lowered the gain, so the
# wheel turned at 18 deg/s, the command 28 degrees ahead and 'turn exceeds limit' showed. The handover (gain and measured
# error) follows the driver torque through this low pass filter; a real grip lasts longer (0.12 to 0.69 s from 50 torque to
# steeringPressed in 000007c2/000007c3). HyundaiAngleRelease and steeringPressed still use the raw torque.
ANGLE_HANDOVER_TORQUE_RC = 0.08  # s
# Vehicle model values of panda HYUNDAI_CANFD_ANGLE_PARAMS (safety/modes/hyundai_canfd.h), used by panda for every
# CAN-FD angle steering car, and a margin under its lateral accel limit for a late wheel speed sample.
# Only frames past these limits change; the controller limits above stay as they are.
ANGLE_SAFETY_SLIP_FACTOR = -0.0005358728290930592
ANGLE_SAFETY_STEER_RATIO = 16.02
ANGLE_SAFETY_WHEELBASE = 3.13
ANGLE_SAFETY_MARGIN = 0.5  # deg
# Only a driver who turns the wheel past the command limit plus the measured error ends active control.
ANGLE_ACTIVE_MEASURED_MAX = ANGLE_ACTIVE_COMMAND_MAX + ANGLE_MAX_MEASURED_ERROR
ANGLE_ENGAGE_GRACE_FRAMES = 50
# KOVA kova_mdpsrel_1130 (janpoo 11/30 22:12 "1.A 2.A"): openpilot lets go of the wheel before and when the MDPS faults.
# IONIQ 9 drive 7ba segment 2: the driver turned the wheel at 384 deg/s (5.0 km/h, driver torque 438) and at 324 deg/s
# (18.9 km/h, 390) while openpilot held it, the MDPS reported an external fault (ADAS_AciFltSig_Lv2 = 2) and the camera
# showed the ADAS check message, 0.2 s and 4.9 s; the fault cleared 0.12 s after openpilot let go.
# kova_mdpsrel3_1130 (janpoo 11/30 23:24 "as long as no fault comes"): thresholds from the replay of that segment.
# The wheel passed 150 deg/s 0.33 s (5.1 km/h, torque 382) and 0.22 s (18.1 km/h, 366) before the two faults, 200 deg/s
# only 0.28 s and 0.17 s before. Up to 367 driver torque below 64 deg/s (144.8 to 153 s, 3.0 to 10.2 km/h) gave no fault
# and stays held. The first fault came at 4.9 to 5.4 km/h in the second before it, so the range starts at 0; it ends at
# 25 km/h, 6 km/h above the second one.
ANGLE_RELEASE_SPEED_RANGE = (0.0, 25.0 * CV.KPH_TO_MS)
ANGLE_RELEASE_RATE = 150.0  # deg/s
ANGLE_RELEASE_TORQUE = 250.0  # driver torque (MDPS_StrTqSnsrVal)
# the fast turn ends once the wheel is slower and the hands are lighter than these
ANGLE_RELEASE_END_RATE = 50.0  # deg/s
ANGLE_RELEASE_END_TORQUE = 100.0
# MDPS_ADASAciActvSta_Lv2 2 "ACTIVE", MDPS_ADAS_AciFltSig_Lv2 bit 1 "Fault Except MDPS" (values 2, 3, 6, 7)
MDPS_LV2_ACTIVE = 2
MDPS_LV2_EXTERNAL_FAULT_BIT = 0x2
# KOVA kova_mdpsrel_1130 (janpoo 11/30 22:14 "B"): an external-only fault that began while openpilot steered reaches the
# camera as no fault this many frames at most; panda allows 0.5 s (HYUNDAI_CANFD_EXT_FAULT_HIDE_US), the host stops
# earlier so a late host frame is not blocked.
CAMERA_MDPS_FAULT_HIDE_FRAMES = 45
# Torque reduction gain recovery: floor to ceiling in 0.5 s, slower when the driver steers again soon
# KOVA kova_handover_1201: fast enough to follow the driver's grip, 0.75 (low speed ceiling to floor) in 0.3 s; in
# 000007c2 and 000007c3 the driver torque took 0.12 to 0.69 s (10th to 90th percentile) from 50 to steeringPressed
ANGLE_GAIN_DOWN_RATE = 0.025  # per frame
ANGLE_GAIN_RECOVERY_TIME = 0.5  # s
ANGLE_GAIN_REPEAT_RECOVERY_TIME = (ANGLE_GAIN_RECOVERY_TIME, 1.0, 2.0, 3.0)  # s, by number of quick repeated interventions
ANGLE_GAIN_INTERVENTION_FRAMES = 30  # steeringPressed this long counts as an intervention
ANGLE_GAIN_REPEAT_WINDOW_FRAMES = 500  # an intervention within 5 s of a full recovery is a repeat
ANGLE_GAIN_STEP = 0.004  # ADAS_ACIAnglTqRedcGainVal CAN resolution
# KOVA kova_handover_1201 (janpoo 12/01 21:31 "핸들을 잡을 때 운전자와 콤마와의 힘싸움을 하는 것 같아 ... 그 전환을 자연스럽게"):
# how much of the wheel goes to the driver, one smooth curve of the driver torque from HANDOVER_TORQUE_START to the end torque
# at this speed. 000007c2 and 000007c3 (IONIQ 9, 121 grips while openpilot steered): with 125 to 250 driver torque at 0 to
# 20 km/h, below steeringPressed, the old curve still sent gain 0.40 to 0.53 and allowed 8 degrees from the wheel, so the
# command stayed up to 6.2 to 6.9 degrees (90th percentile) from where the driver held it.
ANGLE_HANDOVER_TORQUE_START = 40.0
ANGLE_HANDOVER_TORQUE_END_BP = (2.0, 22.0)  # m/s
ANGLE_HANDOVER_TORQUE_END_V = (220.0, 420.0)
ANGLE_FILTER_RC_BP = (5.0, 10.0, 20.0)
ANGLE_FILTER_RC_V = (0.2, 0.1, 0.0)
# A CCNC_0x161 copy is made only of a stock frame read at most this long ago. kova_txfix_1202 (janpoo 12/02 05:16, plan C): panda
# keeps the newest copy and puts its cluster bits into every stock frame it forwards while the copy is less than 150 ms old
# (hyundai_canfd.h HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US), so a late copy is still used; the same 150 ms here. Before, 20 ms: a copy
# had to reach panda before the next stock frame, and in rlog 000007c8 222 stock frames got no copy (copy delay median 13.3 ms,
# 99% 21.0 ms) and the stock frame without our icons went to the cluster.
CCNC_COPY_MAX_AGE_NS = 150_000_000
CCNC_SET_SPEED_UNSET = 255
# KOVA: the set speed shown gray while ready before any set speed, in either unit (janpoo 11/30 07:05 "0으로 해줘";
# kova_standby_1130 showed the openpilot initial set speed 40 km/h, 25 mph)
CCNC_READY_SET_SPEED = 0


class HyundaiCanFDAngleParams:
  STEER_STEP = 1
  ANGLE_LIMITS = AngleSteeringLimitsVM(ANGLE_ACTIVE_COMMAND_MAX, MAX_ANGLE_RATE=1.2)


def hyundai_angle_lateral_authorized(lat_active, openpilot_longitudinal, cruise_enabled, always_on_lateral):
  # With stock longitudinal, panda safety allows lateral control with stock cruise engaged, or with
  # always-on lateral (ALT_EXP_ALWAYS_ON_LATERAL) after a driver engagement.
  return lat_active and (openpilot_longitudinal or cruise_enabled or always_on_lateral)


def update_hyundai_angle_engage(lateral_authorized, engage_frames):
  engage_frames = min(engage_frames + 1, ANGLE_ENGAGE_GRACE_FRAMES) if lateral_authorized else 0
  return engage_frames >= ANGLE_ENGAGE_GRACE_FRAMES, engage_frames


class HyundaiAngleRelease:
  """One state for letting go of the wheel. openpilot lets go while any of these holds:
  - the driver turns the wheel fast and hard at low speed (ANGLE_RELEASE_SPEED_RANGE, faster than ANGLE_RELEASE_RATE with
    more driver torque than ANGLE_RELEASE_TORQUE); the turn lasts until the wheel is slower than ANGLE_RELEASE_END_RATE
    with less driver torque than ANGLE_RELEASE_END_TORQUE, at any speed,
  - the MDPS reports an external fault (MDPS_LV2_EXTERNAL_FAULT_BIT),
  - the MDPS stops accepting the commands (its Lv2 state leaves ACTIVE) while openpilot steers.
  It holds again through the engage grace (ANGLE_ENGAGE_GRACE_FRAMES, 0.5 s) after none is left, also with always-on
  lateral. The driver torque alone still only lowers the torque ceiling.
  hide_fault: an external-only fault (2) that began while openpilot steered goes to the camera as no fault for its first
  CAMERA_MDPS_FAULT_HIDE_FRAMES, and unchanged after that."""

  def __init__(self):
    self.driver_turn = False
    self.mdps_accepted = False
    self.fault_frames = 0
    self.fault_hideable = False
    self.hide_fault = False
    self.release = False

  def update(self, v_ego, steering_rate, steering_torque, mdps_fault, mdps_state, steering):
    """steering: openpilot held the wheel in the last frame. Returns whether to let go in this frame."""
    fast_turn = abs(steering_rate) > ANGLE_RELEASE_RATE and abs(steering_torque) > ANGLE_RELEASE_TORQUE
    if fast_turn and ANGLE_RELEASE_SPEED_RANGE[0] <= v_ego <= ANGLE_RELEASE_SPEED_RANGE[1]:
      self.driver_turn = True
    elif abs(steering_rate) < ANGLE_RELEASE_END_RATE and abs(steering_torque) < ANGLE_RELEASE_END_TORQUE:
      self.driver_turn = False

    mdps_dropped = steering and self.mdps_accepted and mdps_state != MDPS_LV2_ACTIVE
    self.mdps_accepted = steering and mdps_state == MDPS_LV2_ACTIVE

    if mdps_fault == hyundaicanfd.MDPS_LV2_EXTERNAL_FAULT:
      if self.fault_frames == 0:
        self.fault_hideable = steering
      self.fault_frames += 1
    else:
      self.fault_frames = 0
      self.fault_hideable = False
    self.hide_fault = self.fault_hideable and self.fault_frames <= CAMERA_MDPS_FAULT_HIDE_FRAMES

    self.release = self.driver_turn or bool(mdps_fault & MDPS_LV2_EXTERNAL_FAULT_BIT) or mdps_dropped
    return self.release

  def next_hide_fault(self, mdps_fault, steering, fault_frames, fault_hideable):
    """hide_fault that update() gives for the next MDPS frame, without changing this state (camera MDPS mirror sent
    as soon as the frame arrives, CameraMdpsMirror). Returns (hide_fault, fault_frames, fault_hideable) after it."""
    if mdps_fault == hyundaicanfd.MDPS_LV2_EXTERNAL_FAULT:
      if fault_frames == 0:
        fault_hideable = steering
      fault_frames += 1
    else:
      fault_frames = 0
      fault_hideable = False
    return fault_hideable and fault_frames <= CAMERA_MDPS_FAULT_HIDE_FRAMES, fault_frames, fault_hideable


# KOVA kova_clusflash_1201 (janpoo 12/01 18:35 "the cluster warning flashes while driving"): the camera MDPS mirror (0xEA to the
# camera, create_angle_camera_mdps) goes out as soon as card receives the stock MDPS frame, before the rest of the step.
# panda passes a mirror only while it matches the newest or the one before stock MDPS frame (safety hyundai_canfd.h,
# unchanged). Built at the end of the step it was often two stock frames late: IONIQ 9 drive 000007c4 18:18-18:35 (segments
# 0-16) rejected 14 % of all mirrors, up to 47 of 50 in 0.5 s. In segments 7, 8 and 11-16 none of 1,469 mirrors was rejected
# when card took less than 4 ms from the CAN packet with the stock frame to sendcan, 80 % of 4,486 at 15 ms or more. The
# camera then showed its 'check driver assistance / forward-side safety / lane change assist' faults (CCNC_0x162 FAULT_DAS,
# FCA, LCA) 14 times, 0.05 to 0.1 s each (never with fewer than 20 of 50 rejected in 0.5 s). One mirror per stock MDPS
# frame, oldest first, with the camera LFA request of the same CAN packet (or the last one) and the short external fault
# hidden like update() does (HyundaiAngleRelease). Contents, counter and checksum are made exactly as before.
# KOVA kova_clusflash_1201: 카메라 쪽 MDPS 사본(0xEA)을 card가 차 MDPS 프레임을 받은 바로 뒤, 한 걸음의 나머지 일 전에 보낸다.
# 판다는 차 MDPS 최신·바로 앞 프레임과 같은 사본만 내보낸다(안전 코드 그대로). 걸음 끝에 만들면 자주 두 프레임 늦어 거절되고,
# 0.5초에 절반 넘게 빠지면 카메라가 '운전자 보조 시스템 점검' 등을 계기판에 짧게 띄웠다(7c4 14번).
class CameraMdpsMirror:
  def __init__(self, dbc_name, CAN):
    from opendbc.can import CANParser
    self.mdps_parser = CANParser(dbc_name, [("MDPS", 100)], CAN.ECAN)
    self.lfa_parser = CANParser(dbc_name, [("LFA_ALT", 100)], CAN.CAM)
    self.lfa_alt = {}

  def stock_frames(self, can_packets):
    """Stock MDPS frames (signal dicts, oldest first) in these CAN packets, and the newest camera LFA request."""
    self.mdps_parser.update(can_packets)
    self.lfa_parser.update(can_packets)
    lfa_all = self.lfa_parser.vl_all["LFA_ALT"]
    if lfa_all and len(next(iter(lfa_all.values()), [])):
      self.lfa_alt = {name: vals[-1] for name, vals in lfa_all.items()}
    mdps_all = self.mdps_parser.vl_all["MDPS"]
    count = min((len(vals) for vals in mdps_all.values()), default=0)
    return [{name: vals[i] for name, vals in mdps_all.items()} for i in range(count)], self.lfa_alt


# The driver's torque alone never releases angle control (a fast low speed turn does, HyundaiAngleRelease). It hands the
# wheel over: the MDPS torque ceiling (ADAS_ACIAnglTqRedcGainVal) goes down and the command follows the measured angle
# more closely, both along one smooth curve (get_hyundai_angle_handover), and both come back after.
# Ceiling and floor from sunnypilot hkg-angle-steering-2025 compute_torque_reduction_gain (MIT).
# Recovery time from carrot 47b1d34 carcontroller.py (MIT), without its model uncertainty term.
# KOVA kova_handover_1201: before, the gain went from the ceiling to a shelf and from the shelf to the floor in straight
# pieces with corners (at 20 km/h 0.85 to 0.51 between 95 and 135 driver torque, flat to 215, 0.14 at 453), and the
# command stayed 8 degrees from the wheel up to 215. With always-on steering alone the steering also stopped at
# steeringPressed (kovapilot), so the gain fell to 0 in one frame and the wheel jumped back about 1 s after the release.
# KOVA: 운전자 힘이 들기 시작하면(40) 바로 조금씩, 꺾임 없는 한 곡선으로 콤마 힘을 줄이고 명령 각도를 핸들 쪽으로 붙인다.
def get_hyundai_angle_gain_limits(v_ego):
  ceiling = interp_one(v_ego, [0.5, 1.5], [1.0, 0.85])
  floor = interp_one(v_ego, [2.0, 22.0], [0.1, 0.3])
  return ceiling, floor


def get_hyundai_angle_handover(steering_torque, v_ego):
  """0 (openpilot holds the wheel) to 1 (handed over to the driver): smoothstep of the driver torque from
  ANGLE_HANDOVER_TORQUE_START to the end torque at this speed, so it has no corner anywhere."""
  end = interp_one(v_ego, ANGLE_HANDOVER_TORQUE_END_BP, ANGLE_HANDOVER_TORQUE_END_V)
  x = clip_one((abs(steering_torque) - ANGLE_HANDOVER_TORQUE_START) / (end - ANGLE_HANDOVER_TORQUE_START), 0.0, 1.0)
  return x * x * (3.0 - 2.0 * x)


def update_hyundai_angle_torque_reduction_gain(steering_torque, v_ego, authority_requested, gain_last,
                                               recovery_time=ANGLE_GAIN_RECOVERY_TIME):
  ceiling, floor = get_hyundai_angle_gain_limits(v_ego)
  if authority_requested:
    target = ceiling - (ceiling - floor) * get_hyundai_angle_handover(steering_torque, v_ego)
  else:
    target = 0.0

  # Yield at a fixed rate, restore from floor to ceiling over the recovery time. The gain is kept
  # unquantized so slow recoveries still move; quantize_hyundai_angle_gain() gives the sent value.
  rate_up = (ceiling - floor) * DT_CTRL / recovery_time
  gain = clip_one(target, gain_last - ANGLE_GAIN_DOWN_RATE, gain_last + rate_up)
  return clip_one(gain, 0.0, 1.0)


def get_hyundai_angle_max_measured_error(v_ego):
  """How far the command may lead the measured angle without driver torque: 9 degrees up to 30 km/h, 8 from 50 km/h."""
  return interp_one(v_ego, ANGLE_MEASURED_ERROR_BP, (ANGLE_LOW_SPEED_MEASURED_ERROR, ANGLE_MAX_MEASURED_ERROR))


def update_hyundai_angle_measured_error(steering_torque, v_ego, steering, error_last,
                                        recovery_time=ANGLE_GAIN_RECOVERY_TIME):
  """How far the command may stay from the measured angle: get_hyundai_angle_max_measured_error() without driver torque, narrowing
  along the same handover curve as the gain to ANGLE_DRIVER_MEASURED_ERROR, so the MDPS does not hold the wheel 8 degrees
  away from where the driver turns it. It narrows at once (toward the wheel; the angle rate limits still move the command)
  and widens back over the gain recovery time, so after the release the command leaves the wheel where the driver let it
  go and returns to the request as smoothly as the gain comes back. steering: angle control may steer (engage grace done,
  no release); without it the error is ANGLE_DRIVER_MEASURED_ERROR, so control also starts again next to the wheel
  (000007c2/000007c3: back 1.2 s after the release, the command moved at 100 deg/s, 90th percentile 424 deg/s)."""
  max_error = get_hyundai_angle_max_measured_error(v_ego)
  target = ANGLE_DRIVER_MEASURED_ERROR
  if steering:
    target = max_error - (max_error - ANGLE_DRIVER_MEASURED_ERROR) * get_hyundai_angle_handover(steering_torque, v_ego)
  rate_up = (max_error - ANGLE_DRIVER_MEASURED_ERROR) * DT_CTRL / recovery_time
  return clip_one(target, ANGLE_DRIVER_MEASURED_ERROR, error_last + rate_up)


def quantize_hyundai_angle_gain(gain):
  # The 0.004 CAN signal step, so the controller and panda evaluate the exact same value
  return clip_one(round(gain / ANGLE_GAIN_STEP) * ANGLE_GAIN_STEP, 0.0, 1.0)


class HyundaiAngleGainRecovery:
  """Picks the gain recovery time. After an intervention (steeringPressed for 0.3 s) the gain recovers in
  0.5 s. Each new intervention within 5 s of a full recovery slows the next recovery to 1, 2 and 3 s.
  5 s at the ceiling without an intervention resets it to 0.5 s."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.repeats = 0
    self.pressed_frames = 0
    self.recovering = False
    self.recovered_frames = 0

  def update(self, authority_requested, steering_pressed, gain, v_ego):
    if not authority_requested:
      self.reset()
      return ANGLE_GAIN_RECOVERY_TIME

    if steering_pressed:
      self.recovering = True
      self.pressed_frames += 1
      if self.pressed_frames == ANGLE_GAIN_INTERVENTION_FRAMES:
        if 0 < self.recovered_frames < ANGLE_GAIN_REPEAT_WINDOW_FRAMES:
          self.repeats = min(self.repeats + 1, len(ANGLE_GAIN_REPEAT_RECOVERY_TIME) - 1)
        self.recovered_frames = 0
    else:
      self.pressed_frames = 0
      ceiling, _ = get_hyundai_angle_gain_limits(v_ego)
      if self.recovering and gain >= ceiling - 1e-6:
        self.recovering = False
        self.recovered_frames = 1
      elif self.recovered_frames > 0:
        self.recovered_frames += 1
        if self.recovered_frames >= ANGLE_GAIN_REPEAT_WINDOW_FRAMES:
          self.recovered_frames = 0
          self.repeats = 0

    return ANGLE_GAIN_REPEAT_RECOVERY_TIME[self.repeats]


def get_hyundai_steering_output_can(angle_steering, angle_active, angle_torque_reduction_gain, apply_torque):
  if angle_steering:
    return int(round(angle_torque_reduction_gain * 250.0)) if angle_active else 0
  return apply_torque


def get_hyundai_angle_safety_limits(v_ego_raw):
  # What panda accepts at most while steering: the angle at its lateral accel limit and the angle step per frame at
  # its lateral jerk limit, at the wheel speed minus its 1 m/s fudge. Panda takes the lowest of its recent wheel
  # speed samples, which is not above the one of this frame.
  speed = max(v_ego_raw - 1.0, 1.0)
  curvature_to_angle = math.degrees(ANGLE_SAFETY_STEER_RATIO * (1.0 - ANGLE_SAFETY_SLIP_FACTOR * speed * speed) * ANGLE_SAFETY_WHEELBASE)
  max_angle = MAX_LATERAL_ACCEL / (speed * speed) * curvature_to_angle
  max_angle_delta = MAX_LATERAL_JERK / (speed * speed) * curvature_to_angle * DT_CTRL
  return max_angle, max_angle_delta


# KOVA kova_curvefix_1223 (janpoo 12/23 09:23:52 message 1585090531250278553 '2. A'): the vehicle model step of the CAN-FD angle
# command without its lateral accel clip (apply_steer_angle_limits_vm of opendbc/car/lateral.py less that clip). The clip took the
# factory steer ratio (VehicleModel(CP), 16.02 on the IONIQ 9) and no roll or angle offset, while controls clips the curvature to
# 3.0 + roll * g with the learned vehicle (vehicleParameters: 17.7, an angle offset): 0851--18 07:26 it let 3.22 m/s^2 through where
# controls asked 3.29, and cut the command (57.2 km/h: asked -47.4, sent -46.2 deg) all the 4 s the steering was at its limit. The
# lateral accel policy stays controls' 3.0 + roll * g; every active command still stays inside the panda limit minus
# ANGLE_SAFETY_MARGIN (get_hyundai_angle_safety_limits, the same sum as panda's) in apply_hyundai_angle_limits below. The lateral
# jerk step (get_max_angle_delta_vm with HyundaiCanFDAngleParams), MAX_ANGLE_RATE 1.2 deg a frame, STEER_ANGLE_MAX and the measured
# angle while inactive are those of apply_steer_angle_limits_vm. HyundaiCanFDAngleParams, the panda limits and panda are unchanged.
# KOVA: 장푸님 '2. A' — 공장 조향비(16.02)·기울기 0 으로 셈해 3.22 에서 먼저 자르던 옆 가속 자름만 뺄(07:26 controls 3.29, 배운 조향비 17.7·오프셋).
# 옆 가속 정책은 controls 3.0+기울기 그대로, 판다 끝 -0.5° 는 아래 5단계가 지킴. 저크 걸음·1.2°/장·175°·안 켜짐 때 실제 각·판다는 그대로.
def apply_hyundai_angle_step_limits_vm(apply_angle, apply_angle_last, v_ego_raw, steering_angle, lat_active, VM):
  v_ego_raw = max(v_ego_raw, 1)
  limits = HyundaiCanFDAngleParams.ANGLE_LIMITS
  max_angle_delta = min(get_max_angle_delta_vm(v_ego_raw, VM, HyundaiCanFDAngleParams), limits.MAX_ANGLE_RATE)
  new_apply_angle = rate_limit(apply_angle, apply_angle_last, -max_angle_delta, max_angle_delta)
  if not lat_active:
    new_apply_angle = steering_angle
  return float(np.clip(new_apply_angle, -limits.STEER_ANGLE_MAX, limits.STEER_ANGLE_MAX))


def apply_hyundai_angle_limits(requested_angle, apply_angle_last, v_ego, measured_angle, lat_active, authority_allowed, VM=None,
                               measured_error=ANGLE_MAX_MEASURED_ERROR):
  # At the command limit the command is held there, not released. Past 175 + 8 degrees measured the
  # command can not stay inside both the limit and the measured error, so control becomes inactive.
  angle_active = lat_active and authority_allowed and abs(measured_angle) <= ANGLE_ACTIVE_MEASURED_MAX
  if angle_active:
    requested_angle = clip_one(requested_angle, -ANGLE_ACTIVE_COMMAND_MAX, ANGLE_ACTIVE_COMMAND_MAX)
  if VM is not None:
    # KOVA kova_curvefix_1223 (janpoo '2. A'): the step only, the lateral accel by the panda limit below. KOVA: 걸음만, 옆 가속은 아래 판다 한도
    requested_angle = apply_hyundai_angle_step_limits_vm(requested_angle, apply_angle_last, v_ego, measured_angle, angle_active, VM)
  apply_angle = apply_std_steer_angle_limits(requested_angle, apply_angle_last, v_ego, measured_angle,
                                             angle_active, CarControllerParams.ANGLE_LIMITS)
  if angle_active:
    apply_angle = clip_one(apply_angle, measured_angle - measured_error, measured_angle + measured_error)
    apply_angle = clip_one(apply_angle, -ANGLE_ACTIVE_COMMAND_MAX, ANGLE_ACTIVE_COMMAND_MAX)
  if angle_active and VM is not None:
    # The measured error clip can move the command past the panda lateral accel limit (the driver holds the wheel
    # past it) or by more than the lateral jerk step (the wheel turns faster than it). Panda blocks such a frame
    # and restarts its rate limit from the measured angle, so it keeps blocking while the command stays away from
    # the measured angle, and the MDPS faults without commands (79f-85: 3.9 s blocked, MDPS fault 3.5 s). Keep
    # the command inside both limits, and stop steering for the frame when that leaves it past the measured error.
    max_angle, max_angle_delta = get_hyundai_angle_safety_limits(v_ego)
    max_angle -= ANGLE_SAFETY_MARGIN
    lowest = max(apply_angle_last - max_angle_delta, -max_angle)
    highest = min(apply_angle_last + max_angle_delta, max_angle)
    apply_angle = clip_one(apply_angle, lowest, highest)
    # ANGLE_MEASURED_ERROR_EPS: the measured error clip above leaves the command exactly this far, and between 30 and
    # 50 km/h (8.85 degrees and so on) the float sum can come out a hair past it, which turned steering off for a frame
    # and moved the command 8 degrees back to the wheel (kova_sharpturn2_1202, 35 km/h with the wheel 9 degrees behind)
    if lowest > highest or abs(apply_angle - measured_angle) > get_hyundai_angle_max_measured_error(v_ego) + ANGLE_MEASURED_ERROR_EPS:
      angle_active = False
      apply_angle = clip_one(measured_angle, -ANGLE_ACTIVE_COMMAND_MAX, ANGLE_ACTIVE_COMMAND_MAX)
  return apply_angle, angle_active


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0

    self.accel_last = 0
    self.scc_counter = None
    # KOVA kova_hillhold_fix_1201: the standstill hold frame (standstill_hold.py), only CAN-FD angle steering with
    # openpilot longitudinal
    self.standstill_hold = StandstillHold(CP.stopAccel)
    self.apply_torque_last = 0
    self.apply_angle_last = 0.0
    self.angle_filter = FirstOrderFilter(0.0, ANGLE_FILTER_RC_V[1], DT_CTRL)
    self.angle_vm = VehicleModel(CP)
    self.angle_torque_reduction_gain = 0.0
    self.angle_gain = 0.0
    self.angle_measured_error = ANGLE_MAX_MEASURED_ERROR
    self.angle_handover_torque = FirstOrderFilter(0.0, ANGLE_HANDOVER_TORQUE_RC, DT_CTRL)
    self.angle_gain_recovery = HyundaiAngleGainRecovery()
    self.angle_active = False
    self.angle_engage_frames = 0
    self.angle_release = HyundaiAngleRelease()
    # KOVA kova_clusflash_1201: camera MDPS mirror sent as soon as card has the stock frame (CameraMdpsMirror, fast_sends)
    self.camera_mdps_dbc = dbc_names[Bus.pt]
    self.camera_mdps_mirror = None
    self.camera_mdps_fast_frame = -1
    # KOVA kova_lfagreen3_1208: ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN, read at the first use (the host sets alternativeExperience
    # after the controller exists), and the newest camera LFAHDA_CLUSTER copied (create_lfahda_cluster_copy)
    # KOVA kova_lfagreen3_1208: 순정 LFA 초록 비트(처음 쓸 때 읽음)·마지막으로 사본을 만든 카메라 0x1E0 시각
    self.stock_lfa_green = None
    self.lfahda_cam_nanos_last = 0
    self.ccnc_161_nanos_last = 0
    # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC, read at
    # the first use like stock_lfa_green, and whether kovapilot asks for the wheel vibration now (update; vibrate_copies reads it)
    # KOVA kova_ldwvib_1209: 차선 이탈 진동 비트(처음 쓸 때 읽음)·지금 진동 요청(update 가 정하고 fast_sends 가 0x162 사본에 씀)
    self.lane_departure_haptic = None
    self.ldw_vibrate = False
    # KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO,
    # read at the first use like stock_lfa_green, and the newest camera ADRV_0x1ea (nanos, raw bytes) for the camera cruise restart
    # (stock_hda_sync.py RESTART). KOVA kova_stockinfo_1209: 조향 중 순정 정보 비트(처음 쓸 때 읽음)·가장 새 카메라 0x1EA 원 바이트
    self.steer_stock_info = None
    self.adrv_1ea = None
    self.lca_hold = hyundaicanfd.LcaIconHold()  # kova_txfix_1202: cluster LCA icons change after 1 s
    self.lane_hold = hyundaicanfd.LcaIconHold()  # kova_lfapress2_1202: cluster lane lines change after 1 s
    # KOVA kova_hudcurve_1222: the cluster lane curvature source while openpilot steers (the camera's unless 0 for over 2 s)
    # KOVA kova_hudcurve_1222: 조향 중 계기판 굽음 출처(카메라 굽음이 2초 넘게 0 일 때만 콤마 값)
    # KOVA kova_hudcurve_1222_lc (janpoo 12/22 16:04 B): once the camera drew one, always the camera's (no 2 s)
    # KOVA kova_hudcurve_1222_lc: 시동 뒤 카메라 굽음을 한 번이라도 봤으면 늘 카메라 값, 한 번도 없을 때만 콤마 값
    self.lane_curvature_source = hyundaicanfd.LaneCurvatureSource(DT_CTRL)
    self.lfa_stock_nanos_last = 0
    self.lfa_hands_off_hold = LfaHandsOffHold()  # kova_beepfix_1204: the CCNC_0x161 copy chime check 0.3 s after the stock LFA
    self.kova_hda_step = None  # KOVA kova_cardlight_1225: the CarState step whose stock HDA answers the last frame used
    self.nav_road_nanos_last = 0
    # KOVA: always-on lateral is read again at the first frame (update): the host sets alternativeExperience on this
    # CarParams after the controller exists, so the value here is the one before card set the flags.
    self.always_on_lateral = bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): with kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY (setting off, CAN FD) the flag is the panda permission
    # only, always-on lateral is on while CarControl.kovaAlwaysOnLateralEngaged (always_on_lateral_now), read at the first frame too.
    # KOVA kova_lfabtn_1208: LFA 로만 켜는 차면 비트 = 판다 허락뿐, 항시 조향은 CarControl 새 칸일 때만(첫 장에서 다시 읽음).
    self.always_on_lateral_lfa_only = bool(kova_flags(CP) & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)
    self.always_on_lateral_checked = False
    # KOVA: stock camera MAIN/LFA follow openpilot (stock_hda_sync.py), only with ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC.
    # Created at the first frame: the host sets alternativeExperience on this CarParams after the controller exists.
    self.stock_hda_sync = None
    self.stock_hda_sync_checked = False
    # KOVA: automatic cruise with stock longitudinal (stock_auto_cruise.py), only with ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE,
    # created at the first frame like stock_hda_sync. The host clears stock_auto_cruise_allowed at once when the setting
    # is turned off (the panda flag stays until the next start).
    self.stock_auto_cruise = None
    self.stock_auto_cruise_checked = False
    self.stock_auto_cruise_allowed = True
    # KOVA kova_lowspeedlead_1220 (janpoo 12/20 17:26:50 '승인'): the setting '앞차 없이 켜는 속도' (km/h), card sets it like
    # stock_auto_cruise_allowed, for the CAN FD and the CAN automatic cruise. KOVA: 앞차 없이 켜는 속도(card 가 넣음, 기본 25)
    self.auto_cruise_no_lead_min_kph = AUTO_CRUISE_NO_LEAD_KPH
    # KOVA kova_minspeed_1227: the setting '앞차 있어도 최저 속도 지킴' (False off = as before), card sets it with the one above
    self.auto_cruise_min_speed_lead = False
    # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): Hyundai/Kia CAN
    # with stock longitudinal and HYUNDAI_CAN_MAIN_STEER: the cruise MAIN is the steering switch (always-on lateral for the
    # cluster, always_on_lateral_now), and with a setting flag the MAIN (and SET) press copies of can_main_steer.py; read at
    # the first frame like the other flags. KOVA kova_canmain_1209: CAN 차 MAIN 조향 비트·자동 MAIN/SET 누름(첫 장에서 읽음).
    self.can_main_steer = False
    self.can_auto_cruise = None
    self.can_auto_cruise_checked = False
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    self.cancel_counter = 0
    # KOVA steering.auto_blinker (spas_blinker.py): read at the first frame, the host sets the panda flag on this
    # CarParams after the controller exists
    self.spas_blinker = None
    self.turn_signal = 0
    # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): CANFD_ADRV_BLINK_HOLD (read at the first frame like
    # spas_blinker), the side held by ADRV_0x1ea copies now (update decides, fast_sends writes it) and the newest camera frame time.
    # KOVA kova_adrvhold2_1209: 0x1EA 유지 비트(처음 장에 읽음)·지금 0x1EA 로 잡는 쪽(update 가 정하고 fast_sends 가 사본에 씀)·카메라 장 시각.
    self.adrv_hold = None
    self.adrv_hold_side = BLINKER_OFF
    self.adrv_cam_nanos = 0
    # KOVA kova_cpu50_1202: the flags tested in every 100 Hz frame are tested once and again only when CP.flags changed
    # (card never changes them after the interface is made; some tests do). An IntFlag & costs an enum call, this is one
    # integer compare.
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
    self.flag_angle_steering = bool(kova & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.flag_lka_steering = bool(flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    self.flag_long_candidate = bool(kova & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE)
    # KOVA kova_longsm4_1231 (janpoo 12/31 23:05:20, the parent's decision '정한 것' 3, 4): the CAN-FD SCC stop form of this start (kovaFlags
    # CANFD_STOP_FORM, set by kovapilot card after this controller is made - so read here). KOVA: 정차 칸 꼴 비트(다음 시동부터, 여기서 읽음)
    self.flag_stop_form = stop_form_enabled(self.CP)
    # KOVA kova_latdelay_1219 (janpoo 12/19 09:14:24 '3.A'): the raised steering torque limit of this start (kovaFlags
    # STEER_TORQUE_LIMIT_*, set by kovapilot card after this controller is made - so read here, never only in __init__); None = stock.
    # KOVA kova_latdelay_1219: 조향 힘 한도(card 가 이 컨트롤러를 만든 뒤 비트를 실음 — 여기서 읽음), 없으면 순정.
    self.steer_torque_limit = torque_limit(self.CP)
    # KOVA kova_sorfixa_1230 (janpoo 12/30 17:26:47 '가. A'): the moved-radar path (the same test as carstate.py's radar watch) sends
    # the real lead in SCC11 (hyundaican.create_acc_commands real_lead). KOVA: 레이더 옮긴 차 꼴이면 SCC11 실제 앞차.
    self.scc_real_lead = radar_scc_moved(flags, self.CP.carFingerprint)
    # KOVA kova_sorfixa_1230 (janpoo 12/30 17:26:47 '나. A'): the low driver torque allowance of this start's limit (kova_steer_limit.py,
    # a copy of the params with it), None where nothing changes. KOVA: 핸들 힘 150 밑 운전자 여유(안 바뀌는 차 None).
    self.low_allowance_params = low_allowance_params(self.CP, self.params, self.steer_torque_limit)

  def stock_lfa_green_enabled(self):
    """KOVA kova_lfagreen3_1208: ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN on a CAN-FD angle steering car, read once (from the next
    start, like the panda flag)."""
    if self.stock_lfa_green is None:
      self.stock_lfa_green = bool(self.flag_angle_steering and hyundaicanfd.stock_lfa_green_supported(self.CP) and
                                  self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)
    return self.stock_lfa_green

  def lane_departure_haptic_enabled(self):
    """KOVA kova_ldwvib_1209: ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC on a CAN FD angle steering car with the camera
    CCNC_0x162, read once (from the next start, like the panda flag)."""
    if self.lane_departure_haptic is None:
      self.lane_departure_haptic = bool(self.flag_angle_steering and hyundaicanfd.lane_departure_haptic_supported(self.CP) and
                                        self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
    return self.lane_departure_haptic

  def steer_stock_info_enabled(self):
    """KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO on a CAN FD
    angle steering car, read once (from the next start, like the panda flag)."""
    if self.steer_stock_info is None:
      self.steer_stock_info = bool(self.flag_angle_steering and self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO)
    return self.steer_stock_info

  def capture_adrv_1ea(self, can_packets):
    """KOVA kova_stockinfo_1209: keep the newest camera ADRV_0x1ea (32 bytes, camera bus) of these CAN packets; nothing is sent.
    KOVA kova_stockinfo_1209: 카메라 0x1EA 가장 새 원 바이트만 들고 있음(보내는 것 0)."""
    for nanos, packet in can_packets:
      for address, dat, src in packet:
        if address == ADRV_1EA_ADDR and src == self.CAN.CAM and len(dat) == ADRV_1EA_LEN:
          self.adrv_1ea = (nanos, bytes(dat))

  def vibrate_copies(self, can_packets):
    """KOVA kova_ldwvib_1209: while kovapilot asks for the wheel vibration (ldw_vibrate, set in update), one copy towards the car
    of each camera CCNC_0x162 frame in these CAN packets with VIBRATE 1 (raw bytes, checksum redone), none of a camera frame
    that vibrates itself. KOVA kova_ldwvib_1209: 진동 요청 동안 카메라 0x162 새 장마다 진동 1 사본(카메라가 이미 떨면 0)."""
    if not self.ldw_vibrate or not self.lane_departure_haptic_enabled():
      return []
    return [hyundaicanfd.create_ccnc_vibrate_copy(self.CAN, dat) for _, packet in can_packets for address, dat, src in packet
            if address == hyundaicanfd.CCNC_162_ADDR and src == self.CAN.CAM and len(dat) == hyundaicanfd.CCNC_162_LEN and
            hyundaicanfd.ccnc_162_vibrate(dat) == 0]

  def touch_copies(self, can_packets):
    """KOVA kova_lfagreen3_1208: one copy towards the camera of each car hands-on frame 0x2AF in these CAN packets (raw bytes,
    at most the last two: panda passes a copy of the newest car frame or the one before). Cars without 0x2AF send none."""
    frames = [dat for _, packet in can_packets for address, dat, src in packet
              if address == hyundaicanfd.TOUCH_2AF_ADDR and src == self.CAN.ECAN and len(dat) == 8]
    return [hyundaicanfd.create_touch_copy(self.CAN, dat, self.frame) for dat in frames[-2:]]

  def adrv_hold_copies(self, can_packets):
    """KOVA kova_adrvhold2_1209: one copy towards the car of each camera ADRV_0x1ea frame in these CAN packets with only the side
    held now in byte 3 bits 5-6 (none: 0, so panda drops the bits at once), and the newest camera frame time.
    KOVA kova_adrvhold2_1209: 카메라 0x1EA 새 장마다 사본(지금 잡는 쪽만, 없으면 0 — 판다가 곧바로 내림)·카메라 장 시각."""
    ret = []
    for nanos, packet in can_packets:
      for address, dat, src in packet:
        if address == ADRV_1EA_ADDR and src == self.CAN.CAM and len(dat) == ADRV_1EA_LEN:
          self.adrv_cam_nanos = nanos
          ret.append(create_adrv_hold_copy(self.CAN, dat, self.adrv_hold_side))
    return ret

  def adrv_cam_fresh(self, now_nanos) -> bool:
    """KOVA kova_adrvhold2_1209: a camera ADRV_0x1ea came within ADRV_CAM_FRESH_NS (panda takes a copy only then)."""
    return now_nanos is not None and self.adrv_cam_nanos > 0 and 0 <= now_nanos - self.adrv_cam_nanos <= ADRV_CAM_FRESH_NS

  def fast_sends(self, can_packets, CS):
    """KOVA kova_clusflash_1201: frames that go out as soon as card receives these CAN packets, before the rest of the
    step: the camera MDPS mirror of each stock MDPS frame in them, oldest first, at most the last two (panda passes only
    a mirror of the newest stock frame or the one before). update() of the same step then sends no mirror."""
    self.read_flags()
    if not self.flag_angle_steering:
      return []
    # KOVA kova_stockinfo_1209: with STEER_STOCK_INFO the newest camera ADRV_0x1ea for the camera cruise restart (no frame sent)
    if self.steer_stock_info_enabled():
      self.capture_adrv_1ea(can_packets)
    if self.camera_mdps_mirror is None:
      self.camera_mdps_mirror = CameraMdpsMirror(self.camera_mdps_dbc, self.CAN)
    frames, lfa_alt = self.camera_mdps_mirror.stock_frames(can_packets)
    self.camera_mdps_fast_frame = self.frame
    if not lfa_alt:
      lfa_alt = CS.lfa_alt
    release = self.angle_release
    fault_frames, fault_hideable = release.fault_frames, release.fault_hideable
    can_sends = []
    for mdps in frames:
      hide, fault_frames, fault_hideable = release.next_hide_fault(int(mdps.get("MDPS_ADAS_AciFltSig_Lv2", 0)), self.angle_active,
                                                                   fault_frames, fault_hideable)
      can_sends.append((mdps, hide))
    # KOVA kova_lfagreen3_1208: with STOCK_LFA_GREEN the mirror in the carrot form and the hands-on copies (touch_copies)
    green = self.stock_lfa_green_enabled()
    sends = [hyundaicanfd.create_angle_camera_mdps(self.packer, self.CAN, mdps, lfa_alt, hide, stock_lfa_green=green, frame=self.frame)
             for mdps, hide in can_sends[-2:]]
    if green:
      sends += self.touch_copies(can_packets)
    # KOVA kova_ldwvib_1209: with LANE_DEPARTURE_HAPTIC the CCNC_0x162 vibration copies (vibrate_copies). KOVA: 진동 사본
    if self.ldw_vibrate:
      sends += self.vibrate_copies(can_packets)
    # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): with CANFD_ADRV_BLINK_HOLD the ADRV_0x1ea copies
    # (adrv_hold_copies, 0 too). KOVA kova_adrvhold2_1209: 비트 켬이면 0x1EA 사본(0 도).
    if self.adrv_hold:
      sends += self.adrv_hold_copies(can_packets)
    return sends

  def update(self, CC, CS, now_nanos):
    if not self.always_on_lateral_checked:
      self.always_on_lateral_checked = True
      self.always_on_lateral = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
      self.always_on_lateral_lfa_only = bool(kova_flags(self.CP) & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)  # KOVA kova_lfabtn_1208
      self.can_main_steer = can_main_steer_enabled(self.CP)  # KOVA kova_canmain_1209
      # KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
      # openpilot longitudinal CAN with the flag too (the cluster LKAS display follows always-on lateral).
      # KOVA kova_canmain2_1210: openpilot 종방향 CAN 도.
      self.can_main_steer = self.can_main_steer or can_oplong_main_enabled(self.CP)
    actuators = CC.actuators
    hud_control = CC.hudControl
    self.read_flags()
    angle_steering = self.flag_angle_steering

    # steering torque
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)
    # KOVA kova_latdelay_1219 (janpoo 12/19 09:14:24 '3.A', 09:19 받음 '255 까지는 같은 요구에 같은 힘'): with a raised limit the
    # same command on the same 255 scale, up to the chosen limit while the driver does not push against it (kova_steer_limit.py).
    # KOVA kova_latdelay_1219: 한도 비트가 있으면 같은 눈금(255)으로 고른 한도까지 — 운전자가 반대로 미는 동안은 지금 한도.
    if self.steer_torque_limit is not None:
      apply_torque = raised_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params,
                                          self.steer_torque_limit)
    # KOVA kova_sorfixa_1230 (janpoo 12/30 17:26:47 '나. A'): under STEER_THRESHOLD the driver limit with the low allowance, then the
    # panda's check of this frame once more (kova_steer_limit.py); only the Hyundai/Kia CAN torque cars of panda 384 with M < 384.
    # KOVA kova_sorfixa_1230: 핸들 힘 150 밑이면 여유 A 로 다시, 끝에 판다 줄로 한 번 더(최대 384 차·CAN-FD · 다른 브랜드 그대로).
    if self.low_allowance_params is not None:
      apply_torque = low_allowance_torque(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params,
                                          self.low_allowance_params, self.steer_torque_limit, apply_torque)

    # >90 degree steering fault prevention
    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                       self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)

    if not CC.latActive:
      apply_torque = 0

    self.apply_torque_last = apply_torque

    apply_angle = actuators.steeringAngleDeg
    if angle_steering:
      lateral_authorized = hyundai_angle_lateral_authorized(CC.latActive, self.CP.openpilotLongitudinalControl,
                                                            CS.out.cruiseState.enabled, self.always_on_lateral_now(CC))
      # KOVA kova_mdpsrel_1130: a fast low speed driver turn or an MDPS fault lets go of the wheel, and holding comes back
      # through the same engage grace (HyundaiAngleRelease)
      angle_release = self.angle_release.update(CS.out.vEgoRaw, CS.out.steeringRateDeg, CS.out.steeringTorque,
                                                getattr(CS, "mdps_lv2_fault", 0), getattr(CS, "mdps_lv2_state", 0),
                                                self.angle_active)
      angle_engage_ready, self.angle_engage_frames = update_hyundai_angle_engage(lateral_authorized and not angle_release,
                                                                                 self.angle_engage_frames)
      # driver torque and steeringPressed only hand the wheel over (gain and measured error), they do not release control
      authority_allowed = angle_engage_ready
      recovery_time = self.angle_gain_recovery.update(lateral_authorized, CS.out.steeringPressed, self.angle_gain, CS.out.vEgoRaw)
      # kova_sharpturn_1202: the handover follows the filtered driver torque (ANGLE_HANDOVER_TORQUE_RC)
      handover_torque = self.angle_handover_torque.update(CS.out.steeringTorque)
      self.angle_gain = update_hyundai_angle_torque_reduction_gain(
        handover_torque, CS.out.vEgoRaw, lateral_authorized, self.angle_gain, recovery_time,
      )
      self.angle_torque_reduction_gain = quantize_hyundai_angle_gain(self.angle_gain)
      self.angle_measured_error = update_hyundai_angle_measured_error(
        handover_torque, CS.out.vEgoRaw, authority_allowed, self.angle_measured_error, recovery_time,
      )
      if authority_allowed:
        self.angle_filter.update_alpha(interp_one(CS.out.vEgo, ANGLE_FILTER_RC_BP, ANGLE_FILTER_RC_V))
        requested_angle = self.angle_filter.update(actuators.steeringAngleDeg)
      else:
        self.angle_filter.x = CS.out.steeringAngleDeg
        requested_angle = CS.out.steeringAngleDeg
      apply_angle, self.angle_active = apply_hyundai_angle_limits(
        requested_angle, self.apply_angle_last, CS.out.vEgoRaw,
        CS.out.steeringAngleDeg, angle_engage_ready, authority_allowed, self.angle_vm, self.angle_measured_error,
      )
      self.apply_angle_last = apply_angle

    # accel + longitudinal
    accel = clip_one(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    # KOVA steering.auto_blinker: SPAS1 / SPAS2 every frame (100 Hz) while openpilot asks for a side; panda keeps the newest
    # and sends it right behind the next stock frame (spas_blinker.py, safety hyundai_canfd.h rx_tx hook)
    if self.spas_blinker is None:
      self.spas_blinker = spas_blinker_enabled(self.CP)
    if self.spas_blinker:
      self.turn_signal = turn_signal_request(CC, CS.out)
      # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): with CANFD_ADRV_BLINK_HOLD a driver's turn signal
      # (CarControl.kovaTurnSignalHold) goes by ADRV_0x1ea copies (fast_sends) while the camera frame is fresh, with no SPAS
      # request; the navigation turn signal, without the flag or without a fresh camera frame by SPAS as before.
      # KOVA kova_adrvhold2_1209: 비트 켬·카메라 장 새 것이면 운전자 깜빡이는 SPAS 대신 0x1EA 사본으로, 내비 깜빡이·그 밖은 지금처럼 SPAS.
      if self.adrv_hold is None:
        self.adrv_hold = adrv_blinker_hold_enabled(self.CP)
      self.adrv_hold_side = BLINKER_OFF
      # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3·4: with CANFD_ADRV_BLINK_HOLD a driver's turn signal
      # (CarControl.kovaTurnSignalHold) never goes by SPAS: by the ADRV_0x1ea copy while the camera frame is fresh (as before), and
      # while it is not (more than ADRV_CAM_FRESH_NS) nothing - the stock lamp as it is. The navigation turn signal stays SPAS.
      # KOVA kova_adrvonly2_1210: 0x1EA 유지 세션의 운전자 깜빡이는 SPAS 로 안 켬 — 카메라 장 새 것이면 0x1EA 사본, 끊기면 그동안 유지 0(순정대로).
      if self.adrv_hold and bool(getattr(CC, "kovaTurnSignalHold", False)):
        self.turn_signal = BLINKER_OFF
        if self.adrv_cam_fresh(now_nanos):
          self.adrv_hold_side = adrv_hold_request(CC, CS.out)
      can_sends.extend(create_spas_blinker_messages(self.packer, self.CAN, CS.spas_stock, self.turn_signal))

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if self.frame % 100 == 0 and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    # Delay the cancel button send so the brake can disengage factory SCC first.
    # Reset whenever openpilot is no longer requesting cancel.
    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    # *** CAN/CAN FD specific ***
    if self.flag_canfd:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, set_speed_in_units, accel,
                                              stopping, hud_control, CS, CC, now_nanos))
    else:
      # Hold torque with induced temporary fault when cutting the actuation bit
      # FIXME: we don't use this with CAN FD?
      torque_fault = CC.latActive and not apply_steer_req

      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = get_hyundai_steering_output_can(
      angle_steering, self.angle_active, self.angle_torque_reduction_gain, apply_torque,
    )
    new_actuators.steeringAngleDeg = apply_angle
    new_actuators.accel = accel

    self.frame += 1
    return new_actuators, can_sends

  def always_on_lateral_now(self, CC):
    # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): always-on lateral steers or pauses now: the panda flag (the setting on), or with
    # CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY (setting off, CAN FD) only while the LFA button has it engaged.
    # KOVA kova_lfabtn_1208: 항시 조향이 지금 돌거나 쉬는 중 = 비트(설정 켬), LFA 로만 켜는 차는 LFA 로 켠 동안만.
    # KOVA kova_canmain_1209: on a CAN car with HYUNDAI_CAN_MAIN_STEER always-on lateral steers or pauses with the setting off too
    # (the MAIN is the steering switch). KOVA kova_canmain_1209: CAN 차 MAIN 조향 비트면 설정 끔에도 항시 조향.
    return (self.always_on_lateral and (not self.always_on_lateral_lfa_only or bool(getattr(CC, "kovaAlwaysOnLateralEngaged", False)))) or \
      self.can_main_steer

  def lateral_hud_enabled(self, CC):
    return CC.enabled or (self.always_on_lateral_now(CC) and CC.latActive)

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(self.lateral_hud_enabled(CC), self.car_fingerprint,
                                                                                      hud_control)

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, self.lateral_hud_enabled(CC),
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning))

    # Button messages
    if not self.CP.openpilotLongitudinalControl:
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame
      # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): the MAIN
      # standby after ignition and in Park (always-on steering or the automatic cruise on) and the automatic cruise SET (MAIN first)
      # in Drive, CLU11 copies (can_main_steer.py); none in a frame with a CANCEL or RES.
      # KOVA kova_canmain_1209: CAN 차 자동 MAIN(P 대기)·자동 크루즈 SET 누름 사본, CANCEL·RES 보내는 장엔 안 보냄.
      if not self.can_auto_cruise_checked:
        self.can_auto_cruise_checked = True
        if can_auto_main_enabled(self.CP):
          self.can_auto_cruise = CanStockAutoCruise(self.CP)
      if self.can_auto_cruise is not None:
        self.can_auto_cruise.drive_allowed = self.stock_auto_cruise_allowed
        self.can_auto_cruise.no_lead_min_kph = self.auto_cruise_no_lead_min_kph  # KOVA kova_lowspeedlead_1220
        self.can_auto_cruise.min_speed_lead = self.auto_cruise_min_speed_lead  # KOVA kova_minspeed_1227
        self.can_auto_cruise.update(self.frame, CC, CS)
        press = self.can_auto_cruise.press_copy(self.frame, CS)
        if press is not None and self.cancel_counter <= CANCEL_BUTTON_DELAY_FRAMES and not CC.cruiseControl.resume:
          can_sends.append(create_clu11_press(self.packer, self.frame, CS.clu11, press, self.CP))

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      # TODO: unclear if this is needed
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
      # KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
      # SCC11 MainMode_ACC is the openpilot MAIN of openpilot longitudinal CAN (carstate can_oplong_main), 1 without it as before.
      # KOVA kova_canmain2_1210: SCC11 MainMode_ACC = MAIN 상태(비트 없으면 1 그대로), 다른 SCC 칸 그대로.
      oplong_main = getattr(CS, "can_oplong_main", None)
      main_on = True if oplong_main is None else oplong_main.on
      can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                      hud_control, set_speed_in_units, stopping,
                                                      CC.cruiseControl.override, use_fca, self.CP, main_on=main_on,
                                                      real_lead=self.scc_real_lead))  # KOVA kova_sorfixa_1230

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, self.lateral_hud_enabled(CC)))

    # 5 Hz ACC options
    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))

    # 2 Hz front radar options
    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC,
                        now_nanos=None):
    can_sends = []

    self.read_flags()
    lka_steering = self.flag_lka_steering
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl
    angle_steering = self.flag_angle_steering

    # steering control
    if angle_steering:
      can_sends.append(hyundaicanfd.create_angle_steering(self.packer, self.CAN, self.frame, self.angle_active,
                                                          self.apply_angle_last, self.angle_torque_reduction_gain, CS.lfa_alt))
      # the camera MDPS mirror here only when card did not send it already in this step (fast_sends)
      if self.camera_mdps_fast_frame != self.frame:
        can_sends.append(hyundaicanfd.create_angle_camera_mdps(self.packer, self.CAN, CS.mdps, CS.lfa_alt,
                                                               self.angle_release.hide_fault,
                                                               stock_lfa_green=self.stock_lfa_green_enabled(), frame=self.frame))
      # While openpilot steers, send one copy of each new stock CCNC_0x161 frame with the camera hands-on warning
      # removed and the cluster LFA icon green (also with always-on lateral, see lateral_hud_enabled).
      # With openpilot longitudinal, the copy shows the openpilot cruise state instead of the stock camera one:
      # gray cruise and LFA icons while cruise is available but not engaged (from ignition on), the engaged
      # icons while engaged (also at standstill, when lateral pauses), with the openpilot set speed and gap bars,
      # and the gap spacing and followed lead as the engaged stock camera draws them, also after an engage without
      # the stock camera buttons (automatic engage). The NAV icon is green while engaged with navigation info
      # (hudControl.navigationActive), gray otherwise.
      # The hands-on warning and the green LFA icon change only while openpilot steers; without control authority
      # panda passes only copies that differ from the stock frame in these gray icons, set speed and gap bars.
      # panda keeps the newest copy and uses it for the stock frames of the next 150 ms; without a copy the stock frame goes out.
      ccnc_161_nanos = getattr(CS, "ccnc_161_nanos", 0)
      ccnc_fresh = now_nanos is not None and 0 <= now_nanos - ccnc_161_nanos <= CCNC_COPY_MAX_AGE_NS
      # KOVA kova_hudcurve_1222: every new camera CCNC_0x161 frame, steering or not, tells whether the camera draws a curvature
      # KOVA kova_hudcurve_1222: 카메라 0x161 새 장마다(조향 여부 상관없음) 굽음 크기가 0 아닌지 기록
      if ccnc_161_nanos != self.ccnc_161_nanos_last:
        ccnc_161 = getattr(CS, "ccnc_161", None) or {}
        self.lane_curvature_source.update(self.frame, hyundaicanfd.ccnc_curvature_size(ccnc_161.get("LANELINE_CURVATURE", 15)))
      # KOVA kova_beepfix_1204: every controller frame, the newest stock LFA frame that asked for the hands-off warning
      self.lfa_hands_off_hold.update(getattr(CS, "lfa_stock_nanos", 0),
                                     getattr(CS, "lfa_stock_frames", None) or [getattr(CS, "lfa_stock", {})])
      # KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): the stock HDA answers of this step from the CarState that worked them out
      # in this step (stock_hda_road.step_judged, the same values); asked here once when it has none, has another CarParams or was not
      # updated since the last frame (a test stand-in or a controller frame without a CarState update).
      # KOVA kova_cardlight_1225: 이 걸음 CarState 판정을 씀(같은 값) — 없거나·CarParams 다르거나·새 걸음이 아니면 여기서 한 번.
      hda_judged = getattr(CS, "kova_hda_judged", None)
      hda_step = getattr(CS, "kova_hda_step", None)
      if hda_judged is None or hda_step is None or hda_step == self.kova_hda_step or getattr(CS, "CP", None) is not self.CP:
        hda_judged = step_judged(self.CP)
      self.kova_hda_step = hda_step
      long_engaged = bool(self.CP.openpilotLongitudinalControl and CC.enabled)
      long_ready = bool(self.CP.openpilotLongitudinalControl and not CC.enabled and CS.out.cruiseState.available)
      # KOVA: three cluster states from the openpilot state (janpoo 11/29 22:06 "active 상태와 enable 상태를 나누면"):
      # cruise engaged = engaged icons, openpilot cruise MAIN on but not engaged (after a brake, a cancel, from ignition)
      # = gray icons, openpilot cruise MAIN off (the driver MAIN off, CarState.driver_main_off) = no cruise icons;
      # steering active = green LFA, steering paused or ready = gray LFA, steering off with the LFA button
      # (hudControl.lateralOff) = no LFA icon. Before, the gray cruise icons waited for the camera MAIN, which the sync
      # leaves as the driver left it after a disengagement and never presses on at low speed, so a brake at low speed or
      # an engagement below 3 m/s left no cruise icons at all (rlog 000007b0/000007b1, see vault 2026-11-29-CLUSTER-STATES).
      # The driver MAIN off still hides them at once (000007ab: 1,546 copies kept them while the old openpilot MAIN
      # stayed on after the driver MAIN off). Engaged openpilot cruise draws its icons
      # at once, like carrot and sunnypilot draw the cluster from the openpilot cruise state (carrot create_ccnc_messages
      # main_enabled/cruise_enabled, sunnypilot create_ccnc_0x161 main_cruise_enabled/enabled): in 000007b0 the engaged
      # icons waited for the camera MAIN press, 1.6 s after SET (189.6 s, 203.3 s), 39 s at standstill (287.5 s) and never
      # at 5 km/h (108.6 s); 949 of 1,583 engaged copies showed no cruise icons.
      # KOVA 11/29 22:17: with the stock HDA sync the cluster HDA icon follows the openpilot MAIN (off 0, ready gray 1, engaged
      # green 2, also on roads where the camera HDA is off) while panda allows controls (CC.enabled or CC.latActive): without
      # it panda passes only the cruise display bits, so then the camera's own HDA icon stays (gray in standby, like ready).
      # With the camera kept in HDA (stock_hda_sync keep_camera) the copy also draws the openpilot MAIN off (no cruise icons).
      # KOVA 11/29 23:33 (janpoo "응"): with the stock HDA sync the HDA icon is hidden without control authority, and the
      # lead (DISTANCE_LEAD, DISTANCE_SPACING) is hidden unless openpilot cruise is engaged: the kept camera has its own cruise
      # engaged (a MAIN press engages it on the Ioniq 9) and would draw its own green HDA and followed lead. panda lets a copy
      # without control authority only clear these bits (hyundai_canfd_ccnc_display_only).
      keep = self.stock_hda_sync is not None and self.stock_hda_sync.keep_camera
      long_off = bool(self.CP.openpilotLongitudinalControl and not CC.enabled and not CS.out.cruiseState.available)
      # KOVA 11/30 (janpoo 05:58 "Main이 대기면 hda와 navi도 회색으로 그냥 대기하면 되"): the HDA icon follows the openpilot
      # MAIN alone (engaged green, ready gray, MAIN off hidden), also without control authority (panda lets a copy show the
      # HDA icon gray, hyundai_canfd_ccnc_display_only). Before it was gray only while panda allowed controls, so in standby
      # it went hidden whenever always-on steering paused: rlog 000007b2 (2026-11-30) 113 HDA changes in standby, 49 of them
      # less than 1 s apart (hidden in 4,489 and gray in 3,876 standby frames).
      if (CC.latActive or long_engaged or long_ready or (keep and long_off)) and ccnc_161_nanos != self.ccnc_161_nanos_last and ccnc_fresh:
        cruise_icons = (hyundaicanfd.CCNC_CRUISE_ENGAGED if long_engaged else
                        hyundaicanfd.CCNC_CRUISE_READY if long_ready else
                        hyundaicanfd.CCNC_CRUISE_OFF if keep and long_off else None)
        hda_icon = None
        if self.stock_hda_sync is not None:
          hda_icon = (hyundaicanfd.CCNC_HDA_ICON_ACTIVE if long_engaged else
                      hyundaicanfd.CCNC_HDA_ICON_READY if long_ready else hyundaicanfd.CCNC_HDA_ICON_OFF)
        # no set speed yet (openpilot unset value 255 km/h): the stock camera unset value 255, also in mph
        set_speed_unset = hud_control.setSpeed * CV.MS_TO_KPH > CCNC_SET_SPEED_UNSET - 0.5
        ccnc_set_speed = CCNC_SET_SPEED_UNSET if set_speed_unset else set_speed_in_units
        # KOVA 11/30 (janpoo 05:58 "시동 후 대기 ... 속도부분은 회색으로 표시되지 않는데 같이 회색으로"): ready without a set speed
        # yet (from ignition, after a MAIN off and on) shows 0 gray instead of the unset value (janpoo 11/30 07:05 "0으로
        # 해줘", before 40 km/h); rlog 000007b2: 3,933 of 8,400 standby frames showed 255, all of them before a set speed.
        if set_speed_unset and cruise_icons is hyundaicanfd.CCNC_CRUISE_READY:
          ccnc_set_speed = CCNC_READY_SET_SPEED
        if cruise_icons is hyundaicanfd.CCNC_CRUISE_OFF:  # the openpilot MAIN off (kept camera): no set speed, like the stock MAIN off
          ccnc_set_speed = CCNC_SET_SPEED_UNSET
        # KOVA kova_handsnd_fix_1201 (janpoo 12/01 08:26): the stock LFA asks for the hands-off warning (stock_hda_road.py);
        # kova_beepfix_1204 (janpoo 12/04 08:31 "A"): also up to 0.3 s after its newest frame that asked (LfaHandsOffHold): it
        # took the request down 1-2 CCNC_0x161 frames before the chime ended (rlog 000007d4 07:46:28.56, 07:49:05.58-.63)
        lfa_nanos_now = getattr(CS, "lfa_stock_nanos", 0)
        stock_hands_off = bool(hda_judged.hands_off_clear_enabled and (  # KOVA kova_cardlight_1225: stock_hands_off_clear_enabled
          (lfa_nanos_now > 0 and 0 <= now_nanos - lfa_nanos_now <= LFA_HANDS_OFF_MAX_AGE_NS and
           lfa_hands_off(getattr(CS, "lfa_stock_frames", None) or [getattr(CS, "lfa_stock", {})])) or
          self.lfa_hands_off_hold.held(now_nanos)))
        lateral_hud = CC.latActive and self.lateral_hud_enabled(CC)
        lanes = (hud_control.leftLaneLineSeen, hud_control.rightLaneLineSeen,
                 hud_control.leftLaneChangeAvailable, hud_control.rightLaneChangeAvailable)
        # KOVA kova_txfix_1202 (janpoo 12/02 05:16, decision 1 = B): the LCA icons change only after 1 s (LcaIconHold)
        lca_icons = None
        lane_lines = None  # kova_lfapress2_1202: the lane lines too (hyundaicanfd.HOLD_LANE_LINES)
        if lateral_hud:
          lca_icons = self.lca_hold.update(now_nanos, (hyundaicanfd.ccnc_lca_icon(lanes[0], lanes[2]),
                                                      hyundaicanfd.ccnc_lca_icon(lanes[1], lanes[3])))
          if hyundaicanfd.HOLD_LANE_LINES:
            lane_lines = self.lane_hold.update(now_nanos, (hyundaicanfd.ccnc_lane_line(lanes[0], lanes[2]),
                                                           hyundaicanfd.ccnc_lane_line(lanes[1], lanes[3])))
          # KOVA kova_ev9hud_1231 (janpoo 12/31 '3. A'): on the EV9 and IONIQ 9 a lane departure warning blinks that line, a car in
          # that blind spot draws it orange, at once over the held lines (hyundaicanfd.ccnc_lane_line_warned). (getattr: tests with
          # SimpleNamespace hud or CarState.) KOVA kova_ev9hud_1231: 이탈 깜빡·사각지대 주황(바로, 기다린 값 위) — EV9·아이오닉 9 만
          if self.CP.carFingerprint in hyundaicanfd.LANE_LINE_WARNING_CARS:
            shown = lane_lines if lane_lines is not None else (hyundaicanfd.ccnc_lane_line(lanes[0], lanes[2]),
                                                               hyundaicanfd.ccnc_lane_line(lanes[1], lanes[3]))
            bsm_fresh = bool(getattr(CS.out, "blindspotFresh", False))
            lane_lines = (
              hyundaicanfd.ccnc_lane_line_warned(shown[0], bool(getattr(hud_control, "leftLaneDepart", False)),
                                                 bsm_fresh and bool(getattr(CS.out, "leftBlindspot", False)), self.frame),
              hyundaicanfd.ccnc_lane_line_warned(shown[1], bool(getattr(hud_control, "rightLaneDepart", False)),
                                                 bsm_fresh and bool(getattr(CS.out, "rightBlindspot", False)), self.frame))
        else:
          self.lca_hold.reset()
          self.lane_hold.reset()
        # kova_hdaset_1202 (plan B): the cluster lane curvature from the openpilot curvature while openpilot steers, with the
        # stock HDA sync (hyundaicanfd.ccnc_curvature); otherwise the camera's (panda puts it into ADRV_0x1ea too)
        # KOVA kova_hudcurve_1222 (janpoo 12/22 'A'): the camera's while it draws one or drew one within 2 s, else the openpilot
        # curvature (hyundaicanfd.LaneCurvatureSource). KOVA kova_hudcurve_1222: 카메라 굽음이 있으면(0 된 뒤 2초 안 포함) 카메라 값
        # KOVA kova_hudcurve_1222_lc (janpoo 12/22 16:04 B): the camera's in every case once it drew one since the start, ours
        # only while it never did. KOVA kova_hudcurve_1222_lc: 한 번이라도 본 뒤로는 늘 카메라 값
        lane_curvature = None
        if CC.latActive and self.stock_hda_sync is not None and hyundaicanfd.DRAW_LANE_CURVATURE:
          lane_curvature = self.lane_curvature_source.lane_curvature(self.frame, CC.actuators.curvature, CS.out.vEgo)
        # kova_lanemode2_1202: the cluster LKA icon shows the kovapilot lane centering while openpilot steers (the same
        # lateral_hud as the green LFA icon), else the camera's
        lka_icon = None
        if lateral_hud and hyundaicanfd.DRAW_LKA_ICON:
          lka_icon = hyundaicanfd.ccnc_lka_icon(bool(getattr(hud_control, "laneCentering", False)))
        # kova_lcdisplay_1205: the lane change arrows and the target lane kovapilot decided (hudControl), only while openpilot
        # steers (the same lateral_hud); else the camera's
        lane_change_arrows = lane_change_targets = None
        if lateral_hud and hyundaicanfd.DRAW_LANE_CHANGE_DISPLAY:
          lane_change_arrows, lane_change_targets = hyundaicanfd.ccnc_lane_change_display(hud_control)
        can_sends.append(hyundaicanfd.create_ccnc_hands_on_cleared(
          self.packer, self.CAN, CS.ccnc_161, lateral_hud,
          clear_hands_on=CC.latActive, set_speed=ccnc_set_speed if cruise_icons is not None else None,
          cruise_icons=cruise_icons, distance_bars=hud_control.leadDistanceBars,
          lead_followed=long_engaged and hud_control.leadVisible,
          navigation_active=long_engaged and hud_control.navigationActive,
          lanes=lanes,
          lateral_off=bool(getattr(hud_control, "lateralOff", False)),
          hda_icon=hda_icon, lfa_ready=not (keep and long_off) or self.stock_hda_sync.lat_target,
          hide_lead=bool(self.stock_hda_sync is not None and not long_engaged), stock_hands_off=stock_hands_off,
          lca_icons=lca_icons, clear_lane_change_prompt=CC.latActive, lane_lines=lane_lines,
          lane_curvature=lane_curvature, lka_icon=lka_icon,
          lane_change_arrows=lane_change_arrows, lane_change_targets=lane_change_targets,
          # kova_advmsg_1203: with openpilot longitudinal the stock cruise, lane change assist and HDA/LFA off texts go (panda
          # clears the same list in every camera frame, so a copy without control authority stays display only)
          clear_adas_texts=bool(self.CP.openpilotLongitudinalControl),
          # KOVA kova_lfagreen3_1208: the camera green LFA icon gray unless openpilot steers
          stock_lfa_green=self.stock_lfa_green_enabled()))
      self.ccnc_161_nanos_last = ccnc_161_nanos

      # KOVA kova_lfagreen3_1208 (janpoo 12/08 13:37 '콤마가 조향할 때 보내주면 돼'): with STOCK_LFA_GREEN one copy of each new camera
      # LFAHDA_CLUSTER frame with its LFA_ICON green while openpilot steers (the same lateral_hud as the green CCNC_0x161 LFA icon),
      # else the camera's with green shown gray; panda keeps it and puts only that field into the camera frames it forwards.
      # KOVA kova_lfagreen3_1208: 카메라 0x1E0 새 장마다 사본 하나(LFA 칸만, 콤마 조향 때 초록·아니면 초록만 회색).
      # KOVA kova_handsoffpop_1213: while openpilot steers (CC.latActive, as CCNC_0x161 ALERTS_2) the copy has the camera hands-off
      # popup (hyundaicanfd.LFAHDA_HANDS_OFF_POPUPS) and the chime as 0. KOVA kova_handsoffpop_1213: 조향 중 사본은 팝업·경고음 0.
      if self.stock_lfa_green_enabled():
        lfahda_nanos = getattr(CS, "lfahda_cam_nanos", 0)
        lfahda_fresh = now_nanos is not None and 0 <= now_nanos - lfahda_nanos <= CCNC_COPY_MAX_AGE_NS
        if lfahda_nanos != self.lfahda_cam_nanos_last and lfahda_fresh:
          can_sends.append(hyundaicanfd.create_lfahda_cluster_copy(self.packer, self.CAN, getattr(CS, "lfahda_cam", {}),
                                                                   CC.latActive and self.lateral_hud_enabled(CC),
                                                                   clear_hands_off=CC.latActive))
        self.lfahda_cam_nanos_last = lfahda_nanos

      # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): with LANE_DEPARTURE_HAPTIC the wheel
      # vibration while kovapilot warns a lane departure (hudControl.left/rightLaneDepart, controlsd) on a side whose turn signal is
      # off (carrot hyundaicanfd.py 1574-1575); the copies go out in fast_sends with each new camera CCNC_0x162 frame. Off: nothing.
      # KOVA kova_ldwvib_1209: 비트 켬이면 그쪽 깜빡이가 꺼진 쪽 이탈 경고 때만 진동 요청(사본은 fast_sends 가 카메라 0x162 새 장마다).
      if self.lane_departure_haptic_enabled():
        self.ldw_vibrate = bool((hud_control.leftLaneDepart and not CS.out.leftBlinker) or
                                (hud_control.rightLaneDepart and not CS.out.rightBlinker))

      # KOVA (stock_hda_road.py): while openpilot steers, one copy of each new stock LFA frame without the camera
      # hands-off warning (every frame read in this controller frame, in the stock order), and with openpilot
      # longitudinal one copy of each new navigation road info frame with the highway road class.
      # CarParams.alternativeExperience is read here: the host sets it after the controller exists.
      lfa_nanos = getattr(CS, "lfa_stock_nanos", 0)
      # KOVA kova_cardlight_1225: hda_judged = stock_hands_off_clear_enabled / stock_hda_road_enabled of this step
      if CC.latActive and hda_judged.hands_off_clear_enabled and new_frame(lfa_nanos, self.lfa_stock_nanos_last, now_nanos):
        for lfa in getattr(CS, "lfa_stock_frames", None) or [CS.lfa_stock]:
          can_sends.append(create_lfa_hands_off_cleared(self.packer, self.CAN, lfa))
      self.lfa_stock_nanos_last = lfa_nanos
      nav_nanos = getattr(CS, "nav_road_nanos", 0)
      if hda_judged.road_enabled and new_frame(nav_nanos, self.nav_road_nanos_last, now_nanos):
        can_sends.append(create_nav_road_highway(self.packer, self.CAN, CS.nav_road))
      self.nav_road_nanos_last = nav_nanos

      if not self.stock_hda_sync_checked:
        self.stock_hda_sync_checked = True
        if stock_hda_sync_enabled(self.CP):
          # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): the LFA-only car (setting off) holds the target over always-on pauses
          # only while the LFA button has it engaged (stock_hda_sync.py)
          # KOVA kova_lfabtn_1208: LFA 로만 켜는 차(설정 끔)는 LFA 로 켠 항시 조향 동안만 쉼 붙잡기(stock_hda_sync.py)
          self.stock_hda_sync = StockHdaSync(self.CP, bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL),
                                             lfa_only=bool(kova_flags(self.CP) & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY))
      if self.stock_hda_sync is not None:
        if self.steer_stock_info_enabled():  # KOVA kova_stockinfo_1209: the newest camera ADRV_0x1ea for the restart
          self.stock_hda_sync.adrv_1ea = self.adrv_1ea
        self.stock_hda_sync.update(self.frame, CC, CS, now_nanos)
        hda_button = self.stock_hda_sync.press_copy(self.frame, CS)
        if hda_button == IDLE:
          can_sends.append(create_button_copy(self.packer, self.CAN, next_button_counter(CS.buttons_counter), "CRUISE_BUTTONS", 0))
        elif hda_button is not None:
          can_sends.append(create_stock_hda_button(self.packer, self.CAN, next_button_counter(CS.buttons_counter), hda_button))
        # kova_hdasync_1201: the carrot 0x4B9 wake up frames while the camera HDA is off (stock_hda_sync.py camera_4b9)
        frame_4b9 = camera_4b9(self.frame, CS, now_nanos, self.CAN)
        if frame_4b9 is not None:
          can_sends.append(frame_4b9)

      if not self.stock_auto_cruise_checked:
        self.stock_auto_cruise_checked = True
        if stock_auto_cruise_enabled(self.CP):
          self.stock_auto_cruise = StockAutoCruise()
      if self.stock_auto_cruise is not None:
        self.stock_auto_cruise.allowed = self.stock_auto_cruise_allowed
        self.stock_auto_cruise.no_lead_min_kph = self.auto_cruise_no_lead_min_kph  # KOVA kova_lowspeedlead_1220
        self.stock_auto_cruise.min_speed_lead = self.auto_cruise_min_speed_lead  # KOVA kova_minspeed_1227
        self.stock_auto_cruise.update(self.frame, CC, CS)
        cruise_button = self.stock_auto_cruise.press_copy(self.frame, CS)
        if cruise_button is not None:
          can_sends.append(create_stock_hda_button(self.packer, self.CAN, next_button_counter(CS.buttons_counter), cruise_button))
    else:
      can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, self.lateral_hud_enabled(CC),
                                                             apply_steer_req, apply_torque))

    # prevent LFA from activating on LKA steering cars by sending "no lane lines detected" to ADAS ECU
    if self.frame % 5 == 0 and lka_steering:
      can_sends.append(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                                        self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))

    # LFA and HDA icons
    if self.frame % 5 == 0 and not angle_steering and (not lka_steering or lka_steering_long):
      can_sends.append(hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, self.lateral_hud_enabled(CC)))

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

    if self.CP.openpilotLongitudinalControl:
      if lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame))
      elif not angle_steering:
        # KOVA kova_fcaicon_1229 (janpoo 12/29 10:08:44 글 1587276150751756449 '3', 10:14:20 글 1587277559333396552 '승인 A'): the camera's
        # own AEB_SETTING 3 instead of 1, so the cluster does not show the orange FCA off lamp while openpilot does the longitudinal control;
        # the other fields, the even frames and the bus stay. KOVA kova_fcaicon2_1229 (janpoo 12/29 12:11:38 글 1587307078060605683 '1. B',
        # 13:33:43 글 1587327735221588102 '진행해'): every car of this non-HDA2, non-angle path - the camera SCC cars and the radar SCC cars too
        # (init disables their radar for openpilot longitudinal, so their stock FCA is off and the cluster no longer says so; janpoo: the
        # Sorento already shows no lamp, cause unverified). HDA2 above keeps 1.
        # KOVA kova_fcaicon_1229·kova_fcaicon2_1229: 이 길의 모든 차(카메라 SCC·레이더 SCC)에 카메라 평소 값 3(계기판 주황 FCA 꺼짐 등 안 켬)
        # — 레이더 SCC 차는 레이더를 꺼서 순정 긴급 제동이 꺼져 있어도 계기판이 안 알림(쏘렌토는 이미 안 보인다는 말씀, 까닭 미확인). HDA2 는 1 그대로.
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame,  # KOVA kova_fcaicon2_1229
                                                               aeb_setting=hyundaicanfd.AEB_SETTING_ACTIVE_ASSIST))  # KOVA kova_fcaicon2_1229
      if self.frame % 2 == 0:
        hold = None
        if angle_steering:
          hold = self.standstill_hold.update(bool(getattr(CC, "kovaStandstillHold", False)), bool(getattr(CC, "longActive", False)),
                                             accel, self.accel_last, slope_accel(getattr(CC, "orientationNED", [])))
        # KOVA kova_longsm4_1231: the stop form (canfd_stop_form.py) with its bit, never with the hold frame (that frame as before).
        # KOVA kova_longsm4_1231: 정차 칸 꼴 — 비트 있을 때만, 붙잡기 장은 그대로.
        stop_form = (StopForm(float(CS.out.vEgo), float(getattr(CC, "kovaPlanJerk", 0.0)))
                     if self.flag_stop_form and hold is None else None)
        if self.flag_long_candidate:
          if self.scc_counter is None:
            self.scc_counter = (int(CS.cruise_info.get("COUNTER", 0)) + 1) % 0x100
          else:
            self.scc_counter = (self.scc_counter + 1) % 0x100
          can_sends.append(hyundaicanfd.create_acc_control_from_stock(
            self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
            set_speed_in_units, hud_control, CS.cruise_info, self.scc_counter, hold=hold,
            # KOVA kova_stopaeb2_1206 E1: down at jerk 10 while openpilot brakes for a standing lead it may hit
            emergency=bool(getattr(CC, "kovaStoppedLeadBrake", False)),
            stop_form=stop_form,  # KOVA kova_longsm4_1231
          ))
        else:
          can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping,
                                                           CC.cruiseControl.override, set_speed_in_units, hud_control,
                                                           hold=hold, stop_form=stop_form))  # KOVA kova_longsm4_1231
        # with the hold frame the jerk step goes on from the value it sent
        self.accel_last = accel if hold is None else hold.accel
    else:
      # button presses
      if not angle_steering and (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          # Here we send ACC message to cancel, not buttons. Don't delay
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info))
            self.last_button_frame = self.frame
          elif self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    return can_sends
