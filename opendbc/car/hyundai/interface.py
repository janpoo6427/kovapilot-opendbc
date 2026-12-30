from opendbc.car import Bus, get_safety_config, structs, uds
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import (CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, DBC,
                                       HyundaiCanFDEcuDisableStrategy, HyundaiFlags, HyundaiSafetyFlags)
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR, group3_present
from opendbc.car.hyundai.radar_interface import denso_radar_present  # KOVA kova_sorfixb_1230: the Denso front radar tracks
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the KOVA flags are in CarParams.kovaFlags
# KOVA kova_adrvonly2_1210: 우리 표시(각도 조향·종방향 후보·레이더 묶음 3·0x162·SPAS 깜빡이)는 kovaFlags 칸에서 세우고 읽음
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.car.hyundai.radar_scc_moved import RadarSccKept, apply_radar_scc_moved, radar_scc_longitudinal_rests
from opendbc.car.hyundai.radar_scc_moved import SccRxHint, apply_scc_rx_hint  # KOVA kova_seltos_buscache_1220
from opendbc.car.hyundai.spas_blinker import SPAS_MSGS, spas_blinker_present
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.radar_interface import RadarInterface
from opendbc.car.hyundai.trailer import TrailerStateObserver

ButtonType = structs.CarState.ButtonEvent.Type
Ecu = structs.CarParams.Ecu

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise)

# Source-level staging gates for capability-qualified CAN-FD angle and
# longitudinal control. These deliberately are not Params: changing either
# requires review and a new build. The passive message topology is still
# required below, and release builds remain fail-closed for lateral.
# Longitudinal is only offered (alphaLongitudinalAvailable); it stays inactive
# until the user enables the existing alpha longitudinal preference.
ENABLE_CANFD_LATERAL_STAGING = True
ENABLE_CANFD_LONGITUDINAL_STAGING = True


SIDE_CELLS_ADDR = 0x162  # CCNC_0x162, the stock camera's surrounding-vehicle cells
SIDE_CELLS_LEN = 32


def side_cells_present(cam_fingerprint) -> bool:
  """CCNC_0x162 with its CAN-FD length on the camera bus (flag CANFD_SIDE_CELLS)."""
  return isinstance(cam_fingerprint, dict) and cam_fingerprint.get(SIDE_CELLS_ADDR) == SIDE_CELLS_LEN


ADRV_HOLD_FP_ADDR = 0x1EA  # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 1: ADRV_0x1ea, the camera frame the car holds a turn signal by
ADRV_HOLD_FP_LEN = 32


def adrv_hold_fp_present(cam_fingerprint) -> bool:
  """KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 1: ADRV_0x1ea with its CAN-FD length on the camera bus
  (kovaFlags CANFD_ADRV_HOLD_FP, like side_cells_present; carrot sets its CANFD_INDICATOR_HOLD the same way).
  KOVA kova_adrvonly2_1210: 시동 지문 카메라 버스에 0x1EA 32 B."""
  return isinstance(cam_fingerprint, dict) and cam_fingerprint.get(ADRV_HOLD_FP_ADDR) == ADRV_HOLD_FP_LEN


# KOVA: copies of stock frames that panda may drop by design (only ever sent on angle steering CAN-FD, towards the car)
COPY_TX_ADDRS = frozenset((0x12A, 0x161, 0x4A3))
# KOVA: copies towards the camera that panda may drop by design: the camera MDPS mirror 0xEA (panda passes it only when
# it matches the current or previous stock MDPS frame, a late copy is dropped), the CRUISE_BUTTONS press copies 0x1CF and
# the navigation road info 0x4A3. In the 11/29 drive 000007b0 two always-on steering "TAKE CONTROL" offs (343.2 s, 449.2 s)
# came from 5 and 7 dropped 0xEA mirror frames in one pandaStates interval; panda dropped no steering frame (0xCB) then.
# KOVA: 카메라 쪽으로 보내는 사본(0xEA MDPS 거울·0x1CF 버튼·0x4A3)도 판다가 일부러 버릴 수 있다. 000007b0에서
# 항시 조향 꺼짐 2번은 늦어서 버려진 0xEA 거울 5·7개 때문이었고, 그때 조향 프레임(0xCB)은 하나도 안 막혔다.
COPY_TX_CAM_ADDRS = frozenset((0xEA, 0x1CF, 0x4A3))
REJECTED_SRC_OFFSET = 192  # pandad marks a TX frame panda rejected with src = bus + 192


def k8_hybrid_car_params(ret: structs.CarParams, cam_fingerprint) -> None:
  """KOVA kova_k8prep_1204 (janpoo 2026-12-04 19:54, 19:57): the Kia K8 hybrid (KIA_K8_HEV_1ST_GEN, the car carrot
  registers) differs from the other CAN-FD cars only in its CAN; the feature computation stays the same. Only this platform
  is changed here, after every shared CAN-FD check (the angle steering path and its panda conditions are untouched).
  - Stock cruise only (decision 1A): openpilot longitudinal is not offered. On this LKA steering car it would disable the
    ADAS ECU (0x730), which also turns off the stock AEB/FCW.
  - An angle steering K8 (the camera sends LFA_ALT 0xCB) that the CAN-FD angle steering profile does not take (it needs the
    EV accelerator 0x35, panda's angle mode takes EV cars only): no control at all, dashcam only (decision 3A), until an
    angle path is made for it. The torque path would send a torque command to an angle steering MDPS.

  KOVA: K8 하이브리드(carrot 등록 차)는 다른 CAN-FD 차와 CAN만 다르고 기능 연산은 같다. 여기서는 이 플랫폼만, 공통 CAN-FD
  판단이 다 끝난 뒤에 바꾼다(각도 조향 길·판다 각도 조건은 그대로).
  - 순정 크루즈만(정할 것 1A): 콤마 종방향을 내놓지 않는다. 이 차(LKA 조향)에서는 ADAS ECU(0x730)를 꺼야 해 순정 긴급제동·
    전방 경고도 같이 꺼진다.
  - 카메라가 LFA_ALT(0xCB)를 보내는 각도 조향 K8인데 각도 프로필이 안 맞으면(EV 가속 페달 0x35가 있어야 함, 판다 각도 모드는
    EV만): 그 길을 만들 때까지 조향·크루즈 모두 안 함(대시캠, 정할 것 3A). 토크 길은 각도 조향 MDPS에 토크 명령을 보낸다.
  """
  ret.alphaLongitudinalAvailable = False
  ret.openpilotLongitudinalControl = False
  ret.pcmCruise = True
  ret.safetyConfigs[-1].safetyParam &= ~HyundaiSafetyFlags.LONG.value
  if 0xCB in cam_fingerprint and not ret.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
    ret.dashcamOnly = True
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  def __init__(self, CP: structs.CarParams):
    super().__init__(CP)
    flags = CP.flags
    angle_canfd = bool(flags & HyundaiFlags.CANFD and kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    self.trailer_observer = TrailerStateObserver(CanBus(CP).ECAN) if angle_canfd else None
    self.copy_rejected_src = CanBus(CP).ECAN + REJECTED_SRC_OFFSET if angle_canfd else None
    self.copy_rejected_cam_src = CanBus(CP).CAM + REJECTED_SRC_OFFSET if angle_canfd else None
    # KOVA: a turn signal frame later than panda allows after its stock frame is dropped by design (spas_blinker.py)
    self.spas_rejected_src = CanBus(CP).ECAN + REJECTED_SRC_OFFSET if kova_flags(CP) & HyundaiKovaFlags.SPAS_BLINKER else None
    self.copy_tx_rejected = 0

  def update(self, can_packets):
    ret = super().update(can_packets)
    if self.trailer_observer is not None:
      ret.trailerState = self.trailer_observer.update(can_packets)
    # KOVA: count the rejected stock-frame copies, so the host can tell them from panda refusing the steering frames
    if self.copy_rejected_src is not None or self.spas_rejected_src is not None:
      src = self.copy_rejected_src
      cam_src = self.copy_rejected_cam_src
      spas_src = self.spas_rejected_src
      # card passes plain (address, dat, src) tuples here, not CanData
      for _, frames in can_packets:
        for address, _, frame_src in frames:
          if ((frame_src == src and address in COPY_TX_ADDRS) or (frame_src == cam_src and address in COPY_TX_CAM_ADDRS) or
              (frame_src == spas_src and address in SPAS_MSGS)):
            self.copy_tx_rejected += 1
      ret.copyTxRejected = self.copy_tx_rejected
    return ret

  DRIVABLE_GEARS = (structs.CarState.GearShifter.sport, structs.CarState.GearShifter.manumatic)
  KOVA_RADAR_SCC_MOVED = True  # KOVA kova_sorentolongimpl_1207: _get_params takes kova_radar_scc_moved

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs,
                  kova_radar_scc_moved: bool | RadarSccKept | SccRxHint = False) -> structs.CarParams:
    ret.brand = "hyundai"

    if ret.flags & HyundaiFlags.CANFD:
      # Shared configuration for CAN-FD cars

      # "LKA steering" if LKAS or LKAS_ALT messages are seen coming from the camera.
      # Generally means our LKAS message is forwarded to another ECU (commonly ADAS ECU)
      # that finally retransmits our steering command in LFA or LFA_ALT to the MDPS.
      # "LFA steering" if camera directly sends LFA to the MDPS
      cam_can = CanBus(None, fingerprint).CAM
      lka_steering = 0x50 in fingerprint[cam_can] or 0x110 in fingerprint[cam_can]
      CAN = CanBus(None, fingerprint, lka_steering)

      def messages_match(required_messages):
        return all(
          fingerprint[getattr(CAN, requirement.role.value)].get(requirement.address) == requirement.dlc
          for requirement in required_messages
        )

      # Angle steering, and openpilot longitudinal on angle steering cars, follow the messages the car
      # sends (bus, address and length), not the platform or its firmware versions. panda safety's angle
      # steering mode does not accept LKA steering message cars.
      if not lka_steering and messages_match(CANFD_ANGLE_STEERING_PROFILE.required_messages):
        ret.kovaFlags |= HyundaiKovaFlags.CANFD_ANGLE_STEERING.value
        longitudinal_profile = CANFD_ANGLE_LONGITUDINAL_PROFILE
        if longitudinal_profile.configured and messages_match(longitudinal_profile.required_messages):
          ret.kovaFlags |= HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE.value

      ret.alphaLongitudinalAvailable = not (ret.flags & HyundaiFlags.CANFD_NO_RADAR_DISABLE)
      if lka_steering and Ecu.adas not in [fw.ecu for fw in car_fw]:
        # this needs to be figured out for cars without an ADAS ECU
        ret.alphaLongitudinalAvailable = False

      # front radar object list (group 3): only when every slot was seen with its CAN-FD length
      if group3_present(fingerprint.get(CAN.ACAN, {})):
        ret.kovaFlags |= HyundaiKovaFlags.CANFD_RADAR_GROUP3.value

      # stock surrounding-vehicle cells: only when CCNC_0x162 was seen on the camera bus with its CAN-FD length
      if side_cells_present(fingerprint.get(CAN.CAM, {})):
        ret.kovaFlags |= HyundaiKovaFlags.CANFD_SIDE_CELLS.value

      if 0x1ba in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HAS_BSM.value

      # Check if the car is hybrid. Only HEV/PHEV cars have 0xFA on E-CAN.
      if 0xFA in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HYBRID.value
      # KOVA kova_k8prep_1204: on the K8 hybrid only, ACCELERATOR_ALT (0x105) on the E-CAN also marks the hybrid powertrain
      # (carrot's check), so panda reads its gas pedal from 0x105 (HYBRID_GAS). Every other car keeps the 0xFA check alone:
      # newer ICE CAN-FD cars send 0x105 too (commaai/opendbc#1891, db8f4cff).
      # KOVA: K8 하이브리드에서만 E-CAN 0x105도 하이브리드로 본다(carrot 방식, 판다가 가속 페달을 0x105에서 읽음). 다른 차는
      # 지금처럼 0xFA만 본다 — 새 가솔린 CAN-FD 차도 0x105를 보내기 때문(upstream #1891).
      elif candidate == CAR.KIA_K8_HEV_1ST_GEN and 0x105 in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HYBRID.value

      if lka_steering:
        # detect LKA steering
        ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG.value
        if 0x110 in fingerprint[CAN.CAM]:
          ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
      else:
        # no LKA steering
        if 0x1cf not in fingerprint[CAN.ECAN]:
          ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value
        if not ret.flags & HyundaiFlags.CANFD_RADAR_SCC:
          ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value

      # Some LKA steering cars have alternative messages for gear checks
      # ICE cars do not have 0x130; GEARS message on 0x40 or 0x70 instead
      if 0x130 not in fingerprint[CAN.ECAN]:
        if 0x40 not in fingerprint[CAN.ECAN]:
          ret.flags |= HyundaiFlags.CANFD_ALT_GEARS_2.value
        else:
          ret.flags |= HyundaiFlags.CANFD_ALT_GEARS.value

      cfgs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiCanfd), ]
      if CAN.ECAN >= 4:
        cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
      ret.safetyConfigs = cfgs

      if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG.value
        if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT.value
      if ret.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ALT_BUTTONS.value
      if ret.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
      if ret.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ANGLE_STEERING.value

      # KOVA steering.auto_blinker: the car takes a turn signal in SPAS2 (spas_blinker.py). Only marks the car; the panda
      # flag CANFD_SPAS_BLINKER is set per session by kovapilot from the setting.
      if spas_blinker_present(ret.flags, fingerprint.get(CAN.ECAN, {})):
        ret.kovaFlags |= HyundaiKovaFlags.SPAS_BLINKER.value  # KOVA kova_adrvonly2_1210: was CarParams.kovaSpasBlinker
      # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 1: the driver's turn signal hold by the camera ADRV_0x1ea only on
      # a camera SCC angle steering car whose camera sent that frame with 32 bytes in this start's fingerprint.
      # KOVA kova_adrvonly2_1210: 카메라 SCC 각도 조향 차 중 시동 지문 카메라 버스에 0x1EA 32 B 가 있으면 표시(그 차만 0x1EA 유지).
      if (ret.flags & HyundaiFlags.CANFD_CAMERA_SCC and ret.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING and
          adrv_hold_fp_present(fingerprint.get(CAN.CAM, {}))):
        ret.kovaFlags |= HyundaiKovaFlags.CANFD_ADRV_HOLD_FP.value

    else:
      # Shared configuration for non CAN-FD cars
      ret.alphaLongitudinalAvailable = not (ret.flags & (HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL))
      if 0x58b in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_BSM.value

      # Send LFA message on cars with HDA
      if 0x485 in fingerprint[2]:
        ret.flags |= HyundaiFlags.SEND_LFA.value

      # These cars use the FCA11 message for the AEB and FCW signals, all others use SCC12
      if 0x38d in fingerprint[0] or 0x38d in fingerprint[2]:
        ret.flags |= HyundaiFlags.USE_FCA.value

      # KOVA kova_sorentolongimpl_1207 (janpoo 12/07 14:04:50 decision 1 A, radar_scc_moved.py): a radar rewired to bus 2,
      # as kovapilot's check found it at an earlier start, on a car comma keeps from longitudinal with FCA11: the camera SCC
      # path below (safety param 8, cruise on bus 2, stock FCA11/FCA12 forwarded, no radar disable) and openpilot
      # longitudinal offered (LEGACY stays out). Without the check result every car is as before.
      # KOVA: 레이더를 버스 2로 옮긴 차(kovapilot 확인값·범위 A·FCA11)만 아래 카메라 SCC 길 + 종방향 내놓음. 확인값 없으면 그대로.
      apply_radar_scc_moved(ret, kova_radar_scc_moved)
      # KOVA kova_seltos_buscache_1220 (janpoo 12/20 17:54, radar_scc_moved.py): a Seltos whose kept moved result cannot be bound
      # to this start's vehicle (VIN unknown) reads the radar cruise messages on bus 2 (CAMERA_SCC only; it rests longitudinal).
      # KOVA: VIN 모를 때 셀토스 개조 확인값은 버스 2 읽기(카메라 SCC 수신)만, 종방향은 쉼.
      apply_scc_rx_hint(ret, kova_radar_scc_moved)

      if ret.flags & HyundaiFlags.LEGACY:
        # these cars require a special panda safety mode due to missing counters and checksums in the messages
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiLegacy)]
      else:
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundai, 0)]

      if ret.flags & HyundaiFlags.CAMERA_SCC:
        ret.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

      # These cars have the LFA button on the steering wheel
      if 0x391 in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_LDA_BUTTON.value

      # KOVA kova_sorfixb_1230 (janpoo 12/30 16:46:11 message 1587738561023709340 'like the longitudinal decision, look at the CAN
      # data and use the radar tracks by themselves when the conditions hold', 17:26:47 message 1587748775873609731): the Denso
      # front radar tracks (2018-2019 Sorento UM DNMWR006, carrot 86bc2346) when this start's fingerprint has 0x500-0x507 on bus 1,
      # each with 8 bytes, on a platform without a radar DBC (radar_interface.py denso_radar_present). Nothing stored.
      # KOVA: 레이더 DBC 없는 CAN 차종에서 시동 지문 버스 1 에 0x500~0x507 이 모두 8 B 면 Denso 트랙 표시(저장 0).
      if denso_radar_present(DBC[ret.carFingerprint], fingerprint.get(1, {})):
        ret.kovaFlags |= HyundaiKovaFlags.DENSO_RADAR.value

    # Common lateral control setup

    ret.centerToFront = ret.wheelbase * 0.4
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4
    if ret.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
      ret.steerControlType = structs.CarParams.SteerControlType.angle
    else:
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    if ret.flags & HyundaiFlags.ALT_LIMITS:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS.value

    if ret.flags & HyundaiFlags.ALT_LIMITS_2:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS_2.value

      # see https://github.com/commaai/opendbc/pull/1137/
      ret.dashcamOnly = True

    # Common longitudinal control setup

    if ret.kovaFlags & HyundaiKovaFlags.CANFD_RADAR_GROUP3:
      ret.radarUnavailable = False
    # KOVA kova_sorfixb_1230: the Denso front radar tracks (above); nothing below in _get_params sets radarUnavailable again
    elif ret.kovaFlags & HyundaiKovaFlags.DENSO_RADAR:
      ret.radarUnavailable = False
    else:
      ret.radarUnavailable = RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[ret.carFingerprint]
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    # KOVA kova_seltos_engage_1220 (janpoo 12/20 14:41 A, radar_scc_moved.py): a Seltos whose wiring this vehicle's check has
    # not decided rests openpilot longitudinal at this start (no LONG: no accel commands, no radar disable); the setting stays.
    # KOVA: 배선 확인 전 셀토스는 이 시동 콤마 종방향 쉼(LONG·가감속·레이더 끄기 0), 설정 칸은 그대로.
    if radar_scc_longitudinal_rests(ret, kova_radar_scc_moved):
      ret.openpilotLongitudinalControl = False
    ret.pcmCruise = not ret.openpilotLongitudinalControl
    ret.longitudinalActuatorDelay = 0.5

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.LONG.value
    if ret.flags & HyundaiFlags.HYBRID:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.HYBRID_GAS.value
    elif ret.flags & HyundaiFlags.EV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.EV_GAS.value
    elif ret.flags & HyundaiFlags.FCEV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.FCEV_GAS.value

    # Car specific configuration overrides

    if candidate == CAR.KIA_OPTIMA_G4_FL:
      ret.steerActuatorDelay = 0.2

    # Dashcam cars are missing a test route, or otherwise need validation
    # TODO: Optima Hybrid 2017 uses a different SCC12 checksum
    if candidate in (CAR.KIA_OPTIMA_H,):
      ret.dashcamOnly = True

    if ret.flags & HyundaiFlags.CANFD:
      # CAN-FD angle steering cars need the passive message topology checks above.
      # Longitudinal additionally needs the source-level gate and a profile that
      # keeps the stock SCC/ADAS ECUs running (no ECU disable), as carrot's
      # camera-SCC mode does. Stock AEB/FCW preservation is NOT verified on the
      # car (stock_aeb_fcw_status stays UNVERIFIED); it is no longer an
      # availability gate, and the user must still opt in.
      if ret.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
        lateral_staging_enabled = ENABLE_CANFD_LATERAL_STAGING and not is_release
        ret.alphaLongitudinalAvailable = (
          ENABLE_CANFD_LONGITUDINAL_STAGING and lateral_staging_enabled and not ret.dashcamOnly and
          bool(ret.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE) and
          CANFD_ANGLE_LONGITUDINAL_PROFILE.ecu_disable_strategy is HyundaiCanFDEcuDisableStrategy.NONE
        )
        ret.openpilotLongitudinalControl = ret.alphaLongitudinalAvailable and alpha_long
        ret.pcmCruise = not ret.openpilotLongitudinalControl
        if ret.openpilotLongitudinalControl:
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.LONG.value
        else:
          ret.safetyConfigs[-1].safetyParam &= ~HyundaiSafetyFlags.LONG.value

        if not lateral_staging_enabled:
          ret.dashcamOnly = True
          ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]

      if candidate == CAR.KIA_K8_HEV_1ST_GEN:
        k8_hybrid_car_params(ret, fingerprint[CAN.CAM])

      # KOVA kova_ev9impl_1205 (janpoo 2026-12-05 09:29, decision 3A): carrot and sunnypilot both steer the EV9 by angle. An
      # EV9 whose messages the CAN-FD angle steering profile does not take (an HDA2 LKAS_ALT EV9, no camera 0xCB, one length
      # off) would get the shared torque path, a torque command to an angle steering MDPS: dashcam only. dashcamOnly alone:
      # card then runs the car passive (noOutput, no ECU disable); the safety configs and the longitudinal fields stay what
      # the shared code chose (test_hyundai_k8 pins them for every other platform).
      # KOVA: 각도 프로필이 안 맞는 EV9(HDA2 LKAS_ALT 꼴·0xCB 없음·길이 하나 다름)는 대시캠만. dashcamOnly만 켜고(card가 passive·
      # noOutput으로 돌림) safetyConfigs·종방향 칸은 공통 판단 그대로 둔다.
      if candidate == CAR.KIA_EV9 and not ret.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
        ret.dashcamOnly = True

    return ret

  @staticmethod
  def init(CP, can_recv, can_send, communication_control=None):
    # 0x80 silences response
    if communication_control is None:
      communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.DISABLE_RX_DISABLE_TX, uds.MESSAGE_TYPE.NORMAL])

    keep_stock_scc_ecu = bool(CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC))
    if CP.openpilotLongitudinalControl and kova_flags(CP) & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE:
      keep_stock_scc_ecu |= CANFD_ANGLE_LONGITUDINAL_PROFILE.ecu_disable_strategy is HyundaiCanFDEcuDisableStrategy.NONE
    if CP.openpilotLongitudinalControl and not keep_stock_scc_ecu:
      addr, bus = 0x7d0, CanBus(CP).ECAN if CP.flags & HyundaiFlags.CANFD else 0
      if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, CanBus(CP).ECAN
      disable_ecu(can_recv, can_send, bus=bus, addr=addr, com_cont_req=communication_control)

    # for blinkers
    if CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      disable_ecu(can_recv, can_send, bus=CanBus(CP).ECAN, addr=0x7B1, com_cont_req=communication_control)

  @staticmethod
  def deinit(CP, can_recv, can_send):
    communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX, uds.MESSAGE_TYPE.NORMAL])
    CarInterface.init(CP, can_recv, can_send, communication_control)
