from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.values import TeslaSafetyFlags, TeslaFlags, CANBUS, CAR, DBC, GEN2_DAS_STATUS_ADDR, GEN2_REQUIRED_MSGS, UI_WARNING_ADDR
from opendbc.car.tesla.radar_interface import RadarInterface, RADAR_START_ADDR
from opendbc.car.tesla.values import HW45_GEN2_STEER_RATIO  # KOVA kova_teslasteer_1210
from opendbc.car.tesla.values import KOVA_PLATFORM_FLAGS, TeslaKovaFlags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.car.tesla.values import GEN2_CONTROL_PLATFORMS, GEN2_RECEIVE_PLATFORMS
from opendbc.car.tesla.values import GEN2_CONTROL_VEHICLE_MODEL  # KOVA kova_modelyl_1218


def has_gen2_layout(fingerprint) -> bool:
  return GEN2_DAS_STATUS_ADDR in fingerprint[CANBUS.autopilot_party] and UI_WARNING_ADDR not in fingerprint[CANBUS.party]


def has_das_steering_3_bit(fingerprint) -> bool:
  # These messages are only sent by the 3-bit DAS_steeringControlType firmware:
  # - HW3/HW4: DAS_redundantBrakingControl (0x489)
  # - HW2.5/HW3/HW4: DI_autonomyHealth (0x054)
  return 0x489 in fingerprint[CANBUS.autopilot_party] or 0x054 in fingerprint[CANBUS.party]


def gen2_missing_msgs(fingerprint) -> list[tuple[int, int]]:
  return [(bus, addr) for bus, addrs in GEN2_REQUIRED_MSGS.items() for addr in addrs if addr not in fingerprint[bus]]


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): the automatic cruise compares the real 0x3C2 page 1
  # idle frame byte for byte (the DBC leaves bits of it undefined), so it reads the raw frames of this update first; without the
  # setting (no auto_cruise) nothing changes. KOVA: 자동 크루즈는 진짜 쉼 장을 바이트까지 견줌 → 이번 갱신 원 장을 먼저 봄, 설정 끔이면 바뀜 0
  def update(self, can_packets):
    # KOVA kova_teslaacfix_1212 (janpoo 12/12 16:00:41 'A' 1581204129076875398 = 1581202545001365606 A, 1581206561693372478):
    # the controller is made at the first use (card sets the flag after the controller exists): from the first update, before observe
    # KOVA kova_teslaacfix_1212: 처음 쓸 때 만듦(card 는 컨트롤러를 만든 뒤 비트) — 첫 갱신부터, observe 앞에서
    make = getattr(self.CC, "auto_cruise_controller", None)
    auto_cruise = make() if make is not None else None
    if auto_cruise is not None:
      auto_cruise.observe(can_packets)
    # KOVA kova_teslatick_1219: the accelerator sync wheel tick reads the raw page 1 frames too (made at the first use, its flag only)
    # KOVA kova_teslatick_1219: 휠 올림도 이번 갱신 원 장을 먼저 봄(비트 없으면 바뀜 0)
    make_tick = getattr(self.CC, "set_speed_tick_controller", None)
    tick = make_tick() if make_tick is not None else None
    if tick is not None:
      tick.observe(can_packets)
    return super().update(can_packets)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "tesla"
    ret.steerControlType = structs.CarParams.SteerControlType.angle

    gen2_layout = has_gen2_layout(fingerprint)

    # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the KOVA flags are in CarParams.kovaFlags
    # (the platform's PASSIVE_ONLY from KOVA_PLATFORM_FLAGS, the Gen2 layout below). KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸에.
    ret.kovaFlags |= int(KOVA_PLATFORM_FLAGS.get(candidate, 0))
    if ret.kovaFlags & TeslaKovaFlags.PASSIVE_ONLY:
      # Identify the vehicle while its CAN layout and control paths are being validated.
      ret.dashcamOnly = True
      ret.radarUnavailable = True

      gen2_platform = gen2_layout and candidate in GEN2_RECEIVE_PLATFORMS
      if gen2_platform:
        ret.kovaFlags |= TeslaKovaFlags.GEN2_LAYOUT.value
        if 0x3F5 in fingerprint[CANBUS.vehicle]:
          ret.kovaFlags |= TeslaKovaFlags.GEN2_VEHICLE_BUS.value

      # A complete receive layout is necessary for the shared control path. The platform
      # must also be covered by the steering limits enforced by Panda.
      if (candidate not in GEN2_CONTROL_PLATFORMS or not gen2_platform or
          gen2_missing_msgs(fingerprint) or not has_das_steering_3_bit(fingerprint)):
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
        return ret

      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.tesla, TeslaSafetyFlags.GEN2_LAYOUT.value)]
      ret.steerLimitTimer = 0.4
      ret.steerActuatorDelay = 0.1
      ret.steerAtStandstill = True
      # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the complete Gen2 layout with
      # vehicle CAN (bus 1, GEN2_VEHICLE_BUS) is no longer dashcam only and uses the steer ratio fit to this car. Anything
      # missing returns above with dashcamOnly and noOutput as before.
      # KOVA kova_teslasteer_1210: Gen2 조건이 다 맞고 버스 1 이 있으면 대시캠을 풀고 조향비 14 — 하나라도 빠지면 위에서 대시캠·noOutput 그대로.
      if ret.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS:
        ret.dashcamOnly = False
        ret.steerRatio = HW45_GEN2_STEER_RATIO
        # KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 'YL 도 활성해줘'·05:50:10 'B'): a platform in GEN2_CONTROL_VEHICLE_MODEL (the Model Y L)
        # drives with that vehicle model (kova_modelyl_1218_b: its own specs and the steer ratio, ilufix 14.0): wheelbase, steer ratio, centre of
        # gravity and tire stiffness factor here, the per mass values from them in get_params. The HW4.5 is not in it (unchanged).
        # KOVA kova_modelyl_1218_b: Y L 제어 길 차량 모델 = 그 칸 값(Y L 제원 + 조향비 14.0(ilufix) — 축거·조향비·무게중심·타이어 강성 계수,
        # KOVA kova_modelyl_1218: 질량당 값은 get_params 가 셈) — 덮는 곳 여기 하나
        model = GEN2_CONTROL_VEHICLE_MODEL.get(candidate)
        if model is not None:
          ret.wheelbase = model.wheelbase
          ret.steerRatio = model.steerRatio
          ret.centerToFront = model.wheelbase * model.centerToFrontRatio
          ret.tireStiffnessFactor = model.tireStiffnessFactor
          ret.minSteerSpeed = model.minSteerSpeed
          ret.minEnableSpeed = model.minEnableSpeed
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09): openpilot longitudinal during TACC is offered like the stock lines below
        # (alpha, off by default: KovaLink 'openpilot longitudinal control', saved in P, from the next start), panda param 4 + 1
        # KOVA kova_teslalongimpl_1210: 콤마 종방향(TACC 동안 가감속도 콤마) — 아래 순정 세 줄과 같은 꼴(알파·기본 꺼짐·P 저장·다음 시동), 판다 4+1
        ret.alphaLongitudinalAvailable = True
        if alpha_long:
          ret.openpilotLongitudinalControl = True
          ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.LONG_CONTROL.value
        # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): a driver steering override
        # pauses steering instead of disengaging, always on this path (no setting): panda param + 8 (carstate, carcontroller, tesla.h)
        # KOVA kova_teslasoftovimpl_1211: 핸들 세게 잡으면 해제 대신 조향만 쉼 — 설정 없이 이 길에 늘 켬, 판다 + 8
        ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.GEN2_STEER_PAUSE.value
      return ret

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.tesla)]

    ret.steerLimitTimer = 0.4
    ret.steerActuatorDelay = 0.1
    ret.steerAtStandstill = True

    # Model X and HW 2.5 vehicles are missing DAS_settings
    if 0x293 not in fingerprint[CANBUS.autopilot_party]:
      ret.flags |= TeslaFlags.MISSING_DAS_SETTINGS.value

    # Radar support is intended to work for:
    # - Tesla Model 3 vehicles built approximately mid-2017 through early-2021
    # - Tesla Model Y vehicles built approximately mid-2020 through early-2021
    # - Vehicles equipped with the Continental ARS4-B radar (used on HW2 / HW2.5 / early HW3)
    # - Radar CAN lines must be tapped and connected to CAN bus 1 (normally not used for tesla vehicles)
    ret.radarUnavailable = RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[candidate]

    ret.alphaLongitudinalAvailable = True
    if alpha_long:
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.LONG_CONTROL.value

    # Tesla expanded DAS_steeringControl->DAS_steeringControlType to 3 bits: first in the FSD 14 builds for HW4 around 10-26-2025,
    # then in the other HW4 builds around 03-02-2026, and for HW3 and HW2.5 with 2026.8.6 around 04-03-2026.
    # The values were pushed to the right by 1 bit and kept the same definitions, plus 4 = FSD was added.
    # These messages are only sent by the 3-bit firmware:
    # - HW3/HW4: DAS_redundantBrakingControl (0x489)
    # - HW2.5/HW3/HW4: DI_autonomyHealth (0x054)
    das_steering_3_bit = has_das_steering_3_bit(fingerprint)

    ret.dashcamOnly = (candidate in (CAR.TESLA_MODEL_X,) or  # dashcam only, pending find invalidLkasSetting signal
                       (not das_steering_3_bit and not docs) or  # the car's software needs to be updated
                       gen2_layout)  # the Gen2 layout is only handled by the platform that is being validated for it

    return ret
