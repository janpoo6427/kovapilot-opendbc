from dataclasses import dataclass, field
from enum import Enum, IntFlag
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.structs import CarParams, CarState
from opendbc.car.docs_definitions import CarDocs, CarFootnote, CarHarness, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu


class Footnote(Enum):
  HW_TYPE = CarFootnote(
    "Model year 2019 can have HW2.5 or HW3, and model years 2023 and 2024 can have HW3 or HW4, depending on build date and factory. " +
    "To check which hardware type your vehicle has, look for " +
    "<b>Autopilot computer</b> under <b>Software -> Additional Vehicle Information</b> on your vehicle's touchscreen. </br></br>" +
    "See <a href=\"https://www.notateslaapp.com/news/2173/how-to-check-if-your-tesla-has-hardware-4-ai4-or-hardware-3\">this page</a> for more information.",
    Column.MODEL)

  SETUP = CarFootnote(
    "See more setup details for <a href=\"https://github.com/commaai/openpilot/wiki/tesla\" target=\"_blank\">Tesla</a>.",
    Column.MAKE, setup_note=True)


@dataclass
class TeslaCarDocsHW3(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.tesla_a]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.HW_TYPE, Footnote.SETUP])


@dataclass
class TeslaCarDocsHW4(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.tesla_b]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.HW_TYPE, Footnote.SETUP])


@dataclass
class TeslaPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.party: 'tesla_model3_party'})


class TeslaFlags(IntFlag):
  LONG_CONTROL = 1
  MISSING_DAS_SETTINGS = 4

  # deprecated flags
  # old 2-bit FW is now dashcammed
  DAS_STEERING_3_BIT_DEPRECATED = 2


# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the Tesla flags KOVA added, in
# CarParams.kovaFlags (opendbc/car/kova_flags.py), so TeslaFlags above has the stock members (commaai/opendbc 5cb4ca34). Same
# names as they had in TeslaFlags (8, 16, 32), new values from the lowest bit.
# KOVA kova_adrvonly2_1210: 우리가 더한 테슬라 표시는 CarParams.kovaFlags 칸에(위 TeslaFlags 는 순정 칸 그대로). 이름 그대로, 값은 1 부터.
class TeslaKovaFlags(IntFlag):
  # The platform is identified only while its CAN layout and control paths are being validated (KOVA_PLATFORM_FLAGS).
  PASSIVE_ONLY = 1
  # Gen2 bus layout observed in the fingerprint: DAS_status is sent as 0x399 instead of 0x39b,
  # UI_warning (0x311) is absent and DAS_settings is read from the party bus.
  GEN2_LAYOUT = 2
  # Vehicle CAN is connected on bus 1 (VCFRONT_lighting 0x3F5 seen): turn signals and door latches are read from it.
  GEN2_VEHICLE_BUS = 4


class CAR(Platforms):
  TESLA_MODEL_3 = TeslaPlatformConfig(
    [
      TeslaCarDocsHW3("Tesla Model 3 (with HW2.5) 2019"),
      TeslaCarDocsHW3("Tesla Model 3 (with HW3) 2019-23"),
      TeslaCarDocsHW4("Tesla Model 3 (with HW4) 2024-25"),
    ],
    CarSpecs(wheelbase=2.875, steerRatio=12.0),
    {Bus.party: 'tesla_model3_party', Bus.radar: 'tesla_radar_continental_generated'},
  )
  TESLA_MODEL_Y = TeslaPlatformConfig(
    [
      TeslaCarDocsHW3("Tesla Model Y (with HW3) 2020-24"),
      TeslaCarDocsHW4("Tesla Model Y (with HW4) 2023-25"),
    ],
    CarSpecs(wheelbase=2.890, steerRatio=12.0),
    {Bus.party: 'tesla_model3_party', Bus.radar: 'tesla_radar_continental_generated'},
  )
  # Uses the regular Model Y specs (wheelbase 2.890 m). The long-wheelbase Model Y L (3.040 m) is a
  # different vehicle and is not identified by this platform.
  TESLA_MODEL_Y_HW45 = TeslaPlatformConfig(
    [],
    TESLA_MODEL_Y.specs,
    {Bus.party: "tesla_model3_party", Bus.adas: "tesla_model3_vehicle"},
  )
  TESLA_MODEL_Y_L = TeslaPlatformConfig(
    [],
    # Tesla Model Y L owner's manual: 3040 mm wheelbase. The steering ratio is
    # a placeholder for the receive-only platform until measured.
    # KOVA kova_modelyl_1218_b: its control path drives with these specs and the steer ratio YL_GEN2_STEER_RATIO 14.0
    # (GEN2_CONTROL_VEHICLE_MODEL; kova_modelyl_1218_ilufix: 13.31 -> 14.0) / 제어 길 = 이 제원 + 조향비 14.0(아래 칸)
    CarSpecs(wheelbase=3.040, steerRatio=12.0),
    TESLA_MODEL_Y_HW45.dbc_dict.copy(),
  )
  TESLA_MODEL_X = TeslaPlatformConfig(
    [TeslaCarDocsHW4("Tesla Model X (with HW4) 2024")],
    CarSpecs(wheelbase=2.960, steerRatio=12.0),
  )


FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br".+,(?:[EYX]\d?[A-Z]*\d{3}|DL005|Y4OC\.E80\.\d{3})\.\d+(?:\.\d+)?",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.SUPPLIER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    )
  ]
)


class CANBUS:
  party = 0
  vehicle = 1
  autopilot_party = 2


GEAR_MAP = {
  "DI_GEAR_INVALID": CarState.GearShifter.unknown,
  "DI_GEAR_P": CarState.GearShifter.park,
  "DI_GEAR_R": CarState.GearShifter.reverse,
  "DI_GEAR_N": CarState.GearShifter.neutral,
  "DI_GEAR_D": CarState.GearShifter.drive,
  "DI_GEAR_SNA": CarState.GearShifter.unknown,
}


class CarControllerParams:
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    # EPAS faults above this angle
    360,  # deg
    # limit angle rate to both prevent a fault and for low speed comfort (~12 mph rate down to 0 mph)
    MAX_ANGLE_RATE=5,  # deg/20ms frame, EPS faults at 12 at a standstill
  )

  STEER_STEP = 2  # Angle command is sent at 50 Hz
  ACCEL_MAX = 2.0    # m/s^2
  ACCEL_MIN = -3.48  # m/s^2
  JERK_LIMIT_MAX = 4.9  # m/s^3, ACC faults at 5.0
  JERK_LIMIT_MIN = -4.9  # m/s^3, ACC faults at 5.0


class TeslaSafetyFlags(IntFlag):
  LONG_CONTROL = 1
  # Gen2 bus layout: panda does not expect UI_warning (0x311)
  GEN2_LAYOUT = 4
  # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): with GEN2_LAYOUT, a driver steering
  # override (hands-on level 3, above 5 Nm) pauses openpilot steering instead of disengaging (panda tesla.h)
  # KOVA kova_teslasoftovimpl_1211: Gen2 + 이 비트 = 핸들 세게(손 감지 3·5 Nm) 잡으면 해제 대신 조향만 쉼(판다 tesla.h)
  GEN2_STEER_PAUSE = 8

  # deprecated flags
  DAS_STEERING_3_BIT_DEPRECATED = 2


# Gen2 bus layout markers
GEN2_DAS_STATUS_ADDR = 0x399
UI_WARNING_ADDR = 0x311

# Messages that must be present in the fingerprint before the Gen2 layout is configured with the
# steering safety model. Missing any of them keeps the vehicle on the receive-only configuration.
GEN2_REQUIRED_MSGS: dict[int, tuple[int, ...]] = {
  CANBUS.party: (
    0x118,  # DI_systemStatus: gear, accelerator
    0x145,  # ESP_status: brake
    0x155,  # ESP_B: standstill, 2nd speed
    0x257,  # DI_speed
    0x286,  # DI_state: cruise, autopark
    0x293,  # DAS_settings: stock Autosteer setting
    0x370,  # EPAS3S_sysStatus: steering angle, hands on, EPS status
  ),
  CANBUS.vehicle: (
    0x102,  # VCLEFT_doorStatus: left door latches
    0x103,  # VCRIGHT_doorStatus: right door and trunk latches
    0x3F5,  # VCFRONT_lighting: turn signals
  ),
  CANBUS.autopilot_party: (
    0x129,  # SCCM_steeringAngleSensor: steering rate
    0x2B9,  # DAS_control: stock ACC, AEB
    0x399,  # DAS_statusGen2: blind spot
    0x488,  # DAS_steeringControl: stock LKAS
  ),
}

# Gen2 doors: latch states on vehicle CAN (bus 1). A door counts as closed only in LATCH_CLOSED (2), every other value
# (SNA, OPENED, CLOSING, OPENING, AJAR, TIMEOUT, DEFAULT, FAULT) reads as open. The front frunk has no latch here.
# VehicleStatus (0x1E5) bit 18 is not used for doors: on the target vehicle it stayed 0 with all doors closed
# (11/29 logs, and the first 6.8 s of the 11/30 drive).
GEN2_DOOR_LATCHES: tuple[tuple[str, str], ...] = (
  ("VCLEFT_doorStatus", "VCLEFT_frontLatchStatus"),
  ("VCLEFT_doorStatus", "VCLEFT_rearLatchStatus"),
  ("VCRIGHT_doorStatus", "VCRIGHT_frontLatchStatus"),
  ("VCRIGHT_doorStatus", "VCRIGHT_rearLatchStatus"),
  ("VCRIGHT_doorStatus", "VCRIGHT_trunkLatchStatus"),
)
DOOR_LATCH_CLOSED = 2

# DI_vehicleSpeed raw 4095 is "SNA" (tesla_model3_party.dbc VAL_ 599) and decodes to 4095 * 0.08 - 40 = 287.6 km/h
DI_SPEED_SNA_KPH = 4095 * 0.08 - 40

DBC = CAR.create_dbc_map()

STEER_THRESHOLD = 1

# KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): TESLA_MODEL_Y_HW45 Gen2 lateral
# activation values, used only on the Gen2 layout (CarParams flag GEN2_LAYOUT, panda safety param 4).
# KOVA kova_teslasteer_1210: 테슬라 모델 Y HW4.5 Gen2 조향 켜기 값 — Gen2(CarParams GEN2_LAYOUT 비트, 판다 param 4)에서만 씀.
# Steer ratio fit to the target car's 12/09 logs (yaw rate, 18-78 km/h: 13.9-14.0), for CarParams and the panda angle limits.
# KOVA kova_teslasteer_1210: 이 차 12/09 기록으로 잰 조향비(13.9~14.0) — CarParams 와 판다 각도·각속도 한계 둘 다.
HW45_GEN2_STEER_RATIO = 14.0
# Driver buckle on vehicle CAN 0x3A1 page 0: no page 0 frame for this long reads unlatched (every 0.1 s, longest 0.11 s in 4 logs).
# KOVA kova_teslasteer_1210: 0x3A1 페이지 0 장이 이만큼 안 오면 풀림(0.1 s 마다, 4경로 정상 최대 0.11 s).
GEN2_BUCKLE_PAGE0_TIMEOUT_NS = 500_000_000
# A torsion bar torque above this (Nm) disengages like EPAS3S_handsOnLevel 3, panda tesla.h does the same on the Gen2 layout.
# KOVA kova_teslasteer_1210: 핸들 비틀림이 이 값(Nm)을 넘으면 놓음(handsOnLevel 3 과 같게, 판다 tesla.h Gen2 와 같음).
GEN2_STEER_DISENGAGE_TORQUE = 5.0
# KOVA kova_tesladm_1210 (janpoo 12/10 20:25 'A'): right scroll wheel press on vehicle CAN 0x3C2 page 1: no page 1 frame
# for this long reads not pressed (about every 0.1 s, like the 0x3A1 page 0 buckle above).
# KOVA kova_tesladm_1210: 0x3C2 page 1(오른쪽 휠 누름) 장이 이만큼 안 오면 '안 누름'(약 0.1 s 마다, 위 0x3A1 버클과 같은 값).
GEN2_SWC_PAGE1_TIMEOUT_NS = 500_000_000
# KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): steering pause on a driver override
# (TeslaSafetyFlags.GEN2_STEER_PAUSE). The pause ends after the hands-on level is below 3, the EPS reads EAC_AVAILABLE and
# the torsion bar torque is below GEN2_PAUSE_RESUME_TORQUE for GEN2_PAUSE_RESUME_TIME without a break (panda tesla.h ends its
# pause on the first such frame, so it is already over). openpilot then takes the wheel back from the measured angle with its
# angle rate growing by GEN2_PAUSE_RESUME_ANGLE_ACCEL until the normal limits. The EPS reads EAC_INHIBITED while the driver
# holds the wheel (it is back 0.06-0.53 s after hands-on < 3 on this car, RESULT 2-2): during the pause and up to
# GEN2_PAUSE_FAULT_GRACE after the last override frame that is not a steering fault (no alert), later it is again.
# KOVA kova_teslasoftovimpl_1211: 핸들 세게 잡음 = 조향만 쉼 — 손 감지 < 3 ∧ EAC_AVAILABLE ∧ 비틀림 < 0.5 Nm 이 1.0 s 이어지면
# KOVA kova_teslasoftovimpl_1211: 다시 잡음(판다는 그 첫 장에 이미 풂). 되돌릴 땐 지금 각에서 각속도를 300 °/s² 로 키워 감(보통 한계까지).
# KOVA kova_teslasoftovimpl_1211: 잡는 동안 EPS 는 EAC_INHIBITED → 쉼 중·마지막 세게 잡은 장 뒤 1.0 s 까지는 조향 고장 아님(알림 0), 그 뒤엔 고장.
GEN2_PAUSE_RESUME_TORQUE = 0.5  # Nm
GEN2_PAUSE_RESUME_TIME = 1.0  # s
GEN2_PAUSE_RESUME_ANGLE_ACCEL = 300.0  # deg/s^2
GEN2_PAUSE_FAULT_GRACE = 1.0  # s

# KOVA kova_teslayield_1224 (장푸님 12/24 20:30:40 글 1585620724679184606 '툭 넘어가', 20:36:44 글 1585622252810928149 'A 해서
# 시험해보고 알려줘', 21:56:08 글 1585642234206887969 '1. A1 2.A'): handing the wheel over on the Gen2 layout with GEN2_STEER_PAUSE
# (carcontroller Gen2SteerYield). This EPS lets go by itself at the hands-on level 3, from about 2.4 Nm (12/24 logs: level 3 p10
# 2.39-2.51 Nm), well before the 5 Nm above, and it hardly gives (0.08-0.39 deg/Nm), so a push builds up and the wheel jumps at the
# release. Above GEN2_YIELD_START_TORQUE (filtered over GEN2_YIELD_TORQUE_TC) the request follows the driver by GEN2_YIELD_GAIN deg/s per
# Nm (2.1 Nm: 20 deg/s; the angle limits cut it above about 85 km/h: 100 km/h 15.6, 120 km/h 12.3 deg/s), faded in between
# GEN2_YIELD_SPEED_BP (m/s; below it no
# follow: the hands-on torque there reaches the level 3 torque, A1). Below the start torque the driver share goes back within
# GEN2_YIELD_RETURN_TIME (95 % with the hands off, every speed, where the limits let it); after a pause or hold steering starts at the
# measured angle and goes back the same way (its rate not above the GEN2_PAUSE_RESUME_ANGLE_ACCEL take back). GEN2_YIELD_RETURN_MIN_RATE
# is added to the return so the share ends at 0 (then the request is the model angle again: the same bytes as before).
# KOVA kova_teslayield_1224: Gen2+쉼 비트 핸들 넘겨주기 — 이 EPS 는 손 감지 3(2.4 Nm 쯤, 12/24 기록 p10 2.39~2.51)에서 스스로 놓고 거의 안 휨
# KOVA kova_teslayield_1224: (0.08~0.39 °/Nm) → 힘이 쌓였다가 툭. 0.1 s 거른 손 힘이 1.3 Nm 를 넘으면 넘은 1 Nm 당 초당 25° 로 운전자 쪽으로
# KOVA kova_teslayield_1224: 따라감(2.1 Nm 에서 초당 20°, 시속 85 km 넘으면 각 한계가 자름 — 100 km/h 초당 15.6°·120 km/h 12.3°) ·
# KOVA kova_teslayield_1224: 시속 50→60 km 사이 이어서 켜짐(그 밑 0, A1) ·
# KOVA kova_teslayield_1224: 1.3 Nm 밑이면 1.5 s 에 95 % 돌아옴(모든 시속, 한계가 허락하는 만큼) · 쉼·붙듦 뒤엔 잰 각에서 같은 꼴로(옛 300 °/s²
# KOVA kova_teslayield_1224: 되잡기보다 안 빠르게) · 돌아옴에 초당 0.5° 를 더해 몫이 0 에 닿음(그 뒤 요청 = 모델 각, 바이트 같음).
GEN2_YIELD_START_TORQUE = 1.3  # Nm
GEN2_YIELD_GAIN = 25.0  # deg/s per Nm above the start torque
GEN2_YIELD_TORQUE_TC = 0.1  # s
GEN2_YIELD_RETURN_TIME = 1.5  # s, 95 % (the return after letting go and the take back after a pause or hold)
GEN2_YIELD_RETURN_MIN_RATE = 0.5  # deg/s
GEN2_YIELD_SPEED_BP = (50 / 3.6, 60 / 3.6)  # m/s

# KOVA kova_teslaswayfix_1226 (장푸님 12/26 10:55:37 글 1586200785501421729 '조향 도움 중 운전자 개입이 겹쳐 좌우로 심하게 흔들림',
# 11:43:48 글 1586212911603392703 'A로 해보자'; 분석 kova_teslasway_1226 RESULT 3·4절): at speed the follow above was too quick and too
# big for the lateral motion it makes (25 deg/s per Nm at every speed = a lateral jerk of 5.8 m/s^3 at 100 km/h and 8.0 at 130 km/h,
# always cut by the angle limits): the car swerved, the model steered back 0.5-0.7 s later and the driver took the wheel the other way,
# 1.5-2.2 s per swing. Now the follow rate is GEN2_YIELD_LAT_JERK of lateral jerk per Nm above the start torque (GEN2_YIELD_GAIN stays as
# its top: 60 km/h 9.7, 100 km/h 4.3, 130 km/h 3.1 deg/s per Nm) and, while the torque grows it, the driver share is not above
# GEN2_YIELD_LAT_ACCEL_MAX of lateral accel faded in like the follow (60 km/h 5.8, 100 km/h 2.6, 130 km/h 1.9 deg); a larger share from
# before (after a pause or hold, or as the speed rises) is not cut, it goes back by the return only. Both with the vehicle model of the
# angle limits (CarController.VM). Above that the EPS lets go at the hands-on level 3 and 5 Nm as before. Not checked on the car.
# KOVA kova_teslaswayfix_1226: 고속 따라감을 옆 가속 기준으로 — 1.3 Nm 넘은 1 Nm 당 옆 저크 1 m/s³(시속 60 km 초당 9.7° · 100 km 4.3° ·
# KOVA kova_teslaswayfix_1226: 130 km 3.1°, 25 는 위 한계로 남김) · 손 힘으로 키울 때만 몫 상한 옆 0.6 m/s²(60 km 5.8° · 100 km 2.6° ·
# KOVA kova_teslaswayfix_1226: 130 km 1.9°, 50→60 km 이어서) · 전부터 더 큰 몫(쉼·붙듦 뒤·시속이 올라 상한이 준 때)은 안 자르고 되돌림으로만 ·
# KOVA kova_teslaswayfix_1226: 각 한계와 같은 차 모형 · 그보다 세게 틀면 지금처럼 손 감지 3·5 Nm 에서 놓음 · 차량 미검증.
GEN2_YIELD_LAT_JERK = 1.0  # m/s^3 per Nm above the start torque
# KOVA kova_teslaswayfix_1226 (장푸님 12/26 12:29:31 글 1586224418496192594 'A 운전자가 제어할 때 뜻대로 되길 바래'): the cap is 0.6,
# not 0.5 m/s^2 — with 0.5 the 12/24 closed loop model (test_tesla_hw45_steer_yield_1224 (f), 60 km/h 8 deg push and release) held the
# driver at 1.6 Nm against 4.85 deg and the release read 0.0613 against 0.0601; with 0.6 (5.81 deg) every scene is within it.
# KOVA kova_teslaswayfix_1226: 상한 0.5 → 0.6 — 0.5 면 옛 시험 (f) 60 km 8° 장면에서 4.85° 에 막혀 운전자가 1.6 Nm 로 버팀
# KOVA kova_teslaswayfix_1226: (놓는 순간 0.0613 > 기준 0.0601), 0.6(5.81°) 이면 모든 장면 기준 안.
GEN2_YIELD_LAT_ACCEL_MAX = 0.6  # m/s^2
# KOVA kova_teslaswayfix_1226 가 (장푸님 12/26 11:29:17 글 1586209259060863100 '조향 양보에 대한 조건을 섞어보면', 12:09:59 글
# 1586219501647560766 '응 넣어줘'): taking the wheel back hands it back only. When the filtered torque goes above the start torque against
# the side last followed (the share's side, remembered after the share is 0 until the torque has been at or below the start torque for
# GEN2_YIELD_LOCK_QUIET_TIME), the follow locks: no new share either way; while the torque is above the start torque against the share it
# goes back at the hands-off rate (not slowed by the hand, the take back cap stays) to 0 and not past it; else the return as before. The
# lock ends after GEN2_YIELD_LOCK_QUIET_TIME with the torque at or below the start torque, a pause, a hold or not steering clear it.
# Not checked on the car.
# KOVA kova_teslaswayfix_1226 가: 되잡으면 돌려주기만 — 따라간 쪽 반대로 거른 손 힘 1.3 Nm 넘으면 잠금: 어느 쪽으로도 새로 안 따라감 · 몫
# KOVA kova_teslaswayfix_1226 가: 반대쪽 1.3 Nm 넘는 동안 손 뗀 때 빠르기로 0 까지만(넘어 반대로 0) · 1.3 Nm 밑 1.0 s 넘게 이어지면 풀림 ·
# KOVA kova_teslaswayfix_1226 가: 쉼·붙듦·조향 꺼짐이면 지움 · 차량 미검증.
GEN2_YIELD_LOCK_QUIET_TIME = 1.0  # s

# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the platforms' KOVA flags (CarParams.kovaFlags,
# set by the interface like a platform config's flags). KOVA kova_adrvonly2_1210: 플랫폼마다 붙는 우리 표시(전엔 플랫폼 flags=).
KOVA_PLATFORM_FLAGS: dict[str, TeslaKovaFlags] = {
  CAR.TESLA_MODEL_Y_HW45: TeslaKovaFlags.PASSIVE_ONLY,
  CAR.TESLA_MODEL_Y_L: TeslaKovaFlags.PASSIVE_ONLY,
}

GEN2_RECEIVE_PLATFORMS = frozenset((CAR.TESLA_MODEL_Y_HW45, CAR.TESLA_MODEL_Y_L))

# The platforms the Gen2 control path is offered on. Both are limited by the Gen2 limits (tesla.h TESLA_GEN2_STEERING_PARAMS 2.89 m and
# 14, carcontroller get_gen2_safety_CP); the HW4.5 drives with that vehicle model, the Model Y L with its own (GEN2_CONTROL_VEHICLE_MODEL:
# 3.040 m and the steer ratio 14.0, the HW4.5 value from the 12/18 Model Y L log). Everything else is the HW4.5's on both: features, sends,
# KovaLink conditions, card flags and the panda param; without the Gen2 layout, bus 1 or a required message in the fingerprint the car
# stays receive only (interface.py).
# KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 'YL 도 활성해줘'·05:50:10 'B'): the Model Y L added. KOVA: Gen2 제어 길을 여는 차종 — 둘 다
# KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12·07:25:42 'B'): tesla.h Gen2 한계 묶음(2.89 m·14)으로 자름, 차량 모델은 HW4.5 = 그 묶음,
# KOVA kova_modelyl_1218_b: Y L = 자기 제원(3.040 m + 조향비 14.0, ilufix HW4.5 값). 장푸님 07:41:45 글 1583252893199372391: 그 밖(기능·송신·
# KOVA kova_modelyl_1218_b: KovaLink·card 비트·판다 param)은 둘 다 HW4.5 와 같음(조향만 덩이 없앰), 지문에 Gen2·버스 1·필수 장이 없으면
# KOVA kova_modelyl_1218_b: 수신 전용(interface.py).
GEN2_CONTROL_PLATFORMS = frozenset((CAR.TESLA_MODEL_Y_HW45, CAR.TESLA_MODEL_Y_L))

# KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12 글 1583245208575807642 'y와 yl은 분리해서 각각의 차량 제원'·07:25:42 글
# 1583248854281887806 'B'): the Model Y L control-path steer ratio. KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 글
# 1583328973851463804 '1. B'): 14.0, the HW4.5 value (HW45_GEN2_STEER_RATIO above), was 13.31 (14 x 2.890 / 3.040, a value keeping
# steer ratio x wheelbase of the HW4.5 control path, not a fit). A Model Y L log (12/18) fits 13.80-14.19 in five speed bins
# (10-90 km/h, yaw rate, its 3.040 m vehicle model) and the HW4.5 logs fit 14.07-14.15 the same way (it looks like the HW4.5 steering
# gear with a longer wheelbase). A value from that log, not a verified one (paramsd starts from it). The Gen2 limits stay (tesla.h
# TESLA_GEN2_STEERING_PARAMS 2.89 m and 14, carcontroller get_gen2_safety_CP): the host clips with that vehicle model, not with this.
# KOVA kova_modelyl_1218_ilufix: Y L 제어 길 조향비 — 일루님 로그(12/18) 속도 칸 다섯 13.80~14.19 · 같은 방법 HW4.5 14.07~14.15 → HW4.5 와
# KOVA kova_modelyl_1218_ilufix: 같은 14.0 (장푸님 12:44 ①B, 전 13.31 = 같은 굽음 유지 셈값). 로그 근거 값(검증된 값 아님) · 한계 묶음 그대로.
YL_GEN2_STEER_RATIO = 14.0

# KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07·05:50:10 'B'): the vehicle model of a Gen2 control path other than the platform's own specs.
# KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12·07:25:42 'B'): the Model Y L drives with its own CarSpecs (3.040 m, owner's manual,
# the default centre of gravity ratio and tire stiffness factor) and the steer ratio YL_GEN2_STEER_RATIO (kova_modelyl_1218_ilufix: 14.0,
# the HW4.5 value), not the HW4.5 2.890 m (kova_modelyl_1218 took 2.890 m and 14, as the sunnypilot/bfayers branches drive it as the
# regular Model Y; vault faf6d4a and 22b7f29 said
# not to copy them). The Gen2 limits stay (panda tesla.h TESLA_GEN2_STEERING_PARAMS, get_gen2_safety_CP).
# KOVA kova_modelyl_1218_b: Gen2 제어 길 차량 모델 — Y L = 자기 제원(3.040 m·무게중심 비·타이어 강성 계수 기본값) + 조향비 14.0
# KOVA kova_modelyl_1218_b: (kova_modelyl_1218_ilufix: HW4.5 와 같은 값 — 앞 일의 HW4.5 2.890 m 대신). 판다·호스트 Gen2 한계 묶음은 그대로.
GEN2_CONTROL_VEHICLE_MODEL: dict[str, CarSpecs] = {
  CAR.TESLA_MODEL_Y_L: CAR.TESLA_MODEL_Y_L.config.specs.override(steerRatio=YL_GEN2_STEER_RATIO),
}
