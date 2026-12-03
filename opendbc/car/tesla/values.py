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
  PASSIVE_ONLY = 8
  # Gen2 bus layout observed in the fingerprint: DAS_status is sent as 0x399 instead of 0x39b,
  # UI_warning (0x311) is absent and DAS_settings is read from the party bus.
  GEN2_LAYOUT = 16
  # Vehicle CAN is connected on bus 1 (VCFRONT_lighting 0x3F5 seen): turn signals and door latches are read from it.
  GEN2_VEHICLE_BUS = 32

  # deprecated flags
  # old 2-bit FW is now dashcammed
  DAS_STEERING_3_BIT_DEPRECATED = 2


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
    flags=TeslaFlags.PASSIVE_ONLY,
  )
  TESLA_MODEL_X = TeslaPlatformConfig(
    [TeslaCarDocsHW4("Tesla Model X (with HW4) 2024")],
    CarSpecs(wheelbase=2.960, steerRatio=12.0),
  )


FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br".+,(?:[EYX]\d?[A-Z]*\d{3}|DL005)\.\d+(?:\.\d+)?",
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
