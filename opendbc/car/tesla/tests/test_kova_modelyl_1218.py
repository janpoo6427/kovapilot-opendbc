"""KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 글 1583222031434915992 'YL 도 활성해줘', 05:50:10 글 1583224815521763551 'B'): the Tesla
Model Y L control path, car side. KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12 글 1583245208575807642·07:25:42 글 1583248854281887806 'B',
07:41:45 글 1583252893199372391 'YL도 Y와 같은 hw45 … Y에서 되는 기능은 모두 동일하게 허용'): the Model Y L's own vehicle model, and
everything else the HW4.5's (kova_modelyl_1218 kept the features off on it: those tests now show the Model Y L = the HW4.5, names kept).
- (a) a complete Gen2 layout with vehicle CAN (bus 1 0x3F5) and the Model Y L EPS firmware: the HW4.5 control-path CarParams (panda tesla
  4 + 8, + 1 with openpilot longitudinal; not dashcam; the openpilot longitudinal setting) but for the Model Y L's own vehicle model (3.040 m
  and the steer ratio 14.0 (kova_modelyl_1218_ilufix; was the candidate 13.31), the HW4.5 control-path values in the other fields);
  without bus 1, with a missing message or the
  Gen1 layout receive only as before (3.040 m, 12.0, dashcam, noOutput).
- the marks: GEN2_CONTROL_VEHICLE_MODEL holds the Model Y L only, the steering only names of kova_modelyl_1218 are gone, every kovaFlags
  value stays.
- DI_speed SNA (4095) keeps the last valid speed on the Model Y L as on the HW4.5 (the regular Model Y still reads it raw).
- the scene with the inputs that turn the features on (the panda flags forced on as if the settings were on; TACC on with openpilot off =
  cancel; the accelerator release for the automatic cruise; a lane departure; a wheel press with openpilot longitudinal asked for): the
  Model Y L sends what the HW4.5 sends, byte for byte (0x2B9 13, the 0x3C2 press, the vibration); the HW4.5 as before - positive control.
- the host angle limits (car controller vehicle model) of the Model Y L are the HW4.5's.
- kova_modelyl_1218_b: the steer ratio (kova_modelyl_1218_ilufix: 14.0 = the HW4.5 value, from the 12/18 log; was 14 x 2.890 / 3.040),
  the slip factors (panda constant = the limits' vehicle model = the HW4.5 control path; the Model Y L one from 3.040 m), the curvature to
  angle relation against the HW4.5 control path (apart by the wheelbase ratio at low speed, and the slip factor difference at speed) and
  the steering frames do not depend on the Model Y L vehicle model.
KOVA kova_modelyl_1218_b: Y L 제어 길 차 쪽 — CarParams = HW4.5 제어 길(tesla 12·종방향 켬 +1·대시캠 아님·종방향 칸), 차량 모델만 Y L 제원(3.040 + 14.0) ·
버스 1 없음/빠짐/Gen1 = 수신만 · 조향만 이름 없음·kovaFlags 그대로 · SNA · 같은 장면 Y L 송신 = HW4.5 송신(바이트까지) · 호스트 각 한계 같음 ·
조향비 14.0(= HW4.5, kova_modelyl_1218_ilufix)·미끄럼 계수·굽음↔각 관계·차량 모델과 상관없는 조향 장. 시험 이름은 앞 일 그대로(차단 기대 → Y L = HW4.5)."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.structs import CarParams
from opendbc.car.tesla import values as tesla_values
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP, get_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR, tesla_auto_cruise_enabled, tesla_auto_cruise_supported
from opendbc.car.tesla.teslacan import lane_departure_haptic_supported
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, SAFETY_HEADER, CanHarness, gen1_fingerprint, gen2_fingerprint, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import STEP_NS, SWITCH, Car
from opendbc.car.tesla.tests.test_tesla_hw45_long_1210 import das_control, flat
from opendbc.car.tesla.values import (CANBUS, CAR, DI_SPEED_SNA_KPH, GEN2_CONTROL_PLATFORMS, GEN2_CONTROL_VEHICLE_MODEL,
                                      GEN2_RECEIVE_PLATFORMS, GEN2_REQUIRED_MSGS, HW45_GEN2_STEER_RATIO, KOVA_PLATFORM_FLAGS,
                                      YL_GEN2_STEER_RATIO, CarControllerParams, TeslaKovaFlags, TeslaSafetyFlags)
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SafetyModel = CarParams.SafetyModel
Ecu = CarParams.Ecu
HW45, YL = CAR.TESLA_MODEL_Y_HW45, CAR.TESLA_MODEL_Y_L
YL_FW = b"TeMYG4_Main_0.0.0 (92),Y4OC.E80.003.11.2"  # fingerprints.py, the Model Y L EPS line
CONTROL_PARAM = int(TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE)  # 12
GEN2_KOVA = int(TeslaKovaFlags.PASSIVE_ONLY | TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS)
TESLA_FLAGS = int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE |
                  ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
# CarParams fields the vehicle model and lateral control read (opendbc vehicle_model.py, interfaces.get_params, controlsd/paramsd)
VEHICLE_MODEL_FIELDS = ("wheelbase", "steerRatio", "centerToFront", "tireStiffnessFactor", "rotationalInertiaPerMass",
                        "tireStiffnessFrontPerMass", "tireStiffnessRearPerMass", "minSteerSpeed", "minEnableSpeed", "maxLateralAccel",
                        "steerActuatorDelay", "steerLimitTimer", "steerAtStandstill", "steerControlType")
# KOVA kova_modelyl_1218_b: the fields the Model Y L's own vehicle model sets apart from the HW4.5 control path (the rest stay the same)
# KOVA kova_modelyl_1218_b: Y L 제원으로 HW4.5 제어 길과 달라지는 칸(나머지는 같음)
# KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 '1. B'): steerRatio left this list - the Model Y L steer ratio is 14.0, the HW4.5
# value / 조향비는 HW4.5 와 같은 14.0 이라 이 목록에서 뺌(같은 칸)
OWN_MODEL_FIELDS = ("wheelbase", "centerToFront", "rotationalInertiaPerMass")
STANDBY, ENABLED = 1, 2  # DI_cruiseState
DAS_CONTROL, STEERING_CONTROL, EAC_MONITOR = 0x2B9, 0x488, 0x27D
ACC_ON, ACC_CANCEL = 4, 13


def yl_fw():
  return [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=YL_FW)]


def params(candidate, fingerprint=None, alpha_long=False):
  car_fw = yl_fw() if candidate == YL else []
  return CarInterface.get_params(candidate, fingerprint or gen2_fingerprint(), car_fw, alpha_long, False, False)


def haptic_bit(dat: bytes) -> int:
  return dat[0] >> 7  # DAS_steeringHapticRequest


def control_type(dat: bytes) -> int:
  return dat[2] >> 5  # DAS_steeringControlType


class TestModelYLParams(unittest.TestCase):
  def test_firmware_identifies_the_model_y_l(self):
    self.assertEqual(match_fw_to_car(yl_fw(), "", log=False), (True, {YL}))

  def test_control_path(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned no openpilot longitudinal on the Model Y L (no setting,
    # no + 1 with it saved on) -> the HW4.5's: the setting offered, openpilot longitudinal and panda + 1 when it is on.
    # KOVA kova_modelyl_1218_b: 기대값 Y L 종방향 없음 → HW4.5 와 같음(설정 칸·켬이면 콤마 종방향·판다 +1)
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP, hw45 = params(YL, alpha_long=alpha_long), params(HW45, alpha_long=alpha_long)
        long_bit = int(TeslaSafetyFlags.LONG_CONTROL) if alpha_long else 0
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.tesla, CONTROL_PARAM | long_bit)])
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs],
                         [(c.safetyModel, c.safetyParam) for c in hw45.safetyConfigs])
        self.assertFalse(CP.dashcamOnly)
        self.assertTrue(CP.alphaLongitudinalAvailable)
        self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
        self.assertEqual((CP.alphaLongitudinalAvailable, CP.openpilotLongitudinalControl),
                         (hw45.alphaLongitudinalAvailable, hw45.openpilotLongitudinalControl))
        self.assertTrue(CP.pcmCruise)
        self.assertTrue(CP.radarUnavailable)
        self.assertEqual(CP.kovaFlags, GEN2_KOVA)
        self.assertEqual(CP.steerControlType, CarParams.SteerControlType.angle)

  def test_vehicle_model_is_the_hw45_control_path(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12·07:25:42 'B'): pinned the HW4.5 control-path vehicle model in every field (2.890 m,
    # 14, 1.445 m, the same curvature at every point) -> the Model Y L's own: 3.040 m, the steer ratio (kova_modelyl_1218_ilufix: 14.0, the
    # HW4.5 value, so the same field now; was the candidate 13.31), 1.520 m and its
    # rotational inertia (OWN_MODEL_FIELDS); the other fields stay the HW4.5 control path's; the curvature the same at low speed and apart
    # by the slip factor at speed. The test name stays (kova_modelyl_1218).
    # KOVA kova_modelyl_1218_b: 기대값 HW4.5 칸마다 → Y L 제원(3.040·14.0·1.520·관성) + 나머지 칸 HW4.5 그대로 · 굽음은 저속 축거 비·빠르면 미끄럼 계수 차
    # KOVA kova_modelyl_1218_b: (시험 이름은 앞 일 그대로)
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = params(YL, alpha_long=alpha_long), params(HW45, alpha_long=alpha_long)
        for field in VEHICLE_MODEL_FIELDS:
          if field in OWN_MODEL_FIELDS:
            self.assertNotEqual(getattr(yl, field), getattr(hw45, field), field)
          else:
            self.assertEqual(getattr(yl, field), getattr(hw45, field), field)
        self.assertAlmostEqual(yl.wheelbase, 3.040, places=6)
        self.assertAlmostEqual(yl.steerRatio, YL_GEN2_STEER_RATIO, places=5)  # CarParams float32
        self.assertEqual(YL_GEN2_STEER_RATIO, 14.0)  # KOVA kova_modelyl_1218_ilufix: 13.31 -> 14.0 (장푸님 12:44 ①B)
        self.assertAlmostEqual(yl.centerToFront, 1.520, places=6)
        self.assertEqual(yl.tireStiffnessFactor, 1.0)
        self.assertEqual(yl.rotationalInertiaPerMass, params(YL, gen1_fingerprint()).rotationalInertiaPerMass)  # the 3.040 m one
        # the curvature for an angle (paramsd starts from these, controlsd and the planner use them): steer ratio x wheelbase and the
        # slip factor set it apart from the HW4.5 control path, nothing else; at 0.5 m/s it is the same within 0.01 %
        # KOVA kova_modelyl_1218_ilufix: with the HW4.5 steer ratio 14.0 the low speed curvature is apart by the wheelbase ratio (2.890 / 3.040)
        # within 0.01 %, was the same (13.31 kept steer ratio x wheelbase) / 저속 굽음 비 = 축거 비(전 1.0)
        vm_yl, vm_hw45 = VehicleModel(yl), VehicleModel(hw45)
        sf_yl, sf_hw45 = calc_slip_factor(vm_yl), calc_slip_factor(vm_hw45)
        for v in (0.5, 5.0, 15.0, 30.0, 40.0):
          expected = (hw45.steerRatio * hw45.wheelbase) / (yl.steerRatio * yl.wheelbase) * (1 - sf_hw45 * v ** 2) / (1 - sf_yl * v ** 2)
          for angle in (-0.5, -0.05, 0.01, 0.2, 1.0):
            ratio = vm_yl.calc_curvature(angle, v, 0.0) / vm_hw45.calc_curvature(angle, v, 0.0)
            self.assertAlmostEqual(ratio, expected, delta=1e-9)
            if v <= 0.5:
              self.assertAlmostEqual(ratio, hw45.wheelbase / yl.wheelbase, delta=1e-4)  # KOVA kova_modelyl_1218_ilufix: was 1.0
    # the platform's own specs stay (identification, the receive-only path)
    self.assertAlmostEqual(YL.config.specs.wheelbase, 3.040, places=6)
    self.assertEqual(YL.config.specs.steerRatio, 12.0)

  def test_only_these_fields_differ_from_the_hw45(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12·07:25:42 'B'): pinned {carFingerprint, alphaLongitudinalAvailable} (+ the
    # longitudinal two) -> + the Model Y L's own vehicle model fields (OWN_MODEL_FIELDS); 07:41:45 글 1583252893199372391: the longitudinal
    # fields are the HW4.5's now -> {carFingerprint} + OWN_MODEL_FIELDS with the setting off and on.
    # KOVA kova_modelyl_1218_b: 다른 칸 = carFingerprint + Y L 제원 칸 넷(종방향 칸은 이제 HW4.5 와 같음)
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = flat(params(YL, alpha_long=alpha_long).to_dict()), flat(params(HW45, alpha_long=alpha_long).to_dict())
        self.assertEqual(set(yl), set(hw45))
        self.assertEqual({k for k in yl if yl[k] != hw45[k]}, {"carFingerprint"} | set(OWN_MODEL_FIELDS))

  def test_receive_only_otherwise(self):
    cases = [("gen1", gen1_fingerprint())]
    no_vehicle_bus = gen2_fingerprint()
    del no_vehicle_bus[CANBUS.vehicle][0x3F5]
    cases.append(("no 0x3F5", no_vehicle_bus))
    no_bus1 = gen2_fingerprint()
    no_bus1[CANBUS.vehicle].clear()
    cases.append(("no bus 1", no_bus1))
    for bus, addrs in GEN2_REQUIRED_MSGS.items():
      for addr in addrs:
        fingerprint = gen2_fingerprint()
        del fingerprint[bus][addr]
        cases.append((f"missing {bus}:{hex(addr)}", fingerprint))
    missing_marker = gen2_fingerprint()
    del missing_marker[CANBUS.autopilot_party][0x489]
    cases.append(("missing 3-bit marker", missing_marker))
    for name, fingerprint in cases:
      for alpha_long in (False, True):
        with self.subTest(name, alpha_long=alpha_long):
          CP = params(YL, fingerprint, alpha_long)
          self.assertTrue(CP.dashcamOnly)
          self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.noOutput, 0)])
          self.assertAlmostEqual(CP.wheelbase, 3.040, places=6)
          self.assertEqual(CP.steerRatio, 12.0)
          self.assertFalse(CP.alphaLongitudinalAvailable or CP.openpilotLongitudinalControl)

  def test_marks_only_on_the_model_y_l(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the steering only marks on the Model Y L
    # (GEN2_LATERAL_ONLY_PLATFORMS, GEN2_LATERAL_ONLY_TX, gen2_lateral_only) -> they are gone; the vehicle model mark stays the Model Y L only.
    # KOVA kova_modelyl_1218_b: 기대값 조향만 표시(Y L) → 없음, 차량 모델 칸은 Y L 하나 그대로
    for name in ("GEN2_LATERAL_ONLY_PLATFORMS", "GEN2_LATERAL_ONLY_TX", "gen2_lateral_only"):
      self.assertFalse(hasattr(tesla_values, name), name)
    self.assertEqual(set(GEN2_CONTROL_VEHICLE_MODEL), {YL})
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12·07:25:42 'B'): pinned the HW4.5 specs with steer ratio 14 -> the Model Y L specs with
    # the steer ratio candidate. KOVA kova_modelyl_1218_b: 기대값 HW4.5 제원 + 14 → Y L 제원 + 13.31 (kova_modelyl_1218_ilufix: 14.0, 상수를 읽음)
    self.assertEqual(GEN2_CONTROL_VEHICLE_MODEL[YL], YL.config.specs.override(steerRatio=YL_GEN2_STEER_RATIO))
    self.assertEqual(GEN2_CONTROL_PLATFORMS, frozenset((HW45, YL)))
    self.assertEqual(GEN2_RECEIVE_PLATFORMS, frozenset((HW45, YL)))
    # every kovaFlags value as before: the platform flags, and the Model Y L ones equal the HW4.5 ones for the same CAN
    self.assertEqual(KOVA_PLATFORM_FLAGS, {HW45: TeslaKovaFlags.PASSIVE_ONLY, YL: TeslaKovaFlags.PASSIVE_ONLY})
    for fingerprint in (gen1_fingerprint(), gen2_fingerprint()):
      self.assertEqual(params(YL, fingerprint).kovaFlags, params(HW45, fingerprint).kovaFlags)

  def test_auto_cruise_and_vibration_not_supported(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the automatic cruise and the vibration unsupported
    # on the Model Y L -> supported as on the HW4.5 (the name stays). KOVA kova_modelyl_1218_b: 기대값 Y L 지원 안 함 → HW4.5 와 같이 지원
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = params(YL, alpha_long=alpha_long), params(HW45, alpha_long=alpha_long)
        yl.alternativeExperience = hw45.alternativeExperience = TESLA_FLAGS  # as if card had set them (the settings on)
        for judge in (tesla_auto_cruise_supported, tesla_auto_cruise_enabled, lane_departure_haptic_supported):
          self.assertTrue(judge(yl) and judge(hw45), judge.__name__)
        CC_yl, CC_hw45 = CarInterface(yl).CC, CarInterface(hw45).CC
        self.assertIsNotNone(CC_yl.auto_cruise_controller())
        self.assertTrue(CC_yl.lane_departure_haptic_enabled())
        self.assertIsNotNone(CC_hw45.auto_cruise_controller())
        self.assertTrue(CC_hw45.lane_departure_haptic_enabled())
        no_flags = params(YL, alpha_long=alpha_long)  # the settings off (card sets no flag): the same as the HW4.5 without them
        self.assertTrue(tesla_auto_cruise_supported(no_flags) and not tesla_auto_cruise_enabled(no_flags))
        self.assertIsNone(CarInterface(no_flags).CC.auto_cruise_controller())
        self.assertFalse(CarInterface(no_flags).CC.lane_departure_haptic_enabled())

  def test_host_angle_limits_are_the_hw45_ones(self):
    yl, hw45 = CarInterface(params(YL)).CC, CarInterface(params(HW45)).CC
    self.assertEqual(yl.VM.sR, hw45.VM.sR)
    self.assertEqual(yl.VM.l, hw45.VM.l)
    self.assertEqual(yl.VM.l, get_gen2_safety_CP().wheelbase)
    for v in (0.0, 2.0, 8.0, 15.0, 25.0, 35.0):
      for target in (-400.0, -90.0, -10.0, 3.0, 45.0, 400.0):
        for last in (-20.0, 0.0, 20.0):
          a = apply_steer_angle_limits_vm(target, last, v, last, True, CarControllerParams, yl.VM)
          b = apply_steer_angle_limits_vm(target, last, v, last, True, CarControllerParams, hw45.VM)
          self.assertEqual(a, b)


class TestModelYLSpeed(unittest.TestCase):
  def run_sna(self, CP, filtered: bool):
    h = CanHarness(CP)
    ret = h.run(100, merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": 36.0}}))
    self.assertAlmostEqual(ret.vEgoRaw, 10.0, places=2)
    for _ in range(10):
      ret = h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": DI_SPEED_SNA_KPH}}))
      self.assertAlmostEqual(ret.vEgoRaw, 10.0 if filtered else DI_SPEED_SNA_KPH / 3.6, places=2)
    ret = h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": 18.0}}))
    self.assertAlmostEqual(ret.vEgoRaw, 5.0, places=2)

  def test_sna_kept_at_the_last_value(self):
    for name, CP in (("Model Y L control", params(YL)), ("Model Y L receive only", params(YL, gen1_fingerprint())),
                     ("HW4.5", params(HW45))):
      with self.subTest(name):
        self.run_sna(CP, True)
    self.run_sna(params(CAR.TESLA_MODEL_Y, gen1_fingerprint()), False)  # the regular Model Y as before (the input is SNA)


class SendCar(Car):
  """The 1211 Car harness (100 Hz, the real 0x3C2 idle frame every 0.1 s) with a CarControl each update like controlsd: enabled and
  latActive, cruise cancel = cruiseState.enabled and not enabled (controlsd.py:167 with pcmCruise), the request at the measured angle,
  the hud lane departure; every frame the car controller sends is kept with its phase."""

  def __init__(self, candidate, alpha_long=False, alt_exp=TESLA_FLAGS):
    CP = params(candidate, alpha_long=alpha_long)
    CP.alternativeExperience = alt_exp
    super().__init__(CP)
    self.sends: list[tuple[str, int, bytes, int]] = []

  def step(self, phase: str, engaged=False, depart=False, wheel=False, **kw):
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, PRESS_FRAME if wheel else IDLE_FRAME, CANBUS.vehicle))
    values = merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, self.values(**kw))
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    cs = self.CI.update([(self.t, all_frames)])
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = engaged
    CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg)
    CC.cruiseControl.cancel = cs.cruiseState.enabled and not engaged
    CC.hudControl.leftLaneDepart = depart
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    self.sends += [(phase, addr, bytes(dat), bus) for addr, dat, bus in sends]
    return cs

  def run(self, phase: str, seconds: float, **kw):
    for _ in range(int(round(seconds * 100))):
      self.step(phase, **kw)

  def scenario(self):
    """the same inputs on every car: standby, the accelerator release (automatic cruise), TACC on with openpilot off (cancel),
    openpilot engaged with a lane departure warning, a wheel press and release while engaged, TACC off"""
    self.run("standby", 1.5)
    self.run("gas", 0.5, gas=True)
    self.run("release", 0.5)
    self.run("cancel", 1.0, cruise=ENABLED)
    self.run("engaged", 1.0, cruise=ENABLED, engaged=True)
    self.run("depart", 1.0, cruise=ENABLED, engaged=True, depart=True)
    self.run("wheel", 0.3, cruise=ENABLED, engaged=True, wheel=True)
    self.run("wheel_release", 0.5, cruise=ENABLED, engaged=True)
    self.run("off", 0.5, cruise=STANDBY)
    return self.sends


def of(sends, *, phase=None, addr=None):
  return [s for s in sends if (phase is None or s[0] == phase) and (addr is None or s[1] == addr)]


class TestModelYLSends(unittest.TestCase):
  def test_steering_frames_only(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the Model Y L to 0x488 and 0x27D only (no 0x2B9, no
    # 0x3C2, vibration 0) -> it sends what the HW4.5 sends for the same scene (the name stays): the stock cruise cancel 13, the press at the
    # accelerator release, the vibration while it departs, openpilot longitudinal with the setting on.
    # KOVA kova_modelyl_1218_b: 기대값 Y L 조향 장만 → 같은 장면에 HW4.5 와 같은 장(13·누름·진동·켬이면 콤마 종방향)
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = SendCar(YL, alpha_long).scenario(), SendCar(HW45, alpha_long).scenario()
        self.assertEqual({(addr, bus) for _, addr, _, bus in yl}, {(addr, bus) for _, addr, _, bus in hw45})
        self.assertTrue(all(haptic_bit(dat) == 1 for _, _, dat, _ in of(yl, phase="depart", addr=STEERING_CONTROL)))
        self.assertTrue(all(control_type(dat) == 1 for _, _, dat, _ in of(yl, phase="engaged", addr=STEERING_CONTROL)))
        self.assertTrue(all(control_type(dat) == 0 for _, _, dat, _ in of(yl, phase="cancel", addr=STEERING_CONTROL)))
        self.assertEqual(len(of(yl, addr=STEERING_CONTROL)), 340)  # 6.8 s at 100 Hz, every 2nd update
        self.assertEqual(len(of(yl, addr=EAC_MONITOR)), 68)        # every 10th update
        self.assertEqual({das_control(dat)[0] for _, _, dat, _ in of(yl, phase="cancel", addr=DAS_CONTROL)}, {ACC_CANCEL})
        if alpha_long:
          self.assertEqual(len(of(yl, phase="engaged", addr=DAS_CONTROL)), 25)
        else:
          self.assertEqual({(addr, bus) for _, addr, _, bus in yl},
                           {(STEERING_CONTROL, CANBUS.party), (EAC_MONITOR, CANBUS.party), (DAS_CONTROL, CANBUS.party),
                            (SWC_ADDR, CANBUS.vehicle)})
          self.assertEqual([(dat, bus) for _, _, dat, bus in of(yl, addr=SWC_ADDR)], [(PRESS_FRAME, CANBUS.vehicle)])

  def test_hw45_same_inputs_as_before(self):
    # positive control: the inputs turn the features on on the HW4.5
    hw45 = SendCar(HW45).scenario()
    self.assertEqual([(dat, bus) for _, _, dat, bus in of(hw45, addr=SWC_ADDR)], [(PRESS_FRAME, CANBUS.vehicle)])  # O4
    self.assertEqual(of(hw45, addr=SWC_ADDR)[0][0], "release")
    cancels = of(hw45, phase="cancel", addr=DAS_CONTROL)  # O2: the stock cruise cancel every update
    self.assertEqual(len(cancels), 100)
    self.assertEqual({das_control(dat)[0] for _, _, dat, _ in cancels}, {ACC_CANCEL})
    self.assertEqual(of(hw45, phase="engaged", addr=DAS_CONTROL), [])
    self.assertTrue(all(haptic_bit(dat) == 1 for _, _, dat, _ in of(hw45, phase="depart", addr=STEERING_CONTROL)))  # O6
    self.assertTrue(all(haptic_bit(dat) == 0 for _, _, dat, _ in of(hw45, phase="engaged", addr=STEERING_CONTROL)))
    # openpilot longitudinal on the HW4.5: DAS_control every 4th update and the wheel cancel 13 after the release (O1, O2)
    hw45_long = SendCar(HW45, alpha_long=True).scenario()
    self.assertTrue(hw45_long and len(of(hw45_long, phase="engaged", addr=DAS_CONTROL)) == 25)
    self.assertEqual({das_control(dat)[0] for _, _, dat, _ in of(hw45_long, phase="engaged", addr=DAS_CONTROL)}, {ACC_ON})
    self.assertIn(ACC_CANCEL, {das_control(dat)[0] for _, _, dat, _ in of(hw45_long, phase="wheel_release", addr=DAS_CONTROL)})

  def test_model_y_l_steering_frames_are_the_hw45_ones(self):
    # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned 0x488 and 0x27D the HW4.5's but the vibration bit ->
    # every frame the Model Y L sends is the HW4.5's byte for byte, in every phase, the vibration too (the name stays).
    # KOVA kova_modelyl_1218_b: 기대값 진동 빼고 같음 → 모든 장·모든 때 HW4.5 와 바이트까지 같음
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = SendCar(YL, alpha_long).scenario(), SendCar(HW45, alpha_long).scenario()
        for phase in ("standby", "gas", "release", "cancel", "engaged", "depart", "wheel", "wheel_release", "off"):
          self.assertEqual(of(yl, phase=phase), of(hw45, phase=phase), phase)
        self.assertEqual(yl, hw45)


class RequestCar(Car):
  """KOVA kova_modelyl_1218_b: the 1211 Car harness with an angle request (deg) while engaged with TACC on - the car controller limits it.
  KOVA kova_modelyl_1218_b: 켜진 채 각 요청(도)을 넣는 1211 틀 — 컨트롤러가 한계로 자름."""

  def request(self, angle: float, kph: float):
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, IDLE_FRAME, CANBUS.vehicle))
    values = merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, self.values(cruise=ENABLED, kph=kph))
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    self.CI.update([(self.t, all_frames)])
    CC = structs.CarControl()
    CC.enabled = CC.latActive = True
    CC.actuators.steeringAngleDeg = angle
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    return [(addr, bytes(dat), bus) for addr, dat, bus in sends]


class TestModelYLOwnVehicleModel(unittest.TestCase):
  """KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12 글 1583245208575807642·07:25:42 글 1583248854281887806 'B'): the Model Y L control-path
  vehicle model is its own (3.040 m) with the steer ratio 14.0 (kova_modelyl_1218_ilufix, 장푸님 12/18 12:44:04 '1. B': the HW4.5 value -
  the 12/18 Model Y L log fits 13.80-14.19, the HW4.5 logs 14.07-14.15 the same way; was the candidate 13.31 keeping steer ratio x
  wheelbase) - and the Gen2 limits stay (panda tesla.h, get_gen2_safety_CP).
  KOVA kova_modelyl_1218_b: Y L 제어 길 차량 모델 = Y L 제원 + 조향비 14.0(ilufix: HW4.5 값, 로그 근거 — 전 13.31 곡 유지 셈값) · Gen2 한계 그대로."""

  def test_steer_ratio_candidate(self):
    # KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 '1. B'): was 14 x 2.890 / 3.040 to two decimals (13.31, steer ratio x wheelbase
    # kept) -> 14.0 = the HW4.5 value (the 12/18 log: 13.80-14.19, HW4.5 14.07-14.15 the same way); steer ratio x wheelbase is then the
    # wheelbase ratio (+5.2 %) above the HW4.5 control path. KOVA: 14 × 2.890 ÷ 3.040 식 → 14.0 = HW4.5 값(로그 근거), 곱은 축거 비만큼 큼
    self.assertEqual(YL_GEN2_STEER_RATIO, HW45_GEN2_STEER_RATIO)
    self.assertEqual(YL_GEN2_STEER_RATIO, 14.0)
    yl, hw45 = params(YL), params(HW45)
    product_yl, product_hw45 = yl.steerRatio * yl.wheelbase, hw45.steerRatio * hw45.wheelbase
    self.assertAlmostEqual(product_yl, 42.56, places=4)  # KOVA kova_modelyl_1218_ilufix: was 40.4624
    self.assertAlmostEqual(product_hw45, 40.46, places=4)
    # KOVA kova_modelyl_1218_ilufix: the wheelbase ratio, +5.2 % (was below 1e-4, +0.006 %)
    self.assertAlmostEqual(product_yl / product_hw45, YL.config.specs.wheelbase / HW45.config.specs.wheelbase, delta=1e-6)
    # the host limits' vehicle model stays the TESLA_MODEL_Y one with 14 (the panda numbers: test_gen2_layout, SAFETY_HEADER)
    safety = get_gen2_safety_CP()
    self.assertEqual((safety.carFingerprint, safety.steerRatio), (CAR.TESLA_MODEL_Y, HW45_GEN2_STEER_RATIO))
    self.assertAlmostEqual(safety.wheelbase, 2.890, places=6)

  def test_slip_factors(self):
    # the panda constant (tesla.h, calc_slip_factor of the TESLA_MODEL_Y vehicle model) = the host limits' vehicle model = the HW4.5 control
    # path (and the Model Y L of kova_modelyl_1218); the Model Y L's own from 3.040 m: with the centre of gravity ratio 0.5 the per mass
    # tire stiffness does not change, so the slip factor goes with 1 / wheelbase
    text = SAFETY_HEADER.read_text()
    block = text[text.index("TESLA_GEN2_STEERING_PARAMS = {"):]
    self.assertIn(".slip_factor = -0.000580374383851451f", block[:block.index("};")])
    panda = -0.000580374383851451
    sf_safety = calc_slip_factor(VehicleModel(get_gen2_safety_CP()))
    self.assertEqual(sf_safety, calc_slip_factor(VehicleModel(get_safety_CP())))
    self.assertEqual(sf_safety, calc_slip_factor(VehicleModel(params(HW45))))
    self.assertAlmostEqual(sf_safety / panda, 1.0, delta=1e-6)  # 1.4e-7 apart: CarParams holds 2.89 m and 1.445 m as float32
    yl, hw45 = params(YL), params(HW45)
    sf_yl = calc_slip_factor(VehicleModel(yl))
    self.assertAlmostEqual(sf_yl / sf_safety, hw45.wheelbase / yl.wheelbase, delta=1e-9)
    self.assertAlmostEqual(sf_yl, -0.00055174, delta=1e-8)

  def test_steering_frames_do_not_depend_on_the_vehicle_model(self):
    # the car controller limits the request with the safety vehicle model (get_gen2_safety_CP), not with CarParams: the Model Y L frames
    # with its own vehicle model = with the kova_modelyl_1218 fields (the HW4.5 control path) put in, for the same requests and speeds
    yl, yl_prev, hw45 = params(YL), params(YL), params(HW45)
    for field in OWN_MODEL_FIELDS:
      setattr(yl_prev, field, getattr(hw45, field))
    # KOVA kova_modelyl_1218_ilufix: steer ratio 14.0 = the HW4.5 one (not an own field now), the wheelbase sets them apart / 축거로 견줌
    self.assertNotEqual(yl.wheelbase, yl_prev.wheelbase)
    sends = []
    for CP in (yl, yl_prev):
      car = RequestCar(CP)
      out = []
      for kph in (20.0, 60.0, 100.0, 130.0):
        for i in range(100):
          out += car.request(min(i * 1.5, 90.0) * (1 if kph < 100 else -1), kph)
      sends.append(out)
    self.assertEqual(sends[0], sends[1])
    angles = {dat[:2] for addr, dat, _ in sends[0] if addr == STEERING_CONTROL and control_type(dat) == 1}
    self.assertGreater(len(angles), 50)  # the requests went out (limited), not the measured angle


if __name__ == "__main__":
  unittest.main()
