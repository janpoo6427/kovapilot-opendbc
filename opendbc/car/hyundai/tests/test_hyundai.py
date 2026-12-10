import unittest
import copy
import numpy as np
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.structs import CarControl, CarParams, CarState as CarStateStruct
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.carcontroller import (hyundai_angle_lateral_authorized, ANGLE_ENGAGE_GRACE_FRAMES, CarController,
                                                ANGLE_DRIVER_MEASURED_ERROR, ANGLE_GAIN_DOWN_RATE, ANGLE_MAX_MEASURED_ERROR,
                                                ANGLE_LOW_SPEED_MEASURED_ERROR, get_hyundai_angle_max_measured_error,
                                                HyundaiAngleGainRecovery, apply_hyundai_angle_limits,
                                                get_hyundai_angle_gain_limits, get_hyundai_angle_safety_limits,
                                                get_hyundai_steering_output_can,
                                                quantize_hyundai_angle_gain, update_hyundai_angle_engage,
                                                update_hyundai_angle_measured_error,
                                                update_hyundai_angle_torque_reduction_gain)
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import (CanBus, create_acc_control_from_stock, create_angle_camera_mdps,
                                              create_angle_steering, hkg_can_fd_checksum)
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.hyundai.values import (CAR, DATE_FW_ECUS, CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE,
                                        CANFD_FUZZY_WHITELIST, PLATFORM_CODE_ECUS,
                                        HYUNDAI_VERSION_REQUEST_LONG, HyundaiCanFDEcuDisableStrategy, HyundaiCanFDHarnessConnection,
                                        HyundaiCanFDSteeringApi, HyundaiCanFDStockSafetyStatus, HyundaiFlags,
                                        DBC, get_platform_codes, HyundaiSafetyFlags, match_fw_to_car_fuzzy)
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.vehicle_model import VehicleModel
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu

# Some platforms have date codes in a different format we don't yet parse (or are missing).
# For now, assert list of expected missing date cars
NO_DATES_PLATFORMS = {
  # CAN FD
  CAR.KIA_SPORTAGE_5TH_GEN,
  CAR.HYUNDAI_SANTA_CRUZ_1ST_GEN,
  CAR.HYUNDAI_TUCSON_4TH_GEN,
  # CAN
  CAR.HYUNDAI_ELANTRA,
  CAR.HYUNDAI_ELANTRA_GT_I30,
  CAR.KIA_CEED,
  CAR.KIA_CEED_PHEV,
  CAR.KIA_FORTE,
  CAR.KIA_OPTIMA_G4,
  CAR.KIA_OPTIMA_G4_FL,
  CAR.KIA_SORENTO,
  CAR.HYUNDAI_KONA,
  CAR.HYUNDAI_KONA_EV,
  CAR.HYUNDAI_KONA_EV_2022,
  CAR.HYUNDAI_KONA_HEV,
  CAR.HYUNDAI_SONATA_LF,
  CAR.HYUNDAI_VELOSTER,
  CAR.HYUNDAI_KONA_2022,
}

CANFD_EXPECTED_ECUS = {Ecu.fwdCamera, Ecu.fwdRadar, Ecu.adas}

# CAN-only feature flags that should not appear on CAN FD platforms
CAN_FEATURE_FLAGS = (HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.TCU_GEARS | HyundaiFlags.CHECKSUM_CRC8 |
                     HyundaiFlags.CHECKSUM_6B | HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL |
                     HyundaiFlags.CAMERA_SCC)


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


class TestHyundaiCanFDAngleCommand(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("hyundai_canfd_generated")
    self.CAN = CanBus(None, gen_empty_fingerprint())

  @staticmethod
  def assert_valid_crc(msg):
    address, dat, _ = msg
    assert int.from_bytes(dat[:2], "little") == hkg_can_fd_checksum(address, None, bytearray(dat))

  def test_active_command_matches_observed_lfa_alt_contract(self):
    template = {
      "ADAS_ActvACISta": 0xF,
      "ADAS_ActvACILvl2Sta": 0xF,
      "FCA_ESA_ActvSta": 0x3,
      "BYTE7_RESERVED": 0x3F,
      "FCA_ESA_TqBstGainVal": 1.0,
      **{f"BYTE{index}": 0xFF for index in range(9, 24)},
    }
    msg = create_angle_steering(self.packer, self.CAN, 7, True, 12.3, 0.6, template)
    address, dat, bus = msg

    self.assertEqual((address, bus, len(dat)), (0xCB, self.CAN.ECAN, 24))
    self.assertEqual(dat[2], 7)
    self.assertEqual(dat[3], 0x20)
    self.assertEqual(int.from_bytes(dat[4:6], "little") & 0x3FFF, 123)
    self.assertEqual(dat[6], 150)
    self.assertEqual(dat[7], 0xFF)
    self.assertEqual(dat[8], 250)
    self.assertEqual(dat[9:], bytes([0xFF]) * 15)
    self.assert_valid_crc(msg)

  def test_inactive_command_uses_stock_inactive_state(self):
    msg = create_angle_steering(self.packer, self.CAN, 0x105, False, -17.5, 0.8, {})
    _, dat, _ = msg

    self.assertEqual(dat[2], 5)
    self.assertEqual(dat[3], 0x10)
    raw_angle = int.from_bytes(dat[4:6], "little") & 0x3FFF
    self.assertEqual(raw_angle - (1 << 14), -175)
    self.assertEqual(dat[6:], bytes(18))
    self.assert_valid_crc(msg)

  def test_controller_active_command_is_bounded_inside_safety_boundary(self):
    for sign in (1, -1):
      apply_angle = 0.0
      for _ in range(300):
        apply_angle, active = apply_hyundai_angle_limits(sign * 300.0, apply_angle, 0.0, apply_angle, True, True)
        self.assertTrue(active)
        self.assertLessEqual(abs(apply_angle), 175.0)
      # held at the command limit, not released
      self.assertEqual(apply_angle, sign * 175.0)

      for measured in (60.0, 120.0, 175.0, 183.0):
        apply_angle, active = apply_hyundai_angle_limits(sign * 300.0, sign * 175.0, 0.0, sign * measured, True, True)
        self.assertTrue(active)
        self.assertEqual(apply_angle, sign * min(175.0, measured + 8.0))

      # the driver turned past 175 + 8 degrees: inactive, the measured angle clamped to the command limit
      apply_angle, active = apply_hyundai_angle_limits(sign * 300.0, sign * 175.0, 0.0, sign * 184.0, True, True)
      self.assertFalse(active)
      self.assertEqual(apply_angle, sign * 175.0)

    apply_angle, active = apply_hyundai_angle_limits(-120.0, apply_angle, 0.0, 0.0, True, False)
    self.assertFalse(active)
    self.assertEqual(apply_angle, 0.0)

  def test_controller_tracks_measurement_inside_safety_error(self):
    apply_angle, active = apply_hyundai_angle_limits(50.0, 40.0, 15.0, 20.0, True, True)
    self.assertTrue(active)
    self.assertEqual(apply_angle, 28.0)

  def test_vehicle_model_limits_high_speed_angle_and_tracks_measurement_when_inactive(self):
    CP = CarParams.new_message()
    CP.wheelbase = 3.13
    CP.centerToFront = 1.35
    CP.rotationalInertiaPerMass = 2.0
    CP.tireStiffnessFrontPerMass = 45.0
    CP.tireStiffnessRearPerMass = 55.0
    CP.steerRatio = 15.5
    VM = VehicleModel(CP)

    static_angle, active = apply_hyundai_angle_limits(50.0, 40.0, 35.0, 40.0, True, True)
    model_angle, model_active = apply_hyundai_angle_limits(50.0, 40.0, 35.0, 40.0, True, True, VM)
    self.assertTrue(active)
    self.assertGreater(static_angle, 40.0)
    # with the vehicle model, 40 degrees at 126 km/h is more than 8 degrees past the panda lateral accel limit
    # (about 14 degrees): no command can pass panda, so control is inactive for the frame with the measured angle
    self.assertFalse(model_active)
    self.assertEqual(model_angle, 40.0)

    inactive_angle, inactive = apply_hyundai_angle_limits(-50.0, model_angle, 35.0, 17.0, True, False, VM)
    self.assertFalse(inactive)
    self.assertEqual(inactive_angle, 17.0)

  def test_driver_torque_lowers_gain_without_release(self):
    # neither 225 for one frame, nor 700, nor steeringPressed releases control; the gain drops to the floor
    for speed in (2.0, 6.0, 12.0, 25.0):
      _, floor = get_hyundai_angle_gain_limits(speed)
      for torque, pressed in ((225.0, False), (700.0, True), (-700.0, True), (800.0, True)):
        controller, CS, CC = self._angle_controller(speed)
        self._run_angle_controller(controller, CS, CC, 100)
        for frame in range(200):
          _, active, gain = self._run_angle_controller(controller, CS, CC, 1, torque=torque, pressed=pressed and frame >= 5)
          self.assertTrue(active)
          self.assertGreater(gain, 0)
        if abs(torque) >= 700:
          self.assertAlmostEqual(gain, round(floor / 0.004), delta=1)

  def test_angle_torque_reduction_gain_yields_faster_than_recovery(self):
    for speed in (2.0, 12.0, 25.0):
      ceiling, floor = get_hyundai_angle_gain_limits(speed)
      # yield at ANGLE_GAIN_DOWN_RATE per frame (0.025, kova_handover_1201; 0.014 before)
      reduced = update_hyundai_angle_torque_reduction_gain(700.0, speed, True, ceiling)
      self.assertAlmostEqual(ceiling - reduced, ANGLE_GAIN_DOWN_RATE)
      self.assertEqual(ANGLE_GAIN_DOWN_RATE, 0.025)
      # restore from floor to ceiling in 0.5 s, not yet at 0.45 s
      for recovery_time in (0.5, 1.0, 2.0, 3.0):
        gain = floor
        frames = 0
        while gain < ceiling - 1e-9:
          gain = update_hyundai_angle_torque_reduction_gain(0.0, speed, True, gain, recovery_time)
          frames += 1
        self.assertEqual(frames, round(recovery_time * 100), (speed, recovery_time))
      self.assertEqual(update_hyundai_angle_torque_reduction_gain(0.0, speed, False, 0.004), 0.0)
    self.assertEqual(quantize_hyundai_angle_gain(0.8501), 0.852)
    self.assertEqual(quantize_hyundai_angle_gain(0.0), 0.0)

  def test_angle_gain_recovery_slows_for_repeated_interventions(self):
    speed = 12.0
    ceiling, floor = get_hyundai_angle_gain_limits(speed)
    recovery = HyundaiAngleGainRecovery()
    gain = ceiling

    def intervene_and_recover():
      nonlocal gain
      for _ in range(40):
        recovery.update(True, True, gain, speed)
        gain = floor
      frames = 0
      while True:
        recovery_time = recovery.update(True, False, gain, speed)
        if gain >= ceiling - 1e-9:
          return recovery_time, frames
        gain = update_hyundai_angle_torque_reduction_gain(0.0, speed, True, gain, recovery_time)
        frames += 1

    # first intervention: 0.5 s; each new one within 5 s of a full recovery: 1, 2, 3 s, then stays at 3 s
    for expected in (0.5, 1.0, 2.0, 3.0, 3.0):
      _, frames = intervene_and_recover()
      self.assertEqual(frames, round(expected * 100), expected)
    # 5 s without an intervention resets to 0.5 s
    for _ in range(500):
      recovery_time = recovery.update(True, False, gain, speed)
    self.assertEqual(recovery_time, 0.5)
    _, frames = intervene_and_recover()
    self.assertEqual(frames, 50)
    # a short press (under 0.3 s) is not counted as a repeat
    for _ in range(29):
      recovery.update(True, True, gain, speed)
    self.assertEqual(recovery.update(True, False, gain, speed), 0.5)
    # losing authority resets it
    _, _ = intervene_and_recover()
    recovery.update(False, False, gain, speed)
    self.assertEqual(recovery.repeats, 0)

  @staticmethod
  def _angle_controller(speed):
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                                 False, False, False)
    controller = CarController(DBC[CP.carFingerprint], CP)
    out = CarStateStruct()
    out.vEgo = speed
    out.vEgoRaw = speed
    out.cruiseState.enabled = True
    CS = SimpleNamespace(out=out, lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
                         is_metric=True)
    CC = CarControl()
    CC.enabled = True
    CC.latActive = True
    return controller, CS, CC

  @staticmethod
  def _run_angle_controller(controller, CS, CC, frames, request=0.0, torque=0.0, pressed=False, measured=None):
    # measured=None: the wheel follows the sent angle one frame later
    for _ in range(frames):
      CS.out.steeringTorque = torque
      CS.out.steeringPressed = pressed
      CS.out.steeringAngleDeg = controller.apply_angle_last if measured is None else measured
      CC.actuators.steeringAngleDeg = request
      actuators, msgs = controller.update(CC.as_reader(), CS, 0)
      lfa = next(dat for address, dat, _ in msgs if address == 0xCB)
    return actuators, (lfa[3] >> 4) == 2, lfa[6]

  def test_angle_holds_command_limit_at_low_speed(self):
    # 10 km/h, 300 degree request for 2 s: state 2 throughout, held at 175, gain above 0
    for sign in (1, -1):
      controller, CS, CC = self._angle_controller(10 / 3.6)
      self._run_angle_controller(controller, CS, CC, 60)
      for _ in range(300):
        _, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=sign * 300.0)
        self.assertTrue(active)
      for _ in range(200):
        actuators, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=sign * 300.0)
        self.assertTrue(active)
        self.assertGreater(gain, 0)
        self.assertEqual(actuators.steeringAngleDeg, sign * 175.0)

  def test_angle_steering_pressed_does_not_release(self):
    controller, CS, CC = self._angle_controller(30 / 3.6)
    self._run_angle_controller(controller, CS, CC, 60, request=20.0)
    for _ in range(200):
      _, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=20.0, torque=-400.0, pressed=True)
      self.assertTrue(active)
      self.assertGreater(gain, 0)

  def test_angle_driver_past_limit_releases(self):
    for sign in (1, -1):
      controller, CS, CC = self._angle_controller(10 / 3.6)
      self._run_angle_controller(controller, CS, CC, 60)
      self._run_angle_controller(controller, CS, CC, 400, request=sign * 300.0)
      actuators, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=sign * 300.0, measured=sign * 183.0)
      self.assertTrue(active)
      self.assertEqual(actuators.steeringAngleDeg, sign * 175.0)
      actuators, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=sign * 300.0, torque=sign * 500.0,
                                                           pressed=True, measured=sign * 184.0)
      self.assertFalse(active)
      self.assertEqual(gain, 0)
      self.assertEqual(actuators.steeringAngleDeg, sign * 175.0)
      # back inside: active again, near the measured angle
      actuators, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=sign * 300.0, measured=sign * 178.0)
      self.assertTrue(active)
      self.assertGreater(gain, 0)
      self.assertEqual(actuators.steeringAngleDeg, sign * 175.0)

  def test_angle_hard_driver_steering_follows_measured_angle(self):
    # The driver turns the wheel past the request with 900 torque (past the gain floor torque):
    # the command follows the measured angle within 2 degrees instead of holding 8 degrees away from it
    for sign in (1, -1):
      controller, CS, CC = self._angle_controller(30 / 3.6)
      self._run_angle_controller(controller, CS, CC, 100, request=sign * 30.0)
      actuators, active, gain = self._run_angle_controller(controller, CS, CC, 100, request=sign * 30.0, torque=sign * 900.0,
                                                           pressed=True, measured=sign * 40.0)
      self.assertTrue(active)
      self.assertGreater(gain, 0)
      self.assertAlmostEqual(actuators.steeringAngleDeg, sign * 38.0, delta=0.01)

  def test_angle_light_driver_torque_keeps_measured_error(self):
    # without driver torque, and with hand rest torque up to 40, the command stays up to 9 degrees (30 km/h,
    # kova_sharpturn_1202; 8 before) from the measured angle; past it the command comes closer to the wheel the harder the
    # driver holds it (kova_handover_1201)
    last = None
    for torque, pressed in ((0.0, False), (40.0, False), (100.0, False), (200.0, False), (240.0, True), (330.0, True)):
      controller, CS, CC = self._angle_controller(30 / 3.6)
      self._run_angle_controller(controller, CS, CC, 100, request=30.0)
      actuators, active, _ = self._run_angle_controller(controller, CS, CC, 100, request=30.0, torque=torque, pressed=pressed,
                                                        measured=40.0)
      self.assertTrue(active)
      if torque <= 40.0:
        self.assertAlmostEqual(actuators.steeringAngleDeg, 31.0, delta=0.01)
      else:
        self.assertGreater(actuators.steeringAngleDeg, last)
      last = actuators.steeringAngleDeg
    self.assertAlmostEqual(last, 38.0, delta=0.01)

  # KOVA kova_handover_1201 (janpoo 12/01 21:31 "핸들을 잡을 때 ... 힘싸움 ... 자연스럽게 인계"): the wheel goes to the driver
  # along one smooth curve that starts as soon as the driver torque rises. Before, the gain had corners (at 20 km/h from
  # 0.85 to 0.51 between 95 and 135 torque, then flat) and the command stayed 8 degrees from the wheel up to 215 torque.
  def test_angle_handover_is_one_smooth_curve(self):
    for speed in (1.0, 2.0, 5.6, 12.0, 25.0, 33.0):
      ceiling, floor = get_hyundai_angle_gain_limits(speed)
      max_error = get_hyundai_angle_max_measured_error(speed)
      for sign in (1.0, -1.0):
        gains, errors = [], []
        gain, error = ceiling, max_error
        for torque in range(801):
          gain = update_hyundai_angle_torque_reduction_gain(sign * torque, speed, True, gain)
          error = update_hyundai_angle_measured_error(sign * torque, speed, True, error)
          gains.append(gain)
          errors.append(error)
        self.assertAlmostEqual(gains[0], ceiling)
        self.assertAlmostEqual(gains[-1], floor)
        self.assertAlmostEqual(errors[0], max_error)
        self.assertAlmostEqual(errors[-1], ANGLE_DRIVER_MEASURED_ERROR)
        for values, top, bottom in ((gains, ceiling, floor), (errors, max_error, ANGLE_DRIVER_MEASURED_ERROR)):
          span = top - bottom
          steps = [b - a for a, b in zip(values[:-1], values[1:], strict=True)]
          # lighter the harder the driver holds it, never heavier again
          self.assertTrue(all(step <= 1e-12 for step in steps), speed)
          # begins as soon as the driver torque rises: a part of it is handed over at 100 torque
          self.assertLess(values[100], top - 0.03 * span, speed)
          # no corner: the change per torque unit itself changes by less than 0.1 % of the span per unit
          bends = [abs(b - a) for a, b in zip(steps[:-1], steps[1:], strict=True)]
          self.assertLess(max(bends), 0.001 * span, speed)

  def test_angle_handover_follows_a_quick_grip(self):
    # 20 km/h, the driver torque rises from 0 to 300 in 0.3 s (000007c2/000007c3 grips: 0.12 to 0.69 s from 50 to
    # steeringPressed): steering stays active with gain above 0 throughout, and the gain is at the floor 0.12 s later
    # (kova_sharpturn_1202: the handover follows the 0.08 s filtered driver torque, frame 41 instead of 34 before)
    speed = 20 / 3.6
    _, floor = get_hyundai_angle_gain_limits(speed)
    controller, CS, CC = self._angle_controller(speed)
    self._run_angle_controller(controller, CS, CC, 100)
    for frame in range(43):
      torque = min(300.0, frame * 10.0)
      _, active, gain = self._run_angle_controller(controller, CS, CC, 1, torque=torque, pressed=torque > 250.0)
      self.assertTrue(active)
      self.assertGreater(gain, 0)
    self.assertLessEqual(gain, round(floor / 0.004) + 1)

  def test_angle_engage_starts_next_to_the_wheel(self):
    # after angle control stopped (latActive off, the engage grace) the command starts again within
    # ANGLE_DRIVER_MEASURED_ERROR of the measured angle and leaves it no faster than the measured error widens back
    # (6 degrees in the 0.5 s gain recovery). Before it went to 8 degrees from the wheel within 0.1 s at 60 km/h
    # (000007c2/000007c3: 1.2 s after the release the command moved at 100 deg/s, 90th percentile 424 deg/s).
    controller, CS, CC = self._angle_controller(60 / 3.6)
    self._run_angle_controller(controller, CS, CC, 100)
    CC.latActive = False
    self._run_angle_controller(controller, CS, CC, 50, measured=5.0)
    CC.latActive = True
    widen = (ANGLE_MAX_MEASURED_ERROR - ANGLE_DRIVER_MEASURED_ERROR) / 50
    frames_active = 0
    for _ in range(ANGLE_ENGAGE_GRACE_FRAMES + 100):
      actuators, active, _ = self._run_angle_controller(controller, CS, CC, 1, request=10.0, measured=5.0)
      if active:
        frames_active += 1
        self.assertLessEqual(abs(actuators.steeringAngleDeg - 5.0), ANGLE_DRIVER_MEASURED_ERROR + widen * frames_active + 1e-6)
    self.assertGreater(frames_active, 90)
    self.assertAlmostEqual(actuators.steeringAngleDeg, 10.0, delta=0.01)

  def test_angle_always_on_lateral_alone_keeps_steering_while_the_driver_steers(self):
    # always-on lateral without cruise: the driver's grip only hands the wheel over, like with cruise engaged
    speed = 20 / 3.6
    _, floor = get_hyundai_angle_gain_limits(speed)
    controller, CS, CC = self._angle_controller(speed)
    controller.always_on_lateral_checked = True
    controller.always_on_lateral = True
    CS.out.cruiseState.enabled = False
    CC.enabled = False
    self._run_angle_controller(controller, CS, CC, 100, request=5.0)
    for frame in range(200):
      _, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=5.0, torque=-400.0, pressed=frame >= 5)
      self.assertTrue(active)
      self.assertGreater(gain, 0)
    self.assertAlmostEqual(gain, round(floor / 0.004), delta=1)

  def test_angle_measured_error_widens_back_over_gain_recovery(self):
    # after the driver lets go, the command returns to 9 degrees (30 km/h) from the measured angle over the 0.5 s gain recovery, not at once
    controller, CS, CC = self._angle_controller(30 / 3.6)
    self._run_angle_controller(controller, CS, CC, 100, request=30.0)
    self._run_angle_controller(controller, CS, CC, 100, request=30.0, torque=900.0, pressed=True, measured=40.0)
    angle_last = controller.apply_angle_last
    self.assertAlmostEqual(angle_last, 38.0, delta=0.01)
    for frame in range(80):
      actuators, active, _ = self._run_angle_controller(controller, CS, CC, 1, request=30.0, measured=40.0)
      self.assertTrue(active)
      self.assertLessEqual(angle_last - actuators.steeringAngleDeg, 7.0 / 50 + 1e-4)
      angle_last = actuators.steeringAngleDeg
      if frame < 45:
        self.assertGreater(angle_last, 32.5)
    self.assertAlmostEqual(angle_last, 31.0, delta=0.01)

  # KOVA kova_sharpturn_1202 (janpoo 12/02 07:04 "진짜 급한 굽은길도 콤마가 돌 수 있었으면해"): 000007ca 05:49:32, 27 km/h, a 46 m curve.
  # The driver torque signal jumped between about -300 and +160 from frame to frame with no steeringPressed; each jump
  # narrowed the measured error to 2 to 4 degrees, the wheel turned at 18 deg/s and 'turn exceeds limit' showed.
  def test_angle_jittery_driver_torque_keeps_the_lead(self):
    speed = 27 / 3.6
    ceiling, _ = get_hyundai_angle_gain_limits(speed)
    # mean -80 with frame to frame jumps (the 000007ca pattern: -80 +- 200, sign changes every 2 to 3 frames)
    pattern = [-280.0, -200.0, 120.0, -60.0, -260.0, 40.0, -150.0, -300.0, 160.0, -100.0]
    controller, CS, CC = self._angle_controller(speed)
    self._run_angle_controller(controller, CS, CC, 100, measured=0.0)
    leads, gains = [], []
    for frame in range(300):
      actuators, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=60.0, torque=pattern[frame % 10],
                                                           measured=0.0)
      self.assertTrue(active)
      if frame >= 50:
        leads.append(actuators.steeringAngleDeg)
        gains.append(gain * 0.004)
    # before: the lead fell to 2 degrees (mean 2.2), the gain to 0.32 (ceiling 0.85); now 7.0 (mean 7.3) and 0.68
    self.assertGreater(min(leads), 6.5)
    self.assertGreater(sum(leads) / len(leads), 7.0)
    self.assertGreater(min(gains), ceiling - 0.2)

  def test_angle_lead_is_9_degrees_at_low_speed_and_8_from_50_kmh(self):
    self.assertEqual(ANGLE_LOW_SPEED_MEASURED_ERROR, 9.0)
    for kph, lead in ((0, 9.0), (10, 9.0), (30, 9.0), (40, 8.5), (50, 8.0), (60, 8.0), (120, 8.0)):
      self.assertAlmostEqual(get_hyundai_angle_max_measured_error(kph / 3.6), lead, places=6)
      if kph > 60:
        continue
      controller, CS, CC = self._angle_controller(kph / 3.6)
      self._run_angle_controller(controller, CS, CC, 100, measured=2.0)
      actuators, active, _ = self._run_angle_controller(controller, CS, CC, 300, request=30.0, measured=2.0)
      self.assertTrue(active, kph)
      self.assertAlmostEqual(actuators.steeringAngleDeg, 2.0 + lead, delta=0.01, msg=kph)
      # panda allows 10 degrees from the measured angle
      self.assertLessEqual(actuators.steeringAngleDeg - 2.0, 10.0 - 1.0 + 1e-6)

  def test_angle_rate_is_1_degree_per_frame_up_to_30_kmh(self):
    from opendbc.car.hyundai.values import CarControllerParams
    up, down = CarControllerParams.ANGLE_LIMITS.ANGLE_RATE_LIMIT_UP, CarControllerParams.ANGLE_LIMITS.ANGLE_RATE_LIMIT_DOWN
    for v, u, d in ((0.0, 1.2, 1.5), (5.0, 1.0, 1.2), (8.33, 1.0, 1.2)):
      self.assertAlmostEqual(float(np.interp(v, *up)), u)
      self.assertAlmostEqual(float(np.interp(v, *down)), d)
    # from 14 m/s the old line ([0, 5, 25] m/s, up [1.2, 0.8, 0.2], down [1.5, 1.0, 0.3])
    for v in (14.0, 18.0, 25.0, 30.0):
      self.assertAlmostEqual(float(np.interp(v, *up)), float(np.interp(v, [0.0, 5.0, 25.0], [1.2, 0.8, 0.2])), places=6)
      self.assertAlmostEqual(float(np.interp(v, *down)), float(np.interp(v, [0.0, 5.0, 25.0], [1.5, 1.0, 0.3])), places=6)
    # 27 km/h, the wheel follows the command one frame later: the command turns 1.0 degree per frame (0.73 before)
    controller, CS, CC = self._angle_controller(27 / 3.6)
    self._run_angle_controller(controller, CS, CC, 100)
    last = controller.apply_angle_last
    steps = []
    for _ in range(100):
      actuators, active, _ = self._run_angle_controller(controller, CS, CC, 1, request=120.0)
      self.assertTrue(active)
      steps.append(actuators.steeringAngleDeg - last)
      last = actuators.steeringAngleDeg
    self.assertAlmostEqual(max(steps), 1.0, delta=1e-6)

  def test_angle_stays_active_with_the_wheel_behind_between_30_and_50_kmh(self):
    # kova_sharpturn2_1202: the wheel follows the command at about 9.7 deg/s per degree of lead (MDPS in the 7ca/7c8/7c4 rlog),
    # so the command stays at the measured error from the wheel; steering must stay on at every speed of the 9 to 8 degree line
    for kph in (25, 31, 33, 35, 37, 40, 45, 49, 55):
      controller, CS, CC = self._angle_controller(kph / 3.6)
      self._run_angle_controller(controller, CS, CC, 100)
      measured = controller.apply_angle_last
      for request in (175.0, -175.0):
        for _ in range(300):
          actuators, active, _ = self._run_angle_controller(controller, CS, CC, 1, request=request, measured=round(measured, 1))
          self.assertTrue(active, kph)
          measured += 9.7 * (actuators.steeringAngleDeg - measured) * 0.01

  def test_angle_command_stays_inside_panda_limits_with_driver_past_them(self):
    # 79f-85, 55 km/h: the driver turns the wheel to 80 degrees, past the panda lateral accel limit (about 56 degrees)
    # plus 8 degrees. Each active command stays inside that limit, one jerk step from the last command and 8 degrees
    # from the measured angle (panda blocked 79f-85 commands 8 degrees off past the limit for 3.9 s, then the MDPS
    # faulted). Where no command can, control is inactive for the frame with the measured angle and gain 0.
    for sign in (1, -1):
      speed = 55 / 3.6
      controller, CS, CC = self._angle_controller(speed)
      self._run_angle_controller(controller, CS, CC, 100, request=sign * 35.0, measured=sign * 35.0)
      max_angle, max_angle_delta = get_hyundai_angle_safety_limits(speed)
      angle_last = controller.apply_angle_last
      states = []
      for frame in range(400):
        measured = sign * (35.0 + 45.0 * min(frame / 300, 1.0))
        actuators, active, gain = self._run_angle_controller(controller, CS, CC, 1, request=sign * 55.0, torque=sign * 900.0,
                                                             pressed=True, measured=measured)
        angle = actuators.steeringAngleDeg
        if active:
          self.assertLessEqual(abs(angle), max_angle, frame)
          self.assertLessEqual(abs(angle - angle_last), max_angle_delta + 1e-4, frame)
          self.assertLessEqual(abs(angle - measured), 8.0 + 1e-4, frame)
          self.assertGreater(gain, 0)
        else:
          self.assertAlmostEqual(angle, measured, delta=1e-4)
          self.assertEqual(gain, 0)
        states.append(active)
        angle_last = angle
      self.assertTrue(all(states[:100]))
      self.assertFalse(any(states[-100:]))

  def test_angle_torque_output_reports_transmitted_authority(self):
    self.assertEqual(get_hyundai_steering_output_can(True, True, 0.6, 123), 150)
    self.assertEqual(get_hyundai_steering_output_can(True, False, 0.6, 123), 0)
    self.assertEqual(get_hyundai_steering_output_can(False, False, 0.6, 123), 123)

  def test_angle_lateral_authority_follows_panda_safety(self):
    # stock longitudinal: stock cruise, or always-on lateral; openpilot longitudinal: always
    for lat_active in (False, True):
      for op_long in (False, True):
        for cruise in (False, True):
          for always_on in (False, True):
            expected = lat_active and (op_long or cruise or always_on)
            self.assertEqual(expected, hyundai_angle_lateral_authorized(lat_active, op_long, cruise, always_on))

  def test_always_on_lateral_hud_and_authority(self):
    from opendbc.safety import ALTERNATIVE_EXPERIENCE
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                                 False, False, False)
    self.assertFalse(CarController(DBC[CP.carFingerprint], CP).always_on_lateral)
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
    controller = CarController(DBC[CP.carFingerprint], CP)
    self.assertTrue(controller.always_on_lateral)
    for enabled, lat_active, shown in ((False, False, False), (False, True, True), (True, False, True), (True, True, True)):
      self.assertEqual(shown, controller.lateral_hud_enabled(SimpleNamespace(enabled=enabled, latActive=lat_active)))
    controller.always_on_lateral = False
    self.assertFalse(controller.lateral_hud_enabled(SimpleNamespace(enabled=False, latActive=True)))

  def test_always_on_lateral_read_after_card_sets_flags(self):
    # card sets CarParams.alternativeExperience after CarInterface (and its controller) exists
    from opendbc.safety import ALTERNATIVE_EXPERIENCE
    for alt_exp, expected in ((ALTERNATIVE_EXPERIENCE.DEFAULT, False), (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, True),
                              (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, True)):
      CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(),
                                   TestHyundaiFingerprint._ioniq9_fw(), False, False, False)
      CI = CarInterface(CP)
      controller = CI.CC
      assert isinstance(controller, CarController)
      CP.alternativeExperience = alt_exp
      self.assertFalse(controller.always_on_lateral)
      CI.update([])
      CI.apply(CarControl().as_reader(), 0)
      self.assertEqual(expected, controller.always_on_lateral)
      # read once per session, like panda safety
      CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.DEFAULT if expected else ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
      CI.apply(CarControl().as_reader(), 10_000_000)
      self.assertEqual(expected, controller.always_on_lateral)

  def test_angle_engage_waits_for_stable_authority(self):
    frames = 0
    for _ in range(ANGLE_ENGAGE_GRACE_FRAMES - 1):
      ready, frames = update_hyundai_angle_engage(True, frames)
      self.assertFalse(ready)
    ready, frames = update_hyundai_angle_engage(True, frames)
    self.assertTrue(ready)
    ready, frames = update_hyundai_angle_engage(False, frames)
    self.assertFalse(ready)
    self.assertEqual(frames, 0)

  # *** KOVA kova_mdpsrel_1130: let go of the wheel on a fast low speed driver turn and on an MDPS fault ***

  @staticmethod
  def _mdps_release_step(controller, CS, CC, rate=0.0, torque=0.0, fault=0, state=2):
    CS.out.steeringRateDeg = rate
    CS.out.steeringTorque = torque
    CS.out.steeringPressed = abs(torque) > 150
    CS.out.steeringAngleDeg = controller.apply_angle_last
    CS.mdps = CS.mdps | {"MDPS_ADAS_AciFltSig_Lv2": fault, "MDPS_ADASAciActvSta_Lv2": state}
    CS.mdps_lv2_fault = fault
    CS.mdps_lv2_state = state
    CC.actuators.steeringAngleDeg = 0.0
    _, msgs = controller.update(CC.as_reader(), CS, 0)
    lfa = next(dat for address, dat, _ in msgs if address == 0xCB)
    mirror = next(dat for address, dat, bus in msgs if address == 0xEA and bus == controller.CAN.CAM)
    return (lfa[3] >> 4) == 2, (mirror[18] >> 4) & 0x7

  def _mdps_release_controller(self, speed_kph):
    controller, CS, CC = self._angle_controller(speed_kph / 3.6)
    for _ in range(60):
      active, _ = self._mdps_release_step(controller, CS, CC)
    self.assertTrue(active)
    return controller, CS, CC

  def _assert_holds_after_half_second(self, controller, CS, CC, **step):
    for frame in range(49):
      active, _ = self._mdps_release_step(controller, CS, CC, **step)
      self.assertFalse(active, frame)
    active, _ = self._mdps_release_step(controller, CS, CC, **step)
    self.assertTrue(active)

  def test_angle_fast_driver_turn_lets_go(self):
    # 7ba segment 2: 384 deg/s with 438 driver torque at 5.0 km/h, 324 deg/s with 390 at 18.9 km/h; the replay
    # (kova_mdpsrel3_1130) sets the release at 150 deg/s and 250 torque from 0 to 25 km/h
    for sign in (1, -1):
      for speed_kph in (1.0, 5.0, 10.0, 18.9, 24.5):
        controller, CS, CC = self._mdps_release_controller(speed_kph)
        active, _ = self._mdps_release_step(controller, CS, CC, rate=sign * 160.0, torque=sign * 260.0)
        self.assertFalse(active, speed_kph)
        # the wheel slows down but the hands are still on it, or it is still fast: still let go
        for rate, torque in ((sign * 100.0, sign * 50.0), (sign * 30.0, sign * 150.0), (sign * 300.0, 0.0)):
          for _ in range(100):
            active, _ = self._mdps_release_step(controller, CS, CC, rate=rate, torque=torque)
            self.assertFalse(active)
        # slow and light: holds again 0.5 s later
        self._assert_holds_after_half_second(controller, CS, CC, rate=sign * 30.0, torque=sign * 50.0)

  def test_angle_fast_driver_turn_keeps_hold_outside_the_case(self):
    # above 25 km/h, a slower wheel or lighter hands: openpilot keeps the wheel (torque ceiling only). 7ba segment 2
    # 144.8 to 153 s: up to 367 driver torque below 64 deg/s gave no fault
    for speed_kph, rate, torque in ((30.0, 300.0, 350.0), (10.0, 140.0, 400.0), (10.0, 64.0, 367.0), (10.0, 300.0, 240.0)):
      controller, CS, CC = self._mdps_release_controller(speed_kph)
      for _ in range(100):
        active, _ = self._mdps_release_step(controller, CS, CC, rate=rate, torque=torque)
        self.assertTrue(active, (speed_kph, rate, torque))

  def test_angle_mdps_external_fault_lets_go(self):
    # MDPS_ADAS_AciFltSig_Lv2 with the external fault bit: let go in the same frame, hold again 0.5 s after it clears
    for fault in (2, 3, 6, 7):
      controller, CS, CC = self._mdps_release_controller(10.0)
      for _ in range(200):
        active, _ = self._mdps_release_step(controller, CS, CC, fault=fault, state=1)
        self.assertFalse(active, fault)
      self._assert_holds_after_half_second(controller, CS, CC)

  def test_angle_mdps_stops_accepting_lets_go(self):
    controller, CS, CC = self._mdps_release_controller(30.0)
    active, _ = self._mdps_release_step(controller, CS, CC, state=1)
    self.assertFalse(active)
    # holds again 0.5 s later, also while the MDPS has not taken the commands yet
    self._assert_holds_after_half_second(controller, CS, CC, state=1)
    for _ in range(100):
      active, _ = self._mdps_release_step(controller, CS, CC, state=1)
      self.assertTrue(active)

  def test_camera_mdps_hides_short_external_fault(self):
    # a 2 that began while openpilot steered reaches the camera as 4 (no fault) for 45 frames, then as 2
    controller, CS, CC = self._mdps_release_controller(10.0)
    sent = [self._mdps_release_step(controller, CS, CC, fault=2, state=1)[1] for _ in range(60)]
    self.assertEqual(sent, [4] * 45 + [2] * 15)
    # cleared and back while openpilot lets go: shown at once
    self.assertEqual(self._mdps_release_step(controller, CS, CC)[1], 4)
    self.assertEqual(self._mdps_release_step(controller, CS, CC, fault=2, state=1)[1], 2)
    # the MDPS fault bit too (3): never hidden
    controller, CS, CC = self._mdps_release_controller(10.0)
    self.assertEqual(self._mdps_release_step(controller, CS, CC, fault=3, state=1)[1], 3)

  def test_camera_mdps_tracks_stock_lfa_request_and_preserves_faults(self):
    template = {
      "COUNTER": 7,
      "MDPS_LkaToiActvSta": 1,
      "MDPS_LkaToiUnblSta": 0,
      "MDPS_ADASAciActvSta_Lv2": 2,
      "MDPS_ADAS_AciFltSig_Lv2": 0,
    }
    address, dat, bus = create_angle_camera_mdps(self.packer, self.CAN, template, {"ADAS_ActvACILvl2Sta": 1})
    self.assertEqual((address, bus, len(dat)), (0xEA, self.CAN.CAM, 24))
    self.assertEqual(dat[2], 0)
    self.assertEqual(dat[6] & 0xF, 0x4)
    self.assertEqual(dat[18] & 0xF, 1)
    self.assertEqual((dat[18] >> 4) & 0x7, 4)
    self.assert_valid_crc((address, dat, bus))

    _, fault_dat, _ = create_angle_camera_mdps(self.packer, self.CAN,
                                               template | {"MDPS_ADAS_AciFltSig_Lv2": 1, "MDPS_ADASAciActvSta_Lv2": 3},
                                               {"ADAS_ActvACILvl2Sta": 2})
    self.assertEqual((fault_dat[18] >> 4) & 0x7, 1)
    self.assertEqual(fault_dat[18] & 0xF, 3)

    _, stock_active, _ = create_angle_camera_mdps(self.packer, self.CAN, template | {"MDPS_ADASAciActvSta_Lv2": 1},
                                                  {"ADAS_ActvACILvl2Sta": 2})
    self.assertEqual(stock_active[18] & 0xF, 2)

  def test_stock_scc_template_preserves_non_actuation_fields(self):
    class HudControl:
      leadDistanceBars = 3

    stock = {
      "COUNTER": 0x7E,
      "ACC_ObjDist": 42.3,
      "ACC_ObjRelSpd": -1.2,
      "ObjValid": 1,
      "SCC_ObjSta": 5,
      "OBJ_STATUS": 6,
      "NEW_SIGNAL_15": 12.7,
      "ZEROS": 0x123456789ABC,
      "NEW_SIGNAL_8": 9,
    }
    msg = create_acc_control_from_stock(self.packer, self.CAN, True, 0.0, 0.2, False, False, 87, HudControl(), stock)
    address, dat, bus = msg

    self.assertEqual((address, bus, len(dat)), (0x1A0, self.CAN.ECAN, 32))
    self.assertEqual(dat[2], 0x7F)
    self.assert_valid_crc(msg)

    # Repacking the stock template must preserve every DBC-defined field other
    # than checksum, counter, and the explicit longitudinal actuation allowlist.
    stock_msg = self.packer.make_can_msg("SCC_CONTROL", self.CAN.ECAN, stock)
    _, stock_dat, _ = stock_msg
    dbc_msg = self.packer.dbc.name_to_msg["SCC_CONTROL"]
    # NEW_SIGNAL_2 and NEW_SIGNAL_8 are the acceleration limit band (carrot AccelLimitBandUpper), set to 0.
    mutable_signals = {"CHECKSUM", "COUNTER", "ACCMode", "MainMode_ACC", "StopReq", "aReqValue", "aReqRaw", "VSetDis",
                       "JerkLowerLimit", "JerkUpperLimit", "DISTANCE_SETTING", "NEW_SIGNAL_2", "NEW_SIGNAL_8"}
    for name, signal in dbc_msg.sigs.items():
      if name not in mutable_signals:
        self.assertEqual(signal.get_raw_value(dat), signal.get_raw_value(stock_dat), name)
    self.assertEqual(dbc_msg.sigs["NEW_SIGNAL_8"].get_raw_value(dat), 0)
    self.assertEqual(dbc_msg.sigs["NEW_SIGNAL_2"].get_raw_value(dat), 0)

  def test_stock_scc_template_clears_camera_accel_limit_band(self):
    # Ioniq 9 rlog 000007b1 seg 19 (2026-11-29): the camera cruise set to 30 km/h at 70 km/h sent the band bits 168-173 all
    # set (NEW_SIGNAL_2 3, NEW_SIGNAL_8 15; carrot AccelLimitBandUpper 63 = 1.26) with aReqValue -0.7. Copied, the car
    # followed the camera instead of our request. Our frame keeps every other camera field and carries our request only.
    class HudControl:
      leadDistanceBars = 4

    dbc_msg = self.packer.dbc.name_to_msg["SCC_CONTROL"]
    stock = {"COUNTER": 0x10, "ACCMode": 1, "MainMode_ACC": 1, "aReqValue": -0.7, "aReqRaw": -0.7, "VSetDis": 30,
             "JerkUpperLimit": 1.8, "JerkLowerLimit": 1.2, "NEW_SIGNAL_2": 3, "NEW_SIGNAL_8": 15, "ObjValid": 1, "SET_ME_2": 4,
             "SET_ME_3": 3, "SET_ME_TMP_64": 100, "NEW_SIGNAL_15": 42.9, "ACC_ObjDist": 204.6}
    _, cam_dat, _ = self.packer.make_can_msg("SCC_CONTROL", self.CAN.CAM, stock)
    self.assertEqual(cam_dat[21] & 0x3F, 0x3F)  # bits 168-173 = carrot AccelLimitBandUpper 63
    for accel, override in ((0.3, False), (0.0, False), (-1.0, False), (0.0, True)):
      _, dat, _ = create_acc_control_from_stock(self.packer, self.CAN, True, accel, accel, False, override, 79, HudControl(), stock)
      self.assertEqual(dat[21] & 0x3F, 0, (accel, override))
      self.assertEqual(dbc_msg.sigs["NEW_SIGNAL_2"].get_raw_value(dat), 0)
      self.assertEqual(dbc_msg.sigs["NEW_SIGNAL_8"].get_raw_value(dat), 0)
      for name in ("ObjValid", "SET_ME_2", "SET_ME_3", "SET_ME_TMP_64", "NEW_SIGNAL_15", "ACC_ObjDist"):
        self.assertEqual(dbc_msg.sigs[name].get_raw_value(dat), dbc_msg.sigs[name].get_raw_value(cam_dat), name)
      a_req = dbc_msg.sigs["aReqValue"]
      expected = 0.0 if override else accel
      self.assertAlmostEqual(a_req.get_raw_value(dat) * a_req.factor + a_req.offset, expected, places=2)
    # not enabled: no request, still no camera band
    _, dat, _ = create_acc_control_from_stock(self.packer, self.CAN, False, 0.0, 0.5, False, False, 79, HudControl(), stock)
    self.assertEqual(dat[21] & 0x3F, 0)


class TestHyundaiFingerprint(unittest.TestCase):
  @staticmethod
  def _ioniq9_fw():
    return [
      CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0])
      for (ecu, address, _), versions in FW_VERSIONS[CAR.HYUNDAI_IONIQ_9].items()
    ]

  @staticmethod
  def _ioniq9_fingerprint():
    fingerprint = gen_empty_fingerprint()
    CAN = CanBus(None, fingerprint)
    configs = (CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE)
    for config in configs:
      for requirement in config.required_messages:
        fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
    return fingerprint

  def test_feature_detection(self):
    # LKA steering
    for lka_steering in (True, False):
      fingerprint = gen_empty_fingerprint()
      if lka_steering:
        cam_can = CanBus(None, fingerprint).CAM
        fingerprint[cam_can] = [0x50, 0x110]  # LKA steering messages
      CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG) == lka_steering

    # radar available
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.HYUNDAI_SONATA, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  @staticmethod
  def _assert_no_angle(CP):
    # Without the angle steering messages a CAN-FD car takes the regular torque steering path
    # (2026-11-27: previously the angle platform became dashcamOnly with noOutput here).
    assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
    assert CP.steerControlType == CarParams.SteerControlType.torque
    assert CP.safetyConfigs[-1].safetyModel == CarParams.SafetyModel.hyundaiCanfd
    assert not CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING

  def test_angle_steering_capability_is_data_driven_and_lateral_only(self):
    fingerprint = self._ioniq9_fingerprint()
    CAN = CanBus(None, fingerprint)
    steering_config = CANFD_ANGLE_STEERING_PROFILE
    assert steering_config.stock_bus is not None
    stock_bus = getattr(CAN, steering_config.stock_bus.value)
    car_fw = self._ioniq9_fw()

    # Fingerprinting supplies a string in production. Without the user's alpha
    # longitudinal preference the car stays lateral-only (stock ACC owns speed).
    CP = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), fingerprint, car_fw, False, False, False)
    assert CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert not CP.dashcamOnly
    assert CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.hyundaiCanfd
    assert CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    assert not CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.LONG
    # Longitudinal is offered (2026-11-27 unlock) but not active without opt-in.
    assert CP.alphaLongitudinalAvailable
    assert not CP.openpilotLongitudinalControl
    assert CP.pcmCruise

    # With the opt-in, the exact capability enables openpilot longitudinal
    # (2026-11-27 unlock; previously this asserted it stayed unavailable).
    CP = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), fingerprint, car_fw, True, False, False)
    assert steering_config.api == HyundaiCanFDSteeringApi.ANGLE_LFA_ALT
    assert CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
    assert CP.steerControlType == CarParams.SteerControlType.angle
    assert not CP.dashcamOnly
    assert CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.hyundaiCanfd
    assert CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    assert CP.safetyConfigs[0].safetyParam & HyundaiSafetyFlags.LONG
    assert CP.alphaLongitudinalAvailable
    assert CP.openpilotLongitudinalControl
    assert not CP.pcmCruise

    # Source gate and release builds remain fail-closed even with exact evidence.
    with patch("opendbc.car.hyundai.interface.ENABLE_CANFD_LATERAL_STAGING", False):
      gated_CP = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), fingerprint, car_fw, False, False, False)
    assert gated_CP.dashcamOnly
    assert gated_CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.noOutput

    release_CP = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), fingerprint, car_fw, False, True, False)
    assert release_CP.dashcamOnly
    assert release_CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.noOutput

    longitudinal_config = CANFD_ANGLE_LONGITUDINAL_PROFILE
    assert longitudinal_config.harness_connection == HyundaiCanFDHarnessConnection.ADAS
    assert longitudinal_config.ecu_disable_strategy == HyundaiCanFDEcuDisableStrategy.NONE
    assert longitudinal_config.stock_aeb_fcw_status == HyundaiCanFDStockSafetyStatus.UNVERIFIED
    assert longitudinal_config.command_address == 0x1A0
    assert longitudinal_config.command_dlc == 32
    assert longitudinal_config.command_frequency_hz == 50

    # 2026-11-27: the same messages select angle control on another CAN-FD platform as well
    # (previously this asserted torque control for a platform without an angle profile).
    other_CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, car_fw, False, False, False)
    assert other_CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert other_CP.steerControlType == CarParams.SteerControlType.angle

    # Seeing LFA_ALT alone, without the rest of the topology, is not sufficient to select angle control.
    lfa_alt_only = gen_empty_fingerprint()
    lfa_alt_only[stock_bus][steering_config.command_address] = steering_config.command_dlc
    self._assert_no_angle(CarInterface.get_params(CAR.KIA_EV6, lfa_alt_only, car_fw, False, False, False))
    self._assert_no_angle(CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, lfa_alt_only, car_fw, False, False, False))

    # The command address must also have the observed DLC before the capability is exposed.
    fingerprint[stock_bus][steering_config.command_address] = 16
    mismatched_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, False, False, False)
    self._assert_no_angle(mismatched_CP)

    # The same address and DLC on a different logical bus is not sufficient.
    fingerprint = gen_empty_fingerprint()
    wrong_bus = CAN.ECAN if stock_bus != CAN.ECAN else CAN.CAM
    fingerprint[wrong_bus][steering_config.command_address] = steering_config.command_dlc
    wrong_bus_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, False, False, False)
    self._assert_no_angle(wrong_bus_CP)

    # 2026-11-27: firmware versions are not part of the capability any more. A complete passive topology
    # with missing or different firmware gives the same result (previously these asserted noOutput).
    expected_param = CP.safetyConfigs[0].safetyParam
    no_fw_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), [], True, False, False)
    assert no_fw_CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert no_fw_CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.hyundaiCanfd
    assert no_fw_CP.safetyConfigs[0].safetyParam == expected_param

    for index in range(len(car_fw)):
      wrong_fw = self._ioniq9_fw()
      wrong_fw[index].fwVersion = b'\xf1\x00unexpected'
      wrong_fw_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), wrong_fw, True, False, False)
      assert wrong_fw_CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
      assert wrong_fw_CP.safetyConfigs[0].safetyModel == CarParams.SafetyModel.hyundaiCanfd
      assert wrong_fw_CP.safetyConfigs[0].safetyParam == expected_param

    for requirement in steering_config.required_messages:
      requirement_bus = getattr(CAN, requirement.role.value)

      missing = copy.deepcopy(self._ioniq9_fingerprint())
      del missing[requirement_bus][requirement.address]
      missing_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, missing, car_fw, True, False, False)
      self._assert_no_angle(missing_CP)

      wrong_dlc = copy.deepcopy(self._ioniq9_fingerprint())
      wrong_dlc[requirement_bus][requirement.address] = requirement.dlc - 1
      wrong_dlc_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, wrong_dlc, car_fw, True, False, False)
      self._assert_no_angle(wrong_dlc_CP)

      wrong_bus_fingerprint = copy.deepcopy(self._ioniq9_fingerprint())
      del wrong_bus_fingerprint[requirement_bus][requirement.address]
      other_bus = CAN.CAM if requirement_bus != CAN.CAM else CAN.ECAN
      wrong_bus_fingerprint[other_bus][requirement.address] = requirement.dlc
      wrong_bus_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, wrong_bus_fingerprint, car_fw, True, False, False)
      self._assert_no_angle(wrong_bus_CP)

    # Missing observations never select angle steering or the longitudinal candidate.
    empty_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, gen_empty_fingerprint(), [], False, False, False)
    self._assert_no_angle(empty_CP)

  def test_longitudinal_candidate_requires_adas_harness_topology_not_firmware(self):
    config = CANFD_ANGLE_LONGITUDINAL_PROFILE
    fingerprint = self._ioniq9_fingerprint()
    car_fw = self._ioniq9_fw()
    CAN = CanBus(None, fingerprint)

    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, False, False)
    assert CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
    assert CP.flags & HyundaiFlags.CANFD_CAMERA_SCC
    # 2026-11-27 unlock: the exact candidate is now available and opt-in active.
    assert CP.alphaLongitudinalAvailable
    assert CP.openpilotLongitudinalControl
    assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

    # 0x12A is specific to the observed ADAS-harness topology. Losing it must
    # block the longitudinal candidate without weakening the angle capability.
    no_adas_topology = copy.deepcopy(fingerprint)
    del no_adas_topology[CAN.CAM][0x12A]
    no_adas_topology_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, no_adas_topology, car_fw, True, False, False)
    assert no_adas_topology_CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert not no_adas_topology_CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
    assert not no_adas_topology_CP.openpilotLongitudinalControl

    for requirement in config.required_messages:
      missing = copy.deepcopy(fingerprint)
      del missing[getattr(CAN, requirement.role.value)][requirement.address]
      missing_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, missing, car_fw, True, False, False)
      assert not missing_CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
      if requirement in CANFD_ANGLE_STEERING_PROFILE.required_messages:
        # 2026-11-27: a message angle steering also needs puts the car on the regular CAN-FD path, where
        # alpha longitudinal follows the regular CAN-FD rules (previously the platform stayed without it).
        self._assert_no_angle(missing_CP)
      else:
        assert missing_CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
        assert not missing_CP.openpilotLongitudinalControl
        assert not missing_CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

    # 2026-11-27: firmware versions are not part of the candidate any more (previously a different
    # firmware version removed it).
    for index in range(len(car_fw)):
      wrong_fw = self._ioniq9_fw()
      wrong_fw[index].fwVersion = b'\xf1\x00unexpected'
      wrong_fw_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, wrong_fw, True, False, False)
      assert wrong_fw_CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
      assert wrong_fw_CP.openpilotLongitudinalControl
      assert wrong_fw_CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

  def _verified_longitudinal_profile(self):
    profile = replace(CANFD_ANGLE_LONGITUDINAL_PROFILE, stock_aeb_fcw_status=HyundaiCanFDStockSafetyStatus.PRESERVED)
    return patch("opendbc.car.hyundai.interface.CANFD_ANGLE_LONGITUDINAL_PROFILE", profile)

  def test_unverified_stock_aeb_profile_is_opt_in_only(self):
    # 2026-11-27: replaces test_unverified_longitudinal_profile_stays_unavailable.
    # Stock AEB/FCW preservation is still unverified and recorded as such, but it
    # no longer blocks the user's explicit alpha longitudinal choice.
    config = CANFD_ANGLE_LONGITUDINAL_PROFILE
    assert config.stock_aeb_fcw_status == HyundaiCanFDStockSafetyStatus.UNVERIFIED
    fingerprint = self._ioniq9_fingerprint()
    car_fw = self._ioniq9_fw()

    off_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, False, False, False)
    assert off_CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
    assert off_CP.alphaLongitudinalAvailable
    assert not off_CP.openpilotLongitudinalControl
    assert off_CP.pcmCruise
    assert not off_CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, False, False)
    assert CP.alphaLongitudinalAvailable
    assert CP.openpilotLongitudinalControl
    assert not CP.pcmCruise
    assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

    # The source gate still closes it again.
    with patch("opendbc.car.hyundai.interface.ENABLE_CANFD_LONGITUDINAL_STAGING", False):
      gated_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, False, False)
    assert not gated_CP.alphaLongitudinalAvailable
    assert not gated_CP.openpilotLongitudinalControl
    assert gated_CP.pcmCruise
    assert not gated_CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

    # A profile that would disable a stock ECU is never offered by this path.
    disabling = replace(CANFD_ANGLE_LONGITUDINAL_PROFILE, ecu_disable_strategy=HyundaiCanFDEcuDisableStrategy.ADAS)
    with patch("opendbc.car.hyundai.interface.CANFD_ANGLE_LONGITUDINAL_PROFILE", disabling):
      disabling_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, False, False)
    assert not disabling_CP.alphaLongitudinalAvailable
    assert not disabling_CP.openpilotLongitudinalControl

  def test_unlocked_longitudinal_keeps_stock_ecus_and_sends_scc_control(self):
    # Default (unpatched) profile: opt-in longitudinal never disables the stock
    # ADAS/radar ECUs and only replaces SCC_CONTROL on ECAN.
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), self._ioniq9_fw(), True, False, False)
    assert CP.openpilotLongitudinalControl
    assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CAMERA_SCC
    assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    with patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
      CarInterface.init(CP, None, None)
      CarInterface.deinit(CP, None, None)
    disable_ecu.assert_not_called()

    controller = CarController(DBC[CP.carFingerprint], CP)
    CS = SimpleNamespace(
      out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0),
      lfa_alt={},
      mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
      cruise_info={"COUNTER": 0x20},
    )
    hud_control = SimpleNamespace(leadDistanceBars=2)
    CC = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
    controller.frame = 0
    msgs = controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC)
    self.assertEqual([(address, bus, len(dat)) for address, dat, bus in msgs],
                     [(0xCB, controller.CAN.ECAN, 24), (0xEA, controller.CAN.CAM, 24),
                      (0x1A0, controller.CAN.ECAN, 32)])
    # No tester-present / ECU-disable keepalive is sent either.
    assert all(address not in (0x730, 0x7D0) for address, _, _ in msgs)

    # Release builds stay fail-closed.
    release_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), self._ioniq9_fw(), True, True, False)
    assert not release_CP.alphaLongitudinalAvailable
    assert not release_CP.openpilotLongitudinalControl

  def test_longitudinal_staging_requires_source_gate_and_exact_capability(self):
    fingerprint = self._ioniq9_fingerprint()
    car_fw = self._ioniq9_fw()

    # 2026-11-27: the source gate now defaults to on, so the closed case is
    # exercised by patching it off instead of relying on the default.
    with self._verified_longitudinal_profile(), patch("opendbc.car.hyundai.interface.ENABLE_CANFD_LONGITUDINAL_STAGING", False):
      default_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, False, False)
      assert not default_CP.alphaLongitudinalAvailable
      assert not default_CP.openpilotLongitudinalControl

    with self._verified_longitudinal_profile(), patch("opendbc.car.hyundai.interface.ENABLE_CANFD_LONGITUDINAL_STAGING", True):
      off_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, False, False, False)
      assert off_CP.alphaLongitudinalAvailable
      assert not off_CP.openpilotLongitudinalControl
      assert off_CP.pcmCruise
      assert not off_CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

      CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, False, False)
      assert CP.alphaLongitudinalAvailable
      assert CP.openpilotLongitudinalControl
      assert not CP.pcmCruise
      assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG
      assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ANGLE_STEERING

      release_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, True, True, False)
      assert not release_CP.alphaLongitudinalAvailable
      assert not release_CP.openpilotLongitudinalControl
      assert release_CP.dashcamOnly

      # The source gate alone cannot authorize a missing passive capability.
      missing = copy.deepcopy(fingerprint)
      del missing[CanBus(None, fingerprint).CAM][0x12A]
      missing_CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, missing, car_fw, True, False, False)
      assert not missing_CP.alphaLongitudinalAvailable
      assert not missing_CP.openpilotLongitudinalControl
      assert missing_CP.pcmCruise
      assert not missing_CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG

  def test_longitudinal_profile_preserves_stock_ecu_during_init_and_deinit(self):
    with self._verified_longitudinal_profile(), patch("opendbc.car.hyundai.interface.ENABLE_CANFD_LONGITUDINAL_STAGING", True):
      CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), self._ioniq9_fw(), True, False, False)
      assert CP.openpilotLongitudinalControl
      CP.flags &= ~int(HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)
      with patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
        CarInterface.init(CP, None, None)
        CarInterface.deinit(CP, None, None)
      disable_ecu.assert_not_called()

  def test_longitudinal_staging_output_topology(self):
    with self._verified_longitudinal_profile(), patch("opendbc.car.hyundai.interface.ENABLE_CANFD_LONGITUDINAL_STAGING", True):
      CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), self._ioniq9_fw(), True, False, False)

    controller = CarController(DBC[CP.carFingerprint], CP)
    CS = SimpleNamespace(
      out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0),
      lfa_alt={},
      mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
      cruise_info={"COUNTER": 0x20},
    )
    hud_control = SimpleNamespace(leadDistanceBars=2)
    CC = SimpleNamespace(
      enabled=True,
      latActive=True,
      cruiseControl=SimpleNamespace(override=False),
    )

    controller.frame = 0
    controller.angle_active = True
    frame_zero = controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC)
    self.assertEqual([(address, bus, len(dat)) for address, dat, bus in frame_zero],
                     [(0xCB, controller.CAN.ECAN, 24), (0xEA, controller.CAN.CAM, 24),
                      (0x1A0, controller.CAN.ECAN, 32)])
    self.assertEqual(frame_zero[2][1][2], 0x21)

    controller.frame = 1
    frame_one = controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC)
    self.assertEqual([(address, bus, len(dat)) for address, dat, bus in frame_one],
                     [(0xCB, controller.CAN.ECAN, 24), (0xEA, controller.CAN.CAM, 24)])

    controller.frame = 2
    frame_two = controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC)
    self.assertEqual([(address, bus, len(dat)) for address, dat, bus in frame_two],
                     [(0xCB, controller.CAN.ECAN, 24), (0xEA, controller.CAN.CAM, 24),
                      (0x1A0, controller.CAN.ECAN, 32)])
    self.assertEqual(frame_two[2][1][2], 0x22)

  def test_ioniq9_bursty_bsm_does_not_gate_can_validity(self):
    fingerprint = self._ioniq9_fingerprint()
    CAN = CanBus(None, fingerprint)
    fingerprint[CAN.ECAN][0x1BA] = 32
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, self._ioniq9_fw(), True, False, False)

    pt_parser = CarState(CP).get_can_parsers(CP)[Bus.pt]
    assert pt_parser.message_states[0x1BA].ignore_alive

  def test_trailer_observation_preserves_can_health_and_other_car_state(self):
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, self._ioniq9_fingerprint(), self._ioniq9_fw(), False, False, False)
    observed = CarInterface(CP)
    reference = CarInterface(CP)
    reference.trailer_observer = None
    packer = CANPacker("hyundai_canfd_generated")
    bus = CanBus(CP).ECAN
    reference.update([])
    observed.update([])
    assert 0x437 not in observed.can_parsers[Bus.pt].addresses

    for step, (signal, expected) in enumerate(((None, "unknown"), (0, "disconnected"), (1, "connected")), 1):
      frames = [packer.make_can_msg(message.name, parser.bus, {})
                for parser in observed.can_parsers.values() for message in parser.message_states.values()]
      if signal is not None:
        frames.append((0x437, bytes([signal]) + bytes(7), bus))
      packets = [(step * 10_000_000, frames)]
      baseline = reference.update(packets).to_dict()
      state = observed.update(packets)
      assert state.canValid and not state.canTimeout
      with CarStateStruct.from_bytes(state.to_bytes()) as decoded:
        assert decoded.trailerState == expected
      actual = state.to_dict()
      actual.pop("trailerState")
      baseline.pop("trailerState", None)
      assert actual == baseline

  def test_trailer_frame_ignored_without_angle_capability(self):
    CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_IONIQ_9)
    interface = CarInterface(CP)
    frame = (0x437, bytes([1]) + bytes(7), CanBus(CP).ECAN)
    assert interface.update([(1, [frame])]).trailerState == "unknown"

  def test_angle_steering_config_is_complete_and_passive(self):
    steering_config = CANFD_ANGLE_STEERING_PROFILE
    assert steering_config.api == HyundaiCanFDSteeringApi.ANGLE_LFA_ALT
    assert steering_config.command_address is not None
    assert steering_config.command_dlc is not None
    assert steering_config.stock_bus is not None
    assert steering_config.command_bus is not None
    assert steering_config.measured_angle_signal is not None  # metadata-only until the parser path is implemented
    assert steering_config.required_messages

    # 2026-11-27: no platform selects angle steering or its longitudinal profile without the messages
    # (previously the angle platform became dashcamOnly with noOutput on an empty fingerprint).
    for platform in CAR:
      CP = CarInterface.get_params(str(platform), gen_empty_fingerprint(), [], True, False, False)
      assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
      assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE
      assert CP.steerControlType != CarParams.SteerControlType.angle

  def test_alternate_limits(self):
    # Alternate lateral control limits, for high torque cars, verify Panda safety mode flag is set
    fingerprint = gen_empty_fingerprint()
    for car_model in CAR:
      CP = CarInterface.get_params(car_model, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.ALT_LIMITS) == bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.ALT_LIMITS)

  def test_can_features(self):
    for car_model in CAR:
      flags = car_model.config.flags
      # Test no EV/HEV with cluster/TCU gears (should all use ELECT_GEAR)
      if flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
        assert not (flags & (HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.TCU_GEARS))

      # Test CAN FD car not in CAN feature lists
      if flags & HyundaiFlags.CANFD:
        assert not (flags & CAN_FEATURE_FLAGS), "CAN FD car unexpectedly has a CAN feature flag"

  def test_hybrid_ev_flags(self):
    for car_model in CAR:
      flags = car_model.config.flags
      assert not (flags & HyundaiFlags.HYBRID and flags & HyundaiFlags.EV), "Shared cars between hybrid and EV"
      assert not (flags & HyundaiFlags.CANFD and flags & HyundaiFlags.HYBRID), \
        "Hard coding CAN FD cars as hybrid is no longer supported"

  def test_canfd_ecu_whitelist(self):
    # Asserts only expected Ecus can exist in database for CAN-FD cars
    for car_model in CAR:
      if not (car_model.config.flags & HyundaiFlags.CANFD):
        continue
      ecus = {fw[0] for fw in FW_VERSIONS[car_model].keys()}
      ecus_not_in_whitelist = ecus - CANFD_EXPECTED_ECUS
      ecu_strings = ", ".join([f"Ecu.{ecu}" for ecu in ecus_not_in_whitelist])
      assert len(ecus_not_in_whitelist) == 0, \
                       f"{car_model}: Car model has unexpected ECUs: {ecu_strings}"

  def test_blacklisted_parts(self):
    # Asserts no ECUs known to be shared across platforms exist in the database.
    # Tucson having Santa Cruz camera and EPS for example
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        if car_model == CAR.HYUNDAI_SANTA_CRUZ_1ST_GEN:
          raise unittest.SkipTest("Skip checking Santa Cruz for its parts")

        for code, _ in get_platform_codes(ecus[(Ecu.fwdCamera, 0x7c4, None)]):
          if b"-" not in code:
            continue
          part = code.split(b"-")[1]
          assert not part.startswith(b'CW'), "Car has bad part number"

  def test_correct_ecu_response_database(self):
    """
    Assert standard responses for certain ECUs, since they can
    respond to multiple queries with different data
    """
    expected_fw_prefix = HYUNDAI_VERSION_REQUEST_LONG[1:]
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          assert all(fw.startswith(expected_fw_prefix) for fw in fws), \
                          f"FW from unexpected request in database: {(ecu, fws)}"

  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    """Ensure function doesn't raise an exception"""
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_expected_platform_codes(self):
    # Ensures we don't accidentally add multiple platform codes for a car unless it is intentional
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          # Third and fourth character are usually EV/hybrid identifiers
          codes = {code.split(b"-")[0][:2] for code, _ in get_platform_codes(fws)}
          if car_model == CAR.HYUNDAI_PALISADE:
            assert codes == {b"LX", b"ON"}, f"Car has unexpected platform codes: {car_model} {codes}"
          elif car_model == CAR.HYUNDAI_KONA_EV and ecu[0] == Ecu.fwdCamera:
            assert codes == {b"OE", b"OS"}, f"Car has unexpected platform codes: {car_model} {codes}"
          else:
            assert len(codes) == 1, f"Car has multiple platform codes: {car_model} {codes}"

  # Tests for platform codes, part numbers, and FW dates which Hyundai will use to fuzzy
  # fingerprint in the absence of full FW matches:
  def test_platform_code_ecus_available(self):
    # TODO: add queries for these non-CAN FD cars to get EPS
    no_eps_platforms = cars_with(HyundaiFlags.CANFD) | {CAR.KIA_SORENTO, CAR.KIA_OPTIMA_G4, CAR.KIA_OPTIMA_G4_FL, CAR.KIA_OPTIMA_H, CAR.KIA_K7_2017,
                                    CAR.KIA_OPTIMA_H_G4_FL, CAR.HYUNDAI_SONATA_LF, CAR.HYUNDAI_TUCSON, CAR.GENESIS_G90, CAR.GENESIS_G80, CAR.HYUNDAI_ELANTRA}

    # Asserts ECU keys essential for fuzzy fingerprinting are available on all platforms
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for platform_code_ecu in PLATFORM_CODE_ECUS:
          if platform_code_ecu in (Ecu.fwdRadar, Ecu.eps) and car_model == CAR.HYUNDAI_GENESIS:
            continue
          if platform_code_ecu == Ecu.eps and car_model in no_eps_platforms:
            continue
          assert platform_code_ecu in [e[0] for e in ecus]

  def test_fw_format(self):
    # Asserts:
    # - every supported ECU FW version returns one platform code
    # - every supported ECU FW version has a part number
    # - expected parsing of ECU FW dates

    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          codes = set()
          for fw in fws:
            result = get_platform_codes([fw])
            assert 1 == len(result), f"Unable to parse FW: {fw}"
            codes |= result

          if ecu[0] not in DATE_FW_ECUS or car_model in NO_DATES_PLATFORMS:
            assert all(date is None for _, date in codes)
          else:
            assert all(date is not None for _, date in codes)

          if car_model == CAR.HYUNDAI_GENESIS:
            raise unittest.SkipTest("No part numbers for car model")

          # Hyundai places the ECU part number in their FW versions, assert all parsable
          # Some examples of valid formats: b"56310-L0010", b"56310L0010", b"56310/M6300"
          assert all(b"-" in code for code, _ in codes), \
                          f"FW does not have part number: {fw}"

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([b"\xf1\x00DH LKAS 1.1 -150210"])
    assert results == {(b"DH", b"150210")}

    # Some cameras and all radars do not have dates
    results = get_platform_codes([b"\xf1\x00AEhe SCC H-CUP      1.01 1.01 96400-G2000         "])
    assert results == {(b"AEhe-G2000", None)}

    results = get_platform_codes([b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         "])
    assert results == {(b"CV1-CV000", None)}

    results = get_platform_codes([
      b"\xf1\x00DH LKAS 1.1 -150210",
      b"\xf1\x00AEhe SCC H-CUP      1.01 1.01 96400-G2000         ",
      b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         ",
    ])
    assert results == {(b"DH", b"150210"), (b"AEhe-G2000", None), (b"CV1-CV000", None)}

    results = get_platform_codes([
      b"\xf1\x00LX2 MFC  AT USA LHD 1.00 1.07 99211-S8100 220222",
      b"\xf1\x00LX2 MFC  AT USA LHD 1.00 1.08 99211-S8100 211103",
      b"\xf1\x00ON  MFC  AT USA LHD 1.00 1.01 99211-S9100 190405",
      b"\xf1\x00ON  MFC  AT USA LHD 1.00 1.03 99211-S9100 190720",
    ])
    assert results == {(b"LX2-S8100", b"220222"), (b"LX2-S8100", b"211103"),
                               (b"ON-S9100", b"190405"), (b"ON-S9100", b"190720")}

  def test_fuzzy_excluded_platforms(self):
    # Asserts a list of platforms that will not fuzzy fingerprint with platform codes due to them being shared.
    # This list can be shrunk as we combine platforms and detect features
    excluded_platforms = {
      CAR.GENESIS_G70,            # shared platform code, part number, and date
      CAR.GENESIS_G70_2020,
    }
    excluded_platforms |= cars_with(HyundaiFlags.CANFD) - cars_with(HyundaiFlags.EV) - CANFD_FUZZY_WHITELIST  # shared platform codes
    excluded_platforms |= NO_DATES_PLATFORMS  # date codes are required to match

    platforms_with_shared_codes = set()
    for platform, fw_by_addr in FW_VERSIONS.items():
      car_fw = []
      for ecu, fw_versions in fw_by_addr.items():
        ecu_name, addr, sub_addr = ecu
        for fw in fw_versions:
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

      CP = CarParams(carFw=car_fw)
      matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
      if len(matches) == 1:
        assert list(matches)[0] == platform
      else:
        platforms_with_shared_codes.add(platform)

    assert platforms_with_shared_codes == excluded_platforms
