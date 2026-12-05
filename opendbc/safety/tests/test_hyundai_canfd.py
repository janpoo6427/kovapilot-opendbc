#!/usr/bin/env python3
from collections.abc import Callable
from opendbc.testing import parameterized_class
import unittest

import numpy as np

from opendbc.car.hyundai.carcontroller import CarController, HyundaiCanFDAngleParams
from opendbc.car.hyundai.tests import test_hyundai as hyundai_car_tests
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.car.structs import CarControl, CarState
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.hyundaicanfd import CCNC_ADAS_TEXTS, CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.spas_blinker import BLINKER_LEFT, BLINKER_RIGHT, SpasStock, create_spas_blinker_messages
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.hyundai_common import (Buttons, HyundaiAlwaysOnLateralBase, HyundaiButtonBase, HyundaiLongitudinalBase,
                                              PREV_BUTTON_SAMPLES)
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.hyundai.stock_hda_sync import cruise_buttons_checksum

# All combinations of radar/camera-SCC and gas/hybrid/EV cars
ALL_GAS_EV_HYBRID_COMBOS = [
  # Radar SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": 0},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
  # Camera SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CAMERA_SCC},
]


class HyundaiCanfdPedalResumeBase(HyundaiLongitudinalBase):
  """
    ALT_EXP_PEDAL_RESUME: the driver's brake release or accelerator press, hold or release re-allows controls while
    TCS reports cruise available (ACCEnable 0) and no CANCEL was pressed since the last SET/RES.
    Brake, CANCEL and cruise unavailable still exit controls. Needs openpilot longitudinal.
  """

  PT_BUS: int
  _after_safety_reset: Callable[[], None]
  _moving_msg: Callable[..., libsafety_py.CANPacket]
  _user_gas_msg: Callable[..., libsafety_py.CANPacket]

  def setUp(self):
    super().setUp()
    self._pedal_resume()

  def _pedal_resume(self, alt_exp=ALTERNATIVE_EXPERIENCE.PEDAL_RESUME, safety_param=None):
    # fresh safety state as in setUp (init_tests keeps the relay malfunction checks active)
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM if safety_param is None else safety_param)
    self.safety.init_tests()
    self._after_safety_reset()
    self.safety.set_alternative_experience(alt_exp)

  def _tcs_msg(self, brake, acc_enable=0):
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, {"DriverBraking": brake, "ACCEnable": acc_enable})

  def _brake_tap(self, acc_enable=0):
    self._rx(self._tcs_msg(1, acc_enable))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._tcs_msg(0, acc_enable))

  def _gas_tap(self):
    self._rx(self._user_gas_msg(1))
    self._rx(self._user_gas_msg(0))

  def test_pedal_resume_brake_release(self):
    for moving in (False, True):
      self._pedal_resume()
      self._rx(self._moving_msg(moving))
      self._rx(self._tcs_msg(0))
      self.assertFalse(self.safety.get_controls_allowed())
      self._brake_tap()
      self.assertTrue(self.safety.get_controls_allowed())

  def test_pedal_resume_gas_press(self):
    # the accelerator allows controls the moment it is pressed, and stays allowed while held and after release
    for moving in (False, True):
      self._pedal_resume()
      self._rx(self._moving_msg(moving))
      self._rx(self._tcs_msg(0))
      self._rx(self._user_gas_msg(0))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._user_gas_msg(1))
      self.assertTrue(self.safety.get_controls_allowed())
      for _ in range(10):
        self._rx(self._user_gas_msg(1))
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._user_gas_msg(0))
      self.assertTrue(self.safety.get_controls_allowed())

  # *** kova_safety_1203 (cruise fault plan A): a driver moment that allows controls starts the heartbeat check count again ***
  # rlog 000007cf segment 78 (2026-12-03 08:39:18): accelerator held 5.3 s with openpilot not engaged, released, openpilot
  # engaged 3 ms later; the 1 Hz check ran before the first engaged heartbeat (0.1 s) and ended controls (count over 3).

  GAS_FRAMES_PER_S = 100  # the accelerator frame at 100 Hz

  def _heartbeat_checks(self, n):
    allowed = []
    for _ in range(n):
      self.safety.safety_heartbeat_check()
      allowed.append(self.safety.get_controls_allowed())
    return allowed

  def _hold_gas(self, seconds):
    # held accelerator frames with the 1 Hz heartbeat check in between, openpilot not engaged: allowed after every frame
    for frame in range(int(seconds * self.GAS_FRAMES_PER_S)):
      self._rx(self._user_gas_msg(1))
      self.assertTrue(self.safety.get_controls_allowed(), frame)
      if frame % self.GAS_FRAMES_PER_S == self.GAS_FRAMES_PER_S - 1:
        self.safety.safety_heartbeat_check()

  def test_pedal_resume_long_gas_hold_then_engage(self):
    # the scene of 08:39:18: after the release the host has the full 3 checks to send its engaged heartbeat
    self.safety.safety_heartbeat(False)
    self._rx(self._moving_msg(True))
    self._rx(self._tcs_msg(0))
    self._rx(self._user_gas_msg(0))
    self._hold_gas(5.3)
    self._rx(self._user_gas_msg(0))
    self.assertTrue(self.safety.get_controls_allowed())
    # the host engages right after the release; the check runs before its engaged heartbeat arrives
    self.assertEqual(self._heartbeat_checks(1), [True])
    self.safety.safety_heartbeat(True)
    self.assertEqual(self._heartbeat_checks(10), [True] * 10)
    self.safety.safety_heartbeat(False)

  def test_pedal_resume_heartbeat_still_ends_controls(self):
    # the host does not engage: controls still end at the 3rd check after the last allowing moment (threshold unchanged)
    for moment in ("gas_tap", "gas_hold", "brake"):
      self._pedal_resume()
      self.safety.safety_heartbeat(False)
      self._rx(self._moving_msg(True))
      self._rx(self._tcs_msg(0))
      self._rx(self._user_gas_msg(0))
      if moment == "gas_tap":
        self._gas_tap()
      elif moment == "gas_hold":
        self._hold_gas(5.3)
        self._rx(self._user_gas_msg(0))
      else:
        self._brake_tap()
      self.assertTrue(self.safety.get_controls_allowed(), moment)
      self.assertEqual(self._heartbeat_checks(3), [True, True, False], moment)
      # frames that are no allowing moment do not bring them back nor restart the count
      for _ in range(10):
        self._rx(self._user_gas_msg(0))
        self._rx(self._tcs_msg(0))
      self.assertFalse(self.safety.get_controls_allowed(), moment)
      self.assertEqual(self._heartbeat_checks(3), [False] * 3, moment)

  def test_pedal_resume_count_not_restarted_without_allowing(self):
    # allowed by a gas tap, 2 checks without engagement, then a pedal moment that does not allow (braking, CANCEL, cruise
    # unavailable): the count is not restarted
    for setup in ("brake", "cancel", "unavailable"):
      self._pedal_resume()
      self.safety.safety_heartbeat(False)
      self._rx(self._moving_msg(True))
      self._rx(self._tcs_msg(0))
      self._rx(self._user_gas_msg(0))
      self._gas_tap()
      self.assertEqual(self._heartbeat_checks(2), [True, True], setup)
      if setup == "brake":
        self._rx(self._tcs_msg(1))
      elif setup == "cancel":
        self._rx(self._button_msg(Buttons.CANCEL))
        self._rx(self._button_msg(Buttons.NONE))
      else:
        self._rx(self._tcs_msg(0, 1))
      # whatever the moment did to controls, they are not allowed again with a fresh count
      self.safety.set_controls_allowed(True)
      self._rx(self._user_gas_msg(1))
      self._rx(self._user_gas_msg(0))
      self.assertEqual(self._heartbeat_checks(1), [False], setup)

  def test_pedal_resume_gas_release_allows(self):
    # the accelerator release is a resume moment too (janpoo 11/28): a press whose controls were
    # cleared while held (the host did not engage) allows again at the release, not while released.
    # KOVA 11/30 (janpoo 07:52): the held pedal allows them again too (was: only at the release), so the
    # host can start the moment it becomes ready with the pedal still held
    self._rx(self._tcs_msg(0))
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    for _ in range(10):
      self.safety.set_controls_allowed(False)
      self._rx(self._user_gas_msg(1))
      self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    self._rx(self._user_gas_msg(0))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    for _ in range(10):
      self._rx(self._user_gas_msg(0))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_gas_release_keeps_the_blocks(self):
    # released while braking, after CANCEL, or with cruise unavailable: no controls
    for setup in ("brake", "cancel", "unavailable"):
      self._pedal_resume()
      self._rx(self._tcs_msg(0))
      self._rx(self._user_gas_msg(1))
      self.safety.set_controls_allowed(False)
      if setup == "brake":
        self._rx(self._tcs_msg(1))
      elif setup == "cancel":
        self._rx(self._button_msg(Buttons.CANCEL))
        self._rx(self._button_msg(Buttons.NONE))
      else:
        self._rx(self._tcs_msg(0, 1))
      self._rx(self._user_gas_msg(0))
      self.assertFalse(self.safety.get_controls_allowed(), setup)

  def test_pedal_resume_gas_held_keeps_the_blocks(self):
    # KOVA 11/30: a held accelerator allows again only like its press: not while braking, after CANCEL,
    # or with cruise unavailable
    for setup in ("brake", "cancel", "unavailable"):
      self._pedal_resume()
      self._rx(self._tcs_msg(0))
      self._rx(self._user_gas_msg(1))
      self.assertTrue(self.safety.get_controls_allowed(), setup)
      if setup == "brake":
        self._rx(self._tcs_msg(1))
      elif setup == "cancel":
        self._rx(self._button_msg(Buttons.CANCEL))
        self._rx(self._button_msg(Buttons.NONE))
      else:
        self._rx(self._tcs_msg(0, 1))
      self.safety.set_controls_allowed(False)
      for _ in range(10):
        self._rx(self._user_gas_msg(1))
      self.assertFalse(self.safety.get_controls_allowed(), setup)

  def test_pedal_resume_gas_press_after_brake_release(self):
    # brake released (allowed), then controls cleared, then the accelerator press allows again
    self._rx(self._moving_msg(True))
    self._brake_tap()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    # a brake press while the accelerator is held still exits at once
    self._rx(self._tcs_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_needs_release(self):
    self._rx(self._tcs_msg(0))
    for _ in range(10):
      self._rx(self._tcs_msg(0))
      self._rx(self._user_gas_msg(0))
      self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._tcs_msg(1))
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_gas_release_while_braking(self):
    self._rx(self._tcs_msg(1))
    self._gas_tap()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_cruise_unavailable(self):
    for acc_enable in (1, 2, 3):
      self._pedal_resume()
      self._brake_tap(acc_enable)
      self.assertFalse(self.safety.get_controls_allowed())
      self._gas_tap()
      self.assertFalse(self.safety.get_controls_allowed())
      # unavailable exits controls, also after a SET engagement
      self._rx(self._tcs_msg(0))
      self._cruise_engage()
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._tcs_msg(0, acc_enable))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_unavailable_before_tcs(self):
    # cruise counts as unavailable until the first TCS frame
    self._gas_tap()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_brake_exits(self):
    self._rx(self._moving_msg(True))
    self._brake_tap()
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._tcs_msg(1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_pedal_resume_cancel_blocks_until_set_resume(self):
    for unblock in (Buttons.SET, Buttons.RESUME):
      self._pedal_resume()
      self._brake_tap()
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._button_msg(Buttons.CANCEL))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._button_msg(Buttons.NONE))
      self._brake_tap()
      self.assertFalse(self.safety.get_controls_allowed())
      self._gas_tap()
      self.assertFalse(self.safety.get_controls_allowed())
      # the main and LFA buttons do not clear the block
      self._main_button_tap(lfa_button=1)
      self._brake_tap()
      self.assertFalse(self.safety.get_controls_allowed())
      # CANCEL straight to SET/RES and held: not yet a SET/RES release
      self._rx(self._button_msg(Buttons.CANCEL))
      self._rx(self._button_msg(unblock))
      self.assertFalse(self.safety.get_controls_allowed())
      self._brake_tap()
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._button_msg(Buttons.NONE))
      self.assertTrue(self.safety.get_controls_allowed())
      self.safety.set_controls_allowed(False)
      self._brake_tap()
      self.assertTrue(self.safety.get_controls_allowed())

  def _main_button_tap(self, lfa_button=0):
    # one driver MAIN press (optionally with the LFA button)
    self._rx(self._button_msg(Buttons.NONE, main_button=1, lfa_button=lfa_button))
    self._rx(self._button_msg(Buttons.NONE))

  def test_pedal_resume_main_button_does_not_block(self):
    self._main_button_tap()
    self._brake_tap()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_pedal_resume_needs_flag(self):
    self._pedal_resume(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self._brake_tap()
    self.assertFalse(self.safety.get_controls_allowed())
    self._gas_tap()
    self.assertFalse(self.safety.get_controls_allowed())
    # without the flag, cruise unavailable does not exit controls (unchanged)
    self._cruise_engage()
    self._rx(self._tcs_msg(0, 1))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_pedal_resume_needs_longitudinal(self):
    self._pedal_resume(safety_param=self.SAFETY_PARAM & ~HyundaiSafetyFlags.LONG)
    self._rx(self._tcs_msg(0))
    self._brake_tap()
    self._gas_tap()
    self.assertFalse(self.safety.get_controls_allowed())


class TestHyundaiCanfdBase(HyundaiButtonBase, HyundaiAlwaysOnLateralBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest,
                           common.SteerRequestCutSafetyTest):

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

  MAX_RT_DELTA = 112

  DRIVER_TORQUE_ALLOWANCE = 250
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  PT_BUS = 0
  SCC_BUS = 2
  STEER_BUS = 0
  STEER_MSG = ""
  GAS_MSG = ("", "")
  BUTTONS_TX_BUS = 1
  LFA_BUTTON = True

  def _lateral_cmd_allowed(self):
    self._set_prev_torque(0)
    return self._tx(self._torque_cmd_msg(self.MAX_RATE_UP))

  def _stale_counter_msg(self):
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, {"COUNTER": 0})

  def _torque_driver_msg(self, torque):
    values = {"MDPS_StrTqSnsrVal": torque}
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"StrTqReqVal": torque, "ActToiSta": steer_req}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  def _speed_msg(self, speed, wheels=("FL", "FR", "RL", "RR")):
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in wheels}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"DriverBraking": brake}
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, values)

  def _user_gas_msg(self, gas):
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": 1 if enable else 0}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def _button_msg(self, buttons, main_button=0, bus=None, lfa_button=0):
    if bus is None:
      bus = self.PT_BUS
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
      "LDA_BTN": lfa_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, values)

  def test_vehicle_moving_single_wheel(self):
    # vehicle is moving if any checked wheel is above standstill
    for wheel in ("FL", "FR", "RL", "RR"):
      self.assertTrue(self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1, wheels=(wheel,))))
      self.assertTrue(self.safety.get_vehicle_moving())

  def test_other_gas_msgs_ignored(self):
    # the gas messages share one RX slot, but only the configured one is parsed
    for msg, sig in (("ACCELERATOR", "ACCELERATOR_PEDAL"), ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"),
                     ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")):
      if msg != self.GAS_MSG[0]:
        self._reset_safety_hooks()
        self.assertTrue(self._rx(self.packer.make_can_msg_safety(msg, self.PT_BUS, {sig: 1})))
        self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_cruise_engaged_prev(self):
    super().test_cruise_engaged_prev()
    # driver override is engaged
    self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"ACCMode": 2}))
    self.assertTrue(self.safety.get_cruise_engaged_prev())


class TestHyundaiCanfdLFASteeringBase(TestHyundaiCanfdBase):

  TX_MSGS = [[0x12A, 0], [0x1A0, 1], [0x1CF, 0], [0x1E0, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0)}  # LFA, LFAHDA_CLUSTER
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0]}

  STEER_MSG = "LFA"
  BUTTONS_TX_BUS = 2
  EXTRA_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ in ("TestHyundaiCanfdLFASteering", "TestHyundaiCanfdLFASteeringAltButtons"):
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteering(TestHyundaiCanfdLFASteeringBase):
  pass


class TestHyundaiCanfdLFASteeringAltButtonsBase(TestHyundaiCanfdLFASteeringBase):

  EXTRA_SAFETY_PARAM: int

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=1, lfa_button=0):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
      "LDA_BTN": lfa_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _acc_cancel_msg(self, cancel, accel_raw=0, accel_val=0):
    values = {"ACCMode": 4 if cancel else 0, "aReqRaw": accel_raw, "aReqValue": accel_val}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_button_sends(self):
    """
      No button send allowed with alt buttons.
    """
    for enabled in (True, False):
      for btn in range(8):
        self.safety.set_controls_allowed(enabled)
        self.assertFalse(self._tx(self._button_msg(btn)))

  def test_acc_cancel(self):
    # FIXME: the CANFD_ALT_BUTTONS cars are the only ones that use SCC_CONTROL to cancel, why can't we use buttons?
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertTrue(self._tx(self._acc_cancel_msg(True)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_raw=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_val=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(False)))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringAltButtons(TestHyundaiCanfdLFASteeringAltButtonsBase):
  pass


class TestHyundaiCanfdLKASteeringEV(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4)}  # LKAS, CAM_0x2A4
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


class TestHyundaiCanfdLKASteeringHybrid(TestHyundaiCanfdLKASteeringEV):
  # KOVA kova_k8prep_1204: the K8 hybrid (KIA_K8_HEV_1ST_GEN, LKA steering) runs every LKA steering test with the param its
  # CarParams gives (LKA steering | HYBRID_GAS = 18): the gas pedal comes from ACCELERATOR_ALT (0x105).
  # KOVA: K8 하이브리드(LKA 조향)는 CarParams가 주는 param 18(LKA | HYBRID_GAS)로 LKA 조향 시험을 다 돈다 — 가속 페달은 0x105.
  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.HYBRID_GAS
  GAS_MSG = ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL")

  def test_gas_only_from_accelerator_alt(self):
    # the EV (0x35) and ICE (0x100) pedal frames do not count with HYBRID_GAS
    self._rx(self._user_gas_msg(0))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    for name, signal in (("ACCELERATOR", "ACCELERATOR_PEDAL"), ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED")):
      self._rx(self.packer.make_can_msg_safety(name, self.PT_BUS, {signal: 1}))
      self.assertFalse(self.safety.get_gas_pressed_prev(), name)
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self.safety.get_gas_pressed_prev())


# TODO: Handle ICE and HEV configurations once we see cars that use the new messages
class TestHyundaiCanfdLKASteeringAltEV(TestHyundaiCanfdBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x110, 0x362)}  # LKAS_ALT, CAM_0x362
  FWD_BLACKLISTED_ADDRS = {2: [0x110, 0x362]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS_ALT"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


class TestHyundaiCanfdLKASteeringLongEV(HyundaiLongitudinalBase, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x51, 0], [0x730, 1], [0x12a, 1], [0x160, 1],
             [0x1e0, 1], [0x1a0, 1], [0x1ea, 1], [0x200, 1], [0x345, 1], [0x1da, 1]]

  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4), 1: (0x1a0,)}  # LKAS, CAM_0x2A4, SCC_CONTROL

  DISABLED_ECU_UDS_MSG = (0x730, 1)
  DISABLED_ECU_ACTUATION_MSG = (0x1a0, 1)

  STEER_MSG = "LFA"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  STEER_BUS = 1

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 1, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))


class TestHyundaiCanfdAngleSteering(HyundaiButtonBase, HyundaiAlwaysOnLateralBase, common.AngleSteeringSafetyTest, common.CarSafetyTest):

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING

  TX_MSGS = [[0xCB, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0xCB,), 2: (0xEA,)}
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0xCB]}

  PT_BUS = 0
  SCC_BUS = 2
  BUTTONS_TX_BUS = 2
  STANDSTILL_THRESHOLD = 12
  LFA_BUTTON = True

  STEER_ANGLE_MAX = 175.0
  DEG_TO_CAN = 10.0
  LATERAL_FREQUENCY = 100
  # speeds where the vehicle model jerk step stays inside the 10 degree measured error
  VM_TEST_SPEEDS = (5.0, 8.0, 12.0, 20.0, 30.0, 40.0)

  def setUp(self):
    self.angle_counter = 0
    self.angle_frame = 0
    self.VM = VehicleModel(CarInterface.get_non_essential_params("HYUNDAI_IONIQ_9"))
    super().setUp()
    self.stock_lfa = {
      "ADAS_ActvACILvl2Sta": 1,
      "FCA_ESA_ActvSta": 0,
      "BYTE7_RESERVED": 0,
      "FCA_ESA_TqBstGainVal": 0,
      **{f"BYTE{index}": 0 for index in range(9, 24)},
    }
    self._rx(self._stock_angle_msg())
    self.stock_mdps = {
      "COUNTER": 0,
      "MDPS_LkaToiActvSta": 1,
      "MDPS_LkaToiUnblSta": 0,
      "MDPS_EstStrAnglVal": 0,
      "MDPS_StrTqSnsrVal": 0,
      "MDPS_ADASAciActvSta_Lv2": 1,
      "MDPS_ADAS_AciFltSig_Lv2": 0,
    }
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, self.stock_mdps))

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True, state=None, gain=None, counter=None, reserved=None):
    if increment_timer:
      self.safety.set_timer(self.angle_frame * int(1e6 / self.LATERAL_FREQUENCY))
      self.angle_frame += 1
    if counter is None:
      self.angle_counter = (self.angle_counter + 1) & 0xFF
      counter = self.angle_counter
    values = self.stock_lfa | {
      "COUNTER": counter,
      "ADAS_ActvACISta": 0,
      "ADAS_ActvACILvl2Sta": (2 if enabled else 1) if state is None else state,
      "ADAS_StrAnglReqVal": angle,
      "ADAS_ACIAnglTqRedcGainVal": (1.0 if enabled else 0.0) if gain is None else gain,
    }
    if reserved is not None:
      values["BYTE7_RESERVED"] = reserved
    return self.packer.make_can_msg_safety("LFA_ALT", 0, values)

  def _angle_meas_msg(self, angle, **kwargs):
    values = {"MDPS_EstStrAnglVal": angle, "MDPS_StrTqSnsrVal": 0}
    values.update(kwargs)
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _stock_angle_msg(self):
    return self.packer.make_can_msg_safety("LFA_ALT", self.SCC_BUS, self.stock_lfa)

  def _camera_mdps_msg(self, state, values=None, template=None):
    stock_mdps = self.stock_mdps if template is None else template
    camera_values = stock_mdps | {
      "MDPS_LkaToiActvSta": 0,
      "MDPS_LkaToiUnblSta": 1,
      "MDPS_ADASAciActvSta_Lv2": state,
      "MDPS_ADAS_AciFltSig_Lv2": 4 if stock_mdps["MDPS_ADAS_AciFltSig_Lv2"] == 0
                                      else stock_mdps["MDPS_ADAS_AciFltSig_Lv2"],
    }
    if values is not None:
      camera_values.update(values)
    return self.packer.make_can_msg_safety("MDPS", 2, camera_values)

  def _speed_msg(self, speed, wheels=("FL", "FR", "RL", "RR")):
    values = {f"WHL_Spd{pos}Val": speed * 3.6 for pos in wheels}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _set_vm_speed(self, speed):
    # safety fudges the speed by -1 m/s; return the speed it uses, after wheel speed and sample rounding
    kph = round((speed + 1.0) * 3.6 / 0.03125) * 0.03125
    self._reset_speed_measurement(kph / 3.6)
    return max(common.round_speed(kph / 3.6) - 1.0, 1.0)

  def _vehicle_moving_msg(self, speed):
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS,
                                           {"DriverBraking": brake})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ACCELERATOR", self.PT_BUS,
                                           {"ACCELERATOR_PEDAL": gas})

  def _pcm_status_msg(self, enable):
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS,
                                           {"ACCMode": 1 if enable else 0})

  def _button_msg(self, buttons, main_button=0, bus=None, lfa_button=0):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", self.PT_BUS, {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
      "LDA_BTN": lfa_button,
    })

  def _moving_msg(self, moving):
    return self._vehicle_moving_msg(self.STANDSTILL_THRESHOLD + 1 if moving else 0)

  def _stale_counter_msg(self):
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, {"COUNTER": 0})

  def _after_safety_reset(self):
    self._rx(self._stock_angle_msg())
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, self.stock_mdps))

  def _lateral_cmd_allowed(self):
    self._reset_angle_measurement(0)
    self._set_prev_desired_angle(0)
    return self._tx(self._angle_cmd_msg(0, True))

  def test_always_on_lateral_mdps_fault(self):
    self._always_on()
    self._engage_without_cruise()
    self.assertTrue(self._lateral_cmd_allowed())
    # an MDPS fault blocks active control without cruise, inactive frames still pass
    self._rx(self._angle_meas_msg(0, MDPS_LkaFailSta=1))
    self.assertTrue(self.safety.get_lateral_engaged())
    self._set_prev_desired_angle(0)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    # an invalid angle too
    self._rx(self._angle_meas_msg(0x7FFF / 10.0))
    self._set_prev_desired_angle(0)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
    # the fault clears with the next good frame
    self.assertTrue(self._lateral_cmd_allowed())

  def test_always_on_lateral_mdps_fault_with_controls_allowed(self):
    # with controls_allowed the stock behavior is unchanged: the fault drops controls_allowed
    self._always_on()
    self._cruise_engage()
    self._rx(self._angle_meas_msg(0, MDPS_LkaFailSta=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_button_sends(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for button in range(8):
        self.assertFalse(self._tx(self._button_msg(button)))

  def test_angle_reserved_and_state_fields(self):
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True, gain=0.996)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True, gain=0.004)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, gain=0.0)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, gain=1.004)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, state=3)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, reserved=1)))

  def test_stock_fca_payload_must_be_preserved(self):
    self.stock_lfa |= {"FCA_ESA_ActvSta": 1, "FCA_ESA_TqBstGainVal": 0.4, "BYTE9": 0x5A}
    self.assertTrue(self._rx(self._stock_angle_msg()))
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    self.stock_lfa["BYTE9"] = 0
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

  def test_bad_angle_crc_rejected(self):
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    msg = self._angle_cmd_msg(0, True)
    dat = bytearray(msg.data)
    dat[0] ^= 1
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(msg.addr, msg.bus, bytes(dat))))

  def test_angle_counter_jump_rejected_then_resynchronized(self):
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True, counter=10)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True, counter=12)))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True, counter=13)))

  def test_rejected_protocol_frame_does_not_advance_rate_state(self):
    # at 25 m/s the vehicle model allows one 0.3 degree step per frame
    speed = self._set_vm_speed(25.0)
    step = int(get_max_angle_delta_vm(speed, self.VM, HyundaiCanFDAngleParams) * self.DEG_TO_CAN + 1) / self.DEG_TO_CAN
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self.assertFalse(self._tx(self._angle_cmd_msg(step, True, reserved=1)))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._angle_cmd_msg(2 * step, True)))

  def test_angle_measured_error(self):
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(10.0)
    self.assertTrue(self._tx(self._angle_cmd_msg(10.0, True)))
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(10.1)
    self.assertFalse(self._tx(self._angle_cmd_msg(10.1, True)))

  # 79f-85 rlog 38665.2 to 38675.0 (every 0.1 to 0.4 s): seconds, measured angle, driver torque, request, km/h.
  # The driver turned the wheel 20 degrees past the request and past the lateral accel limit; panda blocked the
  # commands, which sat 8 degrees off the measured angle, for 3.9 s and the MDPS faulted.
  DRIVER_PAST_LIMIT_TRACE = (
    (0.0, -34.4, -615, -34.4, 58.1), (0.4, -35.8, -728, -35.1, 58.1), (0.8, -38.1, -807, -35.9, 58.2),
    (1.2, -41.0, -799, -38.6, 58.4), (1.6, -42.0, -858, -42.1, 58.5), (1.9, -48.0, -869, -43.0, 58.4),
    (2.2, -46.0, -753, -42.7, 58.5), (2.6, -47.2, -857, -46.7, 58.6), (3.0, -50.5, -923, -47.9, 58.3),
    (3.3, -53.3, -920, -48.6, 57.8), (3.6, -56.6, -913, -49.7, 57.0), (3.9, -59.7, -891, -51.0, 56.2),
    (4.2, -65.4, -915, -52.8, 55.1), (4.5, -65.8, -819, -54.2, 54.3), (4.8, -73.4, -691, -56.6, 53.1),
    (4.94, -78.3, -706, -57.5, 52.6), (5.2, -73.6, -571, -58.7, 52.1), (5.6, -66.6, -558, -60.5, 51.2),
    (6.0, -67.0, -624, -62.8, 50.1), (6.4, -67.0, -664, -64.0, 49.7), (6.7, -72.8, -610, -65.4, 49.0),
    (7.1, -70.1, -511, -66.7, 48.5), (7.5, -69.0, -455, -68.2, 48.0), (7.8, -67.1, -613, -68.3, 47.9),
    (8.2, -64.5, -653, -68.1, 47.5), (8.6, -64.8, -595, -68.7, 47.5), (9.0, -65.6, -668, -69.9, 47.3),
    (9.4, -63.1, -241, -69.8, 47.4), (9.8, -67.0, -790, -69.1, 47.7),
  )

  def test_controller_commands_pass_with_driver_past_lateral_accel_limit(self):
    controller, CS, CC = hyundai_car_tests.TestHyundaiCanFDAngleCommand._angle_controller(58.1 / 3.6)
    trace = np.array(self.DRIVER_PAST_LIMIT_TRACE)
    self._reset_speed_measurement(58.1 / 3.6)
    self._reset_angle_measurement(-34.4)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(-34.4)
    blocked = []
    for frame in range(int(trace[-1, 0] * 100) + 100):
      t = max(frame - 100, 0) / 100
      measured, torque, request, kph = (float(np.interp(t, trace[:, 0], trace[:, i])) for i in range(1, 5))
      if frame < 100:
        torque = 0.0  # engage first
      self.safety.set_timer(frame * 10000)
      self._rx(self._speed_msg(kph / 3.6))
      self._rx(self._angle_meas_msg(measured, MDPS_StrTqSnsrVal=torque))
      CS.out.vEgo = CS.out.vEgoRaw = kph / 3.6
      CS.out.steeringAngleDeg = round(measured, 1)
      CS.out.steeringTorque = torque
      CS.out.steeringPressed = abs(torque) > 250
      CC.actuators.steeringAngleDeg = request
      _, msgs = controller.update(CC.as_reader(), CS, 0)
      lfa = next(dat for address, dat, _ in msgs if address == 0xCB)
      if not self._tx(libsafety_py.make_CANPacket(0xCB, 0, lfa)):
        blocked.append(round(t, 2))
    self.assertEqual(blocked, [])

  def test_driver_torque_does_not_block_active_angle(self):
    # the controller lowers the MDPS torque ceiling instead of releasing; panda has no driver torque check
    for torque in (251, 600, -251, -600):
      self._reset_angle_measurement(0)
      self._rx(self._angle_meas_msg(0, MDPS_StrTqSnsrVal=torque))
      self.safety.set_controls_allowed(True)
      self._set_prev_desired_angle(0)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))

  def test_camera_mdps_mirror_contract(self):
    self._reset_angle_measurement(0)
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, self.stock_mdps))
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    self.assertTrue(self._tx(self._camera_mdps_msg(1, {"COUNTER": 10})))
    self.assertFalse(self._tx(self._camera_mdps_msg(2, {"COUNTER": 11})))

    self.stock_lfa["ADAS_ActvACILvl2Sta"] = 2
    self.assertTrue(self._rx(self._stock_angle_msg()))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.assertTrue(self._tx(self._camera_mdps_msg(2, {"COUNTER": 12})))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_camera_mdps_mirror_rejects_non_contract_changes(self):
    for values in ({"MDPS_PaStrAnglVal": 1.0}, {"MDPS_LkaToiActvSta": 1},
                   {"MDPS_ADASAciActvSta_Lv2": 2}, {"MDPS_ADAS_AciFltSig_Lv2": 0}):
      self._reset_safety_hooks()
      self._rx(self._stock_angle_msg())
      self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, self.stock_mdps))
      self.safety.set_controls_allowed(True)
      self._set_prev_desired_angle(0)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True, counter=1)))
      self.assertFalse(self._tx(self._camera_mdps_msg(1, values)))

  def test_camera_mdps_mirror_preserves_real_fault(self):
    self._reset_safety_hooks()
    self.stock_mdps |= {"MDPS_ADAS_AciFltSig_Lv2": 1, "MDPS_ADASAciActvSta_Lv2": 3}
    self.stock_lfa["ADAS_ActvACILvl2Sta"] = 2
    self._rx(self._stock_angle_msg())
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, self.stock_mdps))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False, counter=1)))
    self.assertTrue(self._tx(self._camera_mdps_msg(3, {"COUNTER": 10})))
    self.assertFalse(self._tx(self._camera_mdps_msg(2, {"COUNTER": 11})))
    self.assertFalse(self._tx(self._camera_mdps_msg(3, {"COUNTER": 12, "MDPS_ADAS_AciFltSig_Lv2": 4})))

  # *** KOVA kova_mdpsrel_1130: a short MDPS external-only fault (Lv2 = 2) that began while openpilot steered ***

  def _rx_stock_mdps(self, counter, **values):
    self.stock_mdps |= {"COUNTER": counter, **values}
    return self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, self.stock_mdps))

  def _tx_camera_mdps_fault(self, t_us, counter, fault):
    self.safety.set_timer(t_us)
    return self._tx(self._camera_mdps_msg(1, {"COUNTER": counter, "MDPS_ADAS_AciFltSig_Lv2": fault}))

  def _steer_active(self):
    self._rx(self._stock_angle_msg())
    self._reset_angle_measurement(0)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(0)
    return self._tx(self._angle_cmd_msg(0, True))

  def test_camera_mdps_mirror_hides_short_external_fault(self):
    # 7ba segment 2: the MDPS reported 2 while openpilot steered and the camera showed the ADAS check message.
    # The mirror may carry the no-fault value 4 for the first 0.5 s of the fault, and 2 at any time.
    self._reset_safety_hooks()
    self.assertTrue(self._steer_active())
    t0 = 10_000_000
    self.safety.set_timer(t0)
    # the frame before the fault is the same apart from the fault, so the one frame lag allowance is checked too
    self._rx_stock_mdps(0, MDPS_ADAS_AciFltSig_Lv2=0)
    self._rx_stock_mdps(1, MDPS_ADAS_AciFltSig_Lv2=2)
    self.assertTrue(self._tx_camera_mdps_fault(t0, 10, 4))
    self.assertTrue(self._tx_camera_mdps_fault(t0 + 1000, 11, 2))
    self.assertFalse(self._tx_camera_mdps_fault(t0 + 1000, 12, 6))
    # the fault goes on: the window still starts at its first frame
    self.safety.set_timer(t0 + 400_000)
    self._rx_stock_mdps(2)
    self.assertTrue(self._tx_camera_mdps_fault(t0 + 499_999, 13, 4))
    self.assertFalse(self._tx_camera_mdps_fault(t0 + 500_000, 14, 4))
    self.assertTrue(self._tx_camera_mdps_fault(t0 + 500_001, 15, 2))
    # other values are never hidden
    for counter, fault in enumerate((0, 1, 3, 5, 6, 7), start=16):
      self.assertFalse(self._tx_camera_mdps_fault(t0 + 1000, counter, fault))

  def test_camera_mdps_mirror_shows_external_fault_without_steering(self):
    # a fault that begins while openpilot does not steer reaches the camera unchanged
    self._reset_safety_hooks()
    self.assertTrue(self._steer_active())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    t0 = 10_000_000
    self.safety.set_timer(t0)
    self._rx_stock_mdps(1, MDPS_ADAS_AciFltSig_Lv2=2)
    self.assertFalse(self._tx_camera_mdps_fault(t0, 10, 4))
    self.assertTrue(self._tx_camera_mdps_fault(t0, 11, 2))

  def test_camera_mdps_mirror_external_fault_episode(self):
    # the first fault began while steering; openpilot then lets go, the fault clears and comes back: not hidden
    self._reset_safety_hooks()
    self.assertTrue(self._steer_active())
    t0 = 10_000_000
    self.safety.set_timer(t0)
    self._rx_stock_mdps(1, MDPS_ADAS_AciFltSig_Lv2=2)
    self.assertTrue(self._tx_camera_mdps_fault(t0, 10, 4))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.safety.set_timer(t0 + 120_000)
    self._rx_stock_mdps(2, MDPS_ADAS_AciFltSig_Lv2=0)
    self.assertTrue(self._tx_camera_mdps_fault(t0 + 120_000, 11, 4))
    self.safety.set_timer(t0 + 200_000)
    # (another angle, so the one frame lag allowance for the cleared frame does not apply)
    self._rx_stock_mdps(3, MDPS_ADAS_AciFltSig_Lv2=2, MDPS_EstStrAnglVal=1.0)
    self.assertFalse(self._tx_camera_mdps_fault(t0 + 200_000, 12, 4))
    self.assertTrue(self._tx_camera_mdps_fault(t0 + 200_000, 13, 2))
    # a fault with the MDPS fault bit too (3) is never hidden, also right after steering
    self.assertTrue(self._steer_active())
    self.safety.set_timer(t0 + 300_000)
    self._rx_stock_mdps(4, MDPS_ADAS_AciFltSig_Lv2=3)
    self.assertFalse(self._tx_camera_mdps_fault(t0 + 300_000, 14, 4))
    self.assertTrue(self._tx_camera_mdps_fault(t0 + 300_000, 15, 3))

  def test_camera_mdps_mirror_accepts_one_frame_lag_only(self):
    self._reset_safety_hooks()
    previous = self.stock_mdps | {"COUNTER": 10, "MDPS_EstStrAnglVal": 1.0}
    current = self.stock_mdps | {"COUNTER": 11, "MDPS_EstStrAnglVal": 2.0}
    self._rx(self._stock_angle_msg())
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, previous))
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, current))
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(2.0)
    self.assertTrue(self._tx(self._angle_cmd_msg(2.0, True, counter=1)))
    self.assertTrue(self._tx(self._camera_mdps_msg(1, {"COUNTER": 20}, previous)))

    newest = self.stock_mdps | {"COUNTER": 12, "MDPS_EstStrAnglVal": 3.0}
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, newest))
    self.assertFalse(self._tx(self._camera_mdps_msg(1, {"COUNTER": 21}, previous)))
    self.assertTrue(self._tx(self._camera_mdps_msg(1, {"COUNTER": 22}, newest)))

  def test_active_angle_allowed_at_high_measured_angle(self):
    for sign in (1, -1):
      for measured, desired in ((60.0, 59.0), (65.0, 60.0), (120.0, 125.0), (175.0, 170.0), (175.0, 175.0)):
        self._reset_angle_measurement(sign * measured)
        self.safety.set_controls_allowed(True)
        self._set_prev_desired_angle(sign * desired)
        self.assertTrue(self._tx(self._angle_cmd_msg(sign * desired, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(sign * measured, False)))

  def test_active_angle_absolute_limit(self):
    # at low speed the vehicle model allows more than 175 degrees; the absolute limit still holds
    for sign in (1, -1):
      self._reset_angle_measurement(sign * 175.0)
      self.safety.set_controls_allowed(True)
      self._set_prev_desired_angle(sign * 175.0)
      self.assertTrue(self._tx(self._angle_cmd_msg(sign * 175.0, True)))
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * 175.1, True)))

  def test_angle_cmd_when_enabled(self):
    # the speed table is replaced by the vehicle model limits, see test_lateral_accel_limit and test_lateral_jerk_limit
    pass

  def test_carcontroller_frames_pass_safety(self):
    # 0xCB frames from the real controller: speeds 0~35 m/s, requests up to 300 degrees, driver torque up to 800,
    # and a driver turning past 175 + 8 degrees. The wheel follows the sent angle with a lag.
    fingerprint = hyundai_car_tests.TestHyundaiFingerprint._ioniq9_fingerprint()
    car_fw = hyundai_car_tests.TestHyundaiFingerprint._ioniq9_fw()
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, car_fw, False, False, False)
    frames = 900
    t = np.arange(frames) * 0.01
    for speed in (0.0, 3.0, 8.0, 15.0, 25.0, 35.0):
      self._reset_safety_hooks()
      self._after_safety_reset()
      self.angle_frame = 0
      self.safety.set_controls_allowed(True)
      self._reset_speed_measurement(speed)
      controller = CarController(DBC[CP.carFingerprint], CP)
      out = CarState()
      out.vEgo = speed
      out.vEgoRaw = speed
      out.cruiseState.enabled = True
      CS = hyundai_car_tests.SimpleNamespace(out=out, lfa_alt=self.stock_lfa, mdps=self.stock_mdps, is_metric=True)
      CC = CarControl()
      CC.enabled = True
      CC.latActive = True
      measured = 0.0
      blocked = []
      active_frames = 0
      max_sent = 0.0
      for i in range(frames):
        request = 300.0 * np.sin(2 * np.pi * t[i] / 9.0)
        torque = float(np.interp(t[i], [0, 2, 2.5, 4, 4.5, 6, 6.5, 9], [0, 0, 225, 225, 800, 800, -800, -800]))
        driver_past_limit = 5.0 <= t[i] < 5.5 and speed < 5.0
        CS.out.steeringTorque = torque
        CS.out.steeringPressed = abs(torque) > 250
        CS.out.steeringAngleDeg = float(measured)
        CC.actuators.steeringAngleDeg = float(request)
        _, msgs = controller.update(CC.as_reader(), CS, 0)
        address, dat, _ = next(msg for msg in msgs if msg[0] == 0xCB)
        self.safety.set_timer(self.angle_frame * int(1e6 / self.LATERAL_FREQUENCY))
        self.angle_frame += 1
        if not self._tx(libsafety_py.make_CANPacket(address, 0, bytes(dat))):
          blocked.append((speed, i))
        active_frames += (dat[3] >> 4) == 2
        # the wheel follows the sent angle; a driver can turn it past the command limit
        sent = controller.apply_angle_last
        max_sent = max(max_sent, abs(sent))
        measured = 190.0 * np.sign(request) if driver_past_limit else measured + 0.2 * (sent - measured)
        self._rx(self._angle_meas_msg(round(measured, 1), MDPS_StrTqSnsrVal=torque))
      self.assertEqual(blocked, [], speed)
      self.assertGreater(active_frames, frames * 0.8, speed)
      if speed < 5.0:
        self.assertEqual(max_sent, 175.0)

  def test_lateral_accel_limit(self):
    for speed in self.VM_TEST_SPEEDS:
      vm_speed = self._set_vm_speed(speed)
      max_angle_can = int(get_max_angle_vm(vm_speed, self.VM, HyundaiCanFDAngleParams) * self.DEG_TO_CAN + 1)
      limit_can = min(max_angle_can, int(self.STEER_ANGLE_MAX * self.DEG_TO_CAN))
      for sign in (1, -1):
        for angle_can, should_tx in ((limit_can, True), (limit_can + 1, False)):
          angle = sign * angle_can / self.DEG_TO_CAN
          self._reset_angle_measurement(angle)
          self.safety.set_controls_allowed(True)
          self._set_prev_desired_angle(angle)
          self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(angle, True)), (speed, angle))

  def test_lateral_jerk_limit(self):
    for speed in self.VM_TEST_SPEEDS:
      vm_speed = self._set_vm_speed(speed)
      delta_can = int(get_max_angle_delta_vm(vm_speed, self.VM, HyundaiCanFDAngleParams) * self.DEG_TO_CAN + 1)
      self.assertLess(delta_can, 100)
      # start inside the lateral accel limit
      start_max = min(30.0, round(get_max_angle_vm(vm_speed, self.VM, HyundaiCanFDAngleParams) / 2.0))
      for start in (0.0, start_max, -start_max):
        for sign in (1, -1):
          for step_can, should_tx in ((delta_can, True), (delta_can + 1, False)):
            self._reset_angle_measurement(start)
            self.safety.set_controls_allowed(True)
            self._set_prev_desired_angle(start)
            angle = start + sign * step_can / self.DEG_TO_CAN
            self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(angle, True)), (speed, start, angle))

  def test_inactive_high_angle_clamps_to_command_limit(self):
    for measured, commanded in ((300.0, self.STEER_ANGLE_MAX), (-300.0, -self.STEER_ANGLE_MAX)):
      self._reset_angle_measurement(measured)
      self.safety.set_controls_allowed(False)
      self.assertTrue(self._tx(self._angle_cmd_msg(commanded, False)))

  def test_angle_cmd_when_disabled(self):
    # Inactive frames must track the measured angle exactly. Active frames are
    # additionally constrained to a 10 degree envelope around the measurement.
    for controls_allowed in (True, False):
      for angle_meas in range(-90, 91, 10):
        self._reset_angle_measurement(angle_meas)
        for angle_cmd in range(-90, 91, 10):
          self.safety.set_controls_allowed(controls_allowed)
          self._set_prev_desired_angle(angle_cmd)
          self.assertEqual(angle_cmd == angle_meas,
                           self._tx(self._angle_cmd_msg(angle_cmd, False)))

          self.safety.set_controls_allowed(controls_allowed)
          self._set_prev_desired_angle(angle_cmd)
          should_tx = controls_allowed and abs(angle_cmd - angle_meas) <= 10
          self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(angle_cmd, True)))

  def test_mdps_invalid_and_fault_clear_controls(self):
    for values in ({"MDPS_EstStrAnglVal": 3276.6}, {"MDPS_LkaFailSta": 1},
                   {"MDPS_ADAS_AciFltSig": 1}, {"MDPS_ADAS_AciFltSig_Lv2": 1}):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      self._rx(self._angle_meas_msg(0, **values))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_mdps_lv2_fault_semantics(self):
    # 2 is an external ADAS-source fault, not an MDPS measurement or actuator
    # fault. MDPS-internal faults and temporarily-unavailable states remain
    # immediate disengagement conditions.
    for status in range(8):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      self._rx(self._angle_meas_msg(0, MDPS_ADAS_AciFltSig_Lv2=status))
      self.assertEqual(status in (0, 2), self.safety.get_controls_allowed(), status)

  # *** CCNC_0x161: the host copy's cluster bits in the stock camera cluster frame (kova_txfix_1202) ***
  # panda keeps the newest valid host copy (safety_tx_kept, it never goes out itself) and puts its cluster fields into every
  # stock camera frame it forwards to the cluster while the copy is less than 150 ms old (safety_fwd_replace), with the stock
  # counter and the checksum redone; without control authority only the display bits, rechecked on that stock frame.

  CCNC_PERIOD_US = 50000  # stock frame every 50 ms
  CCNC_HOST_DELAY_US = 20000
  CCNC_HOST_MAX_AGE_US = 150000
  # the cluster fields the host draws (hyundaicanfd.py create_ccnc_hands_on_cleared, hyundai_canfd.h HYUNDAI_CANFD_CCNC_HOST_BITS)
  # kova_lcdisplay_1205: + the lane change arrows and the target lane (janpoo 12/05 15:52 '1. B')
  CCNC_HOST_SIGNALS = ("LANELINE_LEFT", "LANELINE_RIGHT", "LANELINE_CURVATURE", "ALERTS_2", "SOUNDS_2", "SETSPEED_HUD",
                       "DISTANCE_LEAD", "DISTANCE_CAR", "DISTANCE_SPACING", "DISTANCE", "SETSPEED_SPEED", "SETSPEED", "HDA_ICON",
                       "NAV_ICON", "LFA_ICON", "LCA_LEFT_ICON", "LCA_RIGHT_ICON", "LKA_ICON", "LCA_LEFT_ARROW", "LCA_RIGHT_ARROW",
                       "LANE_LEFT", "LANE_RIGHT")
  CCNC_ENGAGED = {"SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "LFA_ICON": 2, "ALERTS_2": 0, "SOUNDS_2": 0,
                  "SETSPEED_SPEED": 80}

  CCNC_STOCK_OFF = {"SETSPEED": 0, "SETSPEED_HUD": 0, "DISTANCE_CAR": 0, "DISTANCE": 0, "SETSPEED_SPEED": 255, "LFA_ICON": 0,
                    "LKA_ICON": 3, "ALERTS_2": 1, "SOUNDS_2": 2, "FCA_ICON": 1, "HDA_ICON": 1}
  CCNC_GRAY = {"SETSPEED": 1, "SETSPEED_HUD": 1, "DISTANCE_CAR": 1, "DISTANCE": 4, "SETSPEED_SPEED": 40, "LFA_ICON": 1}
  CCNC_DISPLAY_SIGNALS = ("CHECKSUM", "SETSPEED", "SETSPEED_HUD", "DISTANCE_CAR", "DISTANCE", "SETSPEED_SPEED", "LFA_ICON",
                          "NAV_ICON")
  # panda reads the stock CCNC_0x161 frame (the reference for copies without control) only with openpilot longitudinal
  CCNC_DISPLAY_WITHOUT_CONTROL = False

  def _ccnc_display_mode(self):
    if not self.CCNC_DISPLAY_WITHOUT_CONTROL:
      self.skipTest("no cluster copy without control in this mode")

  def _ccnc_values(self, counter, **values):
    return {**self.CCNC_STOCK_OFF, "COUNTER": counter, **values}

  def _ccnc_stock_msg(self, counter, bus=2, **values):
    return self.packer.make_can_msg_safety("CCNC_0x161", bus, self._ccnc_values(counter, **values))

  def _ccnc_frame(self, t_us, counter, bus=2, **stock_values):
    """A stock camera frame like panda (fdcan.h): the forwarding decision, the RX hook, then the forwarded copy with the bits
    the safety mode puts in (safety_fwd_replace). Returns (bytes the cluster gets, stock bytes, replaced)."""
    self.safety.set_timer(t_us)
    msg = self._ccnc_stock_msg(counter, bus, **stock_values)
    self.assertEqual(self.safety.safety_fwd_hook(bus, 0x161), 0 if bus == 2 else 2)
    self._rx(msg)
    stock = bytes(msg[0].data[0:32])
    out = libsafety_py.make_CANPacket(0x161, bus, stock)
    replaced = self.safety.safety_fwd_replace(msg, out)
    dat = bytes(out[0].data[0:32])
    if replaced:
      self.assertEqual(dat[2], stock[2])  # the stock counter
    else:
      self.assertEqual(dat, stock)
    return dat, stock, replaced

  def _ccnc_keep(self, t_us, msg):
    """A host copy like the firmware: the TX hook, then safety_tx_kept (an accepted copy is always kept, never sent)."""
    self.safety.set_timer(t_us)
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
      self.assertTrue(self.safety.safety_fwd_replace_source(msg))
    return accepted

  def _ccnc_display_cycles(self, start_frame, frames, copy_counter_offset=0, stock_bus=2, copy=True, **copy_values):
    """Per stock frame: (the cluster got other bytes than the stock frame, the host copy of that frame accepted). The copy is
    the stock frame with copy_values changed; panda uses it from the next stock frame on."""
    out = []
    for frame in range(start_frame, start_frame + frames):
      t = frame * self.CCNC_PERIOD_US
      dat, stock, _ = self._ccnc_frame(t, frame & 0xFF, stock_bus)
      sent = None
      if copy:
        msg = self._ccnc_stock_msg((frame + copy_counter_offset) & 0xFF, 0, **copy_values)
        sent = self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, msg)
      out.append((dat != stock, sent))
    return out

  def _ccnc_cycles(self, start_frame, frames, copy=True):
    # the engaged copy (needs control)
    return self._ccnc_display_cycles(start_frame, frames, copy=copy, **self.CCNC_ENGAGED)

  def test_ccnc_copy_bits_in_stock_frames_while_steering(self):
    self.safety.set_controls_allowed(True)
    cycles = self._ccnc_cycles(1, 30)
    # the first stock frame goes out before any copy; from then on every stock frame carries the newest copy (no stock frame
    # is held back any more, so none is lost and no counter is sent twice)
    self.assertEqual(cycles, [(False, True)] + [(True, True)] * 29)

  def test_ccnc_copy_never_goes_out_itself(self):
    # an accepted copy is always kept (_ccnc_keep), also without a stock frame in between; the newest one is used
    self.safety.set_controls_allowed(True)
    for frame in range(1, 6):
      self.assertTrue(self._ccnc_keep(frame * 10000, self._ccnc_stock_msg(frame, 0, **self.CCNC_ENGAGED)))
    newest = {**self.CCNC_ENGAGED, "SETSPEED_SPEED": 90}
    self.assertTrue(self._ccnc_keep(60000, self._ccnc_stock_msg(6, 0, **newest)))
    dat, _, replaced = self._ccnc_frame(70000, 7)
    self.assertTrue(replaced)
    self.assertEqual(dat, bytes(self._ccnc_stock_msg(7, 2, **newest)[0].data[0:32]))

  def test_ccnc_stock_when_not_steering(self):
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._ccnc_cycles(1, 20), [(False, False)] * 20)
    # stock is forwarded with no host copy at all
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._ccnc_cycles(21, 20, copy=False), [(False, None)] * 20)

  def test_ccnc_stock_after_disengage(self):
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._ccnc_cycles(1, 5)[1:], [(True, True)] * 4)
    self.safety.set_controls_allowed(False)
    # the kept engaged copy is not used without control: stock at once, and the engaged copies are refused
    self.assertEqual(self._ccnc_cycles(6, 10), [(False, False)] * 10)

  def test_ccnc_copy_with_always_on_lateral(self):
    self._always_on()
    self._engage_without_cruise()
    self.assertEqual(self._ccnc_cycles(1, 5)[1:], [(True, True)] * 4)
    # braking keeps always-on lateral, and with it the copy
    self._rx(self._user_brake_msg(True))
    self.assertEqual(self._ccnc_cycles(6, 3), [(True, True)] * 3)
    # without lateral control (standstill) stock goes out again
    self._rx(self._moving_msg(False))
    self.assertEqual(self._ccnc_cycles(9, 3), [(False, False)] * 3)

  def test_ccnc_stale_copy_forwards_stock(self):
    for gap, replaced in ((self.CCNC_HOST_MAX_AGE_US - 1, True), (self.CCNC_HOST_MAX_AGE_US, False),
                          (self.CCNC_HOST_MAX_AGE_US + 50000, False)):
      self._reset_safety_hooks()
      self._after_safety_reset()
      self.safety.set_controls_allowed(True)
      self._ccnc_cycles(1, 3)
      last_copy = 3 * self.CCNC_PERIOD_US + self.CCNC_HOST_DELAY_US
      self.assertEqual(self._ccnc_frame(last_copy + gap, 4)[2], replaced, gap)

  def test_ccnc_bad_checksum_copy_forwards_stock(self):
    self.safety.set_controls_allowed(True)
    self._ccnc_cycles(1, 3)
    t = 4 * self.CCNC_PERIOD_US
    self.assertTrue(self._ccnc_frame(t, 4)[2])
    msg = self._ccnc_stock_msg(4, 0, **self.CCNC_ENGAGED)
    dat = bytearray(msg[0].data[0:32])
    dat[0] ^= 1
    self.assertFalse(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, libsafety_py.make_CANPacket(0x161, 0, bytes(dat))))
    # a refused copy also ends the kept one: stock until a valid copy arrives
    self.assertEqual(self._ccnc_cycles(5, 5, copy=False), [(False, None)] * 5)
    self.assertEqual(self._ccnc_cycles(10, 3), [(False, True), (True, True), (True, True)])

  def test_ccnc_late_copy_still_used(self):
    # a stock frame whose copy is late carries the last copy (less than 150 ms old) with its own counter, and the late copy is
    # still kept for the next ones (before: that stock frame went out as it was and the late copy was refused, rlog 000007c8)
    self.safety.set_controls_allowed(True)
    self._ccnc_cycles(1, 3)
    t = 4 * self.CCNC_PERIOD_US
    self.assertTrue(self._ccnc_frame(t, 4)[2])
    self.assertTrue(self._ccnc_frame(t + self.CCNC_PERIOD_US, 5)[2])
    self.assertTrue(self._ccnc_keep(t + self.CCNC_PERIOD_US + 5000, self._ccnc_stock_msg(4, 0, **self.CCNC_ENGAGED)))
    self.assertEqual(self._ccnc_cycles(6, 3), [(True, True)] * 3)

  def test_ccnc_other_buses_and_frames_unchanged(self):
    self.safety.set_controls_allowed(True)
    self._ccnc_cycles(1, 3)
    self.safety.set_timer(4 * self.CCNC_PERIOD_US)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x161), 2)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x162), 0)
    dat = bytes(range(32))
    for addr, bus in ((0x161, 0), (0x161, 1), (0x162, 2), (0x1E0, 2)):
      msg = libsafety_py.make_CANPacket(addr, bus, dat)
      out = libsafety_py.make_CANPacket(addr, bus, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), (hex(addr), bus))
      self.assertEqual(bytes(out[0].data[0:32]), dat, (hex(addr), bus))
    # only a host copy towards the cluster (bus 0) only gives bytes
    for bus in (1, 2):
      self.assertFalse(self.safety.safety_fwd_replace_source(libsafety_py.make_CANPacket(0x161, bus, dat)), bus)

  def test_ccnc_only_host_fields_from_copy(self):
    # with control the cluster gets the stock frame forwarded now with only the cluster fields the host draws taken from the
    # kept copy: every other signal (other warnings and sounds, the camera lane and lead drawing) and the counter follow the
    # stock frame (carrot copies the whole frame)
    sigs = self.packer.dbc.name_to_msg["CCNC_0x161"].sigs
    self.assertTrue(set(self.CCNC_HOST_SIGNALS) <= set(sigs))
    self.safety.set_controls_allowed(True)
    t = 0
    checked = 0
    for name, sig in sigs.items():
      if name in ("CHECKSUM", "COUNTER"):
        continue
      copy_value, stock_value = (1, 2) if sig.size >= 2 else (1, 0)
      if self._adas_texts_cleared() and name in CCNC_ADAS_TEXTS:
        # kova_advmsg_1203: two values panda keeps (the listed ones go 0, test_ccnc_texts_*)
        copy_value, stock_value = [v for v in range(1, 1 << sig.size) if v not in CCNC_ADAS_TEXTS[name]][:2]
      t += self.CCNC_PERIOD_US
      self._ccnc_frame(t, 1)
      self.assertTrue(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, self._ccnc_stock_msg(1, 0, **{name: copy_value})))
      t += self.CCNC_PERIOD_US
      dat, _, replaced = self._ccnc_frame(t, 2, **{name: stock_value})
      self.assertTrue(replaced, name)
      take = copy_value if name in self.CCNC_HOST_SIGNALS else stock_value
      expected = bytes(self._ccnc_stock_msg(2, 2, **{name: take})[0].data[0:32])
      other = bytes(self._ccnc_stock_msg(2, 2, **{name: stock_value if take == copy_value else copy_value})[0].data[0:32])
      self.assertNotEqual(expected, other, name)
      self.assertEqual(dat, expected, name)
      checked += 1
    self.assertGreater(checked, 50)

  # *** kova_hdaset_1202: the lane curvature while steering, CCNC_0x161 bits 100-104 and the same bits in ADRV_0x1ea ***

  @staticmethod
  def _ccnc_curvature_value(raw):
    """The DBC value (100|5@1- (1,15)) of CCNC_0x161 LANELINE_CURVATURE with these raw 5 bits."""
    return (raw - 32 if raw >= 16 else raw) + 15

  @staticmethod
  def _adrv_stock(counter, byte26, byte25=None):
    dat = bytearray((i * 37 + 11) & 0xFF for i in range(32))
    dat[2] = counter & 0xFF
    dat[26] = byte26
    if byte25 is not None:
      dat[25] = byte25
    crc = hkg_can_fd_checksum(0x1EA, None, dat)
    dat[0], dat[1] = crc & 0xFF, (crc >> 8) & 0xFF
    return bytes(dat)

  def _adrv_frame(self, t_us, counter, byte26, bus=2, byte25=None):
    """A stock camera ADRV_0x1ea like panda: the forwarding decision, then the forwarded copy (safety_fwd_replace). Returns
    (bytes the cluster gets, stock bytes, replaced)."""
    self.safety.set_timer(t_us)
    if bus == 2:
      self.assertEqual(self.safety.safety_fwd_hook(2, 0x1EA), 0)
    stock = self._adrv_stock(counter, byte26, byte25)
    msg = libsafety_py.make_CANPacket(0x1EA, bus, stock)
    out = libsafety_py.make_CANPacket(0x1EA, bus, stock)
    replaced = self.safety.safety_fwd_replace(msg, out)
    dat = bytes(out[0].data[0:32])
    if not replaced:
      self.assertEqual(dat, stock)
    return dat, stock, replaced

  def test_adrv_curvature_from_copy_while_steering(self):
    # with control the camera ADRV_0x1ea gets the 5 curvature bits of the kept host copy in byte 26 bits 0-4; every other bit
    # and the counter stay stock, the checksum is redone
    self.safety.set_controls_allowed(True)
    t = 0
    for raw in range(32):
      t += self.CCNC_PERIOD_US
      self._ccnc_frame(t, raw & 0xFF)
      copy = self._ccnc_stock_msg(raw & 0xFF, 0, **self.CCNC_ENGAGED, LANELINE_CURVATURE=self._ccnc_curvature_value(raw))
      self.assertEqual((bytes(copy[0].data[0:32])[12] >> 4) | ((bytes(copy[0].data[0:32])[13] & 1) << 4), raw)
      self.assertTrue(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, copy))
      for stock26 in (0x00, 0xFF, 0xA0 | (~raw & 0x1F), 0x5F):
        dat, stock, replaced = self._adrv_frame(t + self.CCNC_HOST_DELAY_US + 5000, raw + 3, stock26)
        self.assertTrue(replaced, (raw, stock26))
        self.assertEqual(dat[26], (stock26 & 0xE0) | raw, (raw, stock26))
        # kova_advmsg_1203: byte 25 bits 6-7 go 0 with openpilot longitudinal (test_adrv_ok_prompt_*)
        self.assertEqual(dat[25], self._expected_byte25(stock[25]), (raw, stock26))
        self.assertEqual(dat[2:25] + dat[27:], stock[2:25] + stock[27:])
        crc = hkg_can_fd_checksum(0x1EA, None, bytearray(dat))
        self.assertEqual((dat[0], dat[1]), (crc & 0xFF, (crc >> 8) & 0xFF))
        # the cluster CCNC_0x161 carries the same bits
      ccnc, _, ccnc_replaced = self._ccnc_frame(t + self.CCNC_HOST_DELAY_US + 10000, (raw + 1) & 0xFF)
      self.assertTrue(ccnc_replaced)
      self.assertEqual((ccnc[12] >> 4) | ((ccnc[13] & 1) << 4), raw)

  def test_adrv_stock_without_control_or_copy(self):
    # byte 25 without the cleared bits 5-7 here (kova_advmsg_1203: bits 6-7, kova_advmsg3_1203: bit 5 go 0 with openpilot
    # longitudinal, test_adrv_ok_prompt_* and test_adrv_conditions_bit5_*); 0x28 before kova_advmsg3_1203, whose bit 5 now goes 0
    b25 = 0x08
    t = self.CCNC_PERIOD_US
    # no copy yet
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._adrv_frame(t, 1, 0x13, byte25=b25)[2])
    self._ccnc_frame(t, 1)
    copy = self._ccnc_stock_msg(1, 0, **self.CCNC_ENGAGED, LANELINE_CURVATURE=self._ccnc_curvature_value(9))
    self.assertTrue(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, copy))
    self.assertTrue(self._adrv_frame(t + self.CCNC_HOST_DELAY_US + 5000, 2, 0x13, byte25=b25)[2])
    # without control the stock frame goes out unchanged, also with a fresh copy
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._adrv_frame(t + self.CCNC_HOST_DELAY_US + 10000, 3, 0x13, byte25=b25)[2])
    # a stale copy (150 ms or older): stock
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._adrv_frame(t + self.CCNC_HOST_DELAY_US + self.CCNC_HOST_MAX_AGE_US - 1000, 4, 0x13, byte25=b25)[2])
    self.assertFalse(self._adrv_frame(t + self.CCNC_HOST_DELAY_US + self.CCNC_HOST_MAX_AGE_US, 5, 0x13, byte25=b25)[2])

  def test_adrv_other_buses_and_lengths_unchanged(self):
    self.safety.set_controls_allowed(True)
    t = self.CCNC_PERIOD_US
    self._ccnc_frame(t, 1)
    copy = self._ccnc_stock_msg(1, 0, **self.CCNC_ENGAGED, LANELINE_CURVATURE=self._ccnc_curvature_value(9))
    self.assertTrue(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, copy))
    t += self.CCNC_HOST_DELAY_US + 5000
    for bus in (0, 1):
      self.assertFalse(self._adrv_frame(t, 2, 0x13, bus=bus)[2], bus)
    self.safety.set_timer(t)
    for size in (8, 24):
      msg = libsafety_py.make_CANPacket(0x1EA, 2, bytes(size))
      out = libsafety_py.make_CANPacket(0x1EA, 2, bytes(size))
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), size)
      self.assertEqual(bytes(out[0].data[0:size]), bytes(size))
    # a host ADRV_0x1ea frame never gives bytes (there is no host source for it)
    for bus in (0, 1, 2):
      self.assertFalse(self.safety.safety_fwd_replace_source(libsafety_py.make_CANPacket(0x1EA, bus, bytes(32))), bus)

  # *** kova_safety_1203 / kova_advmsg_1203: the stock 'press OK to enable lane change assist' prompt, ADRV_0x1ea byte 25
  # bits 6-7 ***
  # rlog 000007cf (2026-12-03): the camera sets byte 25 from 0 to 0xC0 exactly while the cluster shows the prompt.
  # kova_advmsg_1203 (janpoo 12/03 10:52 plan A): panda clears these two bits with openpilot longitudinal
  # (HyundaiSafetyFlags.LONG), with or without control and a host copy; without it byte 25 stays stock (as in 0980ac4e).
  # The session flag CANFD_LC_PROMPT_CLEAR (kova_lcflag_1203, only while steering) is gone.
  # kova_advmsg3_1203 (janpoo 12/03 14:44 'clear it too', plan 1 A): bit 5 of byte 25 goes 0 with them (test_adrv_conditions_bit5_*),
  # so the expected byte 25 here keeps bits 0-4 only (0x3F before).

  ADRV_OK_PROMPT_BITS = 0xC0
  ADRV_BYTE25_CASES = (0x00, 0xC0, 0x80, 0x40, 0xFF, 0x3F, 0xE5, 0x15)

  def _adas_texts_cleared(self):
    """openpilot longitudinal (HyundaiSafetyFlags.LONG): panda clears the OK prompt bits and the listed CCNC_0x161 texts."""
    return bool(self.safety.get_current_safety_param() & HyundaiSafetyFlags.LONG)

  def _expected_byte25(self, stock25):
    return stock25 & 0x1F if self._adas_texts_cleared() else stock25

  def _set_longitudinal(self, on):
    """A new session (as card at the start) with HyundaiSafetyFlags.LONG on or off; other flags as before."""
    flag = HyundaiSafetyFlags.LONG.value
    param = self.safety.get_current_safety_param()
    self.safety.set_safety_hooks(self.SAFETY_MODEL, (param | flag) if on else (param & ~flag))
    self._after_safety_reset()
    self.assertEqual(self._adas_texts_cleared(), on)

  def _assert_adrv_out(self, dat, stock, replaced, curvature=None):
    """The forwarded ADRV_0x1ea: byte 25 bits 5-7 0 with openpilot longitudinal, byte 26 bits 0-4 the copy's curvature
    (or stock), every other bit and the counter stock, the checksum valid; a frame with nothing to change goes out
    unchanged."""
    expected = bytearray(stock)
    expected[25] = self._expected_byte25(stock[25])
    if curvature is not None:
      expected[26] = (stock[26] & 0xE0) | curvature
    self.assertEqual(replaced, curvature is not None or expected[25] != stock[25])
    self.assertEqual(dat[2:], bytes(expected[2:]))
    crc = hkg_can_fd_checksum(0x1EA, None, bytearray(dat))
    self.assertEqual((dat[0], dat[1]), (crc & 0xFF, (crc >> 8) & 0xFF))

  def _adrv_copy_kept(self, t, counter=1, raw=9):
    self._ccnc_frame(t, counter)
    copy = self._ccnc_stock_msg(counter, 0, **self.CCNC_ENGAGED, LANELINE_CURVATURE=self._ccnc_curvature_value(raw))
    self.assertTrue(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, copy))
    return t + self.CCNC_HOST_DELAY_US

  def test_adrv_ok_prompt_while_steering(self):
    # steering with a fresh copy: the curvature is put in as before, and with openpilot longitudinal byte 25 bits 6-7 (and bit 5,
    # kova_advmsg3_1203) go 0; the rest of byte 25, every other byte and the stock counter stay, the checksum is redone
    self.assertTrue(self._steer_active())
    t = self._adrv_copy_kept(10 * self.CCNC_PERIOD_US, raw=9)
    for counter, stock25 in enumerate(self.ADRV_BYTE25_CASES, start=3):
      dat, stock, replaced = self._adrv_frame(t + 1000 * counter, counter, 0x13, byte25=stock25)
      self._assert_adrv_out(dat, stock, replaced, curvature=0x09)
      self.assertEqual(dat[25], stock25 & 0x1F if self._adas_texts_cleared() else stock25, hex(stock25))

  def test_adrv_ok_prompt_without_steering_command(self):
    # control but the last LFA_ALT command not active: the same (the curvature, byte 25 by openpilot longitudinal only)
    self.assertTrue(self._steer_active())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    t = self._adrv_copy_kept(10 * self.CCNC_PERIOD_US, raw=9)
    for counter, stock25 in enumerate(self.ADRV_BYTE25_CASES, start=3):
      dat, stock, replaced = self._adrv_frame(t + 1000 * counter, counter, 0x13, byte25=stock25)
      self._assert_adrv_out(dat, stock, replaced, curvature=0x09)

  def test_adrv_ok_prompt_without_control_or_copy(self):
    # kova_advmsg_1203: no copy at all, a fresh copy without control, a stale copy: with openpilot longitudinal only byte 25
    # bits 6-7 go 0 (a frame without them goes out unchanged), without it the stock frame goes out unchanged
    t = 10 * self.CCNC_PERIOD_US
    for counter, stock25 in enumerate(self.ADRV_BYTE25_CASES, start=3):
      self._assert_adrv_out(*self._adrv_frame(t + 1000 * counter, counter, 0x13, byte25=stock25))
    self.assertTrue(self._steer_active())
    t = self._adrv_copy_kept(20 * self.CCNC_PERIOD_US, raw=9)
    self.safety.set_controls_allowed(False)
    for counter, stock25 in enumerate(self.ADRV_BYTE25_CASES, start=13):
      self._assert_adrv_out(*self._adrv_frame(t + 1000 * counter, counter, 0x13, byte25=stock25))
    self.safety.set_controls_allowed(True)
    t += self.CCNC_HOST_MAX_AGE_US
    for counter, stock25 in enumerate(self.ADRV_BYTE25_CASES, start=23):
      self._assert_adrv_out(*self._adrv_frame(t + 1000 * counter, counter, 0x13, byte25=stock25))
    # every byte 25 value: only bits 5-7 change (bit 5 since kova_advmsg3_1203)
    for stock25 in range(256):
      dat, stock, replaced = self._adrv_frame(t + 40000, 33, 0x13, byte25=stock25)
      self._assert_adrv_out(dat, stock, replaced)

  def test_adrv_ok_prompt_follows_longitudinal(self):
    # kova_advmsg_1203: the setting (HyundaiSafetyFlags.LONG) comes with a new session (the next start): off, on, off
    for on in (False, True, False):
      self._set_longitudinal(on)
      dat, stock, replaced = self._adrv_frame(5 * self.CCNC_PERIOD_US, 3, 0x13, byte25=self.ADRV_OK_PROMPT_BITS | 0x15)
      self.assertEqual(replaced, on)
      self.assertEqual(dat[25], 0x15 if on else self.ADRV_OK_PROMPT_BITS | 0x15)
      self._assert_adrv_out(dat, stock, replaced)

  def test_adrv_ok_prompt_other_frames_unchanged(self):
    # the same bits in other frames and on other buses are not touched
    self.assertTrue(self._steer_active())
    t = self._adrv_copy_kept(10 * self.CCNC_PERIOD_US, raw=9)
    for bus in (0, 1):
      dat, stock, replaced = self._adrv_frame(t + 1000, 3, 0x13, bus=bus, byte25=self.ADRV_OK_PROMPT_BITS)
      self.assertFalse(replaced, bus)
      self.assertEqual(dat, stock, bus)
    self.safety.set_timer(t + 2000)
    dat = bytearray(32)
    dat[25] = self.ADRV_OK_PROMPT_BITS
    for addr in (0x1EB, 0x1E9, 0x162):
      msg = libsafety_py.make_CANPacket(addr, 2, bytes(dat))
      out = libsafety_py.make_CANPacket(addr, 2, bytes(dat))
      self.safety.safety_fwd_replace(msg, out)
      self.assertEqual(out[0].data[25], self.ADRV_OK_PROMPT_BITS, hex(addr))

  # *** kova_advmsg3_1203 (janpoo 12/03 14:44 'clear it too', plan 1 A): ADRV_0x1ea byte 25 bit 5 ***
  # The camera sets it exactly while the cluster shows CCNC_0x161 ALERTS_3 19 'conditions not met' (rlogs 000007cf and 000007cb:
  # on with it 4 of 4 times, off with it 4 of 4 times, never at another time). With openpilot longitudinal it goes 0 like bits 6-7,
  # with or without control and a host copy; bits 0-4 of byte 25, every other byte, the stock counter and the forwarding (the
  # number of frames) stay, the checksum is redone; without openpilot longitudinal byte 25 stays stock. Checked by number here
  # (not with _expected_byte25).

  ADRV_CONDITIONS_BIT = 0x20
  ADRV_BIT5_CASES = (0x20, 0x21, 0x2A, 0x35, 0x3F, 0x1F, 0x00, 0x60, 0xA0, 0xE0, 0xFF)

  def _assert_adrv_bit5(self, dat, stock, replaced, curvature=None):
    on = bool(self.safety.get_current_safety_param() & HyundaiSafetyFlags.LONG)
    self.assertEqual(dat[25], (stock[25] & 0x1F) if on else stock[25], hex(stock[25]))
    self.assertEqual(dat[25] & self.ADRV_CONDITIONS_BIT, 0 if on else stock[25] & self.ADRV_CONDITIONS_BIT, hex(stock[25]))
    self.assertEqual(dat[25] & 0x1F, stock[25] & 0x1F, hex(stock[25]))
    self.assertEqual(dat[2:25], stock[2:25], hex(stock[25]))  # the stock counter (byte 2) and bytes 3 to 24
    self.assertEqual(dat[26], stock[26] if curvature is None else (stock[26] & 0xE0) | curvature, hex(stock[25]))
    self.assertEqual(dat[27:], stock[27:], hex(stock[25]))
    self.assertEqual(replaced, curvature is not None or (on and (stock[25] & 0xE0) != 0), hex(stock[25]))
    crc = hkg_can_fd_checksum(0x1EA, None, bytearray(dat))
    self.assertEqual((dat[0], dat[1]), (crc & 0xFF, (crc >> 8) & 0xFF), hex(stock[25]))

  def test_adrv_conditions_bit5_1203(self):
    # no copy, steering with a fresh copy (the curvature put in as before), a fresh copy without control, a stale copy
    t = 10 * self.CCNC_PERIOD_US
    for counter, stock25 in enumerate(self.ADRV_BIT5_CASES, start=3):
      self._assert_adrv_bit5(*self._adrv_frame(t + 1000 * counter, counter, 0x13, byte25=stock25))
    self.assertTrue(self._steer_active())
    t = self._adrv_copy_kept(20 * self.CCNC_PERIOD_US, raw=9)
    for n, stock25 in enumerate(self.ADRV_BIT5_CASES, start=1):
      self._assert_adrv_bit5(*self._adrv_frame(t + 1000 * n, 20 + n, 0x13, byte25=stock25), curvature=0x09)
    self.safety.set_controls_allowed(False)
    for n, stock25 in enumerate(self.ADRV_BIT5_CASES, start=12):
      self._assert_adrv_bit5(*self._adrv_frame(t + 1000 * n, 40 + n, 0x13, byte25=stock25))
    self.safety.set_controls_allowed(True)
    t += self.CCNC_HOST_MAX_AGE_US
    for n, stock25 in enumerate(self.ADRV_BIT5_CASES, start=1):
      self._assert_adrv_bit5(*self._adrv_frame(t + 1000 * n, 60 + n, 0x13, byte25=stock25))

  def test_adrv_conditions_bit5_every_value_1203(self):
    # every byte 25 value, over the test frame and over random other bytes: with openpilot longitudinal bits 5-7 go 0 and bits
    # 0-4 stay, the frame is still forwarded (safety_fwd_hook 0); without it the frame goes out unchanged
    rng = np.random.default_rng(0x5203)
    t = 10 * self.CCNC_PERIOD_US
    for stock25 in range(256):
      t += 1000
      self._assert_adrv_bit5(*self._adrv_frame(t, stock25, 0x13, byte25=stock25))
      dat = bytearray(rng.integers(0, 256, 32, dtype=np.uint8).tobytes())
      dat[25] = stock25
      crc = hkg_can_fd_checksum(0x1EA, None, dat)
      dat[0], dat[1] = crc & 0xFF, (crc >> 8) & 0xFF
      self.safety.set_timer(t + 500)
      self.assertEqual(self.safety.safety_fwd_hook(2, 0x1EA), 0)
      msg = libsafety_py.make_CANPacket(0x1EA, 2, bytes(dat))
      out = libsafety_py.make_CANPacket(0x1EA, 2, bytes(dat))
      replaced = self.safety.safety_fwd_replace(msg, out)
      self._assert_adrv_bit5(bytes(out[0].data[0:32]), bytes(dat), replaced)

  def test_adrv_conditions_bit5_follows_longitudinal_1203(self):
    # the setting (HyundaiSafetyFlags.LONG) comes with a new session (the next start): off, on, off
    for on in (False, True, False):
      self._set_longitudinal(on)
      for counter, stock25 in enumerate((self.ADRV_CONDITIONS_BIT, self.ADRV_CONDITIONS_BIT | 0x0A), start=3):
        dat, stock, replaced = self._adrv_frame(5 * self.CCNC_PERIOD_US + 1000 * counter, counter, 0x13, byte25=stock25)
        self.assertEqual((dat[25], bool(replaced)), (stock25 & 0x1F, True) if on else (stock25, False), (on, hex(stock25)))
        self._assert_adrv_bit5(dat, stock, replaced)

  def test_adrv_conditions_bit5_no_host_copy_1203(self):
    # there is no host ADRV_0x1ea on this harness (not in the TX lists, never a source for the forwarded frame): a host frame
    # with only bit 5 cleared, or with byte 25 changed otherwise, is refused on every bus, with and without control, and the
    # next camera frame goes out as without it
    stock = self._adrv_stock(3, 0x13, byte25=self.ADRV_CONDITIONS_BIT | 0x0A)
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      for byte25 in (0x0A, 0x2A, 0x00, 0x1F, 0xEA, 0x6A):
        host = bytearray(stock)
        host[25] = byte25
        crc = hkg_can_fd_checksum(0x1EA, None, host)
        host[0], host[1] = crc & 0xFF, (crc >> 8) & 0xFF
        for bus in (0, 1, 2):
          pkt = libsafety_py.make_CANPacket(0x1EA, bus, bytes(host))
          self.assertFalse(self._tx(pkt), (allowed, hex(byte25), bus))
          self.assertFalse(self.safety.safety_fwd_replace_source(pkt), (allowed, hex(byte25), bus))
    self.safety.set_controls_allowed(False)
    self._assert_adrv_bit5(*self._adrv_frame(10 * self.CCNC_PERIOD_US, 4, 0x13, byte25=self.ADRV_CONDITIONS_BIT | 0x0A))

  # *** kova_advmsg_1203: the stock cruise, lane change assist and HDA/LFA off texts of CCNC_0x161 (ALERTS_2 to ALERTS_5) ***
  # with openpilot longitudinal panda writes a listed value (hyundaicanfd.CCNC_ADAS_TEXTS, the host clears the same list) as 0
  # in every camera frame it forwards, with or without control and a host copy; only 0 and only over a listed value

  CCNC_TEXT_FIELDS = {"ALERTS_2": (134, 5), "ALERTS_3": (139, 5), "ALERTS_4": (144, 8), "ALERTS_5": (152, 5)}

  @staticmethod
  def _ccnc_field(dat, start, size):
    return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)

  def _cleared_texts(self, values):
    """The signal values panda forwards: with openpilot longitudinal the listed texts 0."""
    if not self._adas_texts_cleared():
      return dict(values)
    return {k: (0 if k in CCNC_ADAS_TEXTS and int(v) in CCNC_ADAS_TEXTS[k] else v) for k, v in values.items()}

  def _assert_ccnc_texts_out(self, dat, values, counter):
    # the forwarded frame: the stock frame with these values (listed texts 0 with openpilot longitudinal), the stock
    # counter, the checksum redone
    self.assertEqual(dat, bytes(self._ccnc_stock_msg(counter, 2, **self._cleared_texts(values))[0].data[0:32]), values)

  def test_ccnc_texts_every_value(self):
    # no host copy: every value of every text field; with openpilot longitudinal exactly the listed ones go 0 (only that field,
    # the stock counter, the checksum redone), every other value and without openpilot longitudinal every value stay stock.
    # The values panda clears are the host list hyundaicanfd.CCNC_ADAS_TEXTS.
    sigs = self.packer.dbc.name_to_msg["CCNC_0x161"].sigs
    cleared = {}
    frame = 0
    for name, (start, size) in self.CCNC_TEXT_FIELDS.items():
      self.assertEqual((sigs[name].start_bit, sigs[name].size, sigs[name].is_little_endian), (start, size, True), name)
      for value in range(1 << size):
        frame += 1
        dat, stock, replaced = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF, **{name: value})
        self.assertEqual(self._ccnc_field(stock, start, size), value)
        out = self._ccnc_field(dat, start, size)
        self.assertTrue(out in (0, value), (name, value))
        self.assertEqual(replaced, out != value, (name, value))
        if out != value:
          cleared.setdefault(name, []).append(value)
        self._assert_ccnc_texts_out(dat, {name: value}, frame & 0xFF)
    self.assertEqual({k: tuple(v) for k, v in cleared.items()}, CCNC_ADAS_TEXTS if self._adas_texts_cleared() else {})

  def test_ccnc_texts_random_frames(self):
    # random camera frames (every other bit random, half of them with a listed value in each text field): only the listed text
    # fields change, to 0, with openpilot longitudinal; the counter stays, the checksum is redone; otherwise unchanged
    rng = np.random.default_rng(0x1203)
    for n in range(400):
      raw = int.from_bytes(rng.integers(0, 256, 32, dtype=np.uint8).tobytes(), "little")
      if n % 2 == 0:
        for name, (start, size) in self.CCNC_TEXT_FIELDS.items():
          value = int(rng.choice(CCNC_ADAS_TEXTS[name]))
          raw = (raw & ~(((1 << size) - 1) << start)) | (value << start)
      dat = bytearray(raw.to_bytes(32, "little"))
      crc = hkg_can_fd_checksum(0x161, None, dat)
      dat[0], dat[1] = crc & 0xFF, (crc >> 8) & 0xFF
      self.safety.set_timer((n + 1) * self.CCNC_PERIOD_US)
      msg = libsafety_py.make_CANPacket(0x161, 2, bytes(dat))
      self._rx(msg)
      out = libsafety_py.make_CANPacket(0x161, 2, bytes(dat))
      replaced = self.safety.safety_fwd_replace(msg, out)
      expected = int.from_bytes(dat, "little")
      if self._adas_texts_cleared():
        for name, (start, size) in self.CCNC_TEXT_FIELDS.items():
          if self._ccnc_field(dat, start, size) in CCNC_ADAS_TEXTS[name]:
            expected &= ~(((1 << size) - 1) << start)
      expected_dat = bytearray(expected.to_bytes(32, "little"))
      self.assertEqual(replaced, expected_dat != dat, n)
      if n % 2 == 0:
        self.assertEqual(replaced, self._adas_texts_cleared(), n)
      crc = hkg_can_fd_checksum(0x161, None, expected_dat)
      expected_dat[0], expected_dat[1] = crc & 0xFF, (crc >> 8) & 0xFF
      self.assertEqual(bytes(out[0].data[0:32]), bytes(expected_dat), n)

  def test_ccnc_texts_with_copy_and_control(self):
    # with control the host fields (ALERTS_2 among them) come from the kept copy as before; with openpilot longitudinal a
    # listed text goes 0 after that, also one in the copy's ALERTS_2
    self.safety.set_controls_allowed(True)
    frame = 0
    for name, values in (("ALERTS_2", (6, 3, 4, 1, 2, 7, 9)), ("ALERTS_3", (10, 19, 2, 26, 17)),
                         ("ALERTS_4", (16, 1, 2, 5, 240, 19, 31, 22)), ("ALERTS_5", (3, 4, 5, 2, 1))):
      for value in values:
        frame += 1
        self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF)
        copy_values = {**self.CCNC_ENGAGED, name: value} if name == "ALERTS_2" else dict(self.CCNC_ENGAGED)
        copy = self._ccnc_stock_msg(frame & 0xFF, 0, **copy_values)
        self.assertTrue(self._ccnc_keep(frame * self.CCNC_PERIOD_US + self.CCNC_HOST_DELAY_US, copy), (name, value))
        frame += 1
        stock_values = {name: 2 if name == "ALERTS_2" else value}
        dat, _, replaced = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF, **stock_values)
        self.assertTrue(replaced, (name, value))
        self._assert_ccnc_texts_out(dat, {**stock_values, **copy_values}, frame & 0xFF)

  def test_ccnc_texts_copy_without_control(self):
    # without control (display only, openpilot longitudinal): a copy may carry a listed stock text as 0 (the host clears the
    # same list) or as the stock value, nothing else; the cluster gets the stock texts with the listed ones 0 either way
    self._ccnc_display_mode()
    self.safety.set_controls_allowed(False)
    cases = (
      ("ALERTS_2", 6, 0, True), ("ALERTS_2", 6, 6, True), ("ALERTS_2", 6, 3, False), ("ALERTS_2", 1, 0, False),
      ("ALERTS_2", 0, 6, False), ("ALERTS_2", 4, 0, True),
      ("ALERTS_3", 10, 0, True), ("ALERTS_3", 10, 10, True), ("ALERTS_3", 10, 9, False), ("ALERTS_3", 26, 0, False),
      ("ALERTS_3", 0, 19, False), ("ALERTS_3", 19, 0, True),
      ("ALERTS_4", 16, 0, True), ("ALERTS_4", 5, 0, False), ("ALERTS_4", 240, 0, False), ("ALERTS_4", 0, 1, False),
      # kova_advmsg2_1203: the speed reduced or limited texts (19 to 21, 29 to 31) are listed, 22 is not
      ("ALERTS_4", 31, 0, True), ("ALERTS_4", 19, 19, True), ("ALERTS_4", 22, 0, False), ("ALERTS_4", 29, 30, False),
      ("ALERTS_4", 0, 20, False),
      ("ALERTS_5", 3, 0, True), ("ALERTS_5", 2, 0, False), ("ALERTS_5", 4, 5, False), ("ALERTS_5", 5, 5, True),
    )
    frame = 0
    for name, stock_value, copy_value, accepted in cases:
      frame += 1
      self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF, **{name: stock_value})
      copy = self._ccnc_stock_msg(frame & 0xFF, 0, **{**self.CCNC_GRAY, name: copy_value})
      self.assertEqual(self._ccnc_keep(frame * self.CCNC_PERIOD_US + self.CCNC_HOST_DELAY_US, copy), accepted,
                       (name, stock_value, copy_value))
      frame += 1
      dat, _, _ = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF, **{name: stock_value})
      self._assert_ccnc_texts_out(dat, {**(self.CCNC_GRAY if accepted else {}), name: stock_value}, frame & 0xFF)
    # another bit next to the texts (MUTE, the sounds) changed in the copy is still refused
    for name in ("MUTE", "SOUNDS_1", "SOUNDS_2", "SOUNDS_3", "SOUNDS_4", "ALERTS_1"):
      frame += 1
      self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF, ALERTS_3=10)
      copy = self._ccnc_stock_msg(frame & 0xFF, 0, **{**self.CCNC_GRAY, "ALERTS_3": 0, name: 1})
      self.assertFalse(self._ccnc_keep(frame * self.CCNC_PERIOD_US + self.CCNC_HOST_DELAY_US, copy), name)

  def test_ccnc_texts_follow_longitudinal(self):
    # the setting (HyundaiSafetyFlags.LONG) comes with a new session (the next start): off, on, off
    values = {"ALERTS_2": 6, "ALERTS_3": 10, "ALERTS_4": 16, "ALERTS_5": 3}
    for on in (False, True, False):
      self._set_longitudinal(on)
      dat, _, replaced = self._ccnc_frame(5 * self.CCNC_PERIOD_US, 5, **values)
      self.assertEqual(replaced, on)
      self._assert_ccnc_texts_out(dat, values, 5)
      self.assertEqual(self._ccnc_field(dat, 134, 5), 0 if on else 6)

  # kova_advmsg2_1203 (janpoo 12/03 12:37 "2. A"): the stock cruise's speed reduced or limited texts ALERTS_4 19 to 21 and 29
  # to 31, by number here (not from CCNC_ADAS_TEXTS): 0 with openpilot longitudinal, also without control or a copy, stock
  # without it; the values next to them (17, 18, 22 to 28, 32, 40 and 89 here) always stay
  CCNC_SPEED_TEXTS = (19, 20, 21, 29, 30, 31)

  def test_ccnc_speed_texts_1203(self):
    sigs = self.packer.dbc.name_to_msg["CCNC_0x161"].sigs
    self.assertEqual((sigs["ALERTS_4"].start_bit, sigs["ALERTS_4"].size), (144, 8))
    self.assertTrue(set(self.CCNC_SPEED_TEXTS) <= set(CCNC_ADAS_TEXTS["ALERTS_4"]))
    frame = 0
    for value in self.CCNC_SPEED_TEXTS + (17, 18, 22, 23, 24, 25, 26, 27, 28, 32, 40, 89):
      frame += 1
      dat, _, replaced = self._ccnc_frame(frame * self.CCNC_PERIOD_US, frame & 0xFF, ALERTS_4=value)
      cleared = self._adas_texts_cleared() and value in self.CCNC_SPEED_TEXTS
      self.assertEqual(self._ccnc_field(dat, 144, 8), 0 if cleared else value, value)
      self.assertEqual(replaced, cleared, value)
      self._assert_ccnc_texts_out(dat, {"ALERTS_4": value}, frame & 0xFF)
    # the setting (HyundaiSafetyFlags.LONG) comes with a new session (the next start): off, on, off
    for on in (False, True, False):
      self._set_longitudinal(on)
      dat, _, replaced = self._ccnc_frame(5 * self.CCNC_PERIOD_US, 5, ALERTS_4=31)
      self.assertEqual((self._ccnc_field(dat, 144, 8), replaced), (0, True) if on else (31, False), on)

  def test_ccnc_curvature_copy_needs_control(self):
    # without control a copy may not change the lane curvature (not a display bit): refused; with control it is taken
    self._ccnc_display_mode()
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._ccnc_display_cycles(1, 3, **self.CCNC_GRAY)[1:], [(True, True)] * 2)
    frame = 4
    for raw in (1, 7, 16, 27):
      bent = {**self.CCNC_GRAY, "LANELINE_CURVATURE": self._ccnc_curvature_value(raw)}
      self.assertEqual(self._ccnc_display_cycles(frame, 1, **bent), [(True, False)], raw)
      dat, _, _ = self._ccnc_frame((frame + 1) * self.CCNC_PERIOD_US, (frame + 1) & 0xFF)
      self.assertNotEqual((dat[12] >> 4) | ((dat[13] & 1) << 4), raw)
      self.assertEqual(self._ccnc_display_cycles(frame + 2, 2, **self.CCNC_GRAY)[1:], [(True, True)], raw)
      frame += 4

  # *** kova_lanemode2_1202: the LKA icon (CCNC_0x161 LKA_ICON bits 30-32) from the copy only with control ***

  @staticmethod
  def _lka_icon(dat):
    return (dat[3] >> 6) | ((dat[4] & 1) << 2)

  def test_ccnc_lka_icon_from_copy_while_steering(self):
    # with control the stock frame forwarded now gets the LKA icon of the kept copy (green 4 or gray 3), every other bit of
    # bytes 3 and 4 stays stock
    self.safety.set_controls_allowed(True)
    t = 0
    for frame, (copy_icon, stock_icon) in enumerate(((4, 3), (3, 4), (4, 4), (3, 3), (4, 0), (3, 1)), start=1):
      t += self.CCNC_PERIOD_US
      self._ccnc_frame(t, frame & 0xFF, LKA_ICON=stock_icon)
      copy = self._ccnc_stock_msg(frame & 0xFF, 0, **self.CCNC_ENGAGED, LKA_ICON=copy_icon)
      self.assertEqual(self._lka_icon(bytes(copy[0].data[0:32])), copy_icon)
      self.assertTrue(self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, copy))
      dat, stock, replaced = self._ccnc_frame(t + self.CCNC_HOST_DELAY_US + 5000, (frame + 1) & 0xFF, LKA_ICON=stock_icon)
      self.assertTrue(replaced)
      self.assertEqual(self._lka_icon(dat), copy_icon, (copy_icon, stock_icon))
      self.assertEqual(dat[3] & 0x3F, stock[3] & 0x3F)
      self.assertEqual(dat[4] & 0xFE, stock[4] & 0xFE)

  def test_ccnc_lka_icon_stock_without_control(self):
    # without control the copy's LKA icon is never used: stock frames go out (or only the display bits change)
    self.safety.set_controls_allowed(False)
    t = self.CCNC_PERIOD_US
    self._ccnc_frame(t, 1, LKA_ICON=3)
    self._ccnc_keep(t + self.CCNC_HOST_DELAY_US, self._ccnc_stock_msg(1, 0, **self.CCNC_GRAY, LKA_ICON=4))
    dat, _, _ = self._ccnc_frame(2 * self.CCNC_PERIOD_US, 2, LKA_ICON=3)
    self.assertEqual(self._lka_icon(dat), 3)

  def test_ccnc_lka_icon_copy_needs_control(self):
    # without control a copy may not change the LKA icon (not a display bit): refused, the stock icon stays
    self._ccnc_display_mode()
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._ccnc_display_cycles(1, 3, **self.CCNC_GRAY)[1:], [(True, True)] * 2)
    frame = 4
    for icon in (4, 0, 1):
      self.assertEqual(self._ccnc_display_cycles(frame, 1, **{**self.CCNC_GRAY, "LKA_ICON": icon}), [(True, False)], icon)
      dat, _, _ = self._ccnc_frame((frame + 1) * self.CCNC_PERIOD_US, (frame + 1) & 0xFF)
      self.assertEqual(self._lka_icon(dat), self.CCNC_STOCK_OFF["LKA_ICON"], icon)
      self.assertEqual(self._ccnc_display_cycles(frame + 2, 2, **self.CCNC_GRAY)[1:], [(True, True)], icon)
      frame += 4

  # *** CCNC_0x161 without control authority: the cluster may show a ready (gray) openpilot cruise only ***

  def test_ccnc_kept_copy_checked_again(self):
    # safety_tx_kept runs the check again: an invalid copy the firmware would never offer is kept (never sent) but not used
    self.safety.set_controls_allowed(True)
    msg = self._ccnc_stock_msg(1, 0, **self.CCNC_ENGAGED)
    dat = bytearray(msg[0].data[0:32])
    dat[0] ^= 1
    self.safety.set_timer(10000)
    self.assertTrue(self.safety.safety_tx_kept(libsafety_py.make_CANPacket(0x161, 0, bytes(dat))))
    self.assertFalse(self._ccnc_frame(20000, 2)[2])
    # a frame of another length is neither kept nor changed
    self.assertFalse(self.safety.safety_tx_kept(libsafety_py.make_CANPacket(0x161, 0, bytes(24))))
    self.assertTrue(self._ccnc_keep(30000, self._ccnc_stock_msg(3, 0, **self.CCNC_ENGAGED)))
    self.safety.set_timer(40000)
    short = libsafety_py.make_CANPacket(0x161, 2, bytes(24))
    out = libsafety_py.make_CANPacket(0x161, 2, bytes(24))
    self.assertFalse(self.safety.safety_fwd_replace(short, out))
    self.assertEqual(bytes(out[0].data[0:24]), bytes(24))
    self.assertTrue(self._ccnc_frame(50000, 5)[2])

  def test_ccnc_gray_copy_needs_longitudinal(self):
    # without openpilot longitudinal no copy is accepted without control, even with the stock frame received
    if self.CCNC_DISPLAY_WITHOUT_CONTROL:
      self.skipTest("longitudinal mode")
    self.assertEqual(self._ccnc_display_cycles(1, 10, **self.CCNC_GRAY), [(False, False)] * 10)
    self.assertEqual(self._ccnc_display_cycles(11, 3), [(False, False)] * 3)

  def test_ccnc_gray_cruise_copy_without_control(self):
    self._ccnc_display_mode()
    self.safety.set_controls_allowed(False)
    cycles = self._ccnc_display_cycles(1, 20, **self.CCNC_GRAY)
    self.assertEqual(cycles, [(False, True)] + [(True, True)] * 19)
    self.assertFalse(self.safety.get_controls_allowed())
    # hidden icons, no set speed yet and other gap bars are display only too
    self.assertEqual(self._ccnc_display_cycles(21, 3, SETSPEED=0, SETSPEED_HUD=0, DISTANCE_CAR=0, LFA_ICON=0, DISTANCE=2),
                     [(True, True)] * 3)
    # an unchanged copy as well (the cluster gets the stock bytes)
    self.assertEqual(self._ccnc_display_cycles(24, 3), [(True, True), (False, True), (False, True)])
    # the ready set speed 0 gray before any set speed (janpoo 11/30 07:05 "0으로 해줘") is display only too
    self.assertEqual(self._ccnc_display_cycles(27, 3, **{**self.CCNC_GRAY, "SETSPEED_SPEED": 0}),
                     [(False, True), (True, True), (True, True)])

  def test_ccnc_copy_without_control_no_engaged_icons(self):
    self._ccnc_display_mode()
    # without control the copy may not look engaged
    for name, value in (("SETSPEED", 2), ("SETSPEED", 3), ("SETSPEED_HUD", 2), ("DISTANCE_CAR", 2), ("LFA_ICON", 2), ("LFA_ICON", 5),
                        ("NAV_ICON", 2), ("NAV_ICON", 4)):
      self._reset_safety_hooks()
      self._after_safety_reset()
      self.assertEqual(self._ccnc_display_cycles(1, 3, **self.CCNC_GRAY)[1:], [(True, True)] * 2, (name, value))
      self.assertEqual(self._ccnc_display_cycles(4, 1, **{**self.CCNC_GRAY, name: value}), [(True, False)], (name, value))
      # the refused copy ends the kept one: stock until a valid copy
      self.assertEqual(self._ccnc_display_cycles(5, 2, **self.CCNC_GRAY), [(False, True), (True, True)], (name, value))
      # with control the same copy is fine
      self.safety.set_controls_allowed(True)
      self.assertEqual(self._ccnc_display_cycles(7, 2, **{**self.CCNC_GRAY, name: value}), [(True, True)] * 2, (name, value))

  def test_ccnc_copy_without_control_keeps_other_signals(self):
    self._ccnc_display_mode()
    # every signal outside the cruise display, like the camera warnings, sounds and lane drawing, must stay stock
    sigs = self.packer.dbc.name_to_msg["CCNC_0x161"].sigs
    changed = [name for name in sigs if name not in self.CCNC_DISPLAY_SIGNALS]
    self.assertGreater(len(changed), 40)
    for name in changed:
      self._reset_safety_hooks()
      self._after_safety_reset()
      self._ccnc_display_cycles(1, 2, **self.CCNC_GRAY)
      stock = self._ccnc_values(3)[name] if name in self.CCNC_STOCK_OFF or name == "COUNTER" else 0
      other = (int(stock) + 1) % (1 << sigs[name].size)
      if name == "COUNTER":
        cycles = self._ccnc_display_cycles(3, 1, copy_counter_offset=1, **self.CCNC_GRAY)
      else:
        cycles = self._ccnc_display_cycles(3, 1, **{**self.CCNC_GRAY, name: other})
      self.assertEqual(cycles, [(True, False)], name)
      self.safety.set_controls_allowed(True)
      self.assertEqual(self._ccnc_display_cycles(4, 2, **{**self.CCNC_GRAY, name: other} if name != "COUNTER" else self.CCNC_GRAY),
                       [(False, True), (True, True)], name)

  def test_ccnc_copy_without_control_needs_camera_frame(self):
    self._ccnc_display_mode()
    # the comparison frame is the stock camera frame on bus 2 only
    self.assertEqual(self._ccnc_display_cycles(1, 5, stock_bus=0, **self.CCNC_GRAY), [(False, False)] * 5)
    # a copy of the previous stock frame no longer matches once the next one is received
    self._reset_safety_hooks()
    self._after_safety_reset()
    self._ccnc_display_cycles(1, 3, **self.CCNC_GRAY)
    self.assertEqual(self._ccnc_display_cycles(4, 1, copy_counter_offset=-1, **self.CCNC_GRAY), [(True, False)])

  def test_ccnc_gray_copy_then_control(self):
    self._ccnc_display_mode()
    # the gray copy keeps going into the stock frames when control comes and goes; engaged-looking copies need control
    self._ccnc_display_cycles(1, 2, **self.CCNC_GRAY)
    self.safety.set_controls_allowed(True)
    engaged = {**self.CCNC_GRAY, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "LFA_ICON": 2, "ALERTS_2": 0, "SOUNDS_2": 0}
    self.assertEqual(self._ccnc_display_cycles(3, 3, **engaged), [(True, True)] * 3)
    self.safety.set_controls_allowed(False)
    # the kept copy looks engaged: stock first, then the gray copy again
    self.assertEqual(self._ccnc_display_cycles(6, 3, **self.CCNC_GRAY), [(False, True), (True, True), (True, True)])

  def test_ccnc_engaged_gap_copy_needs_control(self):
    self._ccnc_display_mode()
    # KOVA 11/28: the engaged copy also shows the gap spacing and the followed lead (DISTANCE_SPACING, DISTANCE_LEAD),
    # after an automatic engage too; with control it goes into the stock frames, without control it is refused
    engaged_gap = {**self.CCNC_GRAY, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "DISTANCE_SPACING": 1,
                   "DISTANCE_LEAD": 2, "ALERTS_2": 0, "SOUNDS_2": 0}
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._ccnc_display_cycles(1, 4, **engaged_gap)[1:], [(True, True)] * 3)
    self.safety.set_controls_allowed(False)
    for frame, name in enumerate(("DISTANCE_SPACING", "DISTANCE_LEAD"), start=5):
      self.assertEqual(self._ccnc_display_cycles(frame, 1, **{**self.CCNC_GRAY, name: engaged_gap[name]}), [(False, False)], name)

  def test_ccnc_nav_icon_copy(self):
    self._ccnc_display_mode()
    # KOVA 11/28: the copy shows the NAV icon gray while ready (also over a hidden or green stock icon) and green only
    # while engaged with navigation info; gray or hidden is accepted without control, green or white only with control
    self.safety.set_controls_allowed(False)
    for frame, nav in enumerate((1, 0, 1), start=1):
      self.assertTrue(self._ccnc_display_cycles(frame, 1, **{**self.CCNC_GRAY, "NAV_ICON": nav})[0][1], nav)
    for i, nav in enumerate((2, 4, 3, 15)):
      # refused; the kept copy ends, stock until a gray copy again
      self.assertEqual(self._ccnc_display_cycles(4 + 3 * i, 1, **{**self.CCNC_GRAY, "NAV_ICON": nav}), [(True, False)], nav)
      self.assertEqual(self._ccnc_display_cycles(5 + 3 * i, 2, **{**self.CCNC_GRAY, "NAV_ICON": 1}), [(False, True), (True, True)], nav)
    self.assertFalse(self.safety.get_controls_allowed())
    engaged = {**self.CCNC_GRAY, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "DISTANCE_SPACING": 1, "NAV_ICON": 2,
               "ALERTS_2": 0, "SOUNDS_2": 0}
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._ccnc_display_cycles(16, 3, **engaged), [(True, True)] * 3)


class TestHyundaiCanfdAngleSteeringLong(HyundaiLongitudinalBase, TestHyundaiCanfdAngleSteering):

  SAFETY_PARAM = (HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC |
                  HyundaiSafetyFlags.CANFD_ANGLE_STEERING | HyundaiSafetyFlags.LONG)
  CCNC_DISPLAY_WITHOUT_CONTROL = True

  TX_MSGS = [[0xCB, 0], [0xEA, 2], [0x1A0, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0xCB, 0x1A0), 2: (0xEA,)}
  FWD_BLACKLISTED_ADDRS = {0: [0xEA], 2: [0xCB, 0x1A0]}

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)
  DISABLED_ECU_ACTUATION_MSG = (0x1A0, 0)

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "ACCMode": 1,
      "MainMode_ACC": 1,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self, ecu_disable=True):
    # This profile coexists with the stock ADAS/radar ECUs and must never send
    # diagnostic keepalive or disable traffic.
    super().test_tester_present_allowed(ecu_disable=False)

  def _hold_msg(self, accel, stop_req=True, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
      "ACCMode": 1,
      "MainMode_ACC": 1,
      "StopReq": 1 if stop_req else 0,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def _set_hold_speed(self, speed):
    for _ in range(8):
      self._rx(self._speed_msg(speed))

  def test_standstill_hold_without_controls(self):
    # KOVA kova_hillhold_fix_1201: the standstill hold frame (StopReq with a deceleration, never an acceleration) is
    # allowed without controls only while the car stands or rolls slower than 1.0 m/s
    for gas in (False, True):
      self._rx(self._user_gas_msg(gas))
      self.safety.set_controls_allowed(False)
      for speed, slow in ((0.0, True), (0.9, True), (1.2, False), (5.0, False)):
        self._set_hold_speed(speed)
        for accel in (-3.5, -2.0, -0.5, -0.01):
          self.assertEqual(slow, self._tx(self._hold_msg(accel)), (gas, speed, accel))
          self.assertEqual(slow, self._tx(self._hold_msg(-2.0, accel_value=accel)), (gas, speed, accel))
        self.assertTrue(self._tx(self._hold_msg(0.0)))
        # never an acceleration, never below the minimum, never without StopReq
        for raw, value, stop_req in ((0.5, 0.5, True), (0.01, -2.0, True), (-2.0, 0.01, True), (-3.6, -2.0, True),
                                     (-2.0, -3.6, True), (-2.0, -2.0, False), (-0.5, -0.5, False)):
          self.assertFalse(self._tx(self._hold_msg(raw, stop_req=stop_req, accel_value=value)), (gas, speed, raw, value))
    self._rx(self._user_gas_msg(0))

  def test_standstill_hold_acceleration_needs_controls(self):
    self._set_hold_speed(0.0)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._hold_msg(1.5)))
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._hold_msg(1.5)))
    self.assertFalse(self._tx(self._hold_msg(1.5, stop_req=False)))


class TestHyundaiCanfdAngleSteeringLongPedalResume(HyundaiCanfdPedalResumeBase, TestHyundaiCanfdAngleSteeringLong):
  """
    The automatic cruise MAIN start (ALT_EXP_PEDAL_RESUME, angle steering, openpilot longitudinal): panda follows the
    openpilot MAIN toggle (opendbc carstate driver_main_off) from the driver's own MAIN presses on the car bus, starting on.
    A press that turns it on while openpilot is not engaged allows controls at its release; a press that turns it off,
    or any press while openpilot is engaged, exits controls.
  """
  GAP = 3  # CRUISE_BUTTONS GAP_DIST

  def _main_ready(self, alt_exp=ALTERNATIVE_EXPERIENCE.PEDAL_RESUME, engaged=False, acc_enable=0, safety_param=None, main_off=True):
    self._pedal_resume(alt_exp, safety_param)
    self.safety.safety_heartbeat(engaged)
    self._rx(self._moving_msg(True))
    self._rx(self._tcs_msg(0, acc_enable))
    self._rx(self._button_msg(Buttons.NONE))
    if main_off:
      # the openpilot MAIN starts on (standby): the first driver press turns it off
      self._main_press()
      self.assertFalse(self.safety.get_controls_allowed())

  def _cam_main(self, on):
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", 2, {"MainMode_ACC": int(on)})))

  def _main_press(self, frames=3, buttons=Buttons.NONE, lfa_button=0):
    # a driver MAIN press is 3 CRUISE_BUTTONS frames 20 ms apart (rlog 7a4/7a5), then the idle frame
    for _ in range(frames):
      self._rx(self._button_msg(buttons, main_button=1, lfa_button=lfa_button))
      self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))

  def tearDown(self):
    self.safety.safety_heartbeat(False)
    super().tearDown()

  def _main_button_tap(self, lfa_button=0):
    # KOVA 11/30: here a press turns the openpilot MAIN off and pedal resume waits (test_main_cruise_off_refuses_resume_moments);
    # the second press turns it on again, so the inherited pedal resume tests still check that the MAIN button neither
    # blocks pedal resume nor clears the CANCEL block
    for _ in range(2):
      super()._main_button_tap(lfa_button)

  def test_main_cruise_on_press_allows_at_release(self):
    for moving in (True, False):
      for frames in (1, 3, 10):
        self._main_ready()
        self._rx(self._moving_msg(moving))
        self._main_press(frames)
        self.assertTrue(self.safety.get_controls_allowed())
        # only at the release frame
        self.safety.set_controls_allowed(False)
        for _ in range(10):
          self._rx(self._button_msg(Buttons.NONE))
        self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_release_restarts_heartbeat_count(self):
    # kova_safety_1203: the MAIN on release allows controls with a fresh heartbeat check count, like a pedal moment; without
    # the host engaging they still end at the 3rd check after the release
    self._main_ready()
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self.assertFalse(self.safety.get_controls_allowed())
    # allowed for 2 checks already without the host (the count would end them at the next check)
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._heartbeat_checks(2), [True, True])
    self._rx(self._button_msg(Buttons.NONE))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(self._heartbeat_checks(3), [True, True, False])
    # the host engages within the 3 checks after the release: stays
    self._main_press()
    self.assertFalse(self.safety.get_controls_allowed())
    self._main_press()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(self._heartbeat_checks(2), [True, True])
    self.safety.safety_heartbeat(True)
    self.assertEqual(self._heartbeat_checks(5), [True] * 5)
    self.safety.safety_heartbeat(False)

  def test_main_cruise_toggle_starts_on(self):
    # after the safety mode is set the openpilot MAIN is on (standby): the first press turns it off and exits controls,
    # the second turns it on, the third off again
    self._main_ready(main_off=False)
    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())
    self._main_press()
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_camera_main_does_not_matter(self):
    # the camera is kept in HDA: its MAIN does not tell the openpilot MAIN
    for cam_main in (False, True):
      self._main_ready()
      self._cam_main(cam_main)
      self._main_press()
      self.assertTrue(self.safety.get_controls_allowed())
      self._cam_main(not cam_main)
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_engaged_is_off(self):
    # openpilot engaged (heartbeat): the press is a MAIN off, also when the panda toggle says off
    for main_off in (False, True):
      self._main_ready(engaged=True, main_off=main_off)
      self.safety.set_controls_allowed(True)
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._button_msg(Buttons.NONE))
      self.assertFalse(self.safety.get_controls_allowed())
      # the next press with openpilot disengaged turns it on again
      self.safety.safety_heartbeat(False)
      self._main_press()
      self.assertTrue(self.safety.get_controls_allowed())

  def test_main_cruise_off_wins_while_allowed_by_pedal(self):
    # standby (MAIN on): controls allowed by a pedal moment, the MAIN press turns it off and exits them
    self._main_ready(main_off=False)
    self._gas_tap()
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_not_while_braking(self):
    for brake_at in ("press", "release", "held"):
      self._main_ready()
      if brake_at == "held":
        self._rx(self._tcs_msg(1))
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
      if brake_at == "press":
        self._rx(self._tcs_msg(1))
        self._rx(self._tcs_msg(0))  # a brake release is a pedal moment of its own
        self.safety.set_controls_allowed(False)
      if brake_at == "release":
        self._rx(self._tcs_msg(1))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertEqual(brake_at == "press", self.safety.get_controls_allowed())

  def test_main_cruise_cruise_unavailable(self):
    self._main_ready(acc_enable=1)
    self._main_press()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_other_button_in_press(self):
    for buttons, lfa in ((self.GAP, 0), (Buttons.CANCEL, 0), (Buttons.NONE, 1)):
      for at in ("first", "last"):
        self._main_ready()
        self._rx(self._button_msg(buttons if at == "first" else Buttons.NONE, main_button=1, lfa_button=lfa if at == "first" else 0))
        self._rx(self._button_msg(buttons if at == "last" else Buttons.NONE, main_button=1, lfa_button=lfa if at == "last" else 0))
        self._rx(self._button_msg(Buttons.NONE))
        self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_copy_alone_does_not_toggle(self):
    # host copies go to the camera bus: neither the accepted copy nor a frame seen on the camera bus allows controls
    # or turns the panda toggle
    for alt_exp in (ALTERNATIVE_EXPERIENCE.PEDAL_RESUME, ALTERNATIVE_EXPERIENCE.PEDAL_RESUME | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC):
      self._main_ready(alt_exp)
      for t_us in (0, 20000, 40000):
        self.safety.set_timer(t_us)
        self._tx(_hda_btn(self.packer, ADAPTIVE_CRUISE_MAIN_BTN=1))
      self._tx(_hda_btn(self.packer))
      self.assertFalse(self.safety.get_controls_allowed())
      for _ in range(3):
        self._rx(_hda_btn(self.packer, bus=2, ADAPTIVE_CRUISE_MAIN_BTN=1))
      self._rx(_hda_btn(self.packer, bus=2))
      self.assertFalse(self.safety.get_controls_allowed())
      # the driver press still turns it on afterwards
      self._main_press()
      self.assertTrue(self.safety.get_controls_allowed())

  def test_main_cruise_needs_flag(self):
    # without the automatic cruise flag the MAIN press neither allows nor exits controls (unchanged)
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC,
                    ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE):
      self._main_ready(alt_exp, main_off=False)
      for _ in range(2):
        self._main_press()
        self.assertFalse(self.safety.get_controls_allowed())
      self.safety.set_controls_allowed(True)
      for _ in range(2):
        self._main_press_held_allowed()

  def _main_press_held_allowed(self):
    for _ in range(3):
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
      self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))
    self.assertTrue(self.safety.get_controls_allowed())

  # KOVA 11/30 (janpoo 14:13): the moments that re-allow controls with the openpilot MAIN on (standby)
  RESUME_MOMENTS = ("gas_press", "gas_held", "gas_release", "brake_release", "set", "resume")

  def _resume_moment(self, moment):
    # the frames of one moment; returns controls_allowed after each frame (frames are made after the setup press, in order:
    # the packer counts the message counter when a frame is made)
    if moment == "gas_release":
      # released after a press held while controls were not allowed
      self._rx(self._user_gas_msg(1))
      self.safety.set_controls_allowed(False)
    if moment == "gas_press":
      frames = [self._user_gas_msg(1)]
    elif moment == "gas_held":
      frames = [self._user_gas_msg(1) for _ in range(10)]
    elif moment == "gas_release":
      frames = [self._user_gas_msg(0)]
    elif moment == "brake_release":
      frames = [self._tcs_msg(1), self._tcs_msg(0)]
    else:
      frames = [self._button_msg(Buttons.SET if moment == "set" else Buttons.RESUME), self._button_msg(Buttons.NONE)]
    allowed = []
    for msg in frames:
      self._rx(msg)
      allowed.append(self.safety.get_controls_allowed())
    if moment.startswith("gas"):
      self._rx(self._user_gas_msg(0))  # the accelerator ends released
    return allowed

  def test_main_cruise_off_refuses_resume_moments(self):
    # the driver turned the openpilot MAIN off: no pedal moment and no SET or RES release allows controls,
    # the MAIN press that turns it on again does, and then the same moments allow again
    for moment in self.RESUME_MOMENTS:
      self._main_ready()
      allowed = self._resume_moment(moment)
      self.assertFalse(any(allowed), moment)
      self.assertFalse(self.safety.get_controls_allowed(), moment)
      self._main_press()
      self.assertTrue(self.safety.get_controls_allowed(), moment)
      self.safety.set_controls_allowed(False)
      self.assertTrue(self._resume_moment(moment)[-1], moment)

  def test_main_cruise_off_while_gas_held(self):
    # MAIN off with the accelerator held: the held pedal does not allow controls again
    self._main_ready(main_off=False)
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self.assertFalse(self.safety.get_controls_allowed())
    for _ in range(10):
      self._rx(self._button_msg(Buttons.NONE))
      self._rx(self._user_gas_msg(1))
      self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._user_gas_msg(0))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_off_clears_controls_on_buttons(self):
    # with the MAIN off no cruise button frame keeps controls allowed
    self._main_ready()
    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_main_cruise_standby_after_ignition_allows_resume_moments(self):
    # the openpilot MAIN starts on (standby) after the safety mode is set: the moments allow as before
    for moment in self.RESUME_MOMENTS:
      self._main_ready(main_off=False)
      self.assertTrue(self._resume_moment(moment)[-1], moment)

  def test_main_cruise_off_keeps_always_on_lateral(self):
    # always-on lateral keeps steering while the driver turns the openpilot MAIN off and back on
    alt_exp = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
    self._main_ready(alt_exp, main_off=False)
    self._gas_tap()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_lateral_engaged())
    self._main_press()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_lateral_engaged())
    self.assertTrue(self._lateral_cmd_allowed())
    for moment in self.RESUME_MOMENTS:
      self.assertFalse(any(self._resume_moment(moment)), moment)
      self.assertFalse(self.safety.get_controls_allowed(), moment)
      self.assertTrue(self.safety.get_lateral_engaged(), moment)
      self.assertTrue(self._lateral_cmd_allowed(), moment)
    self._rx(self._tcs_msg(1))
    self.assertTrue(self._lateral_cmd_allowed())
    self._rx(self._tcs_msg(0))
    self._main_press()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._lateral_cmd_allowed())

  def test_main_cruise_off_lfa_still_engages_lateral(self):
    # with the MAIN off from the start the LFA button still turns always-on lateral on, without cruise controls
    alt_exp = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
    self._main_ready(alt_exp)
    self.assertFalse(self.safety.get_lateral_engaged())
    self._gas_tap()
    self.assertFalse(self.safety.get_lateral_engaged())
    self.assertFalse(self._lateral_cmd_allowed())
    self._rx(self._button_msg(Buttons.NONE, lfa_button=1))
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_lateral_engaged())
    self.assertTrue(self._lateral_cmd_allowed())

  def test_main_cruise_off_ccnc_lca_icons_with_always_on_lateral(self):
    # KOVA 12/01 (janpoo 12/01 00:52, decision 1 A): with the openpilot MAIN off always-on lateral keeps steering, and the host
    # copy with the lane lines and the LCA icons white (line seen, no lane change) or gray goes out in place of the stock
    # frame (lateral control allowed, no panda change); at standstill without lateral control the stock frame goes out
    alt_exp = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
    self._main_ready(alt_exp, main_off=False)
    self._gas_tap()
    self._main_press()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._lateral_cmd_allowed())
    lanes = {"LANELINE_LEFT": 2, "LANELINE_RIGHT": 0, "LCA_LEFT_ICON": 4, "LCA_RIGHT_ICON": 1, "LFA_ICON": 2}
    cycles = self._ccnc_display_cycles(1, 5, **lanes)
    self.assertEqual(cycles, [(False, True)] + [(True, True)] * 4)
    self._rx(self._moving_msg(False))
    self.assertFalse(self._lateral_cmd_allowed())
    self.assertEqual(self._ccnc_display_cycles(6, 3, **lanes), [(False, False)] * 3)

  def test_main_cruise_needs_longitudinal(self):
    self._main_ready(safety_param=self.SAFETY_PARAM & ~HyundaiSafetyFlags.LONG, main_off=False)
    for _ in range(2):
      self._main_press()
      self.assertFalse(self.safety.get_controls_allowed())


# Tests longitudinal for ICE, hybrid, EV cars with LFA steering
class TestHyundaiCanfdLFASteeringLongBase(HyundaiLongitudinalBase, TestHyundaiCanfdLFASteeringBase):

  FWD_BLACKLISTED_ADDRS = {2: [0x12a, 0x1e0, 0x1a0, 0x160]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1a0, 0x160)}  # LFA, LFAHDA_CLUSTER, SCC_CONTROL, ADRV_0x160

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)
  DISABLED_ECU_ACTUATION_MSG = (0x1a0, 0)

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | self.EXTRA_SAFETY_PARAM

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=not self.EXTRA_SAFETY_PARAM & HyundaiSafetyFlags.CAMERA_SCC)

  def test_standstill_hold_angle_steering_only(self):
    # KOVA kova_hillhold_fix_1201: without angle steering the standstill hold frame still needs controls
    values = {"aReqRaw": -2.0, "aReqValue": -2.0, "StopReq": 1}
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLong(TestHyundaiCanfdLFASteeringLongBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLong":
      raise unittest.SkipTest


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongAltButtons(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringAltButtonsBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def test_acc_cancel(self):
    # Alt buttons does not use SCC_CONTROL to cancel if longitudinal
    pass


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongPedalResume(HyundaiCanfdPedalResumeBase, TestHyundaiCanfdLFASteeringLongBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongPedalResume":
      raise unittest.SkipTest

  def test_main_cruise_needs_angle_steering(self):
    # the MAIN start is for angle steering (camera SCC) cars only: here a MAIN press neither allows nor exits controls
    self._rx(self._tcs_msg(0))
    for _ in range(2):
      for _ in range(3):
        self._rx(self._button_msg(Buttons.NONE, main_button=1))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertFalse(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(True)
    for _ in range(2):
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertTrue(self.safety.get_controls_allowed())


HYUNDAI_HDA_PRESS_HOLD_US = 40000  # hyundai_canfd.h HYUNDAI_CANFD_HDA_PRESS_HOLD_US
HYUNDAI_HDA_PRESS_GAP_US = 1000000  # hyundai_canfd.h HYUNDAI_CANFD_HDA_PRESS_GAP_US
HYUNDAI_DRIVER_PERIOD_US = 20000  # driver CRUISE_BUTTONS at 50 Hz
HYUNDAI_HDA_LFA_PRESS_COPIES = 10  # hyundai_canfd.h HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES
HYUNDAI_HDA_SPEED_PRESS_GAP_US = 300000  # hyundai_canfd.h HYUNDAI_CANFD_HDA_SPEED_PRESS_GAP_US
HYUNDAI_HDA_HOST_MAX_AGE_US = 45000  # hyundai_canfd.h HYUNDAI_CANFD_HDA_HOST_MAX_AGE_US
HYUNDAI_CAM_HDA_MAX_AGE_US = 200000  # hyundai_canfd.h HYUNDAI_CANFD_CAM_HDA_MAX_AGE_US
HYUNDAI_4B9_GAP_US = 50000  # hyundai_canfd.h HYUNDAI_CANFD_4B9_GAP_US
HYUNDAI_4B9_CAR_QUIET_US = 1000000  # hyundai_canfd.h HYUNDAI_CANFD_4B9_CAR_QUIET_US


def _hda_btn(packer, bus=2, **values):
  return packer.make_can_msg_safety("CRUISE_BUTTONS", bus, {"SET_ME_1": 1, **values})


def _hda_blocked_buttons(packer):
  msgs = [_hda_btn(packer),  # release (no button): not sent by openpilot, blocked
          _hda_btn(packer, ADAPTIVE_CRUISE_MAIN_BTN=1, LDA_BTN=1),
          _hda_btn(packer, SET_ME_1=0, ADAPTIVE_CRUISE_MAIN_BTN=1),
          _hda_btn(packer, NORMAL_CRUISE_MAIN_BTN=1),
          _hda_btn(packer, LEFT_PADDLE=1), _hda_btn(packer, RIGHT_PADDLE=1),
          _hda_btn(packer, ADAPTIVE_CRUISE_MAIN_BTN=1, LEFT_PADDLE=1), _hda_btn(packer, LDA_BTN=1, RIGHT_PADDLE=1),
          _hda_btn(packer, ADAPTIVE_CRUISE_MAIN_BTN=1, NORMAL_CRUISE_MAIN_BTN=1)]
  for btn in range(1, 8):  # RES, SET, GAP, CANCEL and the rest, alone and with MAIN or LFA
    msgs += [_hda_btn(packer, CRUISE_BUTTONS=btn), _hda_btn(packer, CRUISE_BUTTONS=btn, ADAPTIVE_CRUISE_MAIN_BTN=1),
             _hda_btn(packer, CRUISE_BUTTONS=btn, LDA_BTN=1)]
  return msgs


class TestHyundaiCanfdAngleSteeringLongStockHdaSync(TestHyundaiCanfdAngleSteeringLong):
  """ALT_EXP_STOCK_HDA_SYNC: openpilot may press only MAIN, LFA, SET (controls) or RES (controls, moving) towards the camera
  (bus 2). kova_hdasync_1201: panda keeps our frame and puts its button into the next idle driver frames it forwards to the
  camera (safety_tx_kept, safety_fwd_replace), the press limits count those frames."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
    self.out = []
    # kova_txfix_1202: the camera's own cruise engaged (SET and RES towards the camera need it, test_stock_hda_set_resume_need_camera_engaged)
    self._cam_scc_cnt = 0
    self._cam_scc(1)

  def _cam_scc(self, acc_mode, main_on=True):
    """The camera's own SCC_CONTROL on the camera bus (RX checked: counter and checksum)."""
    self._cam_scc_cnt = (self._cam_scc_cnt + 1) % 256
    values = {"MainMode_ACC": int(main_on), "ACCMode": acc_mode, "COUNTER": self._cam_scc_cnt}
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", 2, values)))

  def _driver_msg(self, counter=0, **values):
    """A driver CRUISE_BUTTONS frame on the car bus with the driver checksum (cruise_buttons_checksum)."""
    dat = bytearray(_hda_btn(self.packer, bus=0, COUNTER=counter % 15, **values)[0].data[0:8])
    dat[0] = cruise_buttons_checksum(dat)
    return libsafety_py.make_CANPacket(0x1CF, 0, bytes(dat))

  def _fwd_copy(self, msg):
    """The copy panda forwards to the camera after the safety mode changed it (fdcan.h, can_common.h can_fwd_replace)."""
    out = libsafety_py.make_CANPacket(msg[0].addr, 2, bytes(msg[0].data[0:8]))
    self.safety.safety_fwd_replace(msg, out)
    return bytes(out[0].data[0:8])

  # one driver frame on the car bus like panda: the forwarding decision, the RX hook, then the forwarded copy
  def _driver(self, t_us, counter=0, **values):
    self.safety.set_timer(t_us)
    forwarded = self.safety.safety_fwd_hook(0, 0x1CF) == 2
    msg = self._driver_msg(counter, **values)
    self._rx(msg)
    self.out.append(self._fwd_copy(msg) if forwarded else None)
    return forwarded

  def _out_buttons(self):
    """The button byte of each frame the camera got; the other bytes are the driver's and the checksum is valid."""
    buttons = []
    for dat in self.out:
      self.assertIsNotNone(dat)
      self.assertEqual(dat[0], cruise_buttons_checksum(dat))
      buttons.append(dat[2])
    return buttons

  def _press(self, t_us, counter=0, button="ADAPTIVE_CRUISE_MAIN_BTN"):
    self.safety.set_timer(t_us)
    value = Buttons.SET if button == "CRUISE_BUTTONS" else 1
    return self._keep(_hda_btn(self.packer, COUNTER=counter % 15, **{button: value}))

  def _keep(self, msg):
    """A host frame like the firmware: the TX hook, then safety_tx_kept (an accepted one is always kept, never sent)."""
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
      self.assertTrue(self.safety.safety_fwd_replace_source(msg))
    return accepted

  def test_stock_hda_main_lfa_press_allowed(self):
    t = 0
    self._driver(t)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for counter in range(16):
        t += HYUNDAI_HDA_PRESS_GAP_US  # one press of one button at most once a second
        self.assertTrue(self._press(t, counter, "ADAPTIVE_CRUISE_MAIN_BTN"))
        t += HYUNDAI_HDA_PRESS_GAP_US
        self.assertTrue(self._press(t, counter, "LDA_BTN"))

  def test_stock_hda_other_buttons_blocked(self):
    # the idle frame (no button) is allowed here: it only ends our button (see test_stock_hda_idle_host_frame)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.safety.set_cruise_engaged_prev(controls_allowed)
      self.assertTrue(self._tx(_hda_btn(self.packer)))
      for msg in _hda_blocked_buttons(self.packer)[1:]:
        allowed = controls_allowed and msg[0].data[2] == Buttons.SET  # SET alone with controls (not moving: no RES)
        self.assertEqual(self._tx(msg), allowed)

  def test_stock_hda_raw_bytes_checked(self):
    self._driver(0)
    for i, button in enumerate((0x08, 0x80)):
      self.safety.set_timer((i + 1) * HYUNDAI_HDA_PRESS_GAP_US)
      dat = bytearray([0x5A, 0x30, button, 0x20, 0, 0, 0, 0])  # checksum and counter are free
      self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(dat))))
      for idx, value in ((1, 0x01), (1, 0x08), (3, 0x21), (3, 0x00), (4, 0x01), (5, 0x80), (6, 0x01), (7, 0x01), (2, button | 0x10), (2, button | 0x40)):
        bad = bytearray(dat)
        bad[idx] = value
        self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(bad))), (idx, value))

  def test_stock_hda_press_only_towards_camera(self):
    for bus in (0, 1):
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, ADAPTIVE_CRUISE_MAIN_BTN=1)))
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, LDA_BTN=1)))

  def test_stock_hda_needs_flag(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, ALTERNATIVE_EXPERIENCE.PEDAL_RESUME):
      self.safety.set_alternative_experience(alt_exp)
      self.assertFalse(self._tx(_hda_btn(self.packer, ADAPTIVE_CRUISE_MAIN_BTN=1)))
      self.assertFalse(self._tx(_hda_btn(self.packer, LDA_BTN=1)))
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    self._driver(0)
    self.assertTrue(self._tx(_hda_btn(self.packer, LDA_BTN=1)))

  # *** kova_hdasync_1201: our button inside the driver frames to the camera (safety_fwd_replace), the driver first ***

  def _press_drive(self, phase_us=5000, copies=3, frames=8, button="ADAPTIVE_CRUISE_MAIN_BTN", start=0):
    # driver frames every 20 ms, a host press frame phase_us after driver frames 1 to copies: each one goes into the next
    # driver frame
    fwd, acc = [], []
    for k in range(frames):
      t = start + k * HYUNDAI_DRIVER_PERIOD_US
      fwd.append(self._driver(t, counter=k))
      if 1 <= k <= copies:
        acc.append(self._press(t + phase_us, counter=k + 1, button=button))
    return fwd, acc

  def test_stock_hda_press_in_driver_frames(self):
    for phase_us in (1000, 5000, 10000, 19000):
      self.setUp()
      fwd, acc = self._press_drive(phase_us)
      self.assertEqual(acc, [True] * 3, phase_us)
      # every driver frame goes to the camera, none is held back and no host frame goes out by itself
      self.assertEqual(fwd, [True] * 8, phase_us)
      self.assertEqual(self._out_buttons(), [0, 0, 0x08, 0x08, 0x08, 0, 0, 0], phase_us)
      for k, dat in enumerate(self.out):
        # the driver counter, timing and other bytes of every frame
        self.assertEqual(dat[1:2] + dat[3:], bytes(self._driver_msg(k)[0].data[1:2]) + bytes(self._driver_msg(k)[0].data[3:8]))

  def test_stock_hda_host_button_age(self):
    self._driver(0)
    self.assertTrue(self._press(5000))
    self._driver(5000 + HYUNDAI_HDA_HOST_MAX_AGE_US - 1, counter=1)  # reused for one more driver frame
    self._driver(5000 + HYUNDAI_HDA_HOST_MAX_AGE_US, counter=2)  # too old: the driver frame as it is
    self.assertEqual(self._out_buttons(), [0, 0x08, 0])
    self.assertEqual(self.out[2], bytes(self._driver_msg(2)[0].data[0:8]))

  def test_stock_hda_idle_host_frame(self):
    # the idle host frame ends our button at once (the release after a press)
    self._driver(0)
    self.assertTrue(self._press(5000))
    self._driver(20000, counter=1)
    self.safety.set_timer(25000)
    self.assertTrue(self._keep(_hda_btn(self.packer, COUNTER=2)))
    self._driver(40000, counter=2)
    self.assertEqual(self._out_buttons(), [0, 0x08, 0])
    self.assertEqual(self.out[2], bytes(self._driver_msg(2)[0].data[0:8]))

  def test_stock_hda_press_without_host_unchanged(self):
    for k in range(60):
      self.assertTrue(self._driver(k * HYUNDAI_DRIVER_PERIOD_US, counter=k))
      self.assertEqual(self.out[-1], bytes(self._driver_msg(k)[0].data[0:8]))
    for bus in (0, 1, 2):
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, CRUISE_BUTTONS=Buttons.RESUME)))
    # camera to car CRUISE_BUTTONS (none on this car) and other frames are never changed
    self.assertTrue(self._press(60 * HYUNDAI_DRIVER_PERIOD_US))
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1CF), 0)
    for addr, bus in ((0x1CF, 2), (0x1CF, 1), (0x1CE, 0), (0x1AA, 0)):
      msg = libsafety_py.make_CANPacket(addr, bus, bytes(self._driver_msg(1)[0].data[0:8]))
      out = libsafety_py.make_CANPacket(addr, bus, bytes(self._driver_msg(1)[0].data[0:8]))
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), (hex(addr), bus))
      self.assertEqual(bytes(out[0].data[0:8]), bytes(self._driver_msg(1)[0].data[0:8]))

  def test_stock_hda_press_flag_off_forwards(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, ALTERNATIVE_EXPERIENCE.PEDAL_RESUME,
                    ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD | ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR):
      self.setUp()
      self.safety.set_alternative_experience(alt_exp)
      fwd, acc = self._press_drive()
      self.assertEqual(acc, [False] * 3, alt_exp)
      self.assertEqual(fwd, [True] * 8, alt_exp)
      self.assertEqual(self._out_buttons(), [0] * 8, alt_exp)
      self.assertFalse(self.safety.safety_tx_kept(_hda_btn(self.packer, ADAPTIVE_CRUISE_MAIN_BTN=1)), alt_exp)
    # the flag turned off after a kept frame: the next driver frame goes to the camera unchanged
    self.setUp()
    self._driver(0)
    self.assertTrue(self._press(5000))
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertTrue(self._driver(20000, counter=1))
    self.assertEqual(self._out_buttons(), [0, 0])

  def test_stock_hda_press_driver_first(self):
    # a host frame before any driver frame is only kept, nothing goes out by itself
    self.assertTrue(self._press(0))
    for values in ({"ADAPTIVE_CRUISE_MAIN_BTN": 1}, {"LDA_BTN": 1}, {"CRUISE_BUTTONS": Buttons.SET},
                   {"NORMAL_CRUISE_MAIN_BTN": 1}, {"LEFT_PADDLE": 1}, {"RIGHT_PADDLE": 1}, {"SET_ME_1": 0}):
      self.setUp()
      self._driver(0)
      self.assertTrue(self._press(5000, button="LDA_BTN"))
      self._driver(20000, counter=1)
      self.assertTrue(self._press(25000, button="LDA_BTN"))
      self._driver(40000, counter=2, **values)  # the driver presses: his frame as it is
      self.assertTrue(self._press(45000, button="LDA_BTN"))
      self._driver(60000, counter=3)  # our press ended
      self.assertEqual(self.out[2], bytes(self._driver_msg(2, **values)[0].data[0:8]), values)
      self.assertEqual([self.out[1][2], self.out[3][2]], [0x80, 0], values)
      # a new press only a second after the start of the last one (20 ms)
      self.assertTrue(self._press(20000 + HYUNDAI_HDA_PRESS_GAP_US - 25000, button="LDA_BTN"))
      self._driver(20000 + HYUNDAI_HDA_PRESS_GAP_US - 20000, counter=4)
      self.assertTrue(self._press(20000 + HYUNDAI_HDA_PRESS_GAP_US - 5000, button="LDA_BTN"))
      self._driver(20000 + HYUNDAI_HDA_PRESS_GAP_US, counter=5)
      self.assertEqual([self.out[4][2], self.out[5][2]], [0, 0x80], values)
    # a driver frame with a checksum we do not know goes out unchanged, also while idle
    self.setUp()
    self._driver(0)
    self.assertTrue(self._press(5000))
    self.safety.set_timer(20000)
    dat = bytearray(self._driver_msg(1)[0].data[0:8])
    dat[0] ^= 0x01
    bad = libsafety_py.make_CANPacket(0x1CF, 0, bytes(dat))
    self._rx(bad)
    self.assertEqual(self._fwd_copy(bad), bytes(dat))

  def test_stock_hda_press_copy_limit(self):
    fwd, acc = self._press_drive(copies=4)
    self.assertEqual(acc, [True] * 4)  # all kept: the limit counts what reaches the camera
    self.assertEqual(self._out_buttons(), [0, 0, 0x08, 0x08, 0x08, 0, 0, 0])  # at most 3 per press
    # a new press only a second after the start of the last one (the first frame with our button, 40 ms)
    t0 = 2 * HYUNDAI_DRIVER_PERIOD_US
    self.assertTrue(self._press(t0 + HYUNDAI_HDA_PRESS_GAP_US - 10000, button="LDA_BTN"))
    self._driver(t0 + HYUNDAI_HDA_PRESS_GAP_US - 5000, counter=8)
    self.assertTrue(self._press(t0 + HYUNDAI_HDA_PRESS_GAP_US, button="LDA_BTN"))
    self._driver(t0 + HYUNDAI_HDA_PRESS_GAP_US + 5000, counter=9)
    self.assertEqual(self._out_buttons()[8:], [0, 0x80])
    # another button in the same press is refused, the same button goes on
    self.setUp()
    self._driver(0)
    self.assertTrue(self._press(5000))
    self._driver(20000, counter=1)
    self.assertTrue(self._press(25000, button="LDA_BTN"))
    self._driver(40000, counter=2)
    self.assertTrue(self._press(45000))
    self._driver(60000, counter=3)
    self.assertEqual(self._out_buttons(), [0, 0x08, 0, 0x08])

  # *** KOVA kova_camhda_1129: an LFA press like a driver LFA press (up to 10 frames, 0.2 s) with openpilot longitudinal ***

  def test_stock_hda_lfa_press_ten_copies(self):
    for phase_us in (1000, 5000, 19000):
      self.setUp()
      fwd, acc = self._press_drive(phase_us, copies=HYUNDAI_HDA_LFA_PRESS_COPIES + 1, frames=16, button="LDA_BTN")
      self.assertEqual(acc, [True] * (HYUNDAI_HDA_LFA_PRESS_COPIES + 1), phase_us)
      # driver frames 2 to 11 carry LFA, the 11th frame of the press goes out as it is
      self.assertEqual(self._out_buttons(), [0, 0] + [0x80] * HYUNDAI_HDA_LFA_PRESS_COPIES + [0] * 4, phase_us)

  def test_stock_hda_main_press_still_three_copies(self):
    for button, value in (("ADAPTIVE_CRUISE_MAIN_BTN", 0x08), ("CRUISE_BUTTONS", Buttons.SET)):
      self.setUp()
      self.safety.set_controls_allowed(True)  # SET only with controls
      fwd, acc = self._press_drive(copies=5, frames=10, button=button)
      self.assertEqual(acc, [True] * 5, button)
      self.assertEqual(self._out_buttons(), [0, 0] + [value] * 3 + [0] * 5, button)

  def test_stock_hda_lfa_press_gap_and_driver(self):
    fwd, acc = self._press_drive(copies=HYUNDAI_HDA_LFA_PRESS_COPIES, frames=12, button="LDA_BTN")
    self.assertEqual(self._out_buttons(), [0, 0] + [0x80] * HYUNDAI_HDA_LFA_PRESS_COPIES)
    # a new LFA press only a second after the start of the last one (40 ms)
    t0 = 2 * HYUNDAI_DRIVER_PERIOD_US
    self.assertTrue(self._press(t0 + HYUNDAI_HDA_PRESS_GAP_US - 10000, button="LDA_BTN"))
    self._driver(t0 + HYUNDAI_HDA_PRESS_GAP_US - 5000, counter=12)
    self.assertTrue(self._press(t0 + HYUNDAI_HDA_PRESS_GAP_US, button="LDA_BTN"))
    self._driver(t0 + HYUNDAI_HDA_PRESS_GAP_US + 5000, counter=13)
    self.assertEqual(self._out_buttons()[12:], [0, 0x80])
    # the driver presses during our LFA press: his frame goes out as it is and the press ends
    self.setUp()
    self._driver(0, counter=0)
    for k in range(1, 5):
      self.assertTrue(self._press((k - 1) * HYUNDAI_DRIVER_PERIOD_US + 5000, counter=k, button="LDA_BTN"), k)
      self._driver(k * HYUNDAI_DRIVER_PERIOD_US, counter=k)
    self.assertTrue(self._press(4 * HYUNDAI_DRIVER_PERIOD_US + 5000, counter=5, button="LDA_BTN"))
    self._driver(5 * HYUNDAI_DRIVER_PERIOD_US, counter=5, LDA_BTN=1)
    self.assertTrue(self._press(5 * HYUNDAI_DRIVER_PERIOD_US + 5000, counter=6, button="LDA_BTN"))
    self._driver(6 * HYUNDAI_DRIVER_PERIOD_US, counter=6)
    self.assertEqual(self.out[5], bytes(self._driver_msg(5, LDA_BTN=1)[0].data[0:8]))
    self.assertEqual([dat[2] for dat in self.out], [0, 0x80, 0x80, 0x80, 0x80, 0x80, 0])

  def test_stock_hda_lfa_press_ten_copies_needs_flag(self):
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    fwd, acc = self._press_drive(copies=HYUNDAI_HDA_LFA_PRESS_COPIES, frames=12, button="LDA_BTN")
    self.assertEqual(acc, [False] * HYUNDAI_HDA_LFA_PRESS_COPIES)
    self.assertEqual(fwd, [True] * 12)
    self.assertEqual(self._out_buttons(), [0] * 12)

  def test_stock_hda_set_rechecked_at_driver_frame(self):
    # SET goes into a driver frame only while controls are still allowed then
    self.safety.set_controls_allowed(True)
    self._driver(0)
    self.assertTrue(self._press(5000, button="CRUISE_BUTTONS"))
    self.safety.set_controls_allowed(False)
    self._driver(20000, counter=1)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._press(25000, button="CRUISE_BUTTONS"))
    self._driver(40000, counter=2)
    self.assertEqual(self._out_buttons(), [0, 0, Buttons.SET])

  # *** kova_hdasync_1201: the carrot 0x4B9 wake up frames while the camera HDA is off ***

  WAKE_4B9 = bytes([0x00, 0x00, 0x80, 0x8A, 0x32, 0x30, 0x01, 0x00])
  FF_4B9 = bytes([0xFF] * 8)

  def _cam_hda(self, t_us, mode):
    self.safety.set_timer(t_us)
    self._rx(self.packer.make_can_msg_safety("LFAHDA_CLUSTER", 2, {"NEW_SIGNAL_2": mode & 1, "HDA_ICON": mode >> 1}))

  def _4b9(self, t_us, dat, bus=2):
    self.safety.set_timer(t_us)
    return self._tx(libsafety_py.make_CANPacket(0x4B9, bus, dat))

  def test_4b9_only_while_camera_hda_off(self):
    self.assertFalse(self._4b9(0, self.WAKE_4B9))  # no camera frame yet
    t = 0
    for mode in (1, 2, 3):
      t += 1000000
      self._cam_hda(t, mode)
      self.assertFalse(self._4b9(t + 1000, self.WAKE_4B9), mode)
      self.assertFalse(self._4b9(t + 60000, self.FF_4B9), mode)
    t += 1000000
    self._cam_hda(t, 0)
    self.assertTrue(self._4b9(t + 1000, self.WAKE_4B9))
    self.assertTrue(self._4b9(t + 51000, self.FF_4B9))
    for k, bad in enumerate((bytes(8), self.WAKE_4B9[:7] + b"\x01", b"\xfe" + self.FF_4B9[1:], self.FF_4B9[:4] + bytes(4))):
      self.assertFalse(self._4b9(t + 102000 + k * 51000, bad), k)
    # the camera frame too old
    self.assertFalse(self._4b9(t + HYUNDAI_CAM_HDA_MAX_AGE_US, self.WAKE_4B9))
    for bus in (0, 1):
      self._cam_hda(t + 2000000, 0)
      self.assertFalse(self._4b9(t + 2001000 + bus * 100000, self.WAKE_4B9, bus=bus), bus)
    # the car's own 0x4B9 is forwarded unchanged
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x4B9), 2)

  def test_4b9_rate(self):
    # three wake up and three 0xFF frames 0.1 s apart every 5 s like carrot; at most 6 per 4.5 s and 50 ms apart
    for start in (0, 5000000, 10000000):
      for k in range(6):
        t = start + k * 100000
        self._cam_hda(t, 0)
        self.assertTrue(self._4b9(t + 1000, self.WAKE_4B9 if k < 3 else self.FF_4B9), (start, k))
      self.assertFalse(self._4b9(start + 700000, self.FF_4B9), start)  # a 7th in the window
    self._cam_hda(20000000, 0)
    self.assertTrue(self._4b9(20001000, self.WAKE_4B9))
    self.assertFalse(self._4b9(20001000 + HYUNDAI_4B9_GAP_US - 1, self.WAKE_4B9))
    self.assertTrue(self._4b9(20001000 + HYUNDAI_4B9_GAP_US, self.WAKE_4B9))

  def test_4b9_car_quiet(self):
    self._cam_hda(1000000, 0)
    self.safety.set_timer(1000000)
    self._rx(libsafety_py.make_CANPacket(0x4B9, 0, b"\x00\x00\x39\x06\x11\x30\xfc\xff"))
    for dt in (1000, 500000, HYUNDAI_4B9_CAR_QUIET_US - 1):
      self._cam_hda(1000000 + dt, 0)
      self.assertFalse(self._4b9(1000000 + dt, self.WAKE_4B9), dt)
    self._cam_hda(1000000 + HYUNDAI_4B9_CAR_QUIET_US, 0)
    self.assertTrue(self._4b9(1000000 + HYUNDAI_4B9_CAR_QUIET_US, self.WAKE_4B9))

  def test_4b9_needs_flag(self):
    self._cam_hda(0, 0)
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL):
      self.safety.set_alternative_experience(alt_exp)
      self.assertFalse(self._4b9(1000, self.WAKE_4B9), alt_exp)
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
    self.assertTrue(self._4b9(1000, self.WAKE_4B9))

  def test_stock_hda_kept_and_replaced_only_cruise_buttons(self):
    # other frames are not kept as our button and never only give bytes
    for addr, bus, size in ((0x1CF, 0, 8), (0x1CE, 2, 8), (0x165, 0, 24)):
      msg = libsafety_py.make_CANPacket(addr, bus, bytes(size))
      self.assertFalse(self.safety.safety_tx_kept(msg), hex(addr))
      self.assertFalse(self.safety.safety_fwd_replace_source(msg), hex(addr))
    # a CRUISE_BUTTONS the TX hook refuses is never asked by the firmware; kept here, its button is not used
    self._driver(0)
    self.assertTrue(self.safety.safety_tx_kept(_hda_btn(self.packer, CRUISE_BUTTONS=Buttons.CANCEL)))
    self._driver(20000, counter=1)
    self.assertEqual(self._out_buttons(), [0, 0])
    # a driver CRUISE_BUTTONS of another length is never changed
    self.assertTrue(self._press(25000))
    dat = bytes(self._driver_msg(2)[0].data[0:8]) + bytes(4)
    msg = libsafety_py.make_CANPacket(0x1CF, 0, dat)
    out = libsafety_py.make_CANPacket(0x1CF, 2, dat)
    self.assertFalse(self.safety.safety_fwd_replace(msg, out))
    self.assertEqual(bytes(out[0].data[0:12]), dat)

  def test_4b9_camera_checksum(self):
    # a camera LFAHDA_CLUSTER with a wrong checksum or on another bus is not read, nor a 0x4B9 from the camera bus
    msg = self.packer.make_can_msg_safety("LFAHDA_CLUSTER", 2, {})
    dat = bytearray(msg[0].data[0:16])
    dat[0] ^= 0x01
    self.safety.set_timer(0)
    self._rx(libsafety_py.make_CANPacket(0x1E0, 2, bytes(dat)))
    self._rx(self.packer.make_can_msg_safety("LFAHDA_CLUSTER", 0, {}))
    self.assertFalse(self._4b9(1000, self.WAKE_4B9))
    self._cam_hda(2000000, 0)
    self.safety.set_timer(2000000)
    self._rx(libsafety_py.make_CANPacket(0x4B9, 2, self.FF_4B9))
    self.assertTrue(self._4b9(2001000, self.WAKE_4B9))

  # *** KOVA kova_camhda_1129: without control authority the cluster copy may hide the camera HDA icon and lead ***

  CCNC_STOCK_HDA = {"SETSPEED": 1, "SETSPEED_HUD": 1, "DISTANCE_CAR": 1, "DISTANCE": 4, "SETSPEED_SPEED": 40, "LFA_ICON": 1,
                    "LKA_ICON": 3, "FCA_ICON": 1, "HDA_ICON": 2, "DISTANCE_LEAD": 2, "DISTANCE_SPACING": 1, "NAV_ICON": 1}
  CCNC_HIDDEN = {"HDA_ICON": 0, "DISTANCE_LEAD": 0, "DISTANCE_SPACING": 0}

  def _hide_cycles(self, start, frames, **values):
    self.CCNC_STOCK_OFF = self.CCNC_STOCK_HDA  # the kept camera draws its own green HDA and followed lead
    return self._ccnc_display_cycles(start, frames, **{**self.CCNC_GRAY, **values})

  def test_ccnc_hide_hda_and_lead_without_control(self):
    self.safety.set_controls_allowed(False)
    cycles = self._hide_cycles(1, 6, **self.CCNC_HIDDEN)
    self.assertEqual(cycles, [(False, True)] + [(True, True)] * 5)
    self.assertFalse(self.safety.get_controls_allowed())
    for i, (name, value) in enumerate(self.CCNC_HIDDEN.items()):  # each alone, the others stock
      self.assertEqual(self._hide_cycles(7 + 3 * i, 3, **{name: value}), [(True, True)] * 3, name)
    # unchanged (the kept copy from frame 15 still hides the spacing)
    self.assertEqual(self._hide_cycles(16, 3), [(True, True), (False, True), (False, True)])

  def test_ccnc_hide_only_without_control(self):
    # other values than 0 or stock are refused without control: nothing looks engaged
    # (HDA_ICON 1 gray is allowed since kova_standby_1130, test_ccnc_gray_hda_without_control)
    for name, value in (("HDA_ICON", 3), ("HDA_ICON", 5), ("DISTANCE_LEAD", 1), ("DISTANCE_LEAD", 3),
                        ("DISTANCE_SPACING", 2), ("DISTANCE_SPACING", 15)):
      self._reset_safety_hooks()
      self._after_safety_reset()
      self.assertEqual(self._hide_cycles(1, 3)[1:], [(False, True)] * 2, (name, value))
      self.assertEqual(self._hide_cycles(4, 1, **{name: value}), [(False, False)], (name, value))
      self.assertEqual(self._hide_cycles(5, 2), [(False, True), (False, True)], (name, value))
      self.safety.set_controls_allowed(True)  # with control the same copy is fine
      self.assertEqual(self._hide_cycles(7, 2, **{name: value}), [(False, True), (True, True)], (name, value))

  def test_ccnc_gray_hda_without_control(self):
    # KOVA kova_standby_1130 (janpoo 11/30 05:58): with the openpilot MAIN ready the cluster HDA icon stays gray without
    # control authority, whatever the camera HDA icon (hidden, gray or green); green and other values still need control
    for stock_hda in (0, 1, 2):
      self._reset_safety_hooks()
      self._after_safety_reset()
      self.safety.set_controls_allowed(False)
      self.CCNC_STOCK_HDA = {**TestHyundaiCanfdAngleSteeringLongStockHdaSync.CCNC_STOCK_HDA, "HDA_ICON": stock_hda}
      cycles = self._hide_cycles(1, 4, HDA_ICON=1, DISTANCE_LEAD=0, DISTANCE_SPACING=0)
      self.assertEqual(cycles, [(False, True)] + [(True, True)] * 3, stock_hda)
      self.assertFalse(self.safety.get_controls_allowed())
      frame = 5
      for value in (2, 3, 5):
        if value == stock_hda:
          continue
        # the frame carries the kept copy (gray HDA, hidden lead) only right after the cycles above
        self.assertEqual(self._hide_cycles(frame, 1, HDA_ICON=value), [(frame == 5, False)], (stock_hda, value))
        self.assertEqual(self._hide_cycles(frame + 1, 2), [(False, True), (False, True)], (stock_hda, value))
        frame += 3

  def test_ccnc_gray_hda_needs_flag(self):
    # without ALT_EXP_STOCK_HDA_SYNC a gray HDA icon other than the stock one is refused without control
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(self._hide_cycles(1, 3)[1:], [(False, True)] * 2)
    self.assertEqual(self._hide_cycles(4, 1, HDA_ICON=1), [(False, False)])

  def test_ccnc_hide_needs_flag(self):
    # without ALT_EXP_STOCK_HDA_SYNC the HDA icon and lead stay stock without control
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(self._hide_cycles(1, 3)[1:], [(False, True)] * 2)
    for i, (name, value) in enumerate(self.CCNC_HIDDEN.items()):
      self.assertEqual(self._hide_cycles(4 + 3 * i, 1, **{name: value}), [(False, False)], name)
      self.assertEqual(self._hide_cycles(5 + 3 * i, 2), [(False, True), (False, True)], name)

  def test_stock_hda_set_press_only_with_controls(self):
    # SET towards the camera (its cruise standby after a brake) only while controls are allowed (kova_cluster_1129)
    t = 0
    self._driver(t)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for counter in range(16):
        t += HYUNDAI_HDA_PRESS_GAP_US
        self.assertEqual(self._press(t, counter, "CRUISE_BUTTONS"), controls_allowed, (controls_allowed, counter))
    self.safety.set_controls_allowed(True)
    for bad in (_hda_btn(self.packer, CRUISE_BUTTONS=Buttons.SET, ADAPTIVE_CRUISE_MAIN_BTN=1),
                _hda_btn(self.packer, CRUISE_BUTTONS=Buttons.SET, LDA_BTN=1),
                _hda_btn(self.packer, CRUISE_BUTTONS=Buttons.SET, SET_ME_1=0),
                _hda_btn(self.packer, CRUISE_BUTTONS=Buttons.SET, LEFT_PADDLE=1),
                _hda_btn(self.packer, CRUISE_BUTTONS=Buttons.SET, NORMAL_CRUISE_MAIN_BTN=1),
                _hda_btn(self.packer, bus=0, CRUISE_BUTTONS=Buttons.SET), _hda_btn(self.packer, bus=1, CRUISE_BUTTONS=Buttons.SET)):
      t += HYUNDAI_HDA_PRESS_GAP_US
      self.safety.set_timer(t)
      self.assertFalse(self._tx(bad))
    for btn in (1, 3, 4, 5, 6, 7):  # only SET: RES (here standing still), GAP, CANCEL and the rest stay blocked
      t += HYUNDAI_HDA_PRESS_GAP_US
      self.safety.set_timer(t)
      self.assertFalse(self.safety.get_vehicle_moving())
      self.assertFalse(self._tx(_hda_btn(self.packer, CRUISE_BUTTONS=btn)), btn)

  def test_stock_hda_set_press_raw_bytes_checked(self):
    self._driver(0)
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(HYUNDAI_HDA_PRESS_GAP_US)
    dat = bytearray([0x5A, 0x30, 0x02, 0x20, 0, 0, 0, 0])  # SET, checksum and counter are free
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(dat))))
    for idx, value in ((1, 0x01), (3, 0x21), (3, 0x00), (4, 0x01), (5, 0x80), (6, 0x01), (7, 0x01), (2, 0x0A), (2, 0x82), (2, 0x12)):
      bad = bytearray(dat)
      bad[idx] = value
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(bad))), (idx, value))

  def test_stock_hda_set_press_keeps_controls(self):
    # a SET copy goes to the camera bus only: it neither allows nor ends controls (the rx hook reads the car bus)
    t, counter = 0, 0
    self._driver(t)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      accepted = 0
      for _ in range(3):
        t += HYUNDAI_HDA_PRESS_GAP_US
        accepted += self._press(t, counter + 1, "CRUISE_BUTTONS")
        t += 20000
        counter += 1
        self._driver(t, counter)
      self.assertEqual(accepted, 3 if controls_allowed else 0)
      self.assertEqual(self.safety.get_controls_allowed(), controls_allowed)

  def test_stock_hda_set_resume_need_camera_engaged(self):
    # kova_txfix_1202 (plan 2B) had SET and RES only while the camera cruise was engaged. kova_hdaset_1202 (janpoo 12/02 10:27,
    # plan 1A): SET in every camera cruise state again (off, standby, engaged, MAIN off) while controls are allowed, so the host
    # keeps the camera cruise engaged behind openpilot; RES still only while the camera cruise is engaged (MAIN on, ACCMode 1)
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    t = 0
    self._driver(t)
    for acc_mode, main_on, resume_allowed in ((1, True, True), (4, True, False), (2, True, False), (0, True, False),
                                              (0, False, False), (1, False, False), (1, True, True)):
      self._cam_scc(acc_mode, main_on)
      for btn, allowed in ((Buttons.SET, True), (Buttons.RESUME, resume_allowed)):
        t += HYUNDAI_HDA_PRESS_GAP_US
        self.assertEqual(self._speed_press(t, 1, btn), allowed, (acc_mode, main_on, btn))
    # checked again when the button goes into the driver frame: SET still goes in with the camera in standby, RES does not
    t += HYUNDAI_HDA_PRESS_GAP_US
    self.assertTrue(self._speed_press(t, 2, Buttons.RESUME))
    self._cam_scc(4)
    self._driver(t + 5000, counter=3)
    self.assertEqual(self.out[-1][2], 0)
    t += HYUNDAI_HDA_PRESS_GAP_US
    self.assertTrue(self._speed_press(t, 4, Buttons.SET))
    self._driver(t + 5000, counter=5)
    self.assertEqual(self.out[-1][2], Buttons.SET)
    # MAIN and LFA presses do not depend on it
    t += HYUNDAI_HDA_PRESS_GAP_US
    self.assertTrue(self._press(t, 6, "LDA_BTN"))
    self._driver(t + 5000, counter=7)
    self.assertEqual(self.out[-1][2], 0x80)

  def test_stock_hda_set_any_camera_state_needs_controls(self):
    # kova_hdaset_1202: the SET accepted in every camera cruise state is still refused without controls, also into the driver
    # frame (checked again there), and a controls loss between keeping and forwarding ends it
    self._rx(self._moving_msg(True))
    t = 0
    self._driver(t)
    counter = 0  # the driver counter goes up by one per driver frame (RX checked)
    for acc_mode, main_on in ((1, True), (4, True), (2, True), (0, True), (0, False)):
      self._cam_scc(acc_mode, main_on)
      for controls_allowed in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        t += HYUNDAI_HDA_PRESS_GAP_US
        self.assertEqual(self._speed_press(t, counter + 1, Buttons.SET), controls_allowed, (acc_mode, main_on))
        counter += 1
        self._driver(t + 5000, counter=counter)
        self.assertEqual(self.out[-1][2], Buttons.SET if controls_allowed else 0, (acc_mode, main_on, controls_allowed))
    self.safety.set_controls_allowed(True)
    self._cam_scc(4)
    t += HYUNDAI_HDA_PRESS_GAP_US
    self.assertTrue(self._speed_press(t, counter + 1, Buttons.SET))
    self.safety.set_controls_allowed(False)
    self._driver(t + 5000, counter=counter + 1)
    self.assertEqual(self.out[-1][2], 0)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stock_hda_cancel_resume_still_blocked(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_cruise_engaged_prev(True)
    for bus in (0, 1, 2):
      for btn in (Buttons.CANCEL, Buttons.RESUME):
        self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, CRUISE_BUTTONS=btn)))

  # *** camera set speed sync (kova_camsync_1129): RES (+) and SET (-) copies step the camera VSetDis to openpilot's ***

  def _speed_press(self, t_us, counter, btn):
    self.safety.set_timer(t_us)
    return self._keep(_hda_btn(self.packer, COUNTER=counter % 15, CRUISE_BUTTONS=btn))

  def test_stock_hda_resume_press_only_with_controls_moving(self):
    # RES towards the camera only while controls are allowed and the car moves (a stock + at standstill is a resume)
    t = 0
    self._driver(t)
    for controls_allowed in (False, True):
      for moving in (False, True):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._moving_msg(moving))
        self.assertEqual(self.safety.get_vehicle_moving(), moving)
        for counter in range(16):
          t += HYUNDAI_HDA_PRESS_GAP_US
          self.assertEqual(self._speed_press(t, counter, Buttons.RESUME), controls_allowed and moving,
                           (controls_allowed, moving, counter))
          # SET (-) as before: controls allowed, also standing still
          t += HYUNDAI_HDA_PRESS_GAP_US
          self.assertEqual(self._speed_press(t, counter, Buttons.SET), controls_allowed, (controls_allowed, moving, counter))

  def test_stock_hda_resume_press_raw_bytes_checked(self):
    self._driver(0)
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(HYUNDAI_HDA_PRESS_GAP_US)
    dat = bytearray([0x5A, 0x30, 0x01, 0x20, 0, 0, 0, 0])  # RES, checksum and counter are free
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(dat))))
    for i, (idx, value) in enumerate(((1, 0x01), (3, 0x21), (3, 0x00), (4, 0x01), (5, 0x80), (6, 0x01), (7, 0x01), (2, 0x09),
                                      (2, 0x81), (2, 0x11), (2, 0x03), (2, 0x05))):
      self.safety.set_timer((i + 2) * HYUNDAI_HDA_PRESS_GAP_US)  # a new press each time: only the bytes refuse it
      bad = bytearray(dat)
      bad[idx] = value
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(bad))), (idx, value))
    for bus in (0, 1):
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x1CF, bus, bytes(dat))), bus)
    self.safety.set_timer(20 * HYUNDAI_HDA_PRESS_GAP_US)
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x1CF, 2, bytes(dat))))

  def test_stock_hda_resume_press_needs_flag_and_longitudinal_config(self):
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, ALTERNATIVE_EXPERIENCE.PEDAL_RESUME,
                    ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD | ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR):
      self.safety.set_alternative_experience(alt_exp)
      self._driver(0)
      self.assertFalse(self._speed_press(HYUNDAI_HDA_PRESS_GAP_US, 1, Buttons.RESUME), alt_exp)
      self.assertTrue(self.safety.get_controls_allowed())

  def _speed_hit(self, t_us, btn):
    """A host +/- frame at t_us, then a driver frame 5 ms later: the button byte the camera got."""
    self._speed_press(t_us, 0, btn)
    self._driver(t_us + 5000, counter=len(self.out))
    return self.out[-1][2]

  def _press_hit(self, t_us, button):
    """A host MAIN or LFA frame at t_us, then a driver frame 5 ms later: the button byte the camera got."""
    self._press(t_us, 0, button)
    self._driver(t_us + 5000, counter=len(self.out))
    return self.out[-1][2]

  def test_stock_hda_resume_press_driver_overlap(self):
    # a driver frame with a button (the driver presses + or -) goes to the camera as it is, our press after his release
    for driver_btn in (Buttons.RESUME, Buttons.SET, Buttons.CANCEL, 3):  # 3 = GAP
      for btn in (Buttons.RESUME, Buttons.SET):
        self.setUp()
        self._rx(self._moving_msg(True))
        self._driver(0, counter=0, CRUISE_BUTTONS=driver_btn)
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._speed_press(5000, 1, btn), (driver_btn, btn))
        self._driver(20000, counter=1, CRUISE_BUTTONS=driver_btn)
        self.assertEqual(self.out[1], bytes(self._driver_msg(1, CRUISE_BUTTONS=driver_btn)[0].data[0:8]), (driver_btn, btn))
        # the driver released: the next press goes out (a driver CANCEL ended controls, allowed again here)
        self._driver(40000, counter=2)
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._speed_press(45000, 3, btn), (driver_btn, btn))
        self._driver(60000, counter=3)
        self.assertEqual(self.out[3][2], btn, (driver_btn, btn))

  def test_stock_hda_resume_press_copy_limit(self):
    # like every press: 3 frames of one button, a new press only a second after the start of the last one
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    fwd, acc = self._press_drive(copies=4, button="CRUISE_BUTTONS")  # SET (_press sends SET)
    self.assertEqual(acc, [True] * 4)
    self.assertEqual(self._out_buttons(), [0, 0] + [Buttons.SET] * 3 + [0] * 3)
    self.setUp()
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    self._driver(0, counter=0)
    for k in range(4):
      self.assertTrue(self._speed_press(5000 + k * HYUNDAI_DRIVER_PERIOD_US, k + 1, Buttons.RESUME), k)
      self._driver((k + 1) * HYUNDAI_DRIVER_PERIOD_US, counter=k + 1)
    self.assertEqual(self._out_buttons(), [0] + [Buttons.RESUME] * 3 + [0])  # a 4th frame goes out as it is
    # SET right after RES is another button in the same press: refused until 0.3 s after the start of the RES press, then a
    # new +/- press (carrot presses every 0.3 s, janpoo 11/30 00:22)
    start = HYUNDAI_DRIVER_PERIOD_US
    self.assertEqual(self._speed_hit(start + HYUNDAI_HDA_SPEED_PRESS_GAP_US - 10000, Buttons.SET), 0)
    self.assertEqual(self._speed_hit(start + HYUNDAI_HDA_SPEED_PRESS_GAP_US - 5000, Buttons.SET), Buttons.SET)
    start += HYUNDAI_HDA_SPEED_PRESS_GAP_US
    self.assertEqual(self._speed_hit(start + HYUNDAI_HDA_SPEED_PRESS_GAP_US - 10000, Buttons.RESUME), 0)
    self.assertEqual(self._speed_hit(start + HYUNDAI_HDA_SPEED_PRESS_GAP_US - 5000, Buttons.RESUME), Buttons.RESUME)

  def test_stock_hda_speed_press_gap(self):
    # kova_camhda_1129 step 2 (janpoo 11/30 00:22): +/- after +/- 0.3 s; MAIN or LFA after +/- and +/- after MAIN or LFA 1 s,
    # counted from the first frame of a press that reached the camera
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    self._driver(0)
    t = 1000
    sg = HYUNDAI_HDA_SPEED_PRESS_GAP_US
    order = (Buttons.RESUME, Buttons.RESUME, Buttons.SET, Buttons.RESUME, Buttons.SET, Buttons.SET)
    for k, btn in enumerate(order):
      if k:
        other = Buttons.SET if order[k - 1] == Buttons.RESUME else Buttons.RESUME  # another button inside the last press
        self.assertEqual(self._speed_hit(t + k * sg - 6000, other), 0, k)
      self.assertEqual(self._speed_hit(t + k * sg, btn), btn, k)
    last = t + 5 * sg + 5000  # the first frame of the last SET press
    for button in ("ADAPTIVE_CRUISE_MAIN_BTN", "LDA_BTN"):
      self.assertEqual(self._press_hit(last + sg - 5000, button), 0, button)
      self.assertEqual(self._press_hit(last + HYUNDAI_HDA_PRESS_GAP_US - 10000, button), 0, button)
    self.assertEqual(self._press_hit(last + HYUNDAI_HDA_PRESS_GAP_US - 5000, "LDA_BTN"), 0x80)
    lfa = last + HYUNDAI_HDA_PRESS_GAP_US
    self.assertEqual(self._speed_hit(lfa + sg - 5000, Buttons.RESUME), 0)
    self.assertEqual(self._speed_hit(lfa + HYUNDAI_HDA_PRESS_GAP_US - 10000, Buttons.SET), 0)
    self.assertEqual(self._speed_hit(lfa + HYUNDAI_HDA_PRESS_GAP_US - 5000, Buttons.SET), Buttons.SET)

  def test_stock_hda_speed_press_gap_driver(self):
    # the 0.3 s gap does not change the driver rules: his frames go to the camera as they are and end our press
    self._rx(self._moving_msg(True))
    self.safety.set_controls_allowed(True)
    self._driver(0, counter=0)
    self.assertEqual(self._speed_hit(5000, Buttons.RESUME), Buttons.RESUME)  # the press starts at 10 ms
    self._driver(30000, counter=2, CRUISE_BUTTONS=Buttons.SET)
    self.assertEqual(self.out[-1], bytes(self._driver_msg(2, CRUISE_BUTTONS=Buttons.SET)[0].data[0:8]))
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._speed_hit(31000, Buttons.RESUME), 0)  # the press ended
    self.assertEqual(self._speed_hit(10000 + HYUNDAI_HDA_SPEED_PRESS_GAP_US - 5000, Buttons.SET), Buttons.SET)

  def test_stock_hda_resume_press_keeps_controls(self):
    # a RES copy goes to the camera bus only: it neither allows nor ends controls and is no driver button
    self._rx(self._moving_msg(True))
    t, counter = 0, 0
    self._driver(t)
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      accepted = 0
      for _ in range(3):
        t += HYUNDAI_HDA_PRESS_GAP_US
        accepted += self._speed_press(t, counter + 1, Buttons.RESUME)
        t += 20000
        counter += 1
        self._driver(t, counter)
      self.assertEqual(accepted, 3 if controls_allowed else 0)
      self.assertEqual(self.safety.get_controls_allowed(), controls_allowed)
    # the driver still disengages with the real buttons on the car bus
    self._rx(self._button_msg(Buttons.CANCEL))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._button_msg(Buttons.NONE))
    t += HYUNDAI_HDA_PRESS_GAP_US
    self._driver(t, counter + 1)
    self.assertFalse(self._speed_press(t + 5000, counter + 2, Buttons.RESUME))

  def test_stock_hda_press_does_not_change_safety_state(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for _ in range(20):
        self._tx(_hda_btn(self.packer, ADAPTIVE_CRUISE_MAIN_BTN=1))
        self._tx(_hda_btn(self.packer, LDA_BTN=1))
      self.assertEqual(self.safety.get_controls_allowed(), controls_allowed)
      # the driver still disengages with the real buttons on the car bus
      if controls_allowed:
        self._rx(self._button_msg(Buttons.CANCEL))
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._button_msg(Buttons.NONE))


class TestHyundaiCanfdAngleSteeringStockHdaSyncNoLong(TestHyundaiCanfdAngleSteering):
  """Without openpilot longitudinal the flag allows nothing."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)

  def test_stock_hda_press_blocked_without_longitudinal(self):
    self.safety.set_controls_allowed(True)
    self._rx(self._moving_msg(True))
    for bus in (0, 1, 2):
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, ADAPTIVE_CRUISE_MAIN_BTN=1)))
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, LDA_BTN=1)))
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, CRUISE_BUTTONS=Buttons.RESUME)))

  def test_stock_hda_driver_frames_unchanged_without_longitudinal(self):
    # kova_hdasync_1201: nothing is kept and the driver frames to the camera go out as they are; no 0x4B9
    self.safety.set_controls_allowed(True)
    for k in range(5):
      self.safety.set_timer(k * HYUNDAI_DRIVER_PERIOD_US)
      self.assertFalse(self.safety.safety_tx_kept(_hda_btn(self.packer, ADAPTIVE_CRUISE_MAIN_BTN=1)))
      dat = bytearray(_hda_btn(self.packer, bus=0, COUNTER=k)[0].data[0:8])
      dat[0] = cruise_buttons_checksum(dat)
      msg = libsafety_py.make_CANPacket(0x1CF, 0, bytes(dat))
      out = libsafety_py.make_CANPacket(0x1CF, 2, bytes(dat))
      self._rx(msg)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out))
      self.assertEqual(bytes(out[0].data[0:8]), bytes(dat))
    self.safety.set_timer(200000)
    self._rx(self.packer.make_can_msg_safety("LFAHDA_CLUSTER", 2, {}))
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x4B9, 2, bytes([0x00, 0x00, 0x80, 0x8A, 0x32, 0x30, 0x01, 0x00]))))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongStockHdaSyncFlag(TestHyundaiCanfdLFASteeringLongBase):
  """Other CAN FD configurations ignore the flag: MAIN/LFA presses stay blocked, cancel/resume as before."""
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongStockHdaSyncFlag":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)

  def test_stock_hda_press_blocked_on_other_configs(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for bus in (0, 1, 2):
        self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, ADAPTIVE_CRUISE_MAIN_BTN=1)))
        self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, LDA_BTN=1)))


# *** KOVA: 0x4A3 road class copy (ALT_EXP_STOCK_HDA_ROAD) and LFA 0x12A hands-off clear (ALT_EXP_STOCK_HANDS_OFF_CLEAR) ***

def _nav_dat(link_class, speed_limit=80, byte0_rest=0x08):
  # byte 0: LINK_CLASS bits 0-2, the rest as logged (Frwinfo, km/h); 0xFF everywhere means no road info
  return bytes([(byte0_rest << 3) | link_class, speed_limit, 0x9A, 0x41, 0x26, 0x00, 0x01, 0x00])


NAV_NONE = bytes([0xFF] * 8)


class StockHdaRoadBase(common.SafetyTest):
  NAV_PERIOD_US = 200000  # the car sends 0x4A3 at 5 Hz
  NAV_HOST_DELAY_US = 20000

  def _nav_stock(self, t_us, dat):
    self.safety.set_timer(t_us)
    forwarded = self.safety.safety_fwd_hook(0, 0x4A3) == 2
    self._rx(libsafety_py.make_CANPacket(0x4A3, 0, dat))
    return forwarded

  def _nav_copy(self, t_us, dat, bus=2):
    self.safety.set_timer(t_us)
    return self._tx(libsafety_py.make_CANPacket(0x4A3, bus, dat))

  def _nav_cycles(self, start, frames, stock=None, copy=None, send=True):
    out = []
    for frame in range(start, start + frames):
      t = frame * self.NAV_PERIOD_US
      stock_dat = _nav_dat((0, 2, 5)[frame % 3]) if stock is None else stock
      forwarded = self._nav_stock(t, stock_dat)
      copy_dat = (bytes([(stock_dat[0] & 0xF8) | 1]) + stock_dat[1:]) if copy is None else copy
      out.append((forwarded, self._nav_copy(t + self.NAV_HOST_DELAY_US, copy_dat) if send else None))
    return out


class TestHyundaiCanfdAngleSteeringLongStockHdaRoad(StockHdaRoadBase, TestHyundaiCanfdAngleSteeringLong):
  """ALT_EXP_STOCK_HDA_ROAD: a 0x4A3 copy with only the road class set to highway replaces the stock frame to the camera."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)

  def test_nav_copy_replaces_stock(self):
    for controls_allowed in (False, True):  # no control authority needed: the camera SCC and steering never reach the car
      self._reset_safety_hooks()
      self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)
      self.safety.set_controls_allowed(controls_allowed)
      cycles = self._nav_cycles(1, 30)
      # the first stock frame goes out before the host is known, its late copy is dropped
      self.assertEqual(cycles[0], (True, False))
      self.assertEqual(cycles[1:], [(False, True)] * 29)

  def test_nav_unchanged_copy_allowed(self):
    # highway already and no road info (all bits set): the copy equals stock
    for stock in (_nav_dat(1), NAV_NONE, _nav_dat(1, speed_limit=0)):
      self.assertEqual(self._nav_cycles(1, 5, stock=stock, copy=stock)[1:], [(False, True)] * 4)

  def test_nav_copy_road_class_checked(self):
    self._nav_cycles(1, 3)
    t = 4 * self.NAV_PERIOD_US
    stock = _nav_dat(0)
    self.assertFalse(self._nav_stock(t, stock))
    bad = [bytes([(stock[0] & 0xF8) | link_class]) + stock[1:] for link_class in (0, 2, 3, 4, 5, 6, 7)]
    bad += [bytes([0xFF] * 7 + [0xFE]), bytes([0xFE] + [0xFF] * 7), bytes([0x7F] + [0xFF] * 7)]  # not the no road info frame
    for dat in bad:
      self.assertFalse(self._nav_copy(t + 10000, dat), dat.hex())
    # panda does not see the stock frame: the host copies the other bits (stock_hda_road.py, rlog replay)
    self.assertTrue(self._nav_copy(t + 20000, _nav_dat(1, speed_limit=100)))

  def test_nav_copy_once_per_stock_frame(self):
    self._nav_cycles(1, 3)
    t = 4 * self.NAV_PERIOD_US
    self.assertFalse(self._nav_stock(t, _nav_dat(0)))
    self.assertTrue(self._nav_copy(t + 10000, _nav_dat(1)))
    self.assertFalse(self._nav_copy(t + 20000, _nav_dat(1)))

  def test_nav_copy_without_held_stock_blocked(self):
    self.assertFalse(self._nav_copy(10000, _nav_dat(1)))

  def test_nav_stock_when_host_stops(self):
    self._nav_cycles(1, 5)
    # one held frame is not replaced, then stock again until a new copy arrives
    self.assertEqual(self._nav_cycles(6, 4, send=False), [(False, None)] + [(True, None)] * 3)
    self.assertEqual(self._nav_cycles(10, 3), [(True, False)] + [(False, True)] * 2)

  def test_nav_stale_host_copy(self):
    self._nav_cycles(1, 5)
    # the next stock frame arrives 300 ms or more after the last host copy: stock
    t = 5 * self.NAV_PERIOD_US + self.NAV_HOST_DELAY_US + 300000
    self.assertTrue(self._nav_stock(t, _nav_dat(0)))
    self.assertFalse(self._nav_copy(t + 10000, _nav_dat(1)))

  def test_nav_needs_flag(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR,
                    ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL):
      self._reset_safety_hooks()
      self.safety.set_alternative_experience(alt_exp)
      self.assertEqual(self._nav_cycles(1, 5), [(True, False)] * 5)
    # flag cleared while a host copy is fresh: stock again
    self._reset_safety_hooks()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)
    self._nav_cycles(1, 3)
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(self._nav_cycles(4, 3), [(True, False)] * 3)

  def test_nav_copy_only_towards_camera(self):
    self._nav_cycles(1, 3)
    t = 4 * self.NAV_PERIOD_US
    self._nav_stock(t, _nav_dat(0))
    for bus in (0, 1):
      self.assertFalse(self._nav_copy(t + 10000, _nav_dat(1), bus=bus))


class TestHyundaiCanfdAngleSteeringStockHdaRoadNoLong(StockHdaRoadBase, TestHyundaiCanfdAngleSteering):
  """Stock longitudinal (the camera SCC reaches the car): the flag allows no 0x4A3 copy and stock is always forwarded."""

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)

  def test_nav_copy_blocked_without_longitudinal(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(self._nav_cycles(1, 10), [(True, False)] * 10)
      for bus in (0, 1, 2):
        self.assertFalse(self._nav_copy(0, _nav_dat(1), bus=bus))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongStockHdaRoadFlag(StockHdaRoadBase, TestHyundaiCanfdLFASteeringLongBase):
  """Other CAN FD configurations ignore both flags: no 0x4A3 or LFA copy, stock forwarded."""
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongStockHdaRoadFlag":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD | ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR)

  def test_copies_blocked_on_other_configs(self):
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._nav_cycles(1, 5), [(True, False)] * 5)
    for bus in (1, 2):
      self.assertFalse(self._nav_copy(0, _nav_dat(1), bus=bus))


class StockHandsOffClearBase(HyundaiAlwaysOnLateralBase):
  LFA_PERIOD_US = 10000  # the stock camera sends LFA at 100 Hz
  LFA_HOST_DELAY_US = 3000

  def _hands_off_on(self, alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR):
    # pandad sets the alternative experience before the safety mode: the flag adds the stock LFA RX check
    self.safety.set_alternative_experience(alt_exp)
    self._reset_safety_hooks()
    self._after_safety_reset()

  def _lfa_values(self, counter, sound=0, warning=0, **values):
    return {"COUNTER": counter & 0xFF, "LKA_OptUsmSta": 2, "LKA_RcgSta": 3, "LKA_SysIndReq": 2, "StrTqReqVal": -1024,
            "LKA_UsmMod": 1, "Damping_Gain": 100, "LKA_HndsoffSnd": sound, "LKA_SysWrn": warning, **values}

  def _lfa_stock(self, t_us, values):
    self.safety.set_timer(t_us)
    forwarded = self.safety.safety_fwd_hook(2, 0x12A) == 0
    self._rx(self.packer.make_can_msg_safety("LFA", 2, values))
    return forwarded

  def _lfa_copy(self, t_us, values, bus=0):
    self.safety.set_timer(t_us)
    return self._tx(self.packer.make_can_msg_safety("LFA", bus, values))

  def _lfa_cycles(self, start, frames, sound=1, warning=4, send=True, **copy_values):
    out = []
    for frame in range(start, start + frames):
      t = frame * self.LFA_PERIOD_US
      forwarded = self._lfa_stock(t, self._lfa_values(frame, sound=sound, warning=warning))
      copy = self._lfa_values(frame, **copy_values)
      out.append((forwarded, self._lfa_copy(t + self.LFA_HOST_DELAY_US, copy) if send else None))
    return out

  def _lfa_try(self, start, stock, copy):
    # two good cycles so the host is known, then one stock frame and the candidate copy
    self._lfa_cycles(start, 2, sound=0, warning=0)
    t = (start + 2) * self.LFA_PERIOD_US
    self.assertFalse(self._lfa_stock(t, self._lfa_values(start + 2, **stock)))
    return self._lfa_copy(t + self.LFA_HOST_DELAY_US, self._lfa_values(start + 2, **copy))

  def test_lfa_copy_replaces_stock_while_steering(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    cycles = self._lfa_cycles(1, 40)
    self.assertEqual(cycles[0], (True, False))
    self.assertEqual(cycles[1:], [(False, True)] * 39)

  def test_lfa_stock_when_not_steering(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._lfa_cycles(1, 20), [(True, False)] * 20)
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._lfa_cycles(21, 5, send=False), [(True, None)] * 5)

  def test_lfa_stock_after_disengage(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._lfa_cycles(1, 5)[1:], [(False, True)] * 4)
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._lfa_cycles(6, 10), [(True, False)] * 10)

  def test_lfa_stock_when_host_stops(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 5)
    # four stock frames wait for their copies, the fifth goes out stock and so does every next one
    self.assertEqual(self._lfa_cycles(6, 6, send=False), [(False, None)] * 4 + [(True, None)] * 2)
    self.assertFalse(self._lfa_copy(11 * self.LFA_PERIOD_US + 1000, self._lfa_values(6)))
    self.assertFalse(self._lfa_copy(11 * self.LFA_PERIOD_US + 2000, self._lfa_values(7)))

  def _lfa_burst(self, start, n, gap_us=1000, **stock):
    # n stock frames before the host copy of the first one (several frames in one pandad read)
    self._lfa_cycles(1, start - 1, sound=0, warning=0)
    t = start * self.LFA_PERIOD_US
    forwarded = [self._lfa_stock(t + i * gap_us, self._lfa_values(start + i, sound=1, warning=5, **stock)) for i in range(n)]
    return t + n * gap_us + self.LFA_HOST_DELAY_US, forwarded

  def test_lfa_two_stock_frames_together(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    t, forwarded = self._lfa_burst(5, 2)
    self.assertEqual(forwarded, [False, False])
    # one copy each, in the stock order (COUNTER), then nothing more
    self.assertTrue(self._lfa_copy(t, self._lfa_values(5)))
    self.assertTrue(self._lfa_copy(t + 100, self._lfa_values(6)))
    self.assertFalse(self._lfa_copy(t + 200, self._lfa_values(6)))
    self.assertFalse(self._lfa_copy(t + 300, self._lfa_values(5)))
    # back to one frame and one copy
    self.assertEqual(self._lfa_cycles(8, 5), [(False, True)] * 5)

  def test_lfa_two_stock_frames_copies_in_order(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    t, forwarded = self._lfa_burst(5, 2)
    self.assertEqual(forwarded, [False, False])
    self.assertFalse(self._lfa_copy(t, self._lfa_values(6)))  # the newer copy first: not the oldest held frame
    self.assertTrue(self._lfa_copy(t + 100, self._lfa_values(5)))
    self.assertTrue(self._lfa_copy(t + 200, self._lfa_values(6)))

  def test_lfa_two_stock_frames_each_copy_checked(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    for second in ({"LKA_SysWrn": 3}, {"LKA_HndsoffSnd": 2}, {"StrTqReqVal": -1000}, {"LKA_RcgSta": 2}, {"COUNTER": 5}):
      self._reset_safety_hooks()
      self._after_safety_reset()
      self.safety.set_controls_allowed(True)
      t, forwarded = self._lfa_burst(5, 2)
      self.assertEqual(forwarded, [False, False])
      self.assertTrue(self._lfa_copy(t, self._lfa_values(5)))
      self.assertFalse(self._lfa_copy(t + 100, self._lfa_values(6, **second)), second)
    # bad checksum on the second copy
    self._reset_safety_hooks()
    self._after_safety_reset()
    self.safety.set_controls_allowed(True)
    t, _ = self._lfa_burst(5, 2)
    self.assertTrue(self._lfa_copy(t, self._lfa_values(5)))
    msg = self.packer.make_can_msg_safety("LFA", 0, self._lfa_values(6))
    msg[0].data[0] ^= 0xFF
    self.safety.set_timer(t + 100)
    self.assertFalse(self._tx(msg))

  def test_lfa_three_stock_frames_together(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    t, forwarded = self._lfa_burst(5, 3)
    self.assertEqual(forwarded, [False, False, False])
    for i, counter in enumerate((5, 6, 7)):
      self.assertTrue(self._lfa_copy(t + i * 100, self._lfa_values(counter)))
    self.assertFalse(self._lfa_copy(t + 300, self._lfa_values(7)))
    self.assertEqual(self._lfa_cycles(9, 3), [(False, True)] * 3)

  def test_lfa_four_stock_frames_together(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    t, forwarded = self._lfa_burst(5, 4)
    self.assertEqual(forwarded, [False] * 4)
    for i, counter in enumerate((5, 6, 7, 8)):
      self.assertTrue(self._lfa_copy(t + i * 100, self._lfa_values(counter)))
    self.assertFalse(self._lfa_copy(t + 400, self._lfa_values(8)))
    self.assertEqual(self._lfa_cycles(10, 3), [(False, True)] * 3)

  def test_lfa_five_stock_frames_together(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    t, forwarded = self._lfa_burst(5, 5)
    # only four frames wait: the fifth goes out stock, the held four are dropped and their copies blocked
    self.assertEqual(forwarded, [False, False, False, False, True])
    for counter in (5, 6, 7, 8, 9):
      self.assertFalse(self._lfa_copy(t + counter, self._lfa_values(counter)))
    # the valid copy of one of the newest frames marks the host as back: the next frame waits for its copy again
    self.assertEqual(self._lfa_cycles(10, 3), [(False, True)] * 3)

  # KOVA kova_handsnd_fix_1201: copies that reach panda after the next stock frames, in the time order of panda
  def _lfa_timeline(self, start, frames, delay_us, missing=()):
    events = []
    for frame in range(start, start + frames):
      t = frame * self.LFA_PERIOD_US
      events.append((t, 0, frame))
      if frame not in missing:
        events.append((t + delay_us, 1, frame))
    forwarded, sent = {}, {}
    for t, kind, frame in sorted(events):
      if kind == 0:
        forwarded[frame] = self._lfa_stock(t, self._lfa_values(frame, sound=1, warning=5))
      else:
        sent[frame] = self._lfa_copy(t, self._lfa_values(frame))
    return [forwarded[f] for f in sorted(forwarded)], [sent[f] for f in sorted(sent)]

  def test_lfa_late_copies_found_again(self):
    # the host copy always comes after the next stock frame (15 ms), the next two (25 ms) or the next three (35 ms): before
    # only a copy that came before the next stock frame found the host again, and every stock frame went to the car
    # (rlog 000007c0 segment 4)
    for delay_us, lost in ((15000, 2), (25000, 3), (35000, 4)):
      self._hands_off_on()
      self.safety.set_controls_allowed(True)
      forwarded, sent = self._lfa_timeline(1, 40, delay_us)
      self.assertEqual(forwarded, [True] * lost + [False] * (40 - lost), delay_us)
      # a copy of a stock frame that went to the car only marks the host alive, it is never sent
      self.assertEqual(sent, [False] * lost + [True] * (40 - lost), delay_us)

  def test_lfa_found_again_after_host_gap(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    forwarded, sent = self._lfa_timeline(1, 60, 15000, missing=range(20, 25))
    # four frames without copies wait, then the stock goes to the car until a copy of one of the newest frames comes
    self.assertEqual(forwarded[:19], [True] * 2 + [False] * 17)
    self.assertEqual(forwarded[19:23], [False] * 4)
    self.assertEqual(forwarded[23:], [True] * 3 + [False] * 34)
    self.assertEqual(sent[:19], [False] * 2 + [True] * 17)
    self.assertEqual(sent[19:], [False] * 2 + [True] * 34)

  def test_lfa_too_late_copies_never_hold(self):
    # a copy more than four stock frames late can never replace its frame: every stock frame goes to the car, none is lost
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    forwarded, sent = self._lfa_timeline(1, 40, 45000)
    self.assertEqual((forwarded, sent), ([True] * 40, [False] * 40))

  def test_lfa_two_stock_frames_control_lost_between(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 4, sound=0, warning=0)
    t = 5 * self.LFA_PERIOD_US
    self.assertFalse(self._lfa_stock(t, self._lfa_values(5, sound=1, warning=5)))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._lfa_stock(t + 1000, self._lfa_values(6, sound=1, warning=5)))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._lfa_copy(t + 4000, self._lfa_values(5)))
    self.assertFalse(self._lfa_copy(t + 4100, self._lfa_values(6)))

  def test_lfa_two_stock_frames_need_flag(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD):
      self._hands_off_on(alt_exp)
      self.safety.set_controls_allowed(True)
      t, forwarded = self._lfa_burst(5, 2)
      self.assertEqual(forwarded, [True, True])
      self.assertFalse(self._lfa_copy(t, self._lfa_values(5)))
      self.assertFalse(self._lfa_copy(t + 100, self._lfa_values(6)))

  def test_lfa_stale_host_copy(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 5)
    t = 5 * self.LFA_PERIOD_US + self.LFA_HOST_DELAY_US + 50000
    self.assertTrue(self._lfa_stock(t, self._lfa_values(6, sound=1, warning=4)))

  def test_lfa_copy_once_per_stock_frame(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 3)
    t = 4 * self.LFA_PERIOD_US
    self.assertFalse(self._lfa_stock(t, self._lfa_values(4, sound=1, warning=5)))
    self.assertTrue(self._lfa_copy(t + 2000, self._lfa_values(4)))
    self.assertFalse(self._lfa_copy(t + 4000, self._lfa_values(4)))

  def test_lfa_copy_before_stock_blocked(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._lfa_copy(1000, self._lfa_values(0)))

  def test_lfa_needs_flag(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD):
      self._hands_off_on(alt_exp)
      self.safety.set_controls_allowed(True)
      self.assertEqual(self._lfa_cycles(1, 5), [(True, False)] * 5)
    # flag set only after the safety mode: no stock LFA reference, no copy passes
    self._hands_off_on(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR)
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._lfa_cycles(1, 5), [(True, False)] * 5)
    # flag cleared while a host copy is fresh: stock again
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 3)
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertEqual(self._lfa_cycles(4, 3), [(True, False)] * 3)

  def test_lfa_allowed_changes(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    ok = [({"sound": 1, "warning": 4}, {}), ({"sound": 1, "warning": 5}, {"sound": 1}), ({"sound": 1, "warning": 6}, {"warning": 6}),
          ({"sound": 1, "warning": 5}, {"sound": 1, "warning": 5}), ({"warning": 9}, {"warning": 9}), ({"sound": 1, "warning": 9}, {"warning": 9})]
    bad = [({"warning": 9}, {}), ({"warning": 2}, {}), ({"warning": 7}, {}), ({"warning": 3}, {}), ({"sound": 1, "warning": 4}, {"warning": 5}),
           ({}, {"sound": 1}), ({}, {"sound": 2}), ({"sound": 1}, {"sound": 2}), ({}, {"warning": 4}),
           ({}, {"StrTqReqVal": 0}), ({}, {"LKA_RcgSta": 0}), ({}, {"LKA_LHLnWrnSta": 1}), ({}, {"FCA_LO_WrnSta": 1}),
           ({}, {"ELK_SymbDisp": 3}), ({}, {"LKA_StrSnd": 1}), ({}, {"ActToiSta": 1}), ({}, {"Damping_Gain": 0}),
           ({}, {"LFA_BUTTON": 1}), ({}, {"LKA_SysIndReq": 0}), ({}, {"COUNTER": 0x77})]
    start = 1
    for stock, copy in ok:
      self.assertTrue(self._lfa_try(start, stock, copy), (stock, copy))
      start += 10
    for stock, copy in bad:
      self.assertFalse(self._lfa_try(start, stock, copy), (stock, copy))
      start += 10

  def test_lfa_raw_bits_checked(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    start = 1
    for byte in range(2, 16):
      for bit in range(8):
        if (byte == 4 and bit in (2, 3)) or (byte == 7 and bit >= 4):
          continue
        self._lfa_cycles(start, 2, sound=0, warning=0)
        t = (start + 2) * self.LFA_PERIOD_US
        self.assertFalse(self._lfa_stock(t, self._lfa_values(start + 2)))
        dat = bytearray(self.packer.make_can_msg_safety("LFA", 0, self._lfa_values(start + 2)).data[0:16])
        dat[byte] ^= 1 << bit
        self.assertFalse(self._lfa_copy_raw(t + self.LFA_HOST_DELAY_US, dat), (byte, bit))
        start += 10

  def _lfa_copy_raw(self, t_us, dat):
    # recompute the CAN FD checksum so only the flipped bit differs
    from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
    dat = bytearray(dat)
    crc = hkg_can_fd_checksum(0x12A, None, dat)
    dat[0], dat[1] = crc & 0xFF, crc >> 8
    self.safety.set_timer(t_us)
    return self._tx(libsafety_py.make_CANPacket(0x12A, 0, bytes(dat)))

  def test_lfa_bad_checksum_blocked(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 2, sound=0, warning=0)
    t = 3 * self.LFA_PERIOD_US
    self.assertFalse(self._lfa_stock(t, self._lfa_values(3, sound=1, warning=4)))
    dat = bytearray(self.packer.make_can_msg_safety("LFA", 0, self._lfa_values(3)).data[0:16])
    dat[0] ^= 0x01
    self.safety.set_timer(t + 2000)
    self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x12A, 0, bytes(dat))))

  def test_lfa_copy_only_towards_car(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    self._lfa_cycles(1, 3)
    t = 4 * self.LFA_PERIOD_US
    self._lfa_stock(t, self._lfa_values(4, sound=1, warning=4))
    for bus in (1, 2):
      self.assertFalse(self._lfa_copy(t + 2000, self._lfa_values(4), bus=bus))

  def test_lfa_copy_with_always_on_lateral(self):
    self._hands_off_on(ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    self._rx(self._moving_msg(True))
    self._engage_without_cruise()
    self.assertEqual(self._lfa_cycles(1, 5)[1:], [(False, True)] * 4)


class TestHyundaiCanfdAngleSteeringStockHandsOff(StockHandsOffClearBase, TestHyundaiCanfdAngleSteering):
  pass


class TestHyundaiCanfdAngleSteeringLongStockHandsOff(StockHandsOffClearBase, TestHyundaiCanfdAngleSteeringLong):
  pass


# *** KOVA: automatic cruise with stock longitudinal (ALT_EXP_STOCK_AUTO_CRUISE): SET or MAIN press copies ***

HYUNDAI_AUTO_CRUISE_GAS_US = 500000  # hyundai_canfd.h HYUNDAI_CANFD_AUTO_CRUISE_GAS_US


class StockAutoCruiseBase(common.SafetyTest):
  SCC_BUS: int
  _user_gas_msg: Callable[..., libsafety_py.CANPacket]
  _user_brake_msg: Callable[..., libsafety_py.CANPacket]
  _moving_msg: Callable[..., libsafety_py.CANPacket]

  # one driver frame on the car bus like panda: the forwarding hook decides before the RX hook sees the frame
  def _driver(self, t_us, counter=0, **values):
    self.safety.set_timer(t_us)
    forwarded = self.safety.safety_fwd_hook(0, 0x1CF) == 2
    self._rx(_hda_btn(self.packer, bus=0, COUNTER=counter % 15, **values))
    return forwarded

  def _scc(self, main_on, engaged=False):
    return self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"MainMode_ACC": int(main_on), "ACCMode": 1 if engaged else 0}))

  def _set(self, t_us=None, counter=0, **values):
    if t_us is not None:
      self.safety.set_timer(t_us)
    return self._tx(_hda_btn(self.packer, COUNTER=counter % 15, CRUISE_BUTTONS=Buttons.SET, **values))

  def _main(self, t_us=None, counter=0):
    if t_us is not None:
      self.safety.set_timer(t_us)
    return self._tx(_hda_btn(self.packer, COUNTER=counter % 15, ADAPTIVE_CRUISE_MAIN_BTN=1))

  def _ready(self, main_on=True, gas=True, t_us=0, moving=True):
    # cruise MAIN on and off, the driver frame idle, the driver on the accelerator, the car moving
    self._driver(t_us)
    self._scc(main_on)
    self.safety.set_timer(t_us)
    self._rx(self._moving_msg(moving))
    self._rx(self._user_gas_msg(int(gas)))

  def _lfa(self, t_us=None, counter=0):
    if t_us is not None:
      self.safety.set_timer(t_us)
    return self._tx(_hda_btn(self.packer, COUNTER=counter % 15, LDA_BTN=1))


class TestHyundaiCanfdAngleSteeringStockAutoCruise(StockAutoCruiseBase, TestHyundaiCanfdAngleSteering):
  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)

  def test_auto_cruise_set_allowed(self):
    self._ready()
    self.assertTrue(self._set(5000, counter=1))
    self.assertTrue(self._set(25000, counter=2))
    self.assertTrue(self._set(45000, counter=3))
    self.assertFalse(self._set(65000, counter=4))  # at most 3 copies per press

  def test_auto_cruise_driver_first_and_one_button_per_press(self):
    # kova_hdasync_1201: these copy rules are used only here now (stock longitudinal), the HDA sync counts at the camera
    # no copy before the first driver frame
    self._scc(True)
    self._rx(self._moving_msg(True))
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._set(1000))
    self.setUp()
    self._ready()
    self._driver(1000, counter=1, CRUISE_BUTTONS=Buttons.RESUME)  # the driver presses
    self.assertFalse(self._set(5000, counter=2))
    self._driver(21000, counter=2)
    self.assertTrue(self._set(25000, counter=3))
    self.assertFalse(self._main(30000, counter=4))  # another button in the same press
    self.assertTrue(self._set(45000, counter=4))

  def test_auto_cruise_set_needs_main_on_main_needs_main_off(self):
    self._ready(main_on=False)
    self.assertFalse(self._set(5000))
    self.assertTrue(self._main(6000))
    self._ready(main_on=True, t_us=HYUNDAI_HDA_PRESS_GAP_US)
    self.assertFalse(self._main(HYUNDAI_HDA_PRESS_GAP_US + 5000))  # MAIN never turns the camera MAIN off
    self.assertTrue(self._set(HYUNDAI_HDA_PRESS_GAP_US + 6000))

  def test_auto_cruise_needs_accelerator(self):
    self._ready(gas=False)
    self.assertFalse(self._set(5000))
    self.assertFalse(self._main(6000))
    # the accelerator last seen pressed counts for HYUNDAI_AUTO_CRUISE_GAS_US after its release
    for delay, allowed in ((HYUNDAI_AUTO_CRUISE_GAS_US - 1000, True), (HYUNDAI_AUTO_CRUISE_GAS_US, False)):
      self.setUp()
      self._ready(gas=True, t_us=190000)
      self.safety.set_timer(200000)
      self._rx(self._user_gas_msg(0))
      self.assertEqual(self._set(190000 + delay), allowed, delay)

  def test_auto_cruise_blocked_while_braking_or_engaged(self):
    self._ready()
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self._set(5000))
    self.assertFalse(self._main(5000))
    self._rx(self._user_brake_msg(0))
    self._scc(True, engaged=True)
    self.assertFalse(self._set(6000))
    self._scc(True, engaged=False)
    self.assertTrue(self._set(7000))

  def test_auto_cruise_raw_bytes_checked(self):
    self._ready()
    self.assertFalse(self._set(5000, LDA_BTN=1))
    self.assertFalse(self._set(5000, ADAPTIVE_CRUISE_MAIN_BTN=1))
    self.assertFalse(self._set(5000, NORMAL_CRUISE_MAIN_BTN=1))
    self.assertFalse(self._set(5000, LEFT_PADDLE=1))
    self.assertFalse(self._set(5000, SET_ME_1=0))
    for btn in (Buttons.RESUME, 3, Buttons.CANCEL, 5, 6, 7):
      self.assertFalse(self._tx(_hda_btn(self.packer, CRUISE_BUTTONS=btn)), btn)
    self.assertFalse(self._tx(_hda_btn(self.packer, LDA_BTN=1)))
    for bus in (0, 1):
      self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, CRUISE_BUTTONS=Buttons.SET)))
    self.assertTrue(self._set(5000))

  def test_auto_cruise_driver_first(self):
    self.assertFalse(self._set(0))  # no driver frame seen yet
    for values in ({"ADAPTIVE_CRUISE_MAIN_BTN": 1}, {"LDA_BTN": 1}, {"CRUISE_BUTTONS": Buttons.SET},
                   {"CRUISE_BUTTONS": Buttons.CANCEL}, {"LEFT_PADDLE": 1}):
      self.setUp()
      self._ready()
      self._driver(10000, counter=1, **values)
      self.assertFalse(self._set(15000), values)
      self.assertTrue(self._driver(30000, counter=2, **values), values)
      self._driver(50000, counter=3)
      self.assertTrue(self._set(55000), values)

  def test_auto_cruise_holds_back_driver_frames(self):
    self._ready()
    fwd, acc = [], []
    for k in range(8):
      t = k * HYUNDAI_DRIVER_PERIOD_US
      fwd.append(self._driver(t, counter=k))
      if 1 <= k <= 3:
        acc.append(self._set(t + 5000, counter=k + 1))
    self.assertEqual(acc, [True] * 3)
    self.assertEqual(fwd, [True, True, False, False, False, True, True, True])

  def test_auto_cruise_flag_off(self):
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC,
                    ALTERNATIVE_EXPERIENCE.PEDAL_RESUME, ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD | ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR):
      self.setUp()
      self.safety.set_alternative_experience(alt_exp)
      self._ready()
      self.assertFalse(self._set(5000), alt_exp)
      self.assertFalse(self._main(5000), alt_exp)
      self.assertFalse(self._tx(_hda_btn(self.packer, LDA_BTN=1)), alt_exp)
      self.assertTrue(self._driver(20000), alt_exp)

  def test_auto_cruise_controls_only_on_camera_cruise(self):
    # the SET copies alone allow nothing
    self._ready()
    for k in range(3):
      self.assertTrue(self._set(5000 + k * HYUNDAI_DRIVER_PERIOD_US, counter=k + 1))
    self.assertFalse(self.safety.get_controls_allowed())
    # the camera cruise turning on right after them does, like after a driver SET
    self._driver(70000, counter=1)
    self._scc(True, engaged=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self._scc(True, engaged=False)
    self.assertFalse(self.safety.get_controls_allowed())
    # without a copy, the accelerator alone does not
    self.setUp()
    self._ready()
    for k in range(1, PREV_BUTTON_SAMPLES + 1):
      self._driver(k * HYUNDAI_DRIVER_PERIOD_US, counter=k)
    self._scc(True, engaged=True)
    self.assertFalse(self.safety.get_controls_allowed())
    # the camera cruise turning on only after the button window (8 driver frames) does not
    self.setUp()
    self._ready()
    self.assertTrue(self._set(5000))
    for k in range(1, PREV_BUTTON_SAMPLES + 1):
      self._driver(k * HYUNDAI_DRIVER_PERIOD_US, counter=k)
    self._scc(True, engaged=True)
    self.assertFalse(self.safety.get_controls_allowed())
    # one driver frame less: still within the window
    self.setUp()
    self._ready()
    self.assertTrue(self._set(5000))
    for k in range(1, PREV_BUTTON_SAMPLES):
      self._driver(k * HYUNDAI_DRIVER_PERIOD_US, counter=k)
    self._scc(True, engaged=True)
    self.assertTrue(self.safety.get_controls_allowed())
    # a MAIN copy counts like the driver MAIN (on the Ioniq 9 MAIN turns the camera MAIN on and engages at once, rlog 7a4)
    self.setUp()
    self._ready(main_on=False)
    self.assertTrue(self._main(5000))
    self._scc(True, engaged=True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_auto_cruise_standby_at_standstill(self):
    # janpoo 11/29 (a): MAIN and LFA standby standing still (after ignition, in Park), without the accelerator
    self._ready(main_on=False, gas=False, moving=False)
    self.assertTrue(self._main(5000))
    self.assertTrue(self._lfa(5000 + HYUNDAI_HDA_PRESS_GAP_US))
    # moving: no MAIN without the accelerator, never LFA
    self.setUp()
    self._ready(main_on=False, gas=False, moving=True)
    self.assertFalse(self._main(5000))
    self.assertFalse(self._lfa(6000))
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._lfa(7000))
    self.assertTrue(self._main(8000))
    # standing still: never SET without the accelerator, nothing with the brake or the camera MAIN already on (MAIN)
    self.setUp()
    self._ready(main_on=True, gas=False, moving=False)
    self.assertFalse(self._set(5000))
    self.assertFalse(self._main(5000))
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self._lfa(5000))
    self._rx(self._user_brake_msg(0))
    self.assertTrue(self._lfa(6000))

  def test_auto_cruise_set_gap_stays_one_second(self):
    # the 0.3 s +/- gap is only for openpilot longitudinal (kova_camhda_1129 step 2): stock longitudinal SET keeps 1 s
    self._ready()
    self.assertEqual([self._set(5000 + k * HYUNDAI_DRIVER_PERIOD_US, counter=k + 1) for k in range(3)], [True] * 3)
    self.assertFalse(self._set(5000 + HYUNDAI_HDA_SPEED_PRESS_GAP_US, counter=5))  # no new press after 0.3 s here
    self.assertFalse(self._set(5000 + HYUNDAI_HDA_PRESS_GAP_US - 1, counter=6))
    self.assertTrue(self._set(5000 + HYUNDAI_HDA_PRESS_GAP_US, counter=7))

  def test_auto_cruise_lfa_three_copies(self):
    # the 10-copy LFA press is only for openpilot longitudinal (kova_camhda_1129): stock longitudinal keeps 3
    self._ready(main_on=True, gas=False, moving=False)
    self.assertEqual([self._lfa(5000 + k * HYUNDAI_DRIVER_PERIOD_US, counter=k + 1) for k in range(5)], [True] * 3 + [False] * 2)

  def test_auto_cruise_lfa_copy_is_no_cruise_button(self):
    self._ready(main_on=True, gas=False, moving=False)
    self.assertTrue(self._lfa(5000))
    self._scc(True, engaged=True)
    self.assertFalse(self.safety.get_controls_allowed())


class TestHyundaiCanfdAngleSteeringLongStockAutoCruise(StockAutoCruiseBase, TestHyundaiCanfdAngleSteeringLong):
  # with openpilot longitudinal the flag allows nothing (openpilot engages there itself)
  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)

  def test_auto_cruise_blocked_with_openpilot_longitudinal(self):
    for moving in (True, False):
      self.setUp()
      self._ready(moving=moving)
      self.assertFalse(self._set(5000))
      self.assertFalse(self._main(5000))
      self.assertFalse(self._lfa(5000))
      self.assertTrue(self._driver(20000))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringStockAutoCruiseFlag(StockAutoCruiseBase, TestHyundaiCanfdLFASteeringBase):
  # other CAN FD configurations ignore the flag: SET stays blocked, cancel and resume as before (test_button_sends)
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringStockAutoCruiseFlag":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)

  def test_auto_cruise_blocked_on_other_configs(self):
    for moving in (True, False):
      self.setUp()
      self._ready(moving=moving)
      for bus in (0, 1, 2):
        self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, CRUISE_BUTTONS=Buttons.SET)))
        self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, ADAPTIVE_CRUISE_MAIN_BTN=1)))
        self.assertFalse(self._tx(_hda_btn(self.packer, bus=bus, LDA_BTN=1)))
      self.assertTrue(self.safety.safety_fwd_hook(0, 0x1CF) == 2)


# *** KOVA steering.auto_blinker: SPAS1 / SPAS2 turn signal frames kept by panda and sent right behind the parking ECU's own
# (CANFD_SPAS_BLINKER, safety_tx_kept / safety_rx_tx_hook) ***
SPAS_PERIOD_US = 20000  # the parking ECU sends SPAS1 / SPAS2 every 20 ms on the car bus (IONIQ 9 rlogs)
SPAS_STOCK_US = 100000  # panda keeps a host frame only while a stock frame came this recently (hyundai_canfd.h)
SPAS_KEEP_US = 50000  # a kept frame older than this is dropped when the stock frame comes (hyundai_canfd.h)
SPAS_NAMES = ("SPAS1", "SPAS2")
SPAS_ADDRS = {"SPAS1": 0x165, "SPAS2": 0x16A}
SPAS_LENS = {"SPAS1": 24, "SPAS2": 32}


def _spas_checksum(addr, dat):
  crc = 0
  for b in bytes(dat[2:]) + addr.to_bytes(2, "little"):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ b]) & 0xFFFF
  return crc ^ {24: 0x819D, 32: 0x9F5B}[len(dat)]


class SpasKeepHelpersBase(common.SafetyTestBase):
  """The firmware calls (kovapilot-panda can_common.h, fdcan.h): safety_tx_kept right after an accepted host frame, and
  safety_rx_tx_hook right after the RX hook of every received frame."""

  def _spas(self, name, counter, bus=0, blinker=None, **values):
    if name == "SPAS2" and blinker is not None:
      values["BLINKER_CONTROL"] = blinker
    return self.packer.make_can_msg_safety(name, bus, {"COUNTER": counter, **values})

  def _spas_raw(self, name, counter, patch, bus=0):
    """A frame with bytes changed by patch(data) and a correct checksum."""
    msg = self._spas(name, counter)
    dat = bytearray(msg.data[0:SPAS_LENS[name]])
    patch(dat)
    dat[:2] = _spas_checksum(SPAS_ADDRS[name], dat).to_bytes(2, "little")
    return libsafety_py.make_CANPacket(SPAS_ADDRS[name], bus, bytes(dat))

  def _rx_tx(self, msg):
    """RX hook, then the rx_tx hook: the frame panda sends right behind msg, None if nothing."""
    self._rx(msg)
    out = libsafety_py.ffi.new("CANPacket_t *")
    if not self.safety.safety_rx_tx_hook(msg, out):
      return None
    return out

  def _stock(self, t_us, name, counter, bus=0, msg=None):
    """A stock frame at t_us: the released host frame as (addr, bus, bytes), or None."""
    self.safety.set_timer(t_us)
    out = self._rx_tx(self._spas(name, counter, bus=bus) if msg is None else msg)
    if out is None:
      return None
    return out[0].addr, out[0].bus, bytes(out[0].data[0:SPAS_LENS[name]])

  def _host(self, t_us, name, counter=0, blinker=3, msg=None):
    """A host frame at t_us: accepted by the TX hook (then always kept, never sent now)."""
    self.safety.set_timer(t_us)
    msg = self._spas(name, counter, blinker=blinker) if msg is None else msg
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
    return accepted

  def _expected(self, name, counter, blinker=3):
    """The frame panda sends: the host payload, the counter given, the checksum redone."""
    dat = bytearray(SPAS_LENS[name])
    dat[2] = counter
    if name == "SPAS2":
      dat[16] = blinker << 5
    dat[:2] = _spas_checksum(SPAS_ADDRS[name], dat).to_bytes(2, "little")
    return SPAS_ADDRS[name], 0, bytes(dat)


class HyundaiCanfdSpasBlinkerBase(SpasKeepHelpersBase, common.SafetyTest):
  """Mixin for a camera SCC CAN-FD configuration with HyundaiSafetyFlags.CANFD_SPAS_BLINKER."""

  def test_spas_kept_sent_behind_next_stock(self):
    for name in SPAS_NAMES:
      for blinker in ((3, 4, 0) if name == "SPAS2" else (0,)):
        self.setUp()
        self.assertIsNone(self._stock(SPAS_PERIOD_US, name, 1))
        for frame in range(2, 12):
          t = frame * SPAS_PERIOD_US
          # the host counter does not matter: panda writes the stock counter + 1
          self.assertTrue(self._host(t - SPAS_PERIOD_US + 7000, name, (frame * 37) % 256, blinker), (name, blinker, frame))
          self.assertEqual(self._stock(t, name, frame), self._expected(name, frame + 1, blinker), (name, blinker, frame))

  def test_spas_kept_frame_checksum_valid(self):
    for name in SPAS_NAMES:
      for stock_counter in (0, 1, 7, 128, 254, 255):
        self.setUp()
        self._stock(SPAS_PERIOD_US, name, 3)
        self.assertTrue(self._host(SPAS_PERIOD_US + 5000, name, 99))
        addr, bus, dat = self._stock(2 * SPAS_PERIOD_US, name, stock_counter)
        self.assertEqual((addr, bus, len(dat)), (SPAS_ADDRS[name], 0, SPAS_LENS[name]))
        self.assertEqual(int.from_bytes(dat[:2], "little"), _spas_checksum(addr, dat), (name, stock_counter))
        self.assertEqual(dat[2], (stock_counter + 1) % 256)

  def test_spas_counter_wraps(self):
    for name in SPAS_NAMES:
      self._stock(SPAS_PERIOD_US, name, 254)
      self.assertTrue(self._host(SPAS_PERIOD_US + 1000, name))
      self.assertEqual(self._stock(2 * SPAS_PERIOD_US, name, 255), self._expected(name, 0))
      self.assertTrue(self._host(2 * SPAS_PERIOD_US + 1000, name))
      self.assertEqual(self._stock(3 * SPAS_PERIOD_US, name, 0), self._expected(name, 1))

  def test_spas_keep_needs_stock_within_100ms(self):
    for name in SPAS_NAMES:
      for delay, allowed in ((0, True), (SPAS_PERIOD_US, True), (SPAS_STOCK_US - 1, True), (SPAS_STOCK_US, False),
                             (SPAS_STOCK_US + 1, False), (500000, False)):
        self.setUp()
        self._stock(SPAS_PERIOD_US, name, 7)
        self.assertEqual(self._host(SPAS_PERIOD_US + delay, name), allowed, (name, delay))
        # a frame the TX hook rejected is never kept and never sent
        released = self._stock(SPAS_PERIOD_US + delay + 1000, name, 8)
        self.assertEqual(released, self._expected(name, 9) if allowed else None, (name, delay))

  def test_spas_kept_dropped_after_50ms(self):
    for name in SPAS_NAMES:
      for age, sent in ((1, True), (SPAS_PERIOD_US, True), (SPAS_KEEP_US - 1, True), (SPAS_KEEP_US, False), (SPAS_KEEP_US + 1, False),
                        (90000, False)):
        self.setUp()
        self._stock(SPAS_PERIOD_US, name, 7)
        self.assertTrue(self._host(SPAS_PERIOD_US + 1000, name))
        released = self._stock(SPAS_PERIOD_US + 1000 + age, name, 8)
        self.assertEqual(released, self._expected(name, 9) if sent else None, (name, age))
        # a dropped frame does not come back with the next stock frame
        self.assertIsNone(self._stock(SPAS_PERIOD_US + 1000 + age + SPAS_PERIOD_US, name, 9))

  def test_spas_one_host_frame_per_stock_frame(self):
    for name in SPAS_NAMES:
      self.setUp()
      self._stock(SPAS_PERIOD_US, name, 7)
      self.assertTrue(self._host(SPAS_PERIOD_US + 2000, name))
      self.assertEqual(self._stock(2 * SPAS_PERIOD_US, name, 8), self._expected(name, 9))
      # nothing left for the next stock frame, nor for a second one right behind
      self.assertIsNone(self._stock(2 * SPAS_PERIOD_US + 100, name, 8))
      self.assertIsNone(self._stock(3 * SPAS_PERIOD_US, name, 9))

  def test_spas_newer_host_frame_replaces_kept(self):
    self._stock(SPAS_PERIOD_US, "SPAS2", 7)
    for t, blinker in ((2000, 3), (5000, 0), (9000, 4)):
      self.assertTrue(self._host(SPAS_PERIOD_US + t, "SPAS2", blinker=blinker))
    self.assertEqual(self._stock(2 * SPAS_PERIOD_US, "SPAS2", 8), self._expected("SPAS2", 9, 4))
    self.assertIsNone(self._stock(3 * SPAS_PERIOD_US, "SPAS2", 9))
    # 100 Hz host frames against 50 Hz stock frames: each stock frame releases the newest one, one each
    t0 = 10 * SPAS_PERIOD_US
    released = []
    for tick in range(20):
      t = t0 + tick * 10000
      if tick % 2 == 0:
        released.append(self._stock(t, "SPAS2", tick // 2))
      self.assertTrue(self._host(t + 3000, "SPAS2", blinker=3 + tick % 2))
    self.assertEqual(released[1:], [self._expected("SPAS2", i + 1, 4) for i in range(1, 10)])

  def test_spas_needs_stock_frame(self):
    for name in SPAS_NAMES:
      self.setUp()
      for counter in range(256):
        self.assertFalse(self._host(SPAS_PERIOD_US + counter * 1000, name, counter))
      # a stock frame on another bus neither opens the window nor releases a frame
      self.setUp()
      for bus in (1, 2):
        self.assertIsNone(self._stock(SPAS_PERIOD_US, name, 7, bus=bus))
        self.assertFalse(self._host(SPAS_PERIOD_US + 2000, name))
      self._stock(3 * SPAS_PERIOD_US, name, 7)
      self.assertTrue(self._host(3 * SPAS_PERIOD_US + 2000, name))
      for bus in (1, 2):
        self.assertIsNone(self._stock(4 * SPAS_PERIOD_US, name, 8, bus=bus))
      self.assertEqual(self._stock(4 * SPAS_PERIOD_US + 100, name, 8), self._expected(name, 9))

  def test_spas_stock_bad_frame_ignored(self):
    for name in SPAS_NAMES:
      self.setUp()
      self._stock(SPAS_PERIOD_US, name, 7)
      self.assertTrue(self._host(SPAS_PERIOD_US + 2000, name))
      # bad checksum or another length: not a stock frame, the kept frame waits for the real one
      bad = bytearray(self._spas(name, 8).data[0:SPAS_LENS[name]])
      bad[0] ^= 0xFF
      self.assertIsNone(self._stock(2 * SPAS_PERIOD_US, name, 8, msg=libsafety_py.make_CANPacket(SPAS_ADDRS[name], 0, bytes(bad))))
      short = bytes(self._spas(name, 8).data[0:16])
      self.assertIsNone(self._stock(2 * SPAS_PERIOD_US + 100, name, 8, msg=libsafety_py.make_CANPacket(SPAS_ADDRS[name], 0, short)))
      self.assertEqual(self._stock(2 * SPAS_PERIOD_US + 200, name, 8), self._expected(name, 9))
      # a bad stock frame does not open the window either
      self.setUp()
      self._stock(SPAS_PERIOD_US, name, 7)
      self.safety.set_timer(SPAS_PERIOD_US + SPAS_STOCK_US - 100)
      self._rx(libsafety_py.make_CANPacket(SPAS_ADDRS[name], 0, bytes(bad)))
      self.assertFalse(self._host(SPAS_PERIOD_US + SPAS_STOCK_US + 100, name))

  def test_spas_host_bad_checksum(self):
    for name in SPAS_NAMES:
      self.setUp()
      self._stock(SPAS_PERIOD_US, name, 7)
      self.assertTrue(self._host(SPAS_PERIOD_US + 1000, name, blinker=4))
      msg = self._spas(name, 8, blinker=3)
      dat = bytearray(msg.data[0:SPAS_LENS[name]])
      dat[1] ^= 0x01
      bad = libsafety_py.make_CANPacket(SPAS_ADDRS[name], 0, bytes(dat))
      self.assertFalse(self._host(SPAS_PERIOD_US + 2000, name, msg=bad))
      # even asked directly, a rejected frame does not replace the kept one (a SPAS frame never goes out at once)
      self.assertTrue(self.safety.safety_tx_kept(bad))
      self.assertEqual(self._stock(2 * SPAS_PERIOD_US, name, 8), self._expected(name, 9, 4))

  def test_spas_payload_only_blinker(self):
    # SPAS2 byte 16 bits 5..7: 0, 3 left, 4 right only, nothing in its low bits
    for blinker in range(8):
      self.setUp()
      self._stock(SPAS_PERIOD_US, "SPAS2", 7)
      self.assertEqual(self._host(SPAS_PERIOD_US + 2000, "SPAS2", 8, blinker), blinker in (0, 3, 4), blinker)
      released = self._stock(2 * SPAS_PERIOD_US, "SPAS2", 8)
      self.assertEqual(released, self._expected("SPAS2", 9, blinker) if blinker in (0, 3, 4) else None, blinker)
    for low in (0x01, 0x10, 0x1F):
      self.setUp()
      self._stock(SPAS_PERIOD_US, "SPAS2", 7)
      msg = self._spas_raw("SPAS2", 8, lambda dat, low=low: dat.__setitem__(16, 0x60 | low))
      self.assertFalse(self._host(SPAS_PERIOD_US + 2000, "SPAS2", 8, msg=msg), low)
      self.assertIsNone(self._stock(2 * SPAS_PERIOD_US, "SPAS2", 8))
    # any other byte must stay 0
    for name, size in SPAS_LENS.items():
      for index in range(3, size):
        if name == "SPAS2" and index == 16:
          continue
        self.setUp()
        self._stock(SPAS_PERIOD_US, name, 7)
        msg = self._spas_raw(name, 8, lambda dat, index=index: dat.__setitem__(index, 0x01))
        self.assertFalse(self._host(SPAS_PERIOD_US + 2000, name, 8, msg=msg), (name, index))
        self.assertTrue(self.safety.safety_tx_kept(msg))
        self.assertIsNone(self._stock(2 * SPAS_PERIOD_US, name, 8), (name, index))
    # SPAS1 has no turn signal field: byte 16 is like any other
    self.setUp()
    self._stock(SPAS_PERIOD_US, "SPAS1", 7)
    msg = self._spas_raw("SPAS1", 8, lambda dat: dat.__setitem__(16, 0x60))
    self.assertFalse(self._host(SPAS_PERIOD_US + 2000, "SPAS1", 8, msg=msg))

  def test_spas_frames_independent(self):
    self._stock(SPAS_PERIOD_US, "SPAS1", 7)
    self.assertFalse(self._host(SPAS_PERIOD_US + 2000, "SPAS2"))
    self._stock(SPAS_PERIOD_US + 1000, "SPAS2", 40)
    self.assertTrue(self._host(SPAS_PERIOD_US + 2000, "SPAS2"))
    # a SPAS1 stock frame does not release the kept SPAS2 frame, and the other way round
    self.assertIsNone(self._stock(2 * SPAS_PERIOD_US, "SPAS1", 8))
    self.assertTrue(self._host(2 * SPAS_PERIOD_US + 1000, "SPAS1"))
    self.assertEqual(self._stock(2 * SPAS_PERIOD_US + 2000, "SPAS2", 41), self._expected("SPAS2", 42))
    self.assertIsNone(self._stock(2 * SPAS_PERIOD_US + 3000, "SPAS2", 41))
    self.assertEqual(self._stock(2 * SPAS_PERIOD_US + 4000, "SPAS1", 8), self._expected("SPAS1", 9))

  def test_spas_only_car_bus(self):
    self._stock(SPAS_PERIOD_US, "SPAS2", 7)
    for bus in (1, 2):
      msg = self._spas("SPAS2", 8, bus=bus, blinker=3)
      self.assertFalse(self._tx(msg))
      self.assertFalse(self.safety.safety_tx_kept(msg))
    self.assertTrue(self._host(SPAS_PERIOD_US + 2000, "SPAS2"))

  def test_spas_other_frames_not_kept(self):
    # every other frame goes out at once as before, and a received non-SPAS frame releases nothing
    self._stock(SPAS_PERIOD_US, "SPAS2", 7)
    self.assertTrue(self._host(SPAS_PERIOD_US + 1000, "SPAS2"))
    for addr, bus, size in ((0x12A, 0, 16), (0x12A, 2, 16), (0x1CF, 2, 8), (0x50, 0, 16), (0x2A4, 0, 24), (0x165, 0, 32), (0x16A, 0, 24)):
      msg = libsafety_py.make_CANPacket(addr, bus, b"\x00" * size)
      self.assertFalse(self.safety.safety_tx_kept(msg), (hex(addr), bus))
      # the rx_tx hook only (the RX hook would see a relay malfunction for frames panda sends on bus 0)
      self.safety.set_timer(SPAS_PERIOD_US + 2000)
      self.assertFalse(self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *")), (hex(addr), bus))
    self.assertEqual(self._stock(2 * SPAS_PERIOD_US, "SPAS2", 8), self._expected("SPAS2", 9))

  def test_spas_not_sent_with_relay_malfunction(self):
    self._stock(SPAS_PERIOD_US, "SPAS2", 7)
    self.assertTrue(self._host(SPAS_PERIOD_US + 1000, "SPAS2"))
    self.safety.set_relay_malfunction(True)
    self.assertIsNone(self._stock(2 * SPAS_PERIOD_US, "SPAS2", 8))

  def _flip_b(self, field, byte=0, bit=0):
    state = common.state_buffer("safety_b")
    offset = libsafety_py.ffi.offsetof("SafetyCopy", "state") + libsafety_py.ffi.offsetof("SafetyState", field) + byte
    state[offset] = bytes([state[offset][0] ^ (1 << bit)])

  def _assert_fault(self):
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.assertEqual(common.state_buffer("safety_a")[:], common.state_buffer("safety_b")[:])
    self.safety.safety_redundancy_fault = False

  def test_spas_rx_tx_copies_compared(self):
    # B without the kept frame: a different decision
    self._stock(SPAS_PERIOD_US, "SPAS2", 7)
    self.assertTrue(self._host(SPAS_PERIOD_US + 1000, "SPAS2"))
    self._flip_b("hyundai_spas_kept", byte=1)
    self.assertEqual(self._stock(2 * SPAS_PERIOD_US, "SPAS2", 8), self._expected("SPAS2", 9))
    self._assert_fault()
    # B kept other bytes: the same decision, different frames
    self.assertTrue(self._host(2 * SPAS_PERIOD_US + 1000, "SPAS2"))
    self._flip_b("hyundai_spas_kept_data", byte=32 + 20)
    self.assertEqual(self._stock(3 * SPAS_PERIOD_US, "SPAS2", 9), self._expected("SPAS2", 10))
    self._assert_fault()
    # only B kept a frame
    self._flip_b("hyundai_spas_kept", byte=1)
    self.assertIsNone(self._stock(4 * SPAS_PERIOD_US, "SPAS2", 10))
    self._assert_fault()

  def test_spas_tx_kept_copies_compared(self):
    self._stock(SPAS_PERIOD_US, "SPAS2", 7)
    flag = libsafety_py.ffi.offsetof("SafetyCopy", "setup") + libsafety_py.ffi.offsetof("SafetySetup", "hyundai_canfd_spas_blinker")
    state = common.state_buffer("safety_b")
    state[flag] = b"\x00"
    msg = self._spas("SPAS2", 8, blinker=3)
    self.assertTrue(self.safety.safety_tx_kept(msg))
    self._assert_fault()

  def test_spas_no_diagnostic_request(self):
    # the parking ECU is never asked to go quiet (carrot sends 0x7B1 UDS)
    for bus in (0, 1, 2):
      for dat in (b"\x02\x10\x03\x00\x00\x00\x00\x00", b"\x03\x28\x83\x01\x00\x00\x00\x00", b"\x02\x3E\x80\x00\x00\x00\x00\x00"):
        self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x7B1, bus, dat)))

  def test_spas_stock_forwarded(self):
    # the parking ECU's frames keep going to the camera as before
    for addr in SPAS_ADDRS.values():
      self.assertEqual(self.safety.safety_fwd_hook(0, addr), 2)

  def test_spas_carcontroller_frames_kept(self):
    # the frames opendbc builds every frame (spas_blinker.create_spas_blinker_messages, 100 Hz) are accepted and kept,
    # and each stock frame (50 Hz) releases the newest one with its counter + 1
    CP = CarInterface.get_non_essential_params("HYUNDAI_IONIQ_9")
    CAN = CanBus(CP)
    stock = SpasStock()
    released = []
    for frame in range(12):
      t = (frame + 1) * 10000
      if frame % 2 == 0:
        counter = (254 + frame // 2) % 256
        released.append([self._stock(t, name, counter) for name in SPAS_NAMES])
        stock.counter = {addr: counter for addr in stock.counter}
      stock.fresh = {addr: frame > 0 for addr in stock.fresh}
      msgs = create_spas_blinker_messages(self.packer_cc, CAN, stock, BLINKER_LEFT if frame < 6 else BLINKER_RIGHT)
      self.assertEqual(len(msgs), 2 if frame > 0 else 0)
      self.safety.set_timer(t + 4000)
      for addr, dat, bus in msgs:
        msg = libsafety_py.make_CANPacket(addr, bus, dat)
        self.assertTrue(self._tx(msg), (frame, hex(addr)))
        self.assertTrue(self.safety.safety_tx_kept(msg))
    self.assertEqual(released[0], [None, None])
    for i, frames in enumerate(released[1:], start=1):
      counter = (254 + i + 1) % 256
      blinker = 3 if i <= 3 else 4
      self.assertEqual(frames, [self._expected("SPAS1", counter), self._expected("SPAS2", counter, blinker)], i)

  @property
  def packer_cc(self):
    from opendbc.can import CANPacker
    return CANPacker("hyundai_canfd_generated")


class TestHyundaiCanfdAngleSteeringSpasBlinker(HyundaiCanfdSpasBlinkerBase, TestHyundaiCanfdAngleSteering):
  SAFETY_PARAM = TestHyundaiCanfdAngleSteering.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_SPAS_BLINKER


class TestHyundaiCanfdLFASteeringCameraSccSpasBlinker(HyundaiCanfdSpasBlinkerBase, TestHyundaiCanfdLFASteeringBase):
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  SCC_BUS = 2
  EXTRA_SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_SPAS_BLINKER


class TestHyundaiCanfdAngleSteeringStockHandsOffSpasBlinker(SpasKeepHelpersBase, StockHandsOffClearBase, TestHyundaiCanfdAngleSteering):
  """The LFA 0x12A copy (ALT_EXP_STOCK_HANDS_OFF_CLEAR, every StockHandsOffClearBase test) with the SPAS turn signal on."""
  SAFETY_PARAM = TestHyundaiCanfdAngleSteering.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_SPAS_BLINKER

  def test_lfa_copy_and_spas_kept_together(self):
    self._hands_off_on()
    self.safety.set_controls_allowed(True)
    for frame in range(1, 41):
      t = frame * self.LFA_PERIOD_US
      if frame % 2 == 0:
        released = self._stock(t + 500, "SPAS2", frame // 2)
        self.assertEqual(released, self._expected("SPAS2", frame // 2 + 1) if frame > 2 else None, frame)
      self.safety.set_timer(t)
      stock_lfa = self.packer.make_can_msg_safety("LFA", 2, self._lfa_values(frame, sound=1, warning=4))
      forwarded = self.safety.safety_fwd_hook(2, 0x12A) == 0
      self.assertIsNone(self._rx_tx(stock_lfa), frame)
      self.assertEqual(forwarded, frame == 1, frame)
      self.safety.set_timer(t + self.LFA_HOST_DELAY_US)
      copy = self.packer.make_can_msg_safety("LFA", 0, self._lfa_values(frame))
      self.assertEqual(self._tx(copy), frame > 1, frame)
      self.assertFalse(self.safety.safety_tx_kept(copy), frame)
      self.assertEqual(self._host(t + self.LFA_HOST_DELAY_US + 100, "SPAS2"), frame >= 2, frame)


class SpasBlinkerBlockedBase(common.SafetyTest):
  """Without the flag, or where the car bus is not bus 0, panda passes no SPAS frame even right after a stock one, keeps
  nothing and sends nothing behind a stock frame."""

  def test_spas_blocked(self):
    for name in SPAS_NAMES:
      for bus in (0, 1, 2):
        self.setUp()
        self.safety.set_timer(SPAS_PERIOD_US)
        self._rx(self.packer.make_can_msg_safety(name, bus, {"COUNTER": 7}))
        self.safety.set_timer(SPAS_PERIOD_US + 2000)
        for tx_bus in (0, 1, 2):
          values = {"COUNTER": 8, **({"BLINKER_CONTROL": 3} if name == "SPAS2" else {})}
          msg = self.packer.make_can_msg_safety(name, tx_bus, values)
          self.assertFalse(self._tx(msg), (name, bus, tx_bus))
          self.assertFalse(self.safety.safety_tx_kept(msg), (name, bus, tx_bus))
        stock = self.packer.make_can_msg_safety(name, bus, {"COUNTER": 8})
        self.safety.set_timer(2 * SPAS_PERIOD_US)
        self._rx(stock)
        self.assertFalse(self.safety.safety_rx_tx_hook(stock, libsafety_py.ffi.new("CANPacket_t *")), (name, bus))


class TestHyundaiCanfdAngleSteeringSpasBlinkerOff(SpasBlinkerBlockedBase, TestHyundaiCanfdAngleSteering):
  pass


class TestHyundaiCanfdLKASteeringSpasBlinkerIgnored(SpasBlinkerBlockedBase, TestHyundaiCanfdLKASteeringEV):
  SAFETY_PARAM = TestHyundaiCanfdLKASteeringEV.SAFETY_PARAM | HyundaiSafetyFlags.CANFD_SPAS_BLINKER


class TestKeptHooksOtherModes(common.SafetyTestBase):
  """Modes without the kept host frame hooks keep nothing and send nothing behind a received frame."""
  SAFETY_MODEL = CarParams.SafetyModel.allOutput

  def test_nothing_kept(self):
    for mode, param in ((CarParams.SafetyModel.allOutput, 0), (CarParams.SafetyModel.hyundai, 0), (CarParams.SafetyModel.toyota, 0),
                        (CarParams.SafetyModel.noOutput, 0)):
      self.safety.set_safety_hooks(mode, param)
      for addr, size in ((0x165, 24), (0x16A, 32), (0x123, 8)):
        msg = libsafety_py.make_CANPacket(addr, 0, b"\x00" * size)
        self.assertFalse(self.safety.safety_tx_kept(msg), (mode, hex(addr)))
        self._rx(msg)
        self.assertFalse(self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *")), (mode, hex(addr)))

  def test_nothing_replaced(self):
    # kova_hdasync_1201: modes without the forwarded copy hook change no forwarded frame
    for mode, param in ((CarParams.SafetyModel.allOutput, 0), (CarParams.SafetyModel.hyundai, 0), (CarParams.SafetyModel.toyota, 0),
                        (CarParams.SafetyModel.noOutput, 0)):
      self.safety.set_safety_hooks(mode, param)
      for addr, bus in ((0x1CF, 0), (0x1CF, 2), (0x123, 0)):
        msg = libsafety_py.make_CANPacket(addr, bus, b"\x5a\x30\x80\x20\x00\x00\x00\x00")
        out = libsafety_py.make_CANPacket(addr, bus, b"\x5a\x30\x80\x20\x00\x00\x00\x00")
        self.assertFalse(self.safety.safety_fwd_replace(msg, out), (mode, hex(addr), bus))
        self.assertFalse(self.safety.safety_fwd_replace_source(msg), (mode, hex(addr), bus))
        self.assertEqual(bytes(out[0].data[0:8]), b"\x5a\x30\x80\x20\x00\x00\x00\x00")

  def test_ccnc_not_kept_or_replaced_without_angle_steering(self):
    # kova_txfix_1202: the CCNC_0x161 copy is kept and put into the stock frames only with angle steering
    for param in (HyundaiSafetyFlags.CAMERA_SCC, HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG, 0):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param)
      self.safety.set_controls_allowed(True)
      dat = bytes(range(32))
      self.assertFalse(self.safety.safety_tx_kept(libsafety_py.make_CANPacket(0x161, 0, dat)), param)
      msg = libsafety_py.make_CANPacket(0x161, 2, dat)
      out = libsafety_py.make_CANPacket(0x161, 2, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), param)
      self.assertEqual(bytes(out[0].data[0:32]), dat, param)
      # kova_hdaset_1202: nor the curvature in the camera ADRV_0x1ea
      msg = libsafety_py.make_CANPacket(0x1EA, 2, dat)
      out = libsafety_py.make_CANPacket(0x1EA, 2, dat)
      self.assertFalse(self.safety.safety_fwd_replace(msg, out), param)
      self.assertEqual(bytes(out[0].data[0:32]), dat, param)
      # kova_advmsg_1203: nor the OK prompt bits and the listed texts, also with openpilot longitudinal
      prompt = bytearray(dat)
      prompt[16:20] = bytes((0x80, 0x51, 0x10, 0x03))  # ALERTS_2 6, ALERTS_3 10, ALERTS_4 16, ALERTS_5 3
      prompt[25] = 0xC0
      for addr in (0x161, 0x1EA):
        msg = libsafety_py.make_CANPacket(addr, 2, bytes(prompt))
        out = libsafety_py.make_CANPacket(addr, 2, bytes(prompt))
        self.assertFalse(self.safety.safety_fwd_replace(msg, out), (param, hex(addr)))
        self.assertEqual(bytes(out[0].data[0:32]), bytes(prompt), (param, hex(addr)))

  def test_adrv_conditions_bit5_not_replaced_without_angle_steering(self):
    # kova_advmsg3_1203: nor ADRV_0x1ea byte 25 bit 5 (with ALERTS_3 19), also with openpilot longitudinal
    for param in (HyundaiSafetyFlags.CAMERA_SCC, HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG, 0):
      self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param)
      self.safety.set_controls_allowed(True)
      for byte25 in (0x20, 0x2A, 0xE0, 0xFF):
        dat = bytearray(range(32))
        dat[25] = byte25
        msg = libsafety_py.make_CANPacket(0x1EA, 2, bytes(dat))
        out = libsafety_py.make_CANPacket(0x1EA, 2, bytes(dat))
        self.assertFalse(self.safety.safety_fwd_replace(msg, out), (param, hex(byte25)))
        self.assertEqual(bytes(out[0].data[0:32]), bytes(dat), (param, hex(byte25)))


if __name__ == "__main__":
  unittest.main()
