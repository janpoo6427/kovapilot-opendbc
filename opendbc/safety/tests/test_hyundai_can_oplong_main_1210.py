#!/usr/bin/env python3
# KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A): panda Hyundai CAN
# mode with openpilot longitudinal (radar disabled, camera SCC, FCEV gas) and ALT_EXP_HYUNDAI_CAN_MAIN_STEER: panda keeps the host's
# openpilot MAIN. It starts on only with ALT_EXP_ALWAYS_ON_LATERAL or ALT_EXP_PEDAL_RESUME, every driver MAIN press (cluster CLU11)
# toggles it (a press while openpilot is engaged is a MAIN off), the host SCC11 MainMode_ACC turning on again is followed only
# standing still (the frame is never refused); the MAIN off ends controls and always-on lateral and allows nothing (SET, RES and
# the pedals, decision 1 A); the driver MAIN on engages always-on lateral (moving only, torque limits unchanged), after the host
# MAIN a setting flag and an accelerator press or release do; ALT_EXP_PEDAL_RESUME re-allows controls on the pedals like CAN FD
# (each condition); CANCEL as before. Without the flag: as before. New tests only (the old safety tests are unchanged).
# KOVA kova_canmain2_1210: 판다 CAN openpilot 종방향 새 시험 — 비트 없음 = 그대로 · 시작(설정 비트 있음 = 켜짐/없음 = 꺼짐) · 운전자 MAIN
# 토글 · MAIN 꺼짐 = 허락 끔·SET/RES 무시(①A) · 운전자 MAIN 켬 = 조향 허락(움직일 때만·토크 한도) · 콤마 다시 켬 = 서 있을 때만 ·
# 페달 다시 켬 조건 칸마다(CAN FD 꼴) · CANCEL 그대로.
import unittest

from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
import opendbc.safety.tests.test_hyundai as base_tests
from opendbc.safety.tests.hyundai_common import Buttons

MAIN_STEER = AE.HYUNDAI_CAN_MAIN_STEER
ALWAYS_ON = AE.ALWAYS_ON_LATERAL
PEDAL = AE.PEDAL_RESUME
T0 = 10_000_000  # us


class CanOplongMainCases:
  """The cases, mixed into the openpilot longitudinal CAN safety test classes below (radar disabled, camera SCC, FCEV)."""

  def _start(self, alt=MAIN_STEER, moving=True):
    self.safety.set_alternative_experience(alt)
    self.safety.safety_heartbeat(False)
    self._reset_safety_hooks()
    self.safety.set_timer(T0)
    self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1 if moving else 0))
    self._rx(self._button_msg(Buttons.NONE))  # an idle cluster frame
    self._rx(self._tcs13())
    self._rx(self._user_gas_msg(0))

  def _tcs13(self, brake=False, acc_enable=0):
    return self.packer.make_can_msg_safety("TCS13", 0, {"DriverOverride": 2 if brake else 0, "ACCEnable": acc_enable})

  def _press(self, button):
    self._rx(self._button_msg(button))
    self._rx(self._button_msg(Buttons.NONE))

  def _driver_main(self):
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self._rx(self._button_msg(Buttons.NONE))

  def _host_main(self, main_on):
    return self._tx(self.packer.make_can_msg_safety("SCC11", 0, {"MainMode_ACC": int(main_on)}))

  def _gas(self, pressed):
    self._rx(self._user_gas_msg(int(pressed)))

  def _allowed(self):
    return self.safety.get_controls_allowed()

  def _lateral(self):
    return self.safety.get_lateral_engaged()

  def _set_engages(self):
    """SET (press and release) allows controls only with the panda MAIN on; controls are taken back after."""
    self.safety.set_controls_allowed(False)
    self._press(Buttons.SET)
    allowed = self._allowed()
    self.safety.set_controls_allowed(False)
    return allowed

  # *** without the flag: as before ***

  def test_flag_off_as_before(self):
    for alt in (0, ALWAYS_ON, PEDAL, ALWAYS_ON | PEDAL):
      self._start(alt)
      self.assertTrue(self._set_engages(), alt)
      self._driver_main()
      self.assertTrue(self._set_engages(), alt)  # MAIN does not matter
      self.safety.set_lateral_engaged(False)
      self._driver_main()
      self.assertFalse(self._lateral(), alt)  # MAIN is no engagement
      self.assertTrue(self._set_engages(), alt)
      for main_on in (False, True, False, True):
        self.assertTrue(self._host_main(main_on))
      self.safety.set_lateral_engaged(False)
      self._gas(True)
      self._gas(False)
      self.assertFalse(self._allowed() or self._lateral(), alt)  # no pedal permission on CAN
      self._rx(self._tcs13(acc_enable=1))
      self._press(Buttons.SET)
      self.assertTrue(self._allowed(), alt)  # TCS13 ACCEnable is not read

  # *** the start ***

  def test_start_on_only_with_a_setting_flag(self):
    for alt, on in ((MAIN_STEER, False), (MAIN_STEER | ALWAYS_ON, True), (MAIN_STEER | PEDAL, True),
                    (MAIN_STEER | ALWAYS_ON | PEDAL, True), (MAIN_STEER | AE.STOCK_AUTO_CRUISE, False)):
      self._start(alt)
      self.assertEqual(self._set_engages(), on, alt)

  # *** the driver MAIN ***

  def test_driver_main_toggles(self):
    self._start(MAIN_STEER)
    self.assertFalse(self._set_engages())
    for on in (True, False, True, False):
      self._driver_main()
      self.assertEqual(self._set_engages(), on)
      self.assertEqual(self._lateral(), on)

  def test_main_edge_only(self):
    self._start(MAIN_STEER)
    for _ in range(5):  # a held MAIN is one press
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self._rx(self._button_msg(Buttons.NONE))
    self.assertTrue(self._set_engages())

  def test_main_off_ends_controls_and_steering(self):
    self._start(MAIN_STEER | ALWAYS_ON)
    self._press(Buttons.SET)
    self.assertTrue(self._allowed() and self._lateral() and self._lateral_cmd_allowed())
    self._driver_main()
    self.assertFalse(self._allowed() or self._lateral() or self._lateral_cmd_allowed())

  def test_set_res_do_nothing_while_off(self):
    for alt in (MAIN_STEER, MAIN_STEER | ALWAYS_ON | PEDAL):
      self._start(alt)
      if alt & (ALWAYS_ON | PEDAL):
        self._driver_main()  # off by the driver
      for button in (Buttons.SET, Buttons.RESUME):
        self._press(button)
        self.assertFalse(self._allowed() or self._lateral(), (alt, button))
        self.assertFalse(self._lateral_cmd_allowed())

  def test_driver_main_on_steers_moving_only_with_the_torque_limits(self):
    self._start(MAIN_STEER)
    self._driver_main()
    self.assertTrue(self._lateral() and not self._allowed())
    self.assertTrue(self._lateral_cmd_allowed())
    self._set_prev_torque(0)
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP + 1)))
    self._rx(self._speed_msg(0))
    self.assertFalse(self._lateral_cmd_allowed())
    self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1))
    self.assertTrue(self._lateral_cmd_allowed())

  def test_press_while_engaged_is_main_off(self):
    # the CAN FD form: a press while openpilot is engaged (heartbeat) is a MAIN off, so the two toggles line up again
    self._start(MAIN_STEER)
    self.safety.safety_heartbeat(True)
    self._driver_main()
    self.assertFalse(self._set_engages())
    self.safety.safety_heartbeat(False)
    self._driver_main()
    self.assertTrue(self._set_engages())

  def test_cruise_ended_by_brake_or_cancel_keeps_steering_until_main_off(self):
    for end in ("brake", "cancel"):
      self._start(MAIN_STEER)
      self._driver_main()
      self._press(Buttons.SET)
      self.assertTrue(self._allowed() and self._lateral())
      if end == "brake":
        self._rx(self._tcs13(brake=True))
        self._rx(self._tcs13())
      else:
        self._press(Buttons.CANCEL)
      self.assertFalse(self._allowed(), end)
      self.assertTrue(self._lateral() and self._lateral_cmd_allowed(), end)
      self._driver_main()
      self.assertFalse(self._lateral() or self._lateral_cmd_allowed(), end)

  # *** the host MAIN (SCC11 MainMode_ACC) ***

  def test_host_main_on_again_only_standing(self):
    for moving in (False, True):
      self._start(MAIN_STEER | ALWAYS_ON)
      self.assertTrue(self._host_main(True))
      self._driver_main()  # off by the driver
      self.assertTrue(self._host_main(True))  # the host frames after the press: no rising edge
      self.assertFalse(self._set_engages())
      self.assertTrue(self._host_main(False))  # the host has it off too
      self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1 if moving else 0))
      self.assertTrue(self._host_main(True))  # the host turns it on again (in Park): the frame always goes
      self.assertEqual(self._set_engages(), not moving, moving)

  def test_host_main_off_is_not_followed(self):
    self._start(MAIN_STEER | ALWAYS_ON)
    self.assertTrue(self._host_main(True))
    self.assertTrue(self._host_main(False))
    self.assertTrue(self._set_engages())  # a host frame late after a driver press must not turn it off

  def test_host_main_needs_no_setting_to_be_followed_standing(self):
    # the host turns it on again only with a setting on (opendbc can_oplong_main.py); panda follows any host on standing
    self._start(MAIN_STEER, moving=False)
    self.assertTrue(self._host_main(False))
    self.assertTrue(self._host_main(True))
    self.assertFalse(self._lateral())  # no steering from the host MAIN by itself
    self.assertTrue(self._set_engages())

  # *** the steering after the host MAIN: a setting flag and the accelerator moment ***

  def test_steering_after_the_host_main_at_the_accelerator(self):
    for alt in (MAIN_STEER | ALWAYS_ON, MAIN_STEER | PEDAL, MAIN_STEER | ALWAYS_ON | PEDAL):
      for moment in ("press", "release"):
        self._start(alt)
        self.assertFalse(self._lateral(), alt)
        if moment == "release":
          self._gas(True)
          self.safety.set_lateral_engaged(False)
          self._gas(False)
        else:
          self._gas(True)
        self.assertTrue(self._lateral() and self._lateral_cmd_allowed(), (alt, moment))

  def test_no_steering_at_the_accelerator_without_a_setting_or_with_the_main_off(self):
    self._start(MAIN_STEER)
    self._gas(True)
    self._gas(False)
    self.assertFalse(self._lateral())
    self._start(MAIN_STEER | ALWAYS_ON)
    self._driver_main()  # off
    self._gas(True)
    self._gas(False)
    self.assertFalse(self._lateral() or self._lateral_cmd_allowed())
    # a held accelerator is no new moment
    self._start(MAIN_STEER | ALWAYS_ON)
    self._gas(True)
    self.safety.set_lateral_engaged(False)
    self._gas(True)
    self.assertFalse(self._lateral())

  # *** pedal resume (ALT_EXP_PEDAL_RESUME, the CAN FD form) ***

  def test_pedal_resume_moments(self):
    alt = MAIN_STEER | PEDAL
    self._start(alt)
    self._gas(True)
    self.assertTrue(self._allowed())  # press
    self.safety.set_controls_allowed(False)
    self._gas(True)
    self.assertTrue(self._allowed())  # held
    self.safety.set_controls_allowed(False)
    self._gas(False)
    self.assertTrue(self._allowed())  # release
    self.safety.set_controls_allowed(False)
    self._rx(self._tcs13(brake=True))
    self.assertFalse(self._allowed())
    self._rx(self._tcs13())
    self.assertTrue(self._allowed())  # brake release
    # only with the flag
    self._start(MAIN_STEER | ALWAYS_ON)
    self._gas(True)
    self._rx(self._tcs13(brake=True))
    self._rx(self._tcs13())
    self.assertFalse(self._allowed())

  def test_pedal_resume_each_condition(self):
    alt = MAIN_STEER | PEDAL
    # the MAIN off
    self._start(alt)
    self._driver_main()
    self._gas(True)
    self.assertFalse(self._allowed())
    # TCS13 ACCEnable not 0: cruise unavailable, also ends controls
    self._start(alt)
    self._press(Buttons.SET)
    self.assertTrue(self._allowed())
    self._rx(self._tcs13(acc_enable=1))
    self.assertFalse(self._allowed())
    self._gas(True)
    self.assertFalse(self._allowed())
    self._rx(self._tcs13())
    self._gas(False)
    self.assertTrue(self._allowed())
    # CANCEL since the last SET or RES
    self._start(alt)
    self._press(Buttons.CANCEL)
    self._gas(True)
    self.assertFalse(self._allowed())
    self._gas(False)
    self._press(Buttons.SET)
    self.safety.set_controls_allowed(False)
    self._gas(True)
    self.assertTrue(self._allowed())
    # the brake pressed
    self._start(alt)
    self._rx(self._tcs13(brake=True))
    self._gas(True)
    self.assertFalse(self._allowed())

  def test_cancel_exits_as_before(self):
    self._start(MAIN_STEER | ALWAYS_ON | PEDAL)
    self._press(Buttons.SET)
    self.assertTrue(self._allowed())
    self._rx(self._button_msg(Buttons.CANCEL))
    self.assertFalse(self._allowed())


class TestCanOplongMainRadar(CanOplongMainCases, base_tests.TestHyundaiLongitudinalSafety):
  # the same safety modes as the base classes, whose TX lists the cross-mode check (test_tx_hook_on_wrong_safety_mode) already has
  TX_MSGS = None


class TestCanOplongMainCameraScc(CanOplongMainCases, base_tests.TestHyundaiLongitudinalSafetyCameraSCC):
  TX_MSGS = None


class TestCanOplongMainFcev(CanOplongMainCases, base_tests.TestHyundaiSafetyFCEVLong):
  TX_MSGS = None


# only the cases above run here; the inherited safety tests run in test_hyundai.py
_OWN = set(CanOplongMainCases.__dict__)
for _cls in (TestCanOplongMainRadar, TestCanOplongMainCameraScc, TestCanOplongMainFcev):
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _OWN:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
