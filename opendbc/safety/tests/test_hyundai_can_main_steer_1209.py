#!/usr/bin/env python3
# KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): panda Hyundai CAN mode with
# ALT_EXP_HYUNDAI_CAN_MAIN_STEER (stock longitudinal, radar SCC on bus 0 and camera SCC on bus 2): the radar MAIN (SCC11
# MainMode_ACC) turning on after a driver MAIN press (cluster CLU11, bus 0) or the LFA button (BCM_PO_11 LDA_BTN) engages always-on
# lateral, after an accepted host MAIN copy only with ALT_EXP_ALWAYS_ON_LATERAL or ALT_EXP_STOCK_AUTO_CRUISE; the MAIN turning off
# ends it; the host MAIN and SET copies follow the CAN FD stock automatic cruise conditions; RES, CANCEL, the torque limits and
# 'only while moving' are unchanged. Without the flag: as before. New tests only (the old safety tests are unchanged).
# KOVA kova_canmain_1209: 판다 CAN 모드 새 시험 — 운전자 MAIN·LFA = 항시 조향 켬, 콤마 MAIN 은 설정 비트일 때만, MAIN 꺼짐 = 끔,
# 콤마 MAIN·SET 사본 조건 칸마다, RES·CANCEL·토크 한도·움직일 때만 그대로, 비트 없음 = 지금과 같음.
import unittest

from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
import opendbc.safety.tests.test_hyundai as base_tests
from opendbc.safety.tests.hyundai_common import PREV_BUTTON_SAMPLES, Buttons

MAIN_STEER = AE.HYUNDAI_CAN_MAIN_STEER
ALWAYS_ON = AE.ALWAYS_ON_LATERAL
AUTO_CRUISE = AE.STOCK_AUTO_CRUISE
T0 = 10_000_000  # us


class CanMainSteerCases:
  """The cases, mixed into the CAN safety test classes below (radar SCC, camera SCC, legacy)."""

  def _start(self, alt=MAIN_STEER, moving=True, main_on=False):
    self.safety.set_alternative_experience(alt)
    self._reset_safety_hooks()
    self.safety.set_timer(T0)
    self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1 if moving else 0))
    self._rx(self._button_msg(Buttons.NONE))  # an idle cluster frame
    self._rx(self._scc11(main_on))

  def _at(self, us):
    self.safety.set_timer(T0 + us)

  def _scc11(self, main_on):
    return self.packer.make_can_msg_safety("SCC11", self.SCC_BUS, {"MainMode_ACC": int(main_on)})

  def _lda(self, pressed):
    return self.packer.make_can_msg_safety("BCM_PO_11", 0, {"LDA_BTN": int(pressed)})

  def _driver_main(self):
    self._rx(self._button_msg(Buttons.NONE, main_button=1))
    self._rx(self._button_msg(Buttons.NONE))

  def _copy(self, button=Buttons.NONE, main=0):
    return self._tx(self._button_msg(button, main_button=main, bus=self.BUTTONS_TX_BUS))

  def _main_copy(self):
    return self._copy(Buttons.NONE, main=1)

  def _set_copy(self):
    return self._copy(Buttons.SET)

  def _engaged(self):
    return self.safety.get_lateral_engaged()

  # *** without the flag: as before ***

  def test_flag_off_main_is_not_steering(self):
    for alt in (AE.DEFAULT, ALWAYS_ON, AUTO_CRUISE, ALWAYS_ON | AUTO_CRUISE):
      with self.subTest(alt=alt):
        self._start(alt)
        self._driver_main()
        self._rx(self._scc11(True))
        self.assertFalse(self._engaged())
        self.assertFalse(self._lateral_cmd_allowed())
        self._rx(self._lda(True))
        self.assertFalse(self._engaged())
        self._rx(self._scc11(False))
        self.assertFalse(self._main_copy())
        self._rx(self._scc11(True))
        self._rx(self._user_gas_msg(1))
        self.assertFalse(self._set_copy())

  def test_flag_off_always_on_keeps_the_cruise_engagement(self):
    # ALWAYS_ON_LATERAL alone: the cruise engagement engages, the MAIN off does not end it (as before)
    self._start(ALWAYS_ON)
    self._rx(self._scc11(True))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed() and self._engaged())
    self._rx(self._pcm_status_msg(False))
    self._rx(self._scc11(False))
    self.assertTrue(self._engaged() and self._lateral_cmd_allowed())

  # *** the driver MAIN ***

  def test_driver_main_engages_at_once(self):
    for alt in (MAIN_STEER, MAIN_STEER | ALWAYS_ON, MAIN_STEER | AUTO_CRUISE):
      with self.subTest(alt=alt):
        self._start(alt)
        self.assertFalse(self._lateral_cmd_allowed())
        self._driver_main()
        self._at(50_000)
        self._rx(self._scc11(True))
        self.assertTrue(self._engaged())
        self.assertFalse(self.safety.get_controls_allowed())  # no cruise: lateral only
        self.assertTrue(self._lateral_cmd_allowed())

  def test_driver_main_press_window(self):
    for delay, engaged in ((999_999, True), (1_000_000, False), (2_000_000, False)):
      with self.subTest(delay=delay):
        self._start()
        self._driver_main()
        self._at(delay)
        self._rx(self._scc11(True))
        self.assertEqual(engaged, self._engaged())

  def test_main_on_without_a_press_is_not_an_engagement(self):
    self._start()
    self._rx(self._scc11(True))
    self.assertFalse(self._engaged())
    self.assertFalse(self._lateral_cmd_allowed())
    # a MAIN already on at the first SCC11 frame is no edge either
    self._start(main_on=True)
    self._driver_main()
    self._rx(self._scc11(True))
    self.assertFalse(self._engaged())

  def test_main_off_ends_it(self):
    self._start()
    self._driver_main()
    self._rx(self._scc11(True))
    self.assertTrue(self._lateral_cmd_allowed())
    self._rx(self._scc11(False))
    self.assertFalse(self._engaged())
    self.assertFalse(self._lateral_cmd_allowed())

  def test_cruise_ended_by_the_brake_keeps_steering_until_main_off(self):
    self._start()
    self._driver_main()
    self._rx(self._scc11(True))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._lateral_cmd_allowed())
    self._rx(self._user_brake_msg(False))
    self._rx(self._scc11(False))
    self.assertFalse(self._lateral_cmd_allowed())

  def test_set_with_the_main_on_engages_too(self):
    # the MAIN was already on (no edge seen): SET engages the cruise and always-on lateral (safety.h rising edge)
    self._start(main_on=True)
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._pcm_status_msg(True))
    self._rx(self._pcm_status_msg(False))
    self.assertTrue(self._engaged() and self._lateral_cmd_allowed())

  def test_moving_only_and_torque_limits(self):
    self._start()
    self._driver_main()
    self._rx(self._scc11(True))
    self.assertTrue(self._lateral_cmd_allowed())
    self._set_prev_torque(0)
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP + 1)))
    self._rx(self._speed_msg(0))
    self.assertFalse(self._lateral_cmd_allowed())
    self._rx(self._speed_msg(self.STANDSTILL_THRESHOLD + 1))
    self.assertTrue(self._lateral_cmd_allowed())

  # *** the LFA button ***

  def test_lfa_button_engages(self):
    self._start()
    self._rx(self._lda(False))
    self.assertFalse(self._engaged())
    self._rx(self._lda(True))
    self.assertTrue(self._engaged() and self._lateral_cmd_allowed())
    self.assertFalse(self.safety.get_controls_allowed())

  # *** our MAIN copy ***

  def test_host_main_engages_only_with_a_setting_flag(self):
    for alt, accepted in ((MAIN_STEER, False), (MAIN_STEER | ALWAYS_ON, True), (MAIN_STEER | AUTO_CRUISE, True)):
      with self.subTest(alt=alt):
        self._start(alt, moving=False)
        self.assertEqual(accepted, self._main_copy())
        self._at(100_000)
        self._rx(self._scc11(True))
        self.assertEqual(accepted, self._engaged())

  def test_host_main_copy_conditions(self):
    alt = MAIN_STEER | ALWAYS_ON
    self._start(alt, moving=False)
    self.assertTrue(self._main_copy())  # standing still
    self._start(alt, moving=True)
    self.assertFalse(self._main_copy())  # moving without the accelerator
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self._main_copy())  # the accelerator pressed
    self._start(alt, moving=True)
    self._rx(self._user_gas_msg(1))
    self._rx(self._user_gas_msg(0))
    self._at(499_999)
    self.assertTrue(self._main_copy())  # released 0.5 s ago at most
    self._start(alt, moving=True)
    self._rx(self._user_gas_msg(1))
    self._rx(self._user_gas_msg(0))
    self._at(500_000)
    self.assertFalse(self._main_copy())
    for name, setup in (("main on", lambda: self._rx(self._scc11(True))),
                        ("cruise on", lambda: self._rx(self._pcm_status_msg(True))),
                        ("brake", lambda: self._rx(self._user_brake_msg(True))),
                        ("cluster button", lambda: self._rx(self._button_msg(Buttons.SET))),
                        ("cluster main", lambda: self._rx(self._button_msg(Buttons.NONE, main_button=1)))):
      with self.subTest(name=name):
        self._start(alt, moving=False)
        setup()
        self.assertFalse(self._main_copy())
    # no SCC11 frame yet
    self.safety.set_alternative_experience(alt)
    self._reset_safety_hooks()
    self._rx(self._speed_msg(0))
    self._rx(self._button_msg(Buttons.NONE))
    self.assertFalse(self._main_copy())
    # other shapes: the MAIN bit with a cruise button
    self._start(alt, moving=False)
    self.assertFalse(self._copy(Buttons.SET, main=1))

  def test_press_copy_limits(self):
    self._start(MAIN_STEER | ALWAYS_ON, moving=False)
    self.assertTrue(all(self._main_copy() for _ in range(3)))
    self.assertFalse(self._main_copy())  # at most 3 copies per press
    self._at(999_999)
    self.assertFalse(self._main_copy())
    self._at(1_000_000)
    self.assertTrue(self._main_copy())  # a new press 1 s after the start of the last

  # *** our SET copy ***

  def test_set_copy_conditions(self):
    alt = MAIN_STEER | AUTO_CRUISE
    self._start(alt, main_on=True)
    self.assertFalse(self._set_copy())  # no accelerator moment
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self._set_copy())
    for name, alt2, setup in (("main off", alt, lambda: self._rx(self._scc11(False))),
                              ("cruise on", alt, lambda: self._rx(self._pcm_status_msg(True))),
                              ("brake", alt, lambda: self._rx(self._user_brake_msg(True))),
                              ("cluster button", alt, lambda: self._rx(self._button_msg(Buttons.RESUME))),
                              ("always-on only", MAIN_STEER | ALWAYS_ON, lambda: None),
                              ("main steer only", MAIN_STEER, lambda: None)):
      with self.subTest(name=name):
        self._start(alt2, main_on=True)
        self._rx(self._user_gas_msg(1))
        setup()
        self.assertFalse(self._set_copy())

  def test_set_copy_is_the_recent_button_of_the_cruise_engagement(self):
    self._start(MAIN_STEER | AUTO_CRUISE, main_on=True)
    for _ in range(2 * PREV_BUTTON_SAMPLES):
      self._rx(self._button_msg(Buttons.NONE))  # no driver button for a while
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self._set_copy())
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_res_and_cancel_rules_unchanged(self):
    self._start(MAIN_STEER | ALWAYS_ON | AUTO_CRUISE, main_on=True)
    self.safety.set_controls_allowed(0)
    self.assertFalse(self._copy(Buttons.RESUME))
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._copy(Buttons.RESUME))
    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      self.assertEqual(enabled, self._copy(Buttons.CANCEL))

  # *** the bus of SCC11 ***

  def test_scc11_on_the_other_bus_is_ignored(self):
    other = 2 if self.SCC_BUS == 0 else 0
    self._start()
    self._driver_main()
    self._rx(self.packer.make_can_msg_safety("SCC11", other, {"MainMode_ACC": 1}))
    self.assertFalse(self._engaged())


class TestCanMainSteerRadarScc(CanMainSteerCases, base_tests.TestHyundaiSafety):
  pass


class TestCanMainSteerCameraScc(CanMainSteerCases, base_tests.TestHyundaiSafetyCameraSCC):
  pass


class TestCanMainSteerLegacy(CanMainSteerCases, base_tests.TestHyundaiLegacySafety):
  pass


# only the cases above run here; the inherited safety tests run in test_hyundai.py
_OWN = set(CanMainSteerCases.__dict__)
for _cls in (TestCanMainSteerRadarScc, TestCanMainSteerCameraScc, TestCanMainSteerLegacy):
  for _name in dir(base_tests.TestHyundaiSafety):
    if _name.startswith("test") and _name not in _OWN:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
