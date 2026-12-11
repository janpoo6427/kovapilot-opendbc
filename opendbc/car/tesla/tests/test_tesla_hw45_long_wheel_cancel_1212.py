"""KOVA kova_teslalongwheelimpl_1212 (janpoo 12/12 06:18:35 'A', 1581057636936187966; investigation 1580965131456749670):
TESLA_MODEL_Y_HW45 with openpilot longitudinal control - a real right wheel press while TACC is engaged cancels TACC.
With openpilot longitudinal panda blocks the stock DAS_control (0x2B9), so the car never gets the stock DAS cancel (accState 13, sent
0.27-0.31 s after a press while engaged in the logs). The car controller now puts ACC_CANCEL (13) in its own DAS_control from the next
frame after a real rising press (bus 1, src 1) while TACC is ENABLED, OVERRIDE, PRE_FAULT or PRE_CANCEL (not STANDSTILL), until TACC is
off or 0.6 s after the press (one window per press). Only the state changes: the frame timing, counter and accel fields stay.
- presses from STANDBY, UNAVAILABLE, FAULT, STANDSTILL, our own echoed press (src 129) and the automatic cruise press are none
- TACC off ends the window for good (turning it on again within 0.6 s sends no 13), then kovaWheelCancel and the lock (B) follow
- the Autosteer setting cancel and the controlsd cancel stay 13; openpilot longitudinal off and other Teslas are unchanged
- every DAS_control the car controller sends goes through panda (tesla.h does not check the state with openpilot longitudinal;
  panda tests already sending 13 with it: test_tesla.py TestTeslaGen2LongitudinalSafety test_autopark_summon_behavior and
  test_autopark_summon_while_enabled, and the same in TestTeslaLongitudinalSafety)
KOVA kova_teslalongwheelimpl_1212: 테슬라 HW4.5 콤마 종방향 켬 — TACC 켜진 중(ENABLED·OVERRIDE·PRE_FAULT·PRE_CANCEL, 정지 중 뺌) 진짜 휠
누름 오름 → 다음 0x2B9 부터 13, TACC 꺼지거나 0.6 s 넘으면 4(누름 하나에 한 창, 상태 값만) · 대기·꺼짐·고장·정지 중·메아리·자동 크루즈 흉내 0 ·
끈 뒤 다시 켬 13 0 · 꺼지면 kovaWheelCancel·잠금 그대로 · 메뉴 켬 13·취소 13 그대로 · 콤마 종방향 끔·다른 테슬라 그대로 · 판다 막힘 0."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR
from opendbc.car.tesla.tests.test_gen2_layout import CanHarness, gen1_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import AUTO, CP_with, Car, STEP_NS, SWITCH
from opendbc.car.tesla.values import CANBUS, CAR

DAS_CONTROL = 0x2B9
ACC_ON, ACC_CANCEL = 4, 13  # DAS_accState
UNAVAILABLE, STANDBY, ENABLED, STANDSTILL, OVERRIDE, FAULT, PRE_FAULT, PRE_CANCEL = range(8)  # DI_cruiseState (tesla_model3_party.dbc)
D, P = 4, 1  # DI_gear
WINDOW_STEPS = 60  # 0.6 s of 10 ms updates (WHEEL_CANCEL_NS)


def acc_state(dat: bytes) -> int:
  return dat[1] >> 4  # DAS_accState 12|4


def counter(dat: bytes) -> int:
  return (dat[6] >> 5) & 0x7  # DAS_controlCounter 53|3


class LongCar(Car):
  """The 1211 Car harness (100 Hz, 0x3C2 page 1 frames only where the test puts them) driven like controlsd with pcmCruise: openpilot
  is engaged while TACC is (accel when longActive), and every DAS_control (bus 0) we send is kept with the controller step it was sent
  in. With panda set, the same CAN goes through panda rx and every frame we send through panda tx."""

  def __init__(self, CP, panda=False):
    super().__init__(CP)
    self.steps = 0
    self.das: list[tuple[int, bytes]] = []  # (controller step, frame)
    self.safety = None
    self.tx = self.tx_blocked = 0
    if panda:
      from opendbc.car.structs import CarParams
      from opendbc.safety.tests.libsafety import libsafety_py
      self.lib = libsafety_py
      self.safety = libsafety_py.libsafety
      self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, CP.safetyConfigs[0].safetyParam)
      self.safety.init_tests()
      self.safety.set_alternative_experience(int(CP.alternativeExperience))

  def step(self, swc: bytes | None = None, swc_src: int = CANBUS.vehicle, cancel=False, accel=-1.0, **kw):
    """one 10 ms update and controller step; returns (CarState, [DAS_control frames], [our 0x3C2 frames])"""
    frames = [self.status(self.frame % 2, 1)]
    if swc is not None:
      frames.append(CanData(SWC_ADDR, swc, swc_src))
    values = merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, self.values(**kw))
    if self.safety is not None:  # panda reads ESP_B too: its quality flag and the second speed (within delta of DI_speed)
      values = merge(values, {"ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": kw.get("kph", 40.0)}})
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    if self.safety is not None:
      self.safety.set_timer((self.t // 1000) % (1 << 32))
      for addr, dat, bus in all_frames:
        if bus < 128:
          self.safety.safety_rx_hook(self.lib.make_CANPacket(addr, bus, dat))
    cs = self.CI.update([(self.t, all_frames)])
    CC = structs.CarControl()
    CC.enabled = bool(cs.cruiseState.enabled)
    CC.longActive = CC.enabled
    CC.actuators.accel = accel if CC.longActive else 0.0
    CC.cruiseControl.cancel = cancel
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    das = [bytes(dat) for addr, dat, bus in sends if addr == DAS_CONTROL and bus == CANBUS.party]
    self.das += [(self.steps, dat) for dat in das]
    self.steps += 1
    if self.safety is not None:
      for addr, dat, bus in sends:
        self.tx += 1
        self.tx_blocked += not self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat))
    return cs, das, [bytes(dat) for addr, dat, bus in sends if addr == SWC_ADDR]

  def drive(self, seconds: float, idle_every: int = 10, swc: bytes | None = None, **kw):
    """seconds of updates with the real idle frame (or swc) every idle_every updates; returns the updates' step() results"""
    return [self.step((swc or IDLE_FRAME) if self.frame % idle_every == 0 else None, **kw) for _ in range(int(round(seconds * 100)))]

  def press(self, **kw) -> int:
    """one real press frame (a rising press) in the next update; returns its controller step"""
    p = self.steps
    self.step(PRESS_FRAME, **kw)
    return p

  def states_from(self, step: int) -> list[tuple[int, int]]:
    """(steps after step, DAS_accState) of every DAS_control sent from controller step on"""
    return [(s - step, acc_state(dat)) for s, dat in self.das if s >= step]


def long_car(alt_exp=0, panda=False):
  car = LongCar(CP_with(alt_exp=alt_exp, alpha_long=True), panda=panda)
  car.drive(1.0)  # standby, menu off, 40 km/h
  car.drive(1.0, cruise=ENABLED)
  return car


class TestPressWhileEngaged(unittest.TestCase):
  def test_enabled_press_cancels_from_the_next_frame_for_0_6_s(self):
    # ① + ④: the next DAS_control after the press update is 13, for 0.6 s while TACC stays on (the car did not follow), then 4
    car = long_car()
    p = car.press(cruise=ENABLED)
    car.drive(1.5, cruise=ENABLED)
    self.assertEqual({ACC_ON}, {acc_state(dat) for s, dat in car.das if s < p})
    rows = car.states_from(p)
    self.assertLessEqual(rows[0][0], 3)
    self.assertEqual(ACC_CANCEL, rows[0][1])
    for after, state in rows:
      self.assertEqual(ACC_CANCEL if after <= WINDOW_STEPS else ACC_ON, state, after)
    self.assertIn(sum(state == ACC_CANCEL for _, state in rows), (15, 16))

  def test_only_the_state_changes(self):
    # the 13 frames are the frames a car without the press sends (timing, counter, set speed, accel, jerk), but the state
    car, twin = long_car(), long_car()
    p = car.press(cruise=ENABLED)
    twin.step(IDLE_FRAME, cruise=ENABLED)
    car.drive(1.0, cruise=ENABLED)
    twin.drive(1.0, cruise=ENABLED)
    self.assertEqual([s for s, _ in car.das], [s for s, _ in twin.das])
    cancels = 0
    for (s, dat), (_, ref) in zip(car.das, twin.das, strict=True):
      self.assertEqual(ACC_ON, acc_state(ref))
      if s >= p and acc_state(dat) == ACC_CANCEL:
        cancels += 1
        self.assertEqual(dat[0], ref[0])
        self.assertEqual(dat[1] & 0x0F, ref[1] & 0x0F)
        self.assertEqual(dat[2:7], ref[2:7])
        checksum = (DAS_CONTROL & 0xFF) + (DAS_CONTROL >> 8) + sum(dat[:7])
        self.assertEqual(checksum & 0xFF, dat[7])
      else:
        self.assertEqual(dat, ref)
    self.assertGreaterEqual(cancels, 15)
    counters = [counter(dat) for _, dat in car.das]
    self.assertEqual(counters, [(counters[0] + i) % 8 for i in range(len(counters))])

  def test_engaged_states(self):
    # ② ⑤ ⑥: ENABLED, OVERRIDE, PRE_FAULT, PRE_CANCEL cancel; UNAVAILABLE, STANDBY, STANDSTILL, FAULT do not
    for state in range(8):
      with self.subTest(state=state):
        car = LongCar(CP_with(alt_exp=0, alpha_long=True))
        car.drive(1.0)
        car.drive(1.0, cruise=state, gas=state == OVERRIDE)
        p = car.press(cruise=state, gas=state == OVERRIDE)
        car.drive(0.3, cruise=state, gas=state == OVERRIDE)
        cancels = [after for after, s in car.states_from(p) if s == ACC_CANCEL]
        if state in (ENABLED, OVERRIDE, PRE_FAULT, PRE_CANCEL):
          self.assertTrue(cancels)
          self.assertLessEqual(cancels[0], 3)
        else:
          self.assertEqual([], cancels)

  def test_tacc_off_ends_it_at_the_next_frame(self):
    # ③: TACC off in the update 0.05 s after the press: every frame from that update on is 4
    car = long_car()
    p = car.press(cruise=ENABLED)
    car.drive(0.04, cruise=ENABLED)
    off = car.steps
    car.drive(1.0, cruise=STANDBY)
    self.assertTrue(all(s == ACC_CANCEL for after, s in car.states_from(p) if after < off - p))
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(off)})

  def test_standby_and_standstill_press(self):
    # ⑤ ⑥: a press from STANDBY turns TACC on (the car, 0.15 s later): no 13; a press at standstill: no 13, also once moving
    car = LongCar(CP_with(alt_exp=0, alpha_long=True))
    car.drive(1.0)
    p = car.press()
    car.drive(0.15)
    car.drive(1.0, cruise=ENABLED)
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(p)})
    car.drive(0.5, cruise=STANDSTILL, kph=0.0)
    p = car.press(cruise=STANDSTILL, kph=0.0)
    car.drive(0.2, cruise=STANDSTILL, kph=0.0)
    car.drive(0.5, cruise=ENABLED, kph=5.0)
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(p)})

  def test_long_press_is_one_window(self):
    # ⑦: held 2 s (press frames every 0.1 s) while TACC stays on: one 0.6 s window from the rising press
    car = long_car()
    p = car.press(cruise=ENABLED)
    car.drive(2.0, swc=PRESS_FRAME, cruise=ENABLED)
    car.drive(1.0, cruise=ENABLED)
    for after, state in car.states_from(p):
      self.assertEqual(ACC_CANCEL if after <= WINDOW_STEPS else ACC_ON, state, after)

  def test_new_press_after_the_window_is_a_new_window(self):
    # the car did not follow the first 13: 4 after 0.6 s, and a press after that cancels again
    car = long_car()
    car.press(cruise=ENABLED)
    car.drive(1.0, cruise=ENABLED)
    p = car.press(cruise=ENABLED)
    car.drive(0.3, cruise=ENABLED)
    rows = car.states_from(p)
    self.assertEqual(ACC_CANCEL, rows[0][1])
    self.assertTrue(all(s == ACC_CANCEL for _, s in rows))


class TestNotOurPress(unittest.TestCase):
  def test_echo_is_no_press(self):
    # ⑧: our own press frame echoed back (src 129) while engaged is no driver press
    car = long_car()
    p = car.steps
    car.step(PRESS_FRAME, swc_src=128 + CANBUS.vehicle, cruise=ENABLED)
    car.drive(1.0, cruise=ENABLED)
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(p)})

  def test_auto_cruise_press_is_no_press(self):
    # ⑧: the automatic cruise press (setting on) is sent at the accelerator press in STANDBY; its echo and the TACC it turns on: no 13
    car = LongCar(CP_with(alt_exp=AUTO, alpha_long=True))
    car.drive(1.5)
    p = car.steps
    self.assertEqual([PRESS_FRAME], [o for _, _, ours in car.drive(0.5, gas=True) for o in ours])
    car.step(PRESS_FRAME, swc_src=128 + CANBUS.vehicle, gas=True)  # its echo
    car.drive(1.0, cruise=OVERRIDE, gas=True)
    car.drive(1.0, cruise=ENABLED)
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(p)})


class TestAroundIt(unittest.TestCase):
  def test_off_then_on_again_is_no_13(self):
    # ⑫: pressed off (the car follows 13 at 0.05 s), pressed on again at 0.3 s (TACC on at 0.45 s): every frame after off is 4
    car = long_car()
    car.press(cruise=ENABLED)
    car.drive(0.04, cruise=ENABLED)
    off = car.steps
    car.drive(0.25)
    car.press()
    car.drive(0.15)
    car.drive(1.0, cruise=ENABLED)
    self.assertEqual({ACC_ON}, {s for _, s in car.states_from(off)})

  def test_off_by_the_press_is_the_wheel_cancel_and_the_lock(self):
    # ⑬: press -> 13 -> TACC off: kovaWheelCancel in that update (B: always-on steering off, automatic cruise locked until Park)
    car = long_car(alt_exp=AUTO)
    car.press(cruise=ENABLED)
    rows = car.drive(0.04, cruise=ENABLED) + car.drive(0.5)
    self.assertEqual([4], [i for i, (cs, _, _) in enumerate(rows) if cs.kovaWheelCancel])
    car.drive(1.5)
    self.assertEqual([], [o for _, _, ours in car.drive(0.5, gas=True) for o in ours])  # locked
    car.drive(0.5, gear=P, kph=0.0)
    car.drive(1.0)
    self.assertEqual([PRESS_FRAME], [o for _, _, ours in car.drive(0.5, gas=True) for o in ours])  # Park unlocked

  def test_autosteer_setting_and_controlsd_cancel_unchanged(self):
    # ⑪: the car's Autosteer setting on with TACC engaged and the controlsd cancel stay 13, with or without a press
    car = LongCar(CP_with(alt_exp=0, alpha_long=True))
    car.drive(1.0, menu=1)
    car.drive(1.0, cruise=ENABLED, menu=1)
    car.press(cruise=ENABLED, menu=1)
    car.drive(1.0, cruise=ENABLED, menu=1)
    self.assertEqual({ACC_CANCEL}, {acc_state(dat) for s, dat in car.das if s >= 100})
    car = long_car()
    p = car.steps
    car.drive(0.5, cruise=ENABLED, cancel=True)
    car.press(cruise=ENABLED, cancel=True)
    car.drive(1.0, cruise=ENABLED, cancel=True)
    self.assertEqual({ACC_CANCEL}, {s for _, s in car.states_from(p)})

  def test_openpilot_longitudinal_off_unchanged(self):
    # ⑨: without openpilot longitudinal no DAS_control but the controlsd cancel (13, the stock counter + 1), press or not
    car = LongCar(CP_with(alt_exp=0, alpha_long=False))
    car.drive(1.0)
    car.drive(1.0, cruise=ENABLED)
    car.press(cruise=ENABLED)
    car.drive(1.0, cruise=ENABLED)
    self.assertEqual([], car.das)
    self.assertFalse(car.CI.CC.CP.openpilotLongitudinalControl)
    _, das, _ = car.step(cruise=ENABLED, cancel=True)
    self.assertEqual([ACC_CANCEL], [acc_state(dat) for dat in das])
    self.assertEqual((car.CI.CS.das_control["DAS_controlCounter"] + 1) % 8, counter(das[0]))

  def test_other_teslas_never(self):
    # ⑩: no vehicle CAN parser, the flag stays False, DAS_control 4
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint(), True))
    states = set()
    for _ in range(60):
      cs = h.step({"DI_state": {"DI_cruiseState": ENABLED}, "DI_systemStatus": {"DI_gear": D}})
      CC = structs.CarControl()
      CC.enabled = CC.longActive = bool(cs.cruiseState.enabled)
      _, sends = h.CI.apply(CC.as_reader(), h.t)
      states |= {acc_state(bytes(dat)) for addr, dat, bus in sends if addr == DAS_CONTROL}
      self.assertFalse(h.CI.CS.gen2_wheel_cancel_request)
    self.assertEqual({ACC_ON}, states)


class TestCarControllerAndPanda(unittest.TestCase):
  def test_no_blocked_frame(self):
    # ⑭: the same CAN through panda (tesla.h, openpilot longitudinal param): every frame we send passes, the 13 window included
    car = long_car(panda=True)
    self.assertTrue(car.safety.get_controls_allowed())
    p = car.press(cruise=ENABLED)
    car.drive(0.8, cruise=ENABLED)
    car.press(cruise=ENABLED)
    car.drive(0.04, cruise=ENABLED)
    car.drive(1.0)
    self.assertGreaterEqual(sum(s == ACC_CANCEL for _, s in car.states_from(p)), 16)
    self.assertGreater(car.tx, 200)
    self.assertEqual(0, car.tx_blocked)


if __name__ == "__main__":
  unittest.main()
