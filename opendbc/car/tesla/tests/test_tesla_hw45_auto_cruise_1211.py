"""KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): TESLA_MODEL_Y_HW45 automatic
cruise step 1 (opendbc car/tesla/stock_auto_cruise.py) and the wheel cancel (carstate update_gen2_wheel, carState.kovaWheelCancel).
- the press: one 0x3C2 frame 2965000000003100 on bus 1 at the accelerator press (within 0.4 s, once per press), in the update a real
  idle frame 2955000000003100 came in, only with every condition (menu Autosteer off and fresh, D, STANDBY, no brake, above 25 km/h,
  below 70 degrees, no turn signal, CAN valid, no entry block, setting allowed, 1 s after a real driver press, 1.5 s after ours, not
  locked); the same with openpilot longitudinal; no controller without the panda flag; other Teslas never.
- the wheel cancel: a real press while TACC is engaged and TACC off within 0.6 s = kovaWheelCancel for that update and the lock
  until Park (TACC on again unlocks); the brake ending TACC, a press TACC did not follow within 0.6 s, our own echoed press (src 129)
  and presses from STANDBY are none; other Teslas never.
- carcontroller and panda fed the same CAN: every press the car controller sends goes through panda.
KOVA kova_teslaautocruiseimpl_1211: 테슬라 HW4.5 자동 크루즈 1단계·휠로 끔 시험 — 누름 조건 하나씩·0.4 s 창·한 번·1.5 s·콤마 종방향 같음·
비트 없으면 0·다른 테슬라 0 / 휠로 끔 = 켜진 중 진짜 누름 뒤 0.6 s 안 꺼짐만(브레이크·안 꺼짐·메아리·대기 누름 0)·P 까지 잠금·다시 켜짐에 풀림 /
carcontroller ↔ 판다 막힘 0."""
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.stock_auto_cruise import (IDLE_FRAME, PRESS_FRAME, SWC_ADDR, TeslaAutoCruise, tesla_auto_cruise_enabled,
                                                 tesla_auto_cruise_supported)
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter
AUTO = ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
SWITCH = "VCLEFT_switchStatus"
P, R, N, D = 1, 2, 3, 4  # DI_gear
OFF, STANDBY, ENABLED, OVERRIDE = 0, 1, 2, 4  # DI_cruiseState
STEP_NS = 10_000_000  # 100 Hz, like card


def CP_with(alt_exp=AUTO, alpha_long=False, fingerprint=None):
  CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint or gen2_fingerprint(), alpha_long)
  CP.alternativeExperience = alt_exp
  return CP


class Car(Gen2Harness):
  """Gen2Harness at 100 Hz; 0x3C2 page 1 frames only where the test puts them (the car sends them every 0.1 s)."""

  def __init__(self, CP):
    super().__init__(CP)
    self.cc = structs.CarControl().as_reader()
    self.sent: list[tuple[int, bytes, int]] = []  # (frame, dat, bus) of our 0x3C2 frames

  def values(self, gear=D, gas=False, brake=False, kph=40.0, cruise=STANDBY, menu=0, angle=0.0, left=0, right=0):
    return merge(CLOSED_DOORS, {"DI_systemStatus": {"DI_gear": gear, "DI_accelPedalPos": 20 if gas else 0},
                                "ESP_status": {"ESP_driverBrakeApply": 2 if brake else 1},
                                "ESP_B": {"ESP_vehicleStandstillSts": 0}, "DI_speed": {"DI_vehicleSpeed": kph},
                                "DI_state": {"DI_cruiseState": cruise, "DI_digitalSpeed": 40, "DI_speedUnits": 1},
                                "DAS_settings": {"DAS_autosteerEnabled": menu}, "EPAS3S_sysStatus": {"EPAS3S_internalSAS": -angle,
                                                                                                     "EPAS3S_eacStatus": 1},
                                "ID3F5VCFRONT_lighting": {"VCFRONT_indicatorLeftRequest": left, "VCFRONT_indicatorRightRequest": right}})

  def tick(self, swc: bytes | None = None, swc_src: int = CANBUS.vehicle, entry_blocked=False, allowed=True, **kw):
    """one 10 ms update (+ the car controller), with a 0x3C2 frame when swc is given; returns (CarState, our 0x3C2 frames)"""
    frames = [self.status(self.frame % 2, 1)]
    if swc is not None:
      frames.append(CanData(SWC_ADDR, swc, swc_src))
    values = self.values(**kw)
    all_frames = self.common(merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, values), (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    ret = self.CI.update([(self.t, all_frames)])
    if hasattr(self.CI.CC, "auto_cruise_entry_blocked"):
      self.CI.CC.auto_cruise_entry_blocked = entry_blocked
      self.CI.CC.stock_auto_cruise_allowed = allowed
    _, sends = self.CI.apply(self.cc, self.t)
    ours = [s for s in sends if s[0] == SWC_ADDR]
    self.sent += [(self.frame, bytes(s[1]), s[2]) for s in ours]
    return ret, ours

  def run(self, seconds: float, idle_every: int = 10, **kw):
    """seconds of 10 ms updates with the real idle frame every idle_every updates; returns the updates' (CarState, ours)"""
    out = []
    for _ in range(int(round(seconds * 100))):
      out.append(self.tick(IDLE_FRAME if self.frame % idle_every == 0 else None, **kw))
    return out


def presses(rows):
  return sum(len(ours) for _, ours in rows)


def tap(car, held: float = 0.5, after: float = 0.5, **kw):
  """KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '2. A', 1582014010700726313): the press is at the accelerator release now -
  held seconds pressed, then after seconds released (kw in both); the rows of both. KOVA: 누름은 이제 악셀을 뗄 때 — 밟음→뗌 줄."""
  return car.run(held, gas=True, **kw) + car.run(after, **kw)


class TestSupport(unittest.TestCase):
  def test_supported_cars(self):
    self.assertTrue(tesla_auto_cruise_supported(CP_with()))
    self.assertTrue(tesla_auto_cruise_supported(CP_with(alpha_long=True)))
    self.assertTrue(tesla_auto_cruise_enabled(CP_with()))
    self.assertFalse(tesla_auto_cruise_enabled(CP_with(alt_exp=0)))
    self.assertFalse(tesla_auto_cruise_enabled(CP_with(alt_exp=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)))
    no_vehicle_bus = gen2_fingerprint()
    del no_vehicle_bus[CANBUS.vehicle][0x3F5]
    self.assertFalse(tesla_auto_cruise_supported(CP_with(fingerprint=no_vehicle_bus)))  # dashcam only
    for car, fingerprint in ((CAR.TESLA_MODEL_Y, gen1_fingerprint()), (CAR.TESLA_MODEL_3, gen1_fingerprint())):
      CP = get_params(car, fingerprint)
      CP.alternativeExperience = AUTO
      self.assertFalse(tesla_auto_cruise_supported(CP))

  def test_no_controller_without_the_flag(self):
    car = Car(CP_with(alt_exp=0))
    self.assertIsNone(car.CI.CC.auto_cruise)
    car.run(1.0)
    rows = car.run(1.0, gas=True)
    self.assertEqual(0, presses(rows))

  def test_other_teslas_never(self):
    CP = get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint())
    CP.alternativeExperience = AUTO
    self.assertIsNone(car_controller(CP).auto_cruise)


def car_controller(CP):
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface(CP).CC


class TestPress(unittest.TestCase):
  def setUp(self):
    self.car = Car(CP_with())
    self.car.run(1.5)  # standby, menu off, 40 km/h, no accelerator

  def test_one_press_at_the_accelerator_press(self):
    # KOVA kova_teslaliftfix_1214: none while held, one within 0.4 s of the release (it was the press) / 밟는 동안 0, 뗀 뒤 0.4 s 안 한 번
    self.assertEqual(0, presses(self.car.run(0.5, gas=True)))
    rows = self.car.run(0.5)
    self.assertEqual(1, presses(rows))
    first = next(i for i, (_, ours) in enumerate(rows) if ours)
    self.assertLessEqual(first, 40)  # within 0.4 s
    self.assertEqual([(PRESS_FRAME, CANBUS.vehicle)], [(bytes(s[1]), s[2]) for s in rows[first][1]])
    # in the update of a real idle frame
    self.assertEqual(0, (self.car.frame - len(rows) + first) % 10)
    # released: no second press, also after 1.5 s (KOVA kova_teslaliftfix_1214: was held)
    self.assertEqual(0, presses(self.car.run(3.0)))

  def test_again_after_a_new_accelerator_press(self):
    # KOVA kova_teslaliftfix_1214: the same at the releases (tap) / 뗌마다
    self.assertEqual(1, presses(tap(self.car)))
    self.car.run(1.5)
    self.assertEqual(1, presses(tap(self.car)))
    # a new press within 1.5 s of ours waits (gap), then no press outside its 0.4 s window
    self.car.run(0.3)
    self.assertEqual(0, presses(tap(self.car, held=0.1)))

  def test_window_is_the_first_0_4_s(self):
    # the accelerator press starts while a condition fails (brake) and that clears 0.5 s later: no press for that press
    rows = self.car.run(0.5, gas=True, brake=True) + self.car.run(1.0, gas=True)
    self.assertEqual(0, presses(rows))

  def test_each_condition(self):
    cases = {"menu_on": dict(menu=1), "park": dict(gear=P), "neutral": dict(gear=N), "reverse": dict(gear=R), "off": dict(cruise=OFF),
             "enabled": dict(cruise=ENABLED), "override": dict(cruise=OVERRIDE), "brake": dict(brake=True), "kph_24.9": dict(kph=24.9),
             "kph_10": dict(kph=10.0), "angle_70": dict(angle=70.0), "angle_-71": dict(angle=-71.0), "left": dict(left=1),
             "right": dict(right=1), "entry_blocked": dict(entry_blocked=True), "not_allowed": dict(allowed=False)}
    for name, kw in cases.items():
      with self.subTest(case=name):
        car = Car(CP_with())
        car.run(1.5, **kw)
        self.assertEqual(0, presses(tap(car, **kw)))  # KOVA kova_teslaliftfix_1214: pressed and released with it / 그 조건에서 밟고 뗌
        # the same car presses once the condition is gone (a new accelerator press)
        # KOVA kova_teslabrakeresume_1220: 'brake' presses at that release while moving (the tap is then within 1.5 s): one in both
        # KOVA kova_teslabrakeresume_1220: '브레이크' 칸은 달리며 뗀 그때 누름(악셀은 1.5 s 안) — 둘 합 한 번
        released = car.run(0.5)
        self.assertEqual(1, presses(released) + presses(tap(car)), name)

  def test_passing_values(self):
    for name, kw in {"kph_26": dict(kph=26.0), "angle_69": dict(angle=69.0), "angle_-69": dict(angle=-69.0)}.items():
      with self.subTest(case=name):
        car = Car(CP_with())
        car.run(1.5, **kw)
        self.assertEqual(1, presses(tap(car, **kw)))  # KOVA kova_teslaliftfix_1214: at the release

  def test_idle_frame_byte_for_byte(self):
    for other in ("2955000000003900", "2955000200002100", "2955000100003100", "2955800000003100", "2956000000003100",
                  "2959000000003100", "2955003f00003100"):
      with self.subTest(frame=other):
        car = Car(CP_with())
        car.run(1.5)
        rows = [car.tick(bytes.fromhex(other) if car.frame % 10 == 0 else None, gas=True) for _ in range(50)]
        self.assertEqual(0, presses(rows))

  def test_no_page1_frame_no_press(self):
    rows = [self.car.tick(None, gas=True) for _ in range(50)]
    self.assertEqual(0, presses(rows))

  def test_accelerator_held_from_the_first_update_is_no_press(self):
    # card start or restart while the accelerator is held: only a press seen from released with valid CAN counts
    # KOVA kova_teslaliftfix_1214: none while held; its release (seen with valid CAN) is a release / 밟는 동안 0, 그 뗌은 뗌
    car = Car(CP_with())
    self.assertEqual(0, presses(car.run(2.0, gas=True)))
    self.assertEqual(1, presses(car.run(0.2)))
    self.assertEqual(0, presses(car.run(0.5, gas=True)))

  def test_press_while_can_not_valid_is_no_press_moment(self):
    ac = TeslaAutoCruise()
    cs = fake_cs()
    cs.out.canValid = False
    ac.update(0, cs, True, False)
    cs.out.gasPressed = True
    ac.update(1, cs, True, False)  # the accelerator goes down while CAN is not valid
    cs.out.canValid = True
    out = []
    for frame in range(2, 50):
      ac.page1_frame = IDLE_FRAME
      out.append(ac.update(frame, cs, True, False))
    self.assertEqual([None] * 48, out)

  def test_menu_unread(self):
    # KOVA kova_teslaliftfix_1214: pressed, then released while the menu is unread: none; read off: the next release presses
    ac = TeslaAutoCruise()
    cs = fake_cs(menu=None)
    cs.out.gasPressed = True
    ac.update(0, cs, True, False)
    cs.out.gasPressed = False
    out = []
    for frame in range(1, 50):
      ac.page1_frame = IDLE_FRAME
      out.append(ac.update(frame, cs, True, False))
    self.assertEqual([None] * 49, out)
    cs.gen2_autosteer_menu = False
    cs.out.gasPressed = True
    ac.update(200, cs, True, False)
    cs.out.gasPressed = False
    ac.page1_frame = IDLE_FRAME
    self.assertEqual(PRESS_FRAME, ac.update(201, cs, True, False))

  def test_driver_press_within_1_s(self):
    self.car.tick(PRESS_FRAME)  # the driver presses in standby (TACC would come on: here it stays standby)
    self.car.run(0.5, gas=True)  # KOVA kova_teslaliftfix_1214: the accelerator released 0.5 s after it
    self.assertEqual(0, presses(self.car.run(0.5)))  # 0.5-1.0 s after it
    self.car.run(0.6, gas=True)
    self.assertEqual(1, presses(self.car.run(0.5)))

  def test_openpilot_longitudinal_the_same(self):
    car = Car(CP_with(alpha_long=True))
    car.run(1.5)
    self.assertEqual(1, presses(tap(car)))  # KOVA kova_teslaliftfix_1214: at the release
    self.assertEqual(0, presses(tap(car, cruise=ENABLED)))


def fake_cs(menu=False):
  out = structs.CarState()
  out.gearShifter = GearShifter.drive
  out.vEgo = 11.0
  out.canValid = True
  return SimpleNamespace(out=out, gen2_tacc_engaged=False, gen2_wheel_cancel=False, gen2_cruise_state=STANDBY, autopark=False,
                         gen2_autosteer_menu=menu, gen2_swc_driver_age=1000)


class TestWheelCancel(unittest.TestCase):
  def setUp(self):
    self.car = Car(CP_with())
    self.car.run(1.0)

  def engaged(self, seconds=1.0):
    return self.car.run(seconds, cruise=ENABLED)

  def test_press_then_off_is_the_wheel_cancel_and_locks_until_park(self):
    self.engaged()
    ret, _ = self.car.tick(PRESS_FRAME, cruise=ENABLED)
    self.assertFalse(ret.kovaWheelCancel)
    rows = self.car.run(0.28, cruise=ENABLED) + self.car.run(0.5, cruise=STANDBY)
    cancels = [i for i, (cs, _) in enumerate(rows) if cs.kovaWheelCancel]
    self.assertEqual([28], cancels)  # only the update TACC went off
    # locked: no press at the next accelerator presses (KOVA kova_teslaliftfix_1214: at the releases, tap)
    self.assertEqual(0, presses(tap(self.car)))
    self.car.run(2.0)
    self.assertEqual(0, presses(tap(self.car)))
    # Park unlocks
    self.car.run(0.5, gear=P, kph=0.0)
    self.car.run(1.0)
    self.assertEqual(1, presses(tap(self.car)))

  def test_tacc_on_again_unlocks(self):
    self.engaged()
    self.car.tick(PRESS_FRAME, cruise=ENABLED)
    self.car.run(0.3, cruise=ENABLED)
    self.car.run(1.0)
    self.assertEqual(0, presses(tap(self.car)))  # KOVA kova_teslaliftfix_1214: tap (the release)
    self.car.run(1.5)
    self.car.tick(PRESS_FRAME)  # the driver turns it on again
    self.engaged(0.5)
    self.car.run(1.5)  # brake or anything ends it
    self.assertEqual(1, presses(tap(self.car)))

  def test_over_0_6_s_or_no_off_is_none(self):
    self.engaged()
    self.car.tick(PRESS_FRAME, cruise=ENABLED)
    rows = self.car.run(0.61, cruise=ENABLED) + self.car.run(0.3)
    self.assertFalse(any(cs.kovaWheelCancel for cs, _ in rows))
    self.car.run(0.3)  # 1.05 s after the driver press
    self.assertEqual(1, presses(tap(self.car)))  # no lock (KOVA kova_teslaliftfix_1214: tap)

  def test_brake_off_is_none_and_no_lock(self):
    self.engaged()
    rows = self.car.run(0.1, cruise=ENABLED, brake=True) + self.car.run(1.5)
    self.assertFalse(any(cs.kovaWheelCancel for cs, _ in rows))
    self.assertEqual(1, presses(tap(self.car)))  # KOVA kova_teslaliftfix_1214: tap

  def test_override_press_counts(self):
    self.car.run(0.5, cruise=OVERRIDE, gas=True)
    self.car.tick(PRESS_FRAME, cruise=OVERRIDE, gas=True)
    rows = self.car.run(0.29, cruise=OVERRIDE, gas=True) + self.car.run(0.2, cruise=STANDBY, gas=True)
    self.assertEqual(1, sum(cs.kovaWheelCancel for cs, _ in rows))

  def test_standby_press_and_our_echo_are_none(self):
    self.car.tick(PRESS_FRAME)  # from standby: turns TACC on, then off by the brake within 0.6 s
    rows = self.car.run(0.2, cruise=ENABLED) + self.car.run(0.2, cruise=STANDBY, brake=True)
    self.assertFalse(any(cs.kovaWheelCancel for cs, _ in rows))
    self.engaged()
    age = self.car.CI.CS.gen2_swc_driver_age
    rows = [self.car.tick(PRESS_FRAME, swc_src=128 + CANBUS.vehicle, cruise=ENABLED)] + self.car.run(0.3, cruise=STANDBY)
    self.assertFalse(any(cs.kovaWheelCancel for cs, _ in rows))
    self.assertGreater(self.car.CI.CS.gen2_swc_driver_age, age)

  def test_other_teslas_never(self):
    from opendbc.car.tesla.tests.test_gen2_layout import CanHarness
    h = CanHarness(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()))
    for _ in range(50):
      self.assertFalse(h.step({"DI_state": {"DI_cruiseState": ENABLED}}).kovaWheelCancel)
    for _ in range(50):
      self.assertFalse(h.step({"DI_state": {"DI_cruiseState": STANDBY}}).kovaWheelCancel)


class TestCarControllerAndPanda(unittest.TestCase):
  def test_no_blocked_press(self):
    from opendbc.car.structs import CarParams
    from opendbc.safety.tests.libsafety import libsafety_py
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP = CP_with(alpha_long=alpha_long)
        safety = libsafety_py.libsafety
        safety.set_safety_hooks(CarParams.SafetyModel.tesla, CP.safetyConfigs[0].safetyParam)
        safety.init_tests()
        safety.set_alternative_experience(AUTO)
        car = Car(CP)
        sent = blocked = 0
        orig_update = car.CI.update

        def update(can_packets, orig_update=orig_update, safety=safety):
          for t, frames in can_packets:
            safety.set_timer((t // 1000) % (1 << 32))
            for addr, dat, bus in frames:
              safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
          return orig_update(can_packets)
        car.CI.update = update
        results: list[bool] = []
        orig_apply = car.CI.apply

        def apply(cc, t, orig_apply=orig_apply, safety=safety, results=results):
          # KOVA kova_teslaliftfix_1214: each press to panda in the update it is sent - the press is after the release now, so the panda
          # time at the end of a 1.6 s part is no longer the press time / 누름은 이제 뗀 뒤 → 보낸 그 갱신에 판다에 댐
          actuators, sends = orig_apply(cc, t)
          results.extend(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends if addr == SWC_ADDR)
          return actuators, sends
        car.CI.apply = apply
        # KOVA kova_teslaliftfix_1214: + {} at the end (the last release presses) / 끝에 {} 더함(마지막 뗌)
        for kw in ({}, {"gas": True}, {}, {"gas": True}, {"cruise": ENABLED}, {"gas": True}, {}, {"gas": True}, {}):
          for _cs, ours in car.run(1.6, **kw):
            sent += len(ours)
        blocked = results.count(False)
        self.assertEqual(sent, len(results))
        self.assertGreaterEqual(sent, 3)
        self.assertEqual(0, blocked)


if __name__ == "__main__":
  unittest.main()
