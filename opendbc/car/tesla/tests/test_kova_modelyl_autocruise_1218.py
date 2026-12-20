"""KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 글 1583328973851463804 '2.B', 회장님 12:05:24 글 1583319242751615056): the automatic
cruise press forms of the Model Y L. The 12/18 Model Y L log has its 0x3C2 page 1 idle frame 2955000000003115 (byte 7 0x15, all 22,208)
and the press 2965000000003115; the HW4.5 logs 2955000000003100 / 2965000000003100. The host sends the press paired with the real idle
frame of the update (stock_auto_cruise press_forms): the HW4.5 form on every Gen2 car as before, the Model Y L form only on the
TESLA_MODEL_Y_L; any other frame is no press. Through panda (libsafety, fed the same CAN) the Model Y L press goes out on bus 1.
Whether the Model Y L turns TACC on at that press is not verified (synthetic CAN, no Model Y L drive with it).
KOVA kova_modelyl_1218_ilufix: 자동 크루즈 Y L 누름 꼴 — Y L 쉼 장에 Y L 누름 · HW4.5 그대로 · Y L 꼴이라도 다른 차종(HW4.5)이면 누름 0 · 모르는 꼴 0 ·
판다(libsafety) 통과. Y L 이 그 누름에 TACC 를 켜는지는 미검증(합성)."""
import unittest

from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.stock_auto_cruise import (IDLE_FRAME, PRESS_FORMS, PRESS_FRAME, SWC_ADDR, YL_IDLE_FRAME, YL_PRESS_FORMS, YL_PRESS_FRAME,
                                                 TeslaAutoCruise, press_forms)
from opendbc.car.tesla.tests.test_gen2_layout import merge
from opendbc.car.tesla.tests.test_kova_modelyl_r2_1218 import params
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import AUTO, STEP_NS, SWITCH, Car
from opendbc.car.tesla.values import CANBUS, CAR

YL, HW45 = CAR.TESLA_MODEL_Y_L, CAR.TESLA_MODEL_Y_HW45
# idle frames that are no idle form of any car: byte 7 next to 0x15, byte 6 0x21 with 0x15 (14 of them in the Model Y L log), byte 6 0x30
UNKNOWN_IDLE = tuple(bytes.fromhex(h) for h in ("2955000000003116", "2955000000003114", "2955000000003101", "2955000000002115",
                                                "2955000000003015", "2955000000003195", "0000000000000000"))


def cp(candidate):
  CP = params(candidate)
  CP.alternativeExperience = AUTO  # what card sets with engagement.auto_cruise on a supported car
  return CP


class PandaCar(Car):
  """The 1211 Car harness with panda (libsafety) fed the same CAN (rx) and every 0x3C2 frame we send (tx)."""

  def __init__(self, CP):
    from opendbc.safety.tests.libsafety import libsafety_py
    super().__init__(CP)
    self.lib, self.safety = libsafety_py, libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, int(CP.safetyConfigs[0].safetyParam))
    self.safety.init_tests()
    self.safety.set_alternative_experience(int(CP.alternativeExperience))
    self.panda: list[tuple[bytes, int, bool]] = []  # (frame, bus, panda let it through)

  def tick(self, swc=None, swc_src=CANBUS.vehicle, entry_blocked=False, allowed=True, **kw):
    frames = [self.status(self.frame % 2, 1)]
    if swc is not None:
      frames.append(CanData(SWC_ADDR, swc, swc_src))
    values = self.values(**kw)
    kph = values["DI_speed"]["DI_vehicleSpeed"]
    values = merge(values, {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0},
                            "ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": kph}})  # panda reads its quality flag and speed
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    self.safety.set_timer((self.t // 1000) % (1 << 32))
    for addr, dat, bus in all_frames:
      if bus < 128:
        self.safety.safety_rx_hook(self.lib.make_CANPacket(addr, bus, dat))
    ret = self.CI.update([(self.t, all_frames)])
    self.CI.CC.auto_cruise_entry_blocked = entry_blocked
    self.CI.CC.stock_auto_cruise_allowed = allowed
    _, sends = self.CI.apply(self.cc, self.t)
    ours = [s for s in sends if s[0] == SWC_ADDR]
    for addr, dat, bus in ours:
      self.panda.append((bytes(dat), bus, bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))))
    self.sent += [(self.frame, bytes(s[1]), s[2]) for s in ours]
    return ret, ours


def run_idle(car, idle, seconds, **kw):
  return [car.tick(idle if car.frame % 10 == 0 else None, **kw) for _ in range(int(round(seconds * 100)))]


def scene(candidate, idle, car_class=Car):
  """1 s of idle frames at 40 km/h in STANDBY in Drive (the 0x293 menu read: Autosteer off), then the accelerator pressed 0.5 s and
  released 0.5 s (the press moment is the release); returns the car and our 0x3C2 frames as (frame, bus)"""
  car = car_class(cp(candidate))
  run_idle(car, idle, 1.0)
  rows = run_idle(car, idle, 0.5, gas=True) + run_idle(car, idle, 0.5)
  return car, [(bytes(dat), bus) for _, ours in rows for _addr, dat, bus in ours]


class TestPressForms(unittest.TestCase):
  def test_the_forms(self):
    # the HW4.5 names and values kept (older tests read them)
    self.assertEqual((IDLE_FRAME.hex(), PRESS_FRAME.hex()), ("2955000000003100", "2965000000003100"))
    self.assertEqual((YL_IDLE_FRAME.hex(), YL_PRESS_FRAME.hex()), ("2955000000003115", "2965000000003115"))
    self.assertEqual(PRESS_FORMS, {IDLE_FRAME: PRESS_FRAME})
    self.assertEqual(YL_PRESS_FORMS, {IDLE_FRAME: PRESS_FRAME, YL_IDLE_FRAME: YL_PRESS_FRAME})
    for idle, press in YL_PRESS_FORMS.items():  # the press = its idle frame with VCLEFT_swcRightPressed 1 -> 2 (byte 1 0x55 -> 0x65)
      self.assertEqual(press, idle[:1] + bytes([idle[1] + 0x10]) + idle[2:])

  def test_the_model_y_l_form_only_on_the_model_y_l(self):
    self.assertIs(press_forms(YL), YL_PRESS_FORMS)
    for platform in (HW45, CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_X, None):
      with self.subTest(platform=platform):
        self.assertIs(press_forms(platform), PRESS_FORMS)
    self.assertIs(TeslaAutoCruise().press_forms, PRESS_FORMS)  # no platform: the HW4.5 form only, as before
    self.assertIs(TeslaAutoCruise(YL).press_forms, YL_PRESS_FORMS)
    for candidate, forms in ((YL, YL_PRESS_FORMS), (HW45, PRESS_FORMS)):
      with self.subTest(candidate=candidate):
        self.assertIs(Car(cp(candidate)).CI.CC.auto_cruise.press_forms, forms)  # the car controller makes it with the platform


class TestModelYLAutoCruise(unittest.TestCase):
  def test_model_y_l_idle_gives_the_model_y_l_press(self):
    _, presses = scene(YL, YL_IDLE_FRAME)
    self.assertEqual(presses, [(YL_PRESS_FRAME, CANBUS.vehicle)])

  def test_model_y_l_with_the_hw45_form_as_before(self):
    _, presses = scene(YL, IDLE_FRAME)
    self.assertEqual(presses, [(PRESS_FRAME, CANBUS.vehicle)])

  def test_hw45_unchanged(self):
    _, presses = scene(HW45, IDLE_FRAME)
    self.assertEqual(presses, [(PRESS_FRAME, CANBUS.vehicle)])

  def test_hw45_never_with_the_model_y_l_form(self):
    _, presses = scene(HW45, YL_IDLE_FRAME)
    self.assertEqual(presses, [])

  def test_unknown_forms_no_press(self):
    for idle in UNKNOWN_IDLE:
      for candidate in (YL, HW45):
        with self.subTest(idle=idle.hex(), candidate=candidate):
          _, presses = scene(candidate, idle)
          self.assertEqual(presses, [])

  def test_the_other_conditions_as_before(self):
    # the Model Y L form under the same rules: no press with the car's Autosteer menu on, in Park, in TACC, with the brake, slow
    for kw in ({"menu": 1}, {"gear": 1}, {"cruise": 2}, {"brake": True}, {"kph": 20.0}):
      with self.subTest(**kw):
        car = Car(cp(YL))
        run_idle(car, YL_IDLE_FRAME, 1.0, **kw)
        rows = run_idle(car, YL_IDLE_FRAME, 0.5, gas=True, **kw) + run_idle(car, YL_IDLE_FRAME, 0.5, **kw)
        self.assertEqual(sum(len(ours) for _, ours in rows), 0)

  def test_the_model_y_l_press_goes_through_panda(self):
    for candidate, idle, press in ((YL, YL_IDLE_FRAME, YL_PRESS_FRAME), (YL, IDLE_FRAME, PRESS_FRAME), (HW45, IDLE_FRAME, PRESS_FRAME)):
      with self.subTest(candidate=candidate, idle=idle.hex()):
        car, presses = scene(candidate, idle, PandaCar)
        self.assertEqual(presses, [(press, CANBUS.vehicle)])
        self.assertEqual(car.panda, [(press, CANBUS.vehicle, True)])
        self.assertFalse(car.safety.get_controls_allowed())  # the press never allows controls (only a TACC rising edge does)


if __name__ == "__main__":
  unittest.main()
