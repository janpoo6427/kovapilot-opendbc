"""KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190, plan 1581152935012733114):
TESLA_MODEL_Y_HW45 lane departure vibration - with ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC (card, setting
engagement.lane_departure_haptic) the car controller sets DAS_steeringHapticRequest in the DAS_steeringControl (0x488) it always sends
while kovapilot warns a lane departure (hudControl.left/rightLaneDepart from controlsd) on a side whose turn signal is off.
- ① the flag, a departure and that side's turn signal off: the bit is 1 (both sides) ② that side's turn signal on: 0
- ③ no flag: 0 also with the departure fields set (the stock lane departure values never go out), bytes as before
- ④ the flag without a departure: 0 and the bytes of a car without the flag ⑤ steering and not steering (ANGLE_CONTROL and NONE)
- ⑥ only the bit and the checksum change: the angle, control type, counter and timing stay ⑦ other Teslas never (no Gen2 layout)
- ⑧ create_steering_control without the new argument packs the bytes of before
- the flag is read at the first use: card sets alternativeExperience after the controller exists (card order) and it still works
- ⑨ every DAS_steeringControl with the bit through panda (tesla.h, which does not read the bit): blocked 0
KOVA kova_teslasettingsimpl_1212: 테슬라 HW4.5 차선 이탈 진동 시험 — 비트 ∧ 이탈 ∧ 그쪽 깜빡이 끔 = 0x488 진동 1 · 그쪽 깜빡이 0 · 비트 없음 0(순정
ldw 값 안 옮김) · 이탈 없음 0·바이트 그대로 · 조향 켬·끔 둘 다 · 진동 비트·체크섬만 다름 · 다른 테슬라 0 · 기본 인자 = 바탕 바이트 · card 차례
(컨트롤러 먼저) 에도 켜짐 · 판다 막힘 0."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, SWC_ADDR
from opendbc.car.tesla.teslacan import TeslaCAN, lane_departure_haptic_supported
from opendbc.car.tesla.tests.test_gen2_layout import CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import Car, STEP_NS, SWITCH
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

HAPTIC = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
STEERING_CONTROL = 0x488
ENABLED = 2  # DI_cruiseState


def haptic_bit(dat: bytes) -> int:
  return dat[0] >> 7  # DAS_steeringHapticRequest 7|1@0 (byte 0 bit 7)


def control_type(dat: bytes) -> int:
  return dat[2] >> 5  # DAS_steeringControlType 23|3@0


def counter(dat: bytes) -> int:
  return dat[2] & 0x0F  # DAS_steeringControlCounter 16|4


def checksum_ok(dat: bytes) -> bool:
  return dat[3] == ((STEERING_CONTROL & 0xFF) + (STEERING_CONTROL >> 8) + dat[0] + dat[1] + dat[2]) & 0xFF


def CP_hw45(alt_exp=0, alpha_long=False, fingerprint=None):
  CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint or gen2_fingerprint(), alpha_long)
  CP.alternativeExperience = alt_exp
  return CP


class HapticCar(Car):
  """The 1211 Car harness (100 Hz) driven like controlsd: CarControl with latActive and the hud lane departure fields of the test,
  the steering request at the measured angle. Every DAS_steeringControl sent is kept with its controller step; with panda set the same
  CAN goes through panda rx and every frame we send through panda tx."""

  def __init__(self, CP, panda=False):
    super().__init__(CP)
    self.steps = 0
    self.f488: list[tuple[int, bytes]] = []
    self.safety = None
    self.tx = self.tx_blocked = self.tx_haptic = 0
    if panda:
      from opendbc.car.structs import CarParams
      from opendbc.safety.tests.libsafety import libsafety_py
      self.lib = libsafety_py
      self.safety = libsafety_py.libsafety
      self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, CP.safetyConfigs[0].safetyParam)
      self.safety.init_tests()
      self.safety.set_alternative_experience(int(CP.alternativeExperience))

  def step(self, left_depart=False, right_depart=False, lat_active=False, **kw) -> list[bytes]:
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, IDLE_FRAME, CANBUS.vehicle))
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
    CC.enabled = CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg)
    CC.hudControl.leftLaneDepart = left_depart
    CC.hudControl.rightLaneDepart = right_depart
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    ours = [bytes(dat) for addr, dat, bus in sends if addr == STEERING_CONTROL and bus == CANBUS.party]
    self.f488 += [(self.steps, dat) for dat in ours]
    self.steps += 1
    if self.safety is not None:
      for addr, dat, bus in sends:
        ok = bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))
        self.tx += 1
        self.tx_blocked += not ok
        self.tx_haptic += addr == STEERING_CONTROL and haptic_bit(bytes(dat)) == 1
    return ours

  def drive(self, seconds: float, **kw) -> list[bytes]:
    out = []
    for _ in range(int(round(seconds * 100))):
      out += self.step(**kw)
    return out


def car(alt_exp=HAPTIC, **kw):
  c = HapticCar(CP_hw45(alt_exp), **kw)
  c.drive(0.5)  # standby, 40 km/h, no turn signal
  return c


class TestSupport(unittest.TestCase):
  def test_supported_cars(self):
    for alpha in (False, True):
      self.assertTrue(lane_departure_haptic_supported(CP_hw45(alpha_long=alpha)))
    no_vehicle_bus = gen2_fingerprint()
    del no_vehicle_bus[CANBUS.vehicle][0x3F5]
    self.assertFalse(lane_departure_haptic_supported(CP_hw45(fingerprint=no_vehicle_bus)))  # dashcam only
    for field in ("passive", "dashcamOnly", "notCar"):
      CP = CP_hw45()
      setattr(CP, field, True)
      self.assertFalse(lane_departure_haptic_supported(CP), field)
    for platform in (CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_3):  # ⑦ Gen1
      self.assertFalse(lane_departure_haptic_supported(get_params(platform, gen1_fingerprint())))
    other = structs.CarParams(brand="hyundai", kovaFlags=2)  # the same flag value on another brand
    self.assertFalse(lane_departure_haptic_supported(other))

  def test_read_once_at_the_first_use(self):
    c = HapticCar(CP_hw45(0))
    self.assertIsNone(c.CI.CC.lane_departure_haptic)
    c.CI.CP.alternativeExperience |= HAPTIC  # card sets the flags after the controller exists (selfdrive/car/card.py)
    c.drive(0.1)
    self.assertTrue(c.CI.CC.lane_departure_haptic)
    c.CI.CP.alternativeExperience &= ~HAPTIC  # from the next start only
    rows = c.drive(0.2, left_depart=True)
    self.assertTrue(rows and all(haptic_bit(d) == 1 for d in rows))


class TestVibration(unittest.TestCase):
  def test_left_and_right_departure_vibrate(self):
    # ① both sides, ⑤ while not steering (NONE)
    for side in ("left_depart", "right_depart"):
      c = car()
      rows = c.drive(0.5, **{side: True})
      self.assertTrue(rows)
      self.assertEqual({1}, {haptic_bit(d) for d in rows}, side)
      self.assertEqual({0}, {control_type(d) for d in rows})

  def test_that_side_turn_signal_stops_it(self):
    # ②: the turn signal of the departure side gives 0, the other side's does not
    c = car()
    self.assertEqual({0}, {haptic_bit(d) for d in c.drive(0.5, left_depart=True, left=1)})
    self.assertEqual({0}, {haptic_bit(d) for d in c.drive(0.5, right_depart=True, right=1)})
    self.assertEqual({1}, {haptic_bit(d) for d in c.drive(0.5, left_depart=True, right=1)})
    self.assertEqual({1}, {haptic_bit(d) for d in c.drive(0.5, right_depart=True, left=1)})

  def test_no_flag_never_vibrates_and_sends_the_same_bytes(self):
    # ③: without the flag the hud departure fields (the stock ldw values) are not sent
    c, twin = car(alt_exp=0), car(alt_exp=0)
    for kw in ({"left_depart": True}, {"right_depart": True}, {"left_depart": True, "right_depart": True}):
      rows, ref = c.drive(0.3, **kw), twin.drive(0.3)
      self.assertEqual(ref, rows)
      self.assertEqual({0}, {haptic_bit(d) for d in rows})
    self.assertFalse(c.CI.CC.lane_departure_haptic)

  def test_flag_without_departure_is_the_car_without_the_flag(self):
    # ④: the flag on, no departure: bit 0 and every byte of a car without the flag
    on, off = car(), car(alt_exp=0)
    self.assertEqual(off.drive(1.0), on.drive(1.0))
    self.assertEqual(off.drive(1.0, lat_active=True, cruise=ENABLED), on.drive(1.0, lat_active=True, cruise=ENABLED))
    self.assertEqual({0}, {haptic_bit(d) for _, d in on.f488})

  def test_only_the_bit_and_the_checksum_change(self):
    # ⑤ ⑥: steering (ANGLE_CONTROL) and not (NONE), the departure twin differs in the bit and the checksum only
    for lat_active in (False, True):
      c, twin = car(), car()
      rows = c.drive(1.0, lat_active=lat_active, left_depart=True, cruise=ENABLED, angle=3.0)
      ref = twin.drive(1.0, lat_active=lat_active, cruise=ENABLED, angle=3.0)
      self.assertEqual(len(ref), len(rows))
      self.assertEqual([s for s, _ in twin.f488], [s for s, _ in c.f488])  # the same controller steps (timing)
      self.assertEqual({1 if lat_active else 0}, {control_type(d) for d in rows})
      for dat, base in zip(rows, ref, strict=True):
        self.assertEqual((1, 0), (haptic_bit(dat), haptic_bit(base)))
        self.assertEqual(base[0] | 0x80, dat[0])
        self.assertEqual(base[1:3], dat[1:3])  # the angle low byte, the control type and the counter
        self.assertEqual(counter(base), counter(dat))
        self.assertNotEqual(base[3], dat[3])
        self.assertTrue(checksum_ok(dat) and checksum_ok(base))

  def test_other_teslas_never(self):
    # ⑦: a Gen1 Model Y with the flag and the departure fields sends 0
    CP = get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint())
    CP.alternativeExperience = HAPTIC
    h = CanHarness(CP)
    bits = set()
    for _ in range(50):
      cs = h.step({"DI_systemStatus": {"DI_gear": 4}})
      CC = structs.CarControl()
      CC.hudControl.leftLaneDepart = CC.hudControl.rightLaneDepart = True
      CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg)
      _, sends = h.CI.apply(CC.as_reader(), h.t)
      bits |= {haptic_bit(bytes(dat)) for addr, dat, bus in sends if addr == STEERING_CONTROL}
    self.assertEqual({0}, bits)
    self.assertFalse(h.CI.CC.lane_departure_haptic_enabled())


class TestTeslaCan(unittest.TestCase):
  def test_default_argument_packs_the_bytes_of_before(self):
    # ⑧: the base create_steering_control (DAS_steeringHapticRequest 0) and the new one without haptic, fresh packers (counters)
    CP = CP_hw45()
    new, base = TeslaCAN(CP, CANPacker("tesla_model3_party")), CANPacker("tesla_model3_party")
    for angle in (-90.0, -3.3, 0.0, 0.1, 12.5, 360.0):
      for enabled in (False, True):
        values = {"DAS_steeringAngleRequest": -angle, "DAS_steeringHapticRequest": 0, "DAS_steeringControlType": 1 if enabled else 0}
        self.assertEqual(base.make_can_msg("DAS_steeringControl", CANBUS.party, values),
                         new.create_steering_control(angle, enabled))
    on, off = TeslaCAN(CP, CANPacker("tesla_model3_party")), TeslaCAN(CP, CANPacker("tesla_model3_party"))
    a, b = on.create_steering_control(1.5, True, True)[1], off.create_steering_control(1.5, True, False)[1]
    self.assertEqual((1, 0), (haptic_bit(a), haptic_bit(b)))
    self.assertEqual(a[1:3], b[1:3])
    self.assertTrue(checksum_ok(a) and checksum_ok(b))


class TestCarControllerAndPanda(unittest.TestCase):
  def test_no_blocked_frame(self):
    # ⑨: the same CAN through panda (tesla.h with the Gen2 params): every frame we send passes, the vibration frames included, with
    # panda's controls allowed (TACC engaged, ANGLE_CONTROL) and not (standby, NONE)
    for alpha in (False, True):
      c = HapticCar(CP_hw45(HAPTIC, alpha_long=alpha), panda=True)
      c.drive(0.5)
      c.drive(0.5, left_depart=True)  # not allowed, NONE
      self.assertFalse(c.safety.get_controls_allowed())
      c.drive(0.5, cruise=ENABLED)
      self.assertTrue(c.safety.get_controls_allowed())
      c.drive(1.0, cruise=ENABLED, lat_active=True, right_depart=True, angle=2.0)  # allowed, ANGLE_CONTROL
      self.assertEqual(0, c.tx_blocked, alpha)
      self.assertGreater(c.tx_haptic, 70)
      self.assertGreaterEqual(c.tx, 150)  # 2.5 s: 125 DAS_steeringControl + 25 APS_eacMonitor (+ DAS_control with openpilot longitudinal)


if __name__ == "__main__":
  unittest.main()
