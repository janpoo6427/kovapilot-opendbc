"""KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): TESLA_MODEL_Y_HW45 Gen2 lateral activation, car side.
Dashcam unlock only with the complete Gen2 layout and vehicle CAN, the 0x3A1 page 0 driver buckle, doors = bus 1 latches or
0x261, steer ratio 14 (CarParams and the limits vehicle model), and in carcontroller the panda stock steering latch and the
5 Nm torsion bar release. Other Tesla platforms unchanged.
KOVA kova_teslasteer_1210: 테슬라 모델 Y HW4.5 Gen2 조향 켜기 차 쪽 시험 — 대시캠 풀림·벨트(0x3A1 페이지 0)·문(래치 ∨ 0x261)·조향비 14·
순정 조향 래치·5 Nm 놓음, 다른 테슬라 그대로."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP, get_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import (CANBUS, CAR, GEN2_BUCKLE_PAGE0_TIMEOUT_NS, GEN2_REQUIRED_MSGS, HW45_GEN2_STEER_RATIO,
                                      CarControllerParams, TeslaSafetyFlags)
from opendbc.car.tesla.values import TeslaKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.vehicle_model import VehicleModel

SafetyModel = CarParams.SafetyModel
STATUS = "ID3A1VCFRONT_vehicleStatus"
DOORS = "ID261_doorStatus"
STEP_NS = 20_000_000  # 50 Hz, like CanHarness
NO_TORQUE = {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}


class Gen2Harness:
  """CanHarness pattern (every message CarState reads, 50 Hz) with 0x3A1 and 0x261 built by the test."""

  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.parsers = self.CI.can_parsers
    self.CI.update([])  # registers the messages CarState reads
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.frame = 0
    self.t = 0
    self.status_counter = 0
    self.door_counter = 0

  def common(self, values, skip):
    frames = []
    for key, parser in self.parsers.items():
      for state in parser.message_states.values():
        if state.name in skip or state.name in (STATUS, DOORS):
          continue
        msg_values = dict(values.get(state.name, {}))
        for sig in state.signals:
          if sig.name.endswith("Counter"):
            msg_values[sig.name] = self.frame % (1 << sig.size)
        frames.append(CanData(*self.packers[key].make_can_msg(state.name, parser.bus, msg_values)))
    return frames

  def status(self, page, buckle, bad_checksum=False, counter_step=1):
    self.status_counter = (self.status_counter + counter_step) % 16
    values = {"VCFRONT_vehicleStatusPage": page, "VCFRONT_driverBuckleStatus": buckle,
              "VCFRONT_vehicleStatusCounter": self.status_counter}
    addr, dat, bus = self.packers[Bus.adas].make_can_msg(STATUS, CANBUS.vehicle, values)
    if bad_checksum:
      dat = bytes(dat[:7]) + bytes([dat[7] ^ 0xFF])
    return CanData(addr, dat, bus)

  def doors(self, door_open=False, bad_checksum=False):
    self.door_counter = (self.door_counter + 1) % 16
    values = {"anyDoorOpen": int(door_open), "ID261_doorStatusCounter": self.door_counter}
    addr, dat, bus = self.packers[Bus.body].make_can_msg(DOORS, CANBUS.party, values)
    if bad_checksum:
      dat = bytes([dat[0] ^ 0xFF]) + bytes(dat[1:])
    return CanData(addr, dat, bus)

  def step(self, values=None, skip=(), status=(), doors=True, door_open=False, door_bad=False) -> structs.CarState:
    frames = self.common(merge(NO_TORQUE, values or {}), skip) + list(status)
    if doors:
      frames.append(self.doors(door_open, door_bad))
    self.frame += 1
    self.t += STEP_NS
    return self.CI.update([(self.t, frames)])

  def belt(self, buckle, n=1, values=None, skip=()):
    """n steps with pages 0 and 1 alternating; page 1 frames carry the opposite bit 30, which must not be read."""
    ret = None
    for _ in range(n):
      page = self.frame % 2
      bit = buckle if page == 0 else 1 - buckle
      ret = self.step(values, skip, status=[self.status(page, bit)])
    assert ret is not None
    return ret


def gen2_CP():
  return get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint())


class TestHW45DashcamUnlock(unittest.TestCase):
  def test_complete_layout_unlocks(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)
        self.assertFalse(CP.dashcamOnly)
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): pinned GEN2_LAYOUT -> + LONG_CONTROL with alpha_long (켬 = 4+1)
        # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A'): pinned + GEN2_STEER_PAUSE, always on this path (4+8 / 4+8+1)
        # KOVA kova_teslasoftovimpl_1211: 기대값 + GEN2_STEER_PAUSE(이 길에 늘 켬, 12/13)
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs],
                         [(SafetyModel.tesla, TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE |
                           (TeslaSafetyFlags.LONG_CONTROL if alpha_long else 0))])
        self.assertEqual(CP.kovaFlags, TeslaKovaFlags.PASSIVE_ONLY | TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS)
        self.assertEqual(CP.steerRatio, HW45_GEN2_STEER_RATIO)
        self.assertEqual(HW45_GEN2_STEER_RATIO, 14.0)
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): pinned False -> alpha_long (설정 켬 = 콤마 종방향)
        self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): pinned False -> True (종방향 칸 보임)
        self.assertTrue(CP.alphaLongitudinalAvailable)
        self.assertTrue(CP.radarUnavailable)
        self.assertTrue(CP.pcmCruise)

  def test_any_missing_condition_keeps_dashcam(self):
    cases = [(f"missing {bus}:{hex(addr)}", bus, addr, False) for bus, addrs in GEN2_REQUIRED_MSGS.items() for addr in addrs]
    cases += [("missing 3-bit marker", CANBUS.autopilot_party, 0x489, False), ("UI_warning present", CANBUS.party, 0x311, True)]
    self.assertIn(("missing 1:0x3f5", CANBUS.vehicle, 0x3F5, False), cases)  # vehicle CAN (bus 1)
    for name, bus, addr, add in cases:
      with self.subTest(name):
        fingerprint = gen2_fingerprint()
        if add:
          fingerprint[bus][addr] = 7
        else:
          del fingerprint[bus][addr]
        CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
        self.assertTrue(CP.dashcamOnly)
        self.assertEqual([c.safetyModel for c in CP.safetyConfigs], [SafetyModel.noOutput])
        self.assertEqual(CP.steerRatio, 12.0)

  def test_without_vehicle_bus_stays_dashcam(self):
    fingerprint = gen2_fingerprint()
    for addr in GEN2_REQUIRED_MSGS[CANBUS.vehicle]:
      del fingerprint[CANBUS.vehicle][addr]
    CP = get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint)
    self.assertTrue(CP.dashcamOnly)
    self.assertFalse(CP.kovaFlags & TeslaKovaFlags.GEN2_VEHICLE_BUS)
    self.assertEqual([c.safetyModel for c in CP.safetyConfigs], [SafetyModel.noOutput])

  def test_other_tesla_unchanged(self):
    for platform in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_X):
      with self.subTest(platform=platform):
        CP = get_params(platform, gen1_fingerprint())
        self.assertEqual(CP.steerRatio, 12.0)
        self.assertEqual(CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.GEN2_LAYOUT, 0)
        self.assertNotIn(Bus.body, CarInterface.CarState.get_can_parsers(CP))
        CP = get_params(platform, gen2_fingerprint())
        self.assertTrue(CP.dashcamOnly)
        self.assertEqual(CP.steerRatio, 12.0)


class TestHW45Belt(unittest.TestCase):
  def setUp(self):
    self.h = Gen2Harness(gen2_CP())

  def test_reads_buckle_on_bus1(self):
    self.assertIn(0x3A1, self.h.parsers[Bus.adas].addresses)
    self.assertEqual(self.h.parsers[Bus.body].bus, CANBUS.party)
    self.assertEqual(self.h.parsers[Bus.body].addresses, {0x261})

  def test_buckled_and_unbuckled(self):
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertTrue(ret.canValid)
    self.assertFalse(ret.seatbeltUnlatched)
    ret = self.h.belt(0, 2, CLOSED_DOORS)
    self.assertTrue(ret.seatbeltUnlatched)
    ret = self.h.belt(1, 2, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)

  def test_unlatched_before_page0(self):
    for _ in range(60):
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(1, 1)])
      self.assertTrue(ret.seatbeltUnlatched)

  def test_page1_keeps_then_page0_timeout(self):
    self.assertEqual(GEN2_BUCKLE_PAGE0_TIMEOUT_NS, 500_000_000)
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)
    if self.h.frame % 2 == 0:  # last frame was page 1: one more page 0
      ret = self.h.belt(1, 1, CLOSED_DOORS)
    # only page 1 frames from now on (bit 30 = 0): kept for 0.5 s, then unlatched
    n_kept = GEN2_BUCKLE_PAGE0_TIMEOUT_NS // STEP_NS
    for i in range(n_kept + 5):
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(1, 0)])
      self.assertTrue(self.h.parsers[Bus.adas].body_valid)
      self.assertEqual(ret.seatbeltUnlatched, i + 1 > n_kept, i)
    # page 0 back
    ret = self.h.belt(1, 2, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)

  def test_vehicle_bus_gap(self):
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)
    bus1 = tuple(state.name for state in self.h.parsers[Bus.adas].message_states.values())
    for _ in range(30):
      ret = self.h.step(CLOSED_DOORS, skip=bus1)
    self.assertFalse(self.h.parsers[Bus.adas].body_valid)
    self.assertTrue(ret.canValid)
    self.assertTrue(ret.seatbeltUnlatched)
    self.assertTrue(ret.doorOpen)

  def test_bad_checksum_page0(self):
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)
    # page 0 frames with a bad checksum are not used: after 0.5 s without a good page 0 frame it reads unlatched
    seen = []
    for _ in range(60):
      page = self.h.frame % 2
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(page, 1, bad_checksum=page == 0)])
      seen.append(ret.seatbeltUnlatched)
    self.assertFalse(seen[0])
    self.assertTrue(seen[-1])
    # every frame bad: bus 1 not valid
    for _ in range(60):
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(self.h.frame % 2, 1, bad_checksum=True)])
    self.assertFalse(self.h.parsers[Bus.adas].body_valid)
    self.assertTrue(ret.seatbeltUnlatched)

  def test_counter_jumps(self):
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)
    for _ in range(20):
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(self.h.frame % 2, 1, counter_step=2)])
    self.assertFalse(self.h.parsers[Bus.adas].body_valid)
    self.assertTrue(ret.canValid)
    self.assertTrue(ret.seatbeltUnlatched)

  def test_two_frames_in_one_update(self):
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertFalse(ret.seatbeltUnlatched)
    # page 1 after page 0 in the same update: page 0 (unbuckled) is read
    ret = self.h.step(CLOSED_DOORS, status=[self.h.status(0, 0), self.h.status(1, 1)])
    self.assertTrue(ret.seatbeltUnlatched)
    # page 0 after page 1 (bit 30 = 0 on page 1)
    ret = self.h.step(CLOSED_DOORS, status=[self.h.status(1, 0), self.h.status(0, 1)])
    self.assertFalse(ret.seatbeltUnlatched)
    ret = self.h.step(CLOSED_DOORS, status=[self.h.status(0, 1), self.h.status(1, 0)])
    self.assertFalse(ret.seatbeltUnlatched)

  def test_no_vehicle_bus_unlatched(self):
    fingerprint = gen2_fingerprint()
    for addr in GEN2_REQUIRED_MSGS[CANBUS.vehicle]:
      del fingerprint[CANBUS.vehicle][addr]
    h = Gen2Harness(get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint))
    self.assertNotIn(Bus.adas, h.parsers)
    for _ in range(60):
      ret = h.step()
    self.assertTrue(ret.seatbeltUnlatched)
    self.assertTrue(ret.doorOpen)


class TestHW45Doors(unittest.TestCase):
  def setUp(self):
    self.h = Gen2Harness(gen2_CP())

  def test_closed(self):
    ret = self.h.belt(1, 60, CLOSED_DOORS)
    self.assertFalse(ret.doorOpen)
    self.assertTrue(ret.canValid)

  def test_latch_only_open(self):
    self.h.belt(1, 60, CLOSED_DOORS)
    ret = self.h.belt(1, 1, merge(CLOSED_DOORS, {"VCLEFT_doorStatus": {"VCLEFT_frontLatchStatus": 1}}))
    self.assertTrue(ret.doorOpen)

  def test_0x261_only_open_frunk(self):
    # 0x261 reads 1 with any door, the trunk or the frunk open; the latches have no frunk
    self.h.belt(1, 60, CLOSED_DOORS)
    ret = self.h.step(CLOSED_DOORS, status=[self.h.status(0, 1)], door_open=True)
    self.assertTrue(ret.doorOpen)
    ret = self.h.step(CLOSED_DOORS, status=[self.h.status(1, 0)])
    self.assertFalse(ret.doorOpen)

  def test_0x261_gap_reads_open(self):
    self.h.belt(1, 60, CLOSED_DOORS)
    for _ in range(30):
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(self.h.frame % 2, 1 - self.h.frame % 2)], doors=False)
    self.assertFalse(self.h.parsers[Bus.body].body_valid)
    self.assertTrue(ret.canValid)
    self.assertFalse(ret.canTimeout)
    self.assertTrue(ret.doorOpen)
    self.assertFalse(ret.seatbeltUnlatched)

  def test_0x261_bad_checksum_reads_open(self):
    self.h.belt(1, 60, CLOSED_DOORS)
    for _ in range(30):
      ret = self.h.step(CLOSED_DOORS, status=[self.h.status(self.h.frame % 2, 1 - self.h.frame % 2)], door_bad=True)
    self.assertFalse(self.h.parsers[Bus.body].body_valid)
    self.assertTrue(ret.doorOpen)


class TestHW45SteerRatio(unittest.TestCase):
  def test_limits_vehicle_model(self):
    base, gen2 = get_safety_CP(), get_gen2_safety_CP()
    self.assertEqual(base.steerRatio, 12.0)
    self.assertEqual(gen2.steerRatio, 14.0)
    vm12, vm14 = VehicleModel(base), VehicleModel(gen2)
    for field in ("m", "j", "l", "aF", "aR", "cF", "cR", "chi"):
      self.assertEqual(getattr(vm12, field), getattr(vm14, field), field)
    self.assertEqual((vm12.sR, vm14.sR), (12.0, 14.0))
    self.assertEqual(CarInterface(gen2_CP()).CC.VM.sR, 14.0)
    self.assertEqual(CarInterface(get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint())).CC.VM.sR, 12.0)

  def test_limits_scale(self):
    vm12, vm14 = VehicleModel(get_safety_CP()), VehicleModel(get_gen2_safety_CP())
    for kph in (10, 30, 50, 90):
      v = kph / 3.6
      with self.subTest(kph=kph):
        a12, a14 = get_max_angle_vm(v, vm12, CarControllerParams), get_max_angle_vm(v, vm14, CarControllerParams)
        d12, d14 = get_max_angle_delta_vm(v, vm12, CarControllerParams), get_max_angle_delta_vm(v, vm14, CarControllerParams)
        self.assertAlmostEqual(a14 / a12, 14 / 12, places=6)
        self.assertAlmostEqual(d14 / d12, 14 / 12, places=6)


class TestHW45CarController(unittest.TestCase):
  def setUp(self):
    self.h = Gen2Harness(gen2_CP())
    self.h.belt(1, 60, CLOSED_DOORS)

  def run_cc(self, n, lat_active, stock_type=0, torque=0.0, angle=1.0):
    """n car updates and controller steps; returns the DAS_steeringControl frames we sent (type of each)."""
    sent = []
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = angle
    values = merge(CLOSED_DOORS, {"DAS_steeringControl": {"DAS_steeringControlType": stock_type},
                                  "EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": torque}})
    for _ in range(n):
      self.h.belt(1, 1, values)
      _, sends = self.h.CI.apply(CC.as_reader(), self.h.t)
      sent += [dat[2] >> 5 for addr, dat, _bus in sends if addr == 0x488]
    return sent

  def test_stock_steering_latched_while_not_steering(self):
    self.assertEqual(set(self.run_cc(10, False)), {0})
    # the stock Autosteer starts (ANGLE_CONTROL) while we are not steering: latched, we stop sending
    self.assertEqual(self.run_cc(10, False, stock_type=1), [])
    self.assertTrue(self.h.CI.CS.out.stockLkas)
    # still latched with openpilot asking to steer
    self.assertEqual(self.run_cc(10, True, stock_type=1), [])
    # stock back to NONE: sending again, steering
    sent = self.run_cc(10, True, stock_type=0)
    self.assertEqual(set(sent), {1})
    self.assertFalse(self.h.CI.CS.out.stockLkas)

  def test_stock_steering_not_latched_while_steering(self):
    self.assertEqual(set(self.run_cc(10, True)), {1})
    for stock_type in (1, 2, 3, 4):
      with self.subTest(stock_type=stock_type):
        # KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A):
        # the stock ANGLE_CONTROL (1) now latches while we steer: nothing sent until NONE; 2-4 unchanged
        # KOVA kova_teslasplit_1210: 순정 종류 1 은 이제 조향 중에도 잡음(NONE 까지 안 보냄), 2~4 는 그대로
        self.assertEqual(set(self.run_cc(6, True, stock_type=stock_type)), set() if stock_type == 1 else {1})
        self.assertEqual(set(self.run_cc(2, True, stock_type=0)), {1})

  def test_every_stock_type_latches(self):
    for stock_type in range(1, 8):
      with self.subTest(stock_type=stock_type):
        self.assertEqual(set(self.run_cc(4, False)), {0})
        self.assertEqual(self.run_cc(4, False, stock_type=stock_type), [])
        self.assertEqual(set(self.run_cc(4, False, stock_type=0)), {0})

  def test_torsion_release(self):
    for torque, steering in ((0.0, True), (4.99, True), (5.0, True), (-5.0, True), (5.01, False), (-5.01, False), (8.0, False)):
      with self.subTest(torque=torque):
        sent = self.run_cc(4, True, torque=torque)
        self.assertEqual(set(sent), {1 if steering else 0})
        # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A'): pinned steeringDisengage not steering -> False (above 5 Nm: pause)
        # KOVA kova_teslasoftovimpl_1211: 기대값 steeringDisengage 거짓(5 Nm 넘음 = 쉼, 종류 0 은 위 줄 그대로)
        self.assertEqual(self.h.CI.CS.out.steeringDisengage, False)

  def test_never_sends_lkas(self):
    sent = []
    for stock_type in (0, 2, 0, 1, 0):
      for lat in (False, True):
        sent += self.run_cc(4, lat, stock_type=stock_type)
    self.assertTrue(set(sent) <= {0, 1})

  def test_regular_platform_unchanged(self):
    # other Tesla: no 5 Nm release, stockLkas only LANE_KEEP_ASSIST, limits steer ratio 12
    CP = get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint())
    h = CanHarness(CP)
    self.assertFalse(h.CI.CC.gen2_layout)
    self.assertEqual(h.CI.CC.VM.sR, 12.0)
    ret = h.run(60, {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 8.0},
                     "DAS_steeringControl": {"DAS_steeringControlType": 1}})
    self.assertTrue(ret.canValid)
    self.assertFalse(ret.steeringDisengage)
    self.assertFalse(ret.stockLkas)
    ret = h.run(2, {"DAS_steeringControl": {"DAS_steeringControlType": 2}})
    self.assertTrue(ret.stockLkas)


if __name__ == "__main__":
  unittest.main()
