"""KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A): the car side
of the openpilot MAIN on Hyundai/Kia CAN with openpilot longitudinal (can_oplong_main.py): which cars and flags, the start from the
settings only, the driver MAIN toggle, the MAIN turned on again in Park (standing, once per stop, never against the driver's press
in that stop, 1.05 s after it), carState.cruiseState.available following it, SCC11 MainMode_ACC following it (every other SCC11,
SCC12 and SCC14 byte as before), and the stock longitudinal CAN cars and CAN FD unchanged by the flag.
KOVA kova_canmain2_1210: openpilot 종방향 CAN MAIN 상태 차 쪽 새 시험(차·비트·설정으로만 시작·운전자 토글·P 다시 켬·available·SCC11
MainMode_ACC·다른 SCC 바이트 그대로·순정 종방향 CAN·CAN FD 그대로).
"""
import copy
import unittest
from types import SimpleNamespace

from opendbc.can import CANDefine, CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai import can_oplong_main as com
from opendbc.car.hyundai import hyundaican
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
MAIN_STEER = AE.HYUNDAI_CAN_MAIN_STEER
SETTINGS = (AE.ALWAYS_ON_LATERAL, AE.PEDAL_RESUME, AE.ALWAYS_ON_LATERAL | AE.PEDAL_RESUME)
CAN_MSGS = (0x260, 0x371, 0x386, 0x394, 0x420, 0x421, 0x4F1, 0x50A, 0x58B, 0x251, 0x340)
STEP_NS = 10_000_000


def can_fingerprint():
  fp = gen_empty_fingerprint()
  for addr in CAN_MSGS:
    fp[0][addr] = 8
  fp[2][0x340] = 8
  fp[2][0x485] = 4
  return fp


def oplong_platforms():
  return [p for p in CAR if not p.config.flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL)]


def oplong_can(alt=MAIN_STEER, platform=None):
  """A CAN car with openpilot longitudinal (radar disabled; camera SCC ones too), the flags as card sets them."""
  platform = platform or next(p for p in oplong_platforms() if not p.config.flags & HyundaiFlags.CAMERA_SCC)
  CP = CarInterface.get_params(str(platform), copy.deepcopy(can_fingerprint()), [], True, False, False)
  assert CP.openpilotLongitudinalControl and not CP.pcmCruise, platform
  CP.alternativeExperience = alt
  return CP


def stock_can(alt=MAIN_STEER):
  CP = CarInterface.get_params(str(CAR.KIA_SORENTO), copy.deepcopy(can_fingerprint()), [], False, False, False)
  CP.alternativeExperience = alt
  return CP


def out(main_press=False, gear=GearShifter.park, standstill=True):
  buttons = [SimpleNamespace(type=ButtonType.mainCruise, pressed=True)] if main_press else []
  return SimpleNamespace(buttonEvents=buttons, gearShifter=gear, standstill=standstill)


class TestCars(unittest.TestCase):
  def test_supported_cars(self):
    for platform in CAR:
      if platform.config.flags & HyundaiFlags.CANFD:
        continue
      for alpha_long in (False, True):
        CP = CarInterface.get_params(str(platform), copy.deepcopy(can_fingerprint()), [], alpha_long, False, False)
        expected = CP.safetyConfigs[-1].safetyModel == "hyundai" and CP.openpilotLongitudinalControl and not CP.pcmCruise
        self.assertEqual(com.can_oplong_main_supported(CP), expected, (platform, alpha_long))
    self.assertTrue(com.can_oplong_main_supported(oplong_can()))
    self.assertFalse(com.can_oplong_main_supported(stock_can()))  # stock longitudinal: kova_canmain_1209
    ioniq9 = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), angle_fingerprint(), [], True, False, False)
    self.assertFalse(com.can_oplong_main_supported(ioniq9))  # CAN FD
    toyota = SimpleNamespace(brand="toyota", flags=0, safetyConfigs=[SimpleNamespace(safetyModel="toyota")], pcmCruise=False,
                             openpilotLongitudinalControl=True)
    self.assertFalse(com.can_oplong_main_supported(toyota))

  def test_flags(self):
    for alt, enabled, setting in ((0, False, False), (AE.ALWAYS_ON_LATERAL, False, False), (AE.PEDAL_RESUME, False, False),
                                  (MAIN_STEER, True, False), (MAIN_STEER | AE.ALWAYS_ON_LATERAL, True, True),
                                  (MAIN_STEER | AE.PEDAL_RESUME, True, True), (MAIN_STEER | AE.STOCK_AUTO_CRUISE, True, False),
                                  (MAIN_STEER | AE.ALWAYS_ON_LATERAL | AE.PEDAL_RESUME, True, True)):
      CP = oplong_can(alt)
      self.assertEqual((com.can_oplong_main_enabled(CP), com.can_oplong_main_setting(CP)), (enabled, setting), alt)
    self.assertFalse(com.can_oplong_main_enabled(stock_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL)))

  def test_holdoff_is_longer_than_the_kovapilot_driver_window(self):
    self.assertEqual(com.MAIN_REON_HOLDOFF_FRAMES, 105)  # kovapilot bridges/always_lateral_runtime.py MAIN_PRESS_WINDOW_NS = 1 s


class TestCanOplongMain(unittest.TestCase):
  def test_start_from_the_settings_only(self):
    self.assertFalse(com.CanOplongMain(oplong_can(MAIN_STEER)).on)
    self.assertFalse(com.CanOplongMain(oplong_can(MAIN_STEER | AE.STOCK_AUTO_CRUISE)).on)
    for setting in SETTINGS:
      self.assertTrue(com.CanOplongMain(oplong_can(MAIN_STEER | setting)).on, setting)

  def test_driver_main_toggles_in_any_gear(self):
    for alt in (MAIN_STEER, MAIN_STEER | AE.ALWAYS_ON_LATERAL):
      for gear in (GearShifter.drive, GearShifter.reverse, GearShifter.neutral, GearShifter.park):
        m = com.CanOplongMain(oplong_can(alt))
        start = m.on
        states = [m.update(out(main_press=True, gear=gear, standstill=False)) for _ in range(4)]
        self.assertEqual(states, [not start, start, not start, start], (alt, gear))

  def test_on_again_in_park_standing_once_per_stop(self):
    m = com.CanOplongMain(oplong_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL))
    m.update(out(gear=GearShifter.drive, standstill=False))
    self.assertFalse(m.update(out(main_press=True, gear=GearShifter.drive, standstill=False)))  # off by the driver in Drive
    for _ in range(200):
      self.assertFalse(m.update(out(gear=GearShifter.drive, standstill=False)))
    self.assertFalse(m.update(out(gear=GearShifter.park, standstill=False)))  # Park, still rolling
    self.assertTrue(m.update(out(gear=GearShifter.park, standstill=True)))  # standing in Park: on again
    self.assertFalse(m.update(out(main_press=True)))  # the driver turns it off in this Park stop
    for _ in range(500):
      self.assertFalse(m.update(out()))  # never turned back in this stop
    m.update(out(gear=GearShifter.drive, standstill=True))  # a new stop
    self.assertTrue(m.update(out()))

  def test_not_on_again_out_of_park_or_without_a_setting(self):
    m = com.CanOplongMain(oplong_can(MAIN_STEER | AE.PEDAL_RESUME))
    m.update(out(main_press=True, gear=GearShifter.drive))
    for gear in (GearShifter.drive, GearShifter.reverse, GearShifter.neutral):
      for _ in range(300):
        self.assertFalse(m.update(out(gear=gear, standstill=True)), gear)
    m = com.CanOplongMain(oplong_can(MAIN_STEER))
    for gear in (GearShifter.drive, GearShifter.park):
      for _ in range(300):
        self.assertFalse(m.update(out(gear=gear)), gear)

  def test_on_again_waits_after_the_driver_press(self):
    m = com.CanOplongMain(oplong_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL))
    m.update(out(gear=GearShifter.drive, standstill=False))
    m.update(out(main_press=True, gear=GearShifter.drive, standstill=True))  # off, then straight into Park standing
    states = [m.update(out()) for _ in range(com.MAIN_REON_HOLDOFF_FRAMES + 2)]
    first_on = states.index(True)
    self.assertEqual(first_on + 1, com.MAIN_REON_HOLDOFF_FRAMES)  # frames after the press frame
    self.assertTrue(all(states[first_on:]))

  def test_main_on_in_park_is_left_alone(self):
    m = com.CanOplongMain(oplong_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL))
    for _ in range(300):
      self.assertTrue(m.update(out()))


class TestCarStateAndController(unittest.TestCase):
  def setUp(self):
    self.i = 0

  def _gear(self, CP, packer, gear):
    define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    flags = CP.flags
    if flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      msg, sig = "ELECT_GEAR", "Elect_Gear_Shifter"
    elif flags & HyundaiFlags.FCEV:
      msg, sig = "EMS20", "HYDROGEN_GEAR_SHIFTER"
    elif flags & HyundaiFlags.CLUSTER_GEARS:
      msg, sig = "CLU15", "CF_Clu_Gear"
    elif flags & HyundaiFlags.TCU_GEARS:
      msg, sig = "TCU12", "CUR_GR"
    else:
      msg, sig = "LVR12", "CF_Lvr_Gear"
    value = next(v for v, name in define.dv[msg][sig].items() if name == gear)
    return packer.make_can_msg(msg, 0, {sig: value})

  def _step(self, CI, packer, *, main=0, acc_enable=0, gear="P", speed=0.0, cc=None):
    """one 10 ms step: CLU11, TCS13, WHL_SPD11 and the gear frame every other step; returns (carState, sends)"""
    frames = []
    if self.i % 2 == 0:
      frames = [packer.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwMain": main, "CF_Clu_AliveCnt1": (self.i // 2) % 16}),
                packer.make_can_msg("TCS13", 0, {"ACCEnable": acc_enable}),
                packer.make_can_msg("WHL_SPD11", 0, {f"WHL_SPD_{w}": speed for w in ("FL", "FR", "RL", "RR")}),
                self._gear(CI.CP, packer, gear)]
    t = self.i * STEP_NS
    self.i += 1
    cs = CI.update([(t, frames)])
    sends = []
    if cc is not None:
      _, sends = CI.apply(cc, t)
    return cs, sends

  def _press_main(self, CI, packer, **kw):
    for main in (1, 1, 0, 0):
      cs, _ = self._step(CI, packer, main=main, **kw)
    return cs

  def test_available_follows_the_main_with_the_flag(self):
    for alt in (MAIN_STEER, MAIN_STEER | AE.ALWAYS_ON_LATERAL):
      self.i = 0
      CP = oplong_can(alt)
      CI = CarInterface(CP)
      packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
      start = bool(alt & AE.ALWAYS_ON_LATERAL)
      cs, _ = self._step(CI, packer, gear="D", speed=50.0)
      self.assertIsNotNone(CI.CS.can_oplong_main)
      self.assertEqual(cs.cruiseState.available, start, alt)
      for expected in (not start, start, not start):
        cs = self._press_main(CI, packer, gear="D", speed=50.0)
        self.assertEqual(cs.cruiseState.available, expected, alt)
      # TCS13 ACCEnable stays accFaulted (the MAIN stays the MAIN)
      cs, _ = self._step(CI, packer, acc_enable=1, gear="D", speed=50.0)
      cs, _ = self._step(CI, packer, acc_enable=1, gear="D", speed=50.0)
      self.assertTrue(cs.accFaulted)
      self.assertEqual(cs.cruiseState.available, not start, alt)

  def test_available_as_before_without_the_flag(self):
    for alt in (0, AE.ALWAYS_ON_LATERAL, AE.PEDAL_RESUME):
      self.i = 0
      CP = oplong_can(alt)
      CI = CarInterface(CP)
      packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
      for acc_enable, main in ((0, 0), (0, 1), (1, 0), (0, 1), (0, 0)):
        for _ in range(2):
          cs, _ = self._step(CI, packer, main=main, acc_enable=acc_enable, gear="D", speed=50.0)
        self.assertEqual(cs.cruiseState.available, acc_enable == 0, (alt, acc_enable, main))
      self.assertIsNone(CI.CS.can_oplong_main)

  def test_scc11_main_follows_the_main(self):
    CP = oplong_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL)
    CI = CarInterface(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    cc = structs.CarControl().as_reader()
    mains = []
    for press in (False, True, False, True):
      if press:
        for main in (1, 1, 0, 0):
          cs, sends = self._step(CI, packer, main=main, gear="D", speed=50.0, cc=cc)
      for _ in range(4):
        cs, sends = self._step(CI, packer, gear="D", speed=50.0, cc=cc)
        scc11 = [s for s in sends if s[0] == 0x420]
        if scc11:
          mains.append((cs.cruiseState.available, scc11[0][1][0] & 1))
    self.assertTrue(all(available == bool(bit) for available, bit in mains), mains)
    self.assertEqual({bit for _, bit in mains}, {0, 1})

  def test_scc11_main_without_the_flag_is_1(self):
    for alt in (0, AE.ALWAYS_ON_LATERAL):
      CP = oplong_can(alt)
      CI = CarInterface(CP)
      packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
      cc = structs.CarControl().as_reader()
      bits = set()
      for main in (0, 0, 1, 1, 0, 0, 1, 1, 0, 0):
        _, sends = self._step(CI, packer, main=main, gear="D", speed=50.0, cc=cc)
        bits |= {s[1][0] & 1 for s in sends if s[0] == 0x420}
      self.assertEqual(bits, {1}, alt)

  def test_stock_longitudinal_can_and_canfd_take_no_openpilot_main(self):
    CP = stock_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL)
    CI = CarInterface(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self._step(CI, packer, gear="D", speed=50.0)
    self.assertIsNone(CI.CS.can_oplong_main)
    ioniq9 = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), angle_fingerprint(), [], True, False, False)
    ioniq9.alternativeExperience = MAIN_STEER | AE.ALWAYS_ON_LATERAL | AE.PEDAL_RESUME
    self.assertFalse(com.can_oplong_main_enabled(ioniq9))


class TestAccCommands(unittest.TestCase):
  def test_only_the_main_bit_changes(self):
    CP = oplong_can()
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    for enabled in (False, True):
      for use_fca in (False, True):
        hud = SimpleNamespace(leadDistanceBars=2, leadVisible=True)
        args = (packer, enabled, -0.5, 3.0, 7, hud, 50, False, False, use_fca, CP)
        default = hyundaican.create_acc_commands(*args)
        on = hyundaican.create_acc_commands(*args, main_on=True)
        off = hyundaican.create_acc_commands(*args, main_on=False)
        self.assertEqual(default, on)
        self.assertEqual([m[0] for m in off], [m[0] for m in on])
        for a, b in zip(on, off, strict=True):
          if a[0] == 0x420:
            diff = [i for i, (x, y) in enumerate(zip(a[1], b[1], strict=True)) if x != y]
            self.assertEqual(diff, [0])
            self.assertEqual((a[1][0] ^ b[1][0], a[1][0] & 1, b[1][0] & 1), (1, 1, 0))
          else:
            self.assertEqual(a, b)


if __name__ == "__main__":
  unittest.main()
