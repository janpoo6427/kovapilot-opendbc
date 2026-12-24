"""KOVA kova_canmain_1209 (janpoo 12/09 20:20, 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): the car side of the
Hyundai/Kia CAN MAIN steering switch (can_main_steer.py): which cars and flags, the CLU11 MAIN and SET copies, the MAIN standby in
Park and the automatic cruise SET in Drive by the CAN FD rules (CanStockAutoCruise), the press limit, the car controller (CAN path,
cluster HUD) and the CAN FD path unchanged by the flag.
KOVA kova_canmain_1209: CAN 차 MAIN 조향 스위치 차 쪽 새 시험(차·비트·CLU11 사본·P 대기 MAIN·D 자동 크루즈 SET·상한·CarController·CAN FD 그대로).
"""
import copy
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai import can_main_steer as cms
from opendbc.car.hyundai import stock_auto_cruise as sac
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, DBC, Buttons, HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

GearShifter = structs.CarState.GearShifter
CAN_MSGS = (0x260, 0x371, 0x386, 0x394, 0x420, 0x421, 0x4F1, 0x50A, 0x58B, 0x251, 0x340)
MAIN_STEER = AE.HYUNDAI_CAN_MAIN_STEER
WAIT = sac._frames(sac.DRIVE_START_WAIT_S)


def can_fingerprint(lda=False, camera_scc=False):
  fp = gen_empty_fingerprint()
  for addr in CAN_MSGS:
    fp[0][addr] = 8
  if lda:
    fp[0][0x391] = 8
  fp[2][0x340] = 8
  fp[2][0x485] = 4
  if camera_scc:  # the SCC frames on the camera side
    for addr in (0x420, 0x421):
      del fp[0][addr]
      fp[2][addr] = 8
  return fp


def sorento(alt=0, long=False, lda=False):
  CP = CarInterface.get_params(str(CAR.KIA_SORENTO), copy.deepcopy(can_fingerprint(lda)), [], long, False, False)
  CP.alternativeExperience = alt
  return CP


def oplong_can(alt=0):
  """A CAN car with openpilot longitudinal (the Sorento is UNSUPPORTED_LONGITUDINAL: stock longitudinal also with alpha_long)."""
  platform = next(p for p in CAR if not p.config.flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY |
                                                           HyundaiFlags.UNSUPPORTED_LONGITUDINAL | HyundaiFlags.CAMERA_SCC))
  CP = CarInterface.get_params(str(platform), copy.deepcopy(can_fingerprint()), [], True, False, False)
  assert CP.openpilotLongitudinalControl and not CP.pcmCruise, platform
  CP.alternativeExperience = alt
  return CP


class CanCar:
  """CarState and CarControl stand-ins of a CAN car: the radar MAIN (cruiseState.available) follows a MAIN press, the cruise a SET
  press with the MAIN on, after a delay."""
  def __init__(self, alt, main_on=False, gear=GearShifter.park, v_ego=0.0, react=True, react_frames=5):
    self.CP = sorento(alt)
    self.main_on = main_on
    self.cruise_on = False
    self.gear = gear
    self.v_ego = v_ego
    self.gas = False
    self.brake = False
    self.lead = False
    self.angle = 0.0
    self.blinker = False
    self.button = 0
    self.main_button = 0
    self.lda_button = 0
    self.react = react
    self.react_frames = react_frames
    self.pending = None
    self.frame = 0
    self.copies = []
    self.sac = cms.CanStockAutoCruise(self.CP)

  def cs(self):
    return SimpleNamespace(
      out=SimpleNamespace(gasPressed=self.gas, brakePressed=self.brake, brakeHoldActive=False, parkingBrake=False, canValid=True,
                          cruiseState=SimpleNamespace(enabled=self.cruise_on, available=self.main_on), gearShifter=self.gear,
                          vEgo=self.v_ego, steeringAngleDeg=self.angle, leftBlinker=self.blinker, rightBlinker=False),
      cruise_buttons=[self.button], main_buttons=[self.main_button], lda_button=self.lda_button)

  def step(self, n=1):
    for _ in range(n):
      CS = self.cs()
      CC = SimpleNamespace(hudControl=SimpleNamespace(leadVisible=self.lead))
      started = self.sac.update(self.frame, CC, CS)
      if started is not None and self.react:
        self.pending = (self.frame + self.react_frames, started)
      copy_ = self.sac.press_copy(self.frame, CS)
      if copy_ is not None:
        self.copies.append((self.frame, copy_))
      if self.pending is not None and self.frame >= self.pending[0]:
        if self.pending[1] == hs.MAIN:
          self.main_on = not self.main_on
        elif self.main_on:
          self.cruise_on = True
        self.pending = None
      self.frame += 1

  def starts(self):
    return [button for _, button in self.sac.presses]


class TestCars(unittest.TestCase):
  def test_supported_cars(self):
    self.assertTrue(cms.can_main_steer_supported(sorento()))
    self.assertTrue(cms.can_main_steer_supported(sorento(long=True)))  # UNSUPPORTED_LONGITUDINAL: stock longitudinal still
    self.assertFalse(cms.can_main_steer_supported(oplong_can()))  # openpilot longitudinal: as before
    ioniq9 = CarInterface.get_params(str(CAR.HYUNDAI_IONIQ_9), angle_fingerprint(), [], False, False, False)
    self.assertFalse(cms.can_main_steer_supported(ioniq9))  # CAN FD
    toyota = SimpleNamespace(brand="toyota", flags=0, safetyConfigs=[SimpleNamespace(safetyModel="toyota")], pcmCruise=True,
                             openpilotLongitudinalControl=False)
    self.assertFalse(cms.can_main_steer_supported(toyota))
    for platform in CAR:
      if not platform.config.flags & HyundaiFlags.CANFD:
        CP = CarInterface.get_params(str(platform), copy.deepcopy(can_fingerprint()), [], False, False, False)
        self.assertEqual(cms.can_main_steer_supported(CP), CP.pcmCruise and not CP.openpilotLongitudinalControl, platform)

  def test_flags(self):
    for alt, enabled, main, set_ in ((0, False, False, False), (AE.ALWAYS_ON_LATERAL, False, False, False),
                                     (AE.STOCK_AUTO_CRUISE, False, False, False), (MAIN_STEER, True, False, False),
                                     (MAIN_STEER | AE.ALWAYS_ON_LATERAL, True, True, False),
                                     (MAIN_STEER | AE.STOCK_AUTO_CRUISE, True, True, True),
                                     (MAIN_STEER | AE.ALWAYS_ON_LATERAL | AE.STOCK_AUTO_CRUISE, True, True, True)):
      CP = sorento(alt)
      self.assertEqual((cms.can_main_steer_enabled(CP), cms.can_auto_main_enabled(CP), cms.can_auto_set_enabled(CP)),
                       (enabled, main, set_), alt)
    self.assertFalse(cms.can_main_steer_enabled(oplong_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL)))

  def test_lda_button_flag_from_the_fingerprint(self):
    self.assertTrue(sorento(lda=True).flags & HyundaiFlags.HAS_LDA_BUTTON)
    self.assertFalse(sorento(lda=False).flags & HyundaiFlags.HAS_LDA_BUTTON)


class TestClu11Copies(unittest.TestCase):
  def setUp(self):
    self.CP = sorento(MAIN_STEER | AE.STOCK_AUTO_CRUISE)
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.clu11 = {"CF_Clu_CruiseSwState": 0, "CF_Clu_CruiseSwMain": 0, "CF_Clu_SldMainSW": 0, "CF_Clu_ParityBit1": 0,
                  "CF_Clu_VanzDecimal": 0.125, "CF_Clu_Vanz": 31, "CF_Clu_SPEED_UNIT": 0, "CF_Clu_DetentOut": 1,
                  "CF_Clu_RheostatLevel": 12, "CF_Clu_CluInfo": 0, "CF_Clu_AmpInfo": 0, "CF_Clu_AliveCnt1": 9}

  def test_main_and_set_copies(self):
    from opendbc.car.hyundai import hyundaican
    for button, state, main in ((hs.MAIN, Buttons.NONE, 1), (hs.SET, Buttons.SET_DECEL, 0)):
      for frame in (0, 7, 33):
        addr, dat, bus = cms.create_clu11_press(self.packer, frame, self.clu11, button, self.CP)
        self.assertEqual((addr, bus), (0x4F1, 0))  # radar SCC: bus 0, like the RES and CANCEL copies
        # CF_Clu_CruiseSwState 0|3, CF_Clu_CruiseSwMain 3|1, CF_Clu_AliveCnt1 = the frame like the RES and CANCEL copies
        self.assertEqual((dat[0] & 0x7, (dat[0] >> 3) & 1, dat[3] >> 4), (state, main, frame % 16))
        # every other field as the RES copy of the same cluster frame
        _, res, _ = hyundaican.create_clu11(self.packer, frame, self.clu11, Buttons.RES_ACCEL, self.CP)
        self.assertEqual(bytes(dat[1:]), bytes(res[1:]))
        self.assertEqual(dat[0] & 0xF0, res[0] & 0xF0)
    # the cluster frame itself is not changed
    self.assertEqual(self.clu11["CF_Clu_CruiseSwMain"], 0)

  def test_camera_scc_bus(self):
    CP = sorento(MAIN_STEER | AE.STOCK_AUTO_CRUISE)
    CP.flags = int(CP.flags) | int(HyundaiFlags.CAMERA_SCC)
    _, _, bus = cms.create_clu11_press(self.packer, 0, self.clu11, hs.MAIN, CP)
    self.assertEqual(bus, 2)


class TestStandbyMain(unittest.TestCase):
  def test_main_once_after_ignition_in_park(self):
    for alt in (MAIN_STEER | AE.ALWAYS_ON_LATERAL, MAIN_STEER | AE.STOCK_AUTO_CRUISE):
      car = CanCar(alt)
      car.step(200)
      self.assertEqual(car.starts(), [hs.MAIN], alt)
      self.assertTrue(car.main_on)
      # the CAN FD press length: 3 copies 20 ms apart from the start
      self.assertEqual(car.copies, [(0, hs.MAIN), (2, hs.MAIN), (4, hs.MAIN)])

  def test_no_main_when_on_braking_or_moving(self):
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL, main_on=True)
    car.step(200)
    self.assertEqual(car.starts(), [])
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL)
    car.brake = True
    car.step(200)
    self.assertEqual(car.starts(), [])
    car.brake = False
    car.step(1)
    self.assertEqual(car.starts(), [hs.MAIN])  # brake released
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL, v_ego=1.0)
    car.step(200)
    self.assertEqual(car.starts(), [])

  def test_driver_choice_in_this_park_stop(self):
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL)
    car.step(100)
    self.assertTrue(car.main_on)
    # the driver turns the MAIN off in this Park stop: not pressed back
    car.main_button = 1
    car.step(3)
    car.main_button = 0
    car.main_on = False
    car.step(500)
    self.assertEqual(car.starts(), [hs.MAIN])
    # out of Park and back: once again
    car.gear = GearShifter.drive
    car.step(10)
    car.gear = GearShifter.park
    car.step(200)
    self.assertEqual(car.starts(), [hs.MAIN, hs.MAIN])

  def test_once_per_park_stop(self):
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL)
    car.step(100)
    car.main_on = False  # the MAIN went off by itself in this Park stop
    car.step(500)
    self.assertEqual(car.starts(), [hs.MAIN])

  def test_unfollowed_main_limit(self):
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL, react=False)  # the radar never follows our MAIN
    for _ in range(4):
      car.step(300)
      car.gear = GearShifter.drive
      car.step(10)
      car.gear = GearShifter.park
    self.assertEqual(car.starts(), [hs.MAIN])  # KOVA kova_seltosready_1224 4 A: none at 0 km/h after an unfollowed (was [MAIN] * LIMIT)
    self.assertEqual(car.sac.main_unfollowed, 1)  # KOVA kova_seltosready_1224 4 A (was cms.MAIN_UNFOLLOWED_LIMIT)

  def test_setting_turned_off_stops_the_automatic_cruise_standby(self):
    car = CanCar(MAIN_STEER | AE.STOCK_AUTO_CRUISE)
    car.sac.drive_allowed = False
    car.step(200)
    self.assertEqual(car.starts(), [])
    car = CanCar(MAIN_STEER | AE.ALWAYS_ON_LATERAL)  # always-on steering: from the start, not the live automatic cruise
    car.sac.drive_allowed = False
    car.step(200)
    self.assertEqual(car.starts(), [hs.MAIN])


class TestDriveSet(unittest.TestCase):
  def _drive_car(self, alt=MAIN_STEER | AE.STOCK_AUTO_CRUISE, main_on=True, wait=True):
    car = CanCar(alt, main_on=main_on, gear=GearShifter.drive, v_ego=20.0)
    if wait:
      car.step(WAIT)
    return car

  def _press_gas(self, car, frames=5):
    car.gas = True
    car.step(frames)

  def test_set_after_the_20_s_at_the_accelerator(self):
    car = self._drive_car(wait=False)
    car.step(WAIT - 30)
    self._press_gas(car, 20)
    car.gas = False
    car.step(5)
    self.assertEqual(car.starts(), [])  # the first 20 s in Drive
    car.step(100)
    self._press_gas(car)
    self.assertEqual(car.starts(), [])  # KOVA kova_seltosready_1224 2 B: no SET on CAN (was [hs.SET])
    car.step(50)
    self.assertFalse(car.cruise_on)  # KOVA kova_seltosready_1224 2 B (was assertTrue)

  def test_set_at_the_release(self):
    car = self._drive_car(wait=False)
    car.gas = True
    car.step(WAIT + 50)  # held over the end of the wait
    self.assertEqual(car.starts(), [])
    car.gas = False
    car.step(5)
    self.assertEqual(car.starts(), [])  # KOVA kova_seltosready_1224 2 B: no SET on CAN (was [hs.SET])

  def test_main_first_when_off(self):
    car = self._drive_car(main_on=False)
    self._press_gas(car, 200)
    self.assertEqual(car.starts(), [hs.MAIN])  # KOVA kova_seltosready_1224 2 B: the MAIN as before, no SET (was [hs.MAIN, hs.SET])
    self.assertTrue(car.main_on and not car.cruise_on)  # KOVA kova_seltosready_1224 2 B (was main_on and cruise_on)

  def test_conditions(self):
    for name, change in (("slow", lambda c: setattr(c, "v_ego", 2.0)), ("angle", lambda c: setattr(c, "angle", 75.0)),
                         ("blinker", lambda c: setattr(c, "blinker", True)), ("brake", lambda c: setattr(c, "brake", True))):
      car = self._drive_car()
      change(car)
      self._press_gas(car, 100)
      self.assertEqual(car.starts(), [], name)
    car = self._drive_car()
    car.v_ego = 2.0
    car.lead = True  # a lead below 10 km/h
    self._press_gas(car)
    self.assertEqual(car.starts(), [])  # KOVA kova_seltosready_1224 2 B: no SET on CAN (was [hs.SET])

  def test_driver_cancel_locks_until_set(self):
    car = self._drive_car()
    car.button = Buttons.CANCEL
    car.step(3)
    car.button = 0
    car.step(150)
    self._press_gas(car, 100)
    self.assertEqual(car.starts(), [])
    car.gas = False
    car.button = Buttons.SET_DECEL
    car.step(3)
    car.button = 0
    car.step(150)
    self._press_gas(car)
    self.assertEqual(car.starts(), [])  # KOVA kova_seltosready_1224 2 B: no SET on CAN (was [hs.SET])

  def test_no_drive_press_without_the_automatic_cruise(self):
    car = self._drive_car(alt=MAIN_STEER | AE.ALWAYS_ON_LATERAL, main_on=False)
    self._press_gas(car, 300)
    self.assertEqual(car.starts(), [])
    car = self._drive_car()
    car.sac.drive_allowed = False
    self._press_gas(car, 300)
    self.assertEqual(car.starts(), [])


class TestCarController(unittest.TestCase):
  def _run(self, CP, frames, gear=GearShifter.park, v_ego=0.0, main_on=False):
    """The CAN path of the car controller (create_can_msgs) frame by frame, the flags read as at the first frame of update()."""
    from opendbc.car.hyundai.carcontroller import CarController
    controller = CarController(DBC[CP.carFingerprint], CP)
    controller.can_main_steer = cms.can_main_steer_enabled(CP)  # update() first frame (test_first_frame_reads_the_flag)
    clu11 = {"CF_Clu_CruiseSwState": 0, "CF_Clu_CruiseSwMain": 0, "CF_Clu_SldMainSW": 0, "CF_Clu_ParityBit1": 0,
             "CF_Clu_VanzDecimal": 0, "CF_Clu_Vanz": 0, "CF_Clu_SPEED_UNIT": 0, "CF_Clu_DetentOut": 0, "CF_Clu_RheostatLevel": 0,
             "CF_Clu_CluInfo": 0, "CF_Clu_AmpInfo": 0, "CF_Clu_AliveCnt1": 0}
    lkas11 = {name: 0 for name in ("CF_Lkas_LdwsActivemode", "CF_Lkas_LdwsSysState", "CF_Lkas_SysWarning", "CF_Lkas_LdwsLHWarning",
                                    "CF_Lkas_LdwsRHWarning", "CF_Lkas_HbaLamp", "CF_Lkas_FcwBasReq", "CF_Lkas_HbaSysState",
                                    "CF_Lkas_FcwOpt", "CF_Lkas_HbaOpt", "CF_Lkas_FcwSysState", "CF_Lkas_FcwCollisionWarning",
                                    "CF_Lkas_FusionState", "CF_Lkas_FcwOpt_USM", "CF_Lkas_LdwsOpt_USM")}
    CS = SimpleNamespace(
      out=SimpleNamespace(gearShifter=gear, gasPressed=False, brakePressed=False, brakeHoldActive=False, parkingBrake=False,
                          canValid=True, cruiseState=SimpleNamespace(enabled=False, available=main_on), vEgo=v_ego,
                          steeringAngleDeg=0.0, leftBlinker=False, rightBlinker=False),
      clu11=clu11, lkas11=lkas11, cruise_buttons=[0], main_buttons=[0], lda_button=0)
    hud = SimpleNamespace(leftLaneVisible=False, rightLaneVisible=False, leftLaneDepart=False, rightLaneDepart=False,
                          visualAlert=structs.CarControl.HUDControl.VisualAlert.none, leadVisible=False)
    CC = SimpleNamespace(enabled=False, latActive=False, hudControl=hud, cruiseControl=SimpleNamespace(cancel=False, resume=False))
    sent = []
    for frame in range(frames):
      controller.frame = frame
      for addr, dat, bus in controller.create_can_msgs(False, 0, False, 0, 0.0, False, hud, None, CS, CC):
        sent.append((frame, addr, bytes(dat), bus))
    return controller, sent

  def test_first_frame_reads_the_flag(self):
    import inspect
    from opendbc.car.hyundai.carcontroller import CarController
    src = inspect.getsource(CarController.update)
    self.assertIn("self.can_main_steer = can_main_steer_enabled(self.CP)  # KOVA kova_canmain_1209", src)

  def test_standby_main_copies_only_with_the_flags(self):
    _, sent = self._run(sorento(MAIN_STEER | AE.ALWAYS_ON_LATERAL), 20)
    clu11 = [(frame, dat[0], bus) for frame, addr, dat, bus in sent if addr == 0x4F1]
    self.assertEqual([frame for frame, _, _ in clu11], [0, 2, 4])
    self.assertTrue(all(byte & 0x08 and not byte & 0x07 and bus == 0 for _, byte, bus in clu11))  # MAIN bit, no cruise button
    for alt in (0, AE.ALWAYS_ON_LATERAL, AE.ALWAYS_ON_LATERAL | AE.STOCK_AUTO_CRUISE, MAIN_STEER):
      controller, sent = self._run(sorento(alt), 20)
      self.assertEqual([s for s in sent if s[1] == 0x4F1], [], alt)
      self.assertIsNone(controller.can_auto_cruise)
    # openpilot longitudinal CAN: the button section is not run at all and the flag is not taken (test_flags)
    self.assertFalse(cms.can_auto_main_enabled(oplong_can(MAIN_STEER | AE.ALWAYS_ON_LATERAL)))

  def test_cluster_hud_follows_comma_steering_with_the_flag(self):
    for alt, expected in ((MAIN_STEER, True), (0, False), (MAIN_STEER | AE.ALWAYS_ON_LATERAL, True), (AE.ALWAYS_ON_LATERAL, True)):
      controller, _ = self._run(sorento(alt), 1, gear=GearShifter.drive, v_ego=20.0, main_on=True)
      controller.always_on_lateral = bool(alt & AE.ALWAYS_ON_LATERAL)  # update() first frame
      CC = SimpleNamespace(enabled=False, latActive=True)
      self.assertEqual(controller.lateral_hud_enabled(CC), expected, alt)
      self.assertFalse(controller.lateral_hud_enabled(SimpleNamespace(enabled=False, latActive=False)), alt)

  def test_canfd_unchanged_by_the_flag(self):
    from opendbc.car.hyundai.tests import test_stock_auto_cruise as sac_tests
    for base in (AE.STOCK_AUTO_CRUISE, AE.STOCK_AUTO_CRUISE | AE.ALWAYS_ON_LATERAL):
      ca, sent_a = sac_tests.TestStockAutoCruiseCarController()._drive(base)
      cb, sent_b = sac_tests.TestStockAutoCruiseCarController()._drive(base | MAIN_STEER)
      self.assertEqual(sent_a, sent_b, base)
      self.assertTrue(sent_a)
      self.assertFalse(cms.can_main_steer_enabled(cb.CP))
      self.assertIsNone(cb.can_auto_cruise)
      CC = SimpleNamespace(kovaAlwaysOnLateralEngaged=False, enabled=False, latActive=True)
      cb.can_main_steer = cms.can_main_steer_enabled(cb.CP)
      self.assertEqual(ca.always_on_lateral_now(CC), cb.always_on_lateral_now(CC), base)
      self.assertEqual(ca.lateral_hud_enabled(CC), cb.lateral_hud_enabled(CC), base)


if __name__ == "__main__":
  unittest.main()
