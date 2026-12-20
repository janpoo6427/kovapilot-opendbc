"""KOVA automatic cruise with stock longitudinal: SET (MAIN first when off) press copies towards the camera."""
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.hyundai import stock_auto_cruise as sac
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, DBC, Buttons
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter


def ioniq9_cp(long=False, alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE):
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), [], long, False, False)
  CP.alternativeExperience = alt_exp
  return CP


class Car:
  """CarState and CarControl stand-ins: camera MAIN follows a MAIN press, the cruise a SET press, after a delay."""
  def __init__(self, main_on=True, v_ego=20.0, react_frames=10):
    self.main_on = main_on
    self.cruise_on = False
    self.v_ego = v_ego
    self.gas = False
    self.brake = False
    self.gear = GearShifter.drive
    self.lead = False
    self.angle = 0.0
    self.blinker = False
    self.hold = False
    self.button = 0
    self.main_button = 0
    self.lda_button = 0
    self.react_frames = react_frames
    self.react = None
    self.sac = sac.StockAutoCruise()
    self.copies = []
    self.frame = 0
    self.camera_reacts = True
    self.lfa_on = False
    # KOVA kova_drive20s_1207: the car has stood in Drive for the 20 s wait before frame 0 (janpoo 12/07 19:33 1 = A)
    for frame in range(-sac._frames(sac.DRIVE_START_WAIT_S), 0):
      self.sac.update(frame, SimpleNamespace(hudControl=SimpleNamespace(leadVisible=self.lead)), self.cs())

  def cs(self):
    return SimpleNamespace(
      out=SimpleNamespace(gasPressed=self.gas, brakePressed=self.brake, brakeHoldActive=self.hold, parkingBrake=False,
                          canValid=True, cruiseState=SimpleNamespace(enabled=self.cruise_on), gearShifter=self.gear,
                          vEgo=self.v_ego, steeringAngleDeg=self.angle, leftBlinker=self.blinker, rightBlinker=False),
      cruise_info={"MainMode_ACC": int(self.main_on)}, cruise_buttons=[self.button], main_buttons=[self.main_button],
      lda_button=self.lda_button, ccnc_161={"LFA_ICON": int(self.lfa_on)})

  def step(self, n=1):
    for _ in range(n):
      CS = self.cs()
      CC = SimpleNamespace(hudControl=SimpleNamespace(leadVisible=self.lead))
      started = self.sac.update(self.frame, CC, CS)
      if started is not None and self.camera_reacts:
        self.react = (self.frame + self.react_frames, started)
      copy = self.sac.press_copy(self.frame, CS)
      if copy is not None:
        self.copies.append((self.frame, copy))
      if self.react is not None and self.frame >= self.react[0]:
        if self.react[1] == hs.MAIN:
          self.main_on = not self.main_on
        elif self.react[1] == hs.LFA:
          self.lfa_on = not self.lfa_on
        elif self.main_on:
          self.cruise_on = True
        self.react = None
      self.frame += 1

  def starts(self):
    return [button for _, button in self.sac.presses]


class TestStockAutoCruiseGate(unittest.TestCase):
  def test_enabled_only_with_flag_and_stock_long(self):
    self.assertTrue(sac.stock_auto_cruise_enabled(ioniq9_cp()))
    self.assertFalse(sac.stock_auto_cruise_enabled(ioniq9_cp(alt_exp=0)))
    self.assertFalse(sac.stock_auto_cruise_enabled(ioniq9_cp(alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)))
    self.assertFalse(sac.stock_auto_cruise_enabled(ioniq9_cp(long=True)))

  def test_set_message(self):
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.hyundai.hyundaicanfd import CanBus
    CP = ioniq9_cp()
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    addr, dat, bus = hs.create_stock_hda_button(packer, CAN, 3, hs.SET)
    self.assertEqual((addr, bus), (0x1CF, CAN.CAM))
    self.assertEqual(dat[2], Buttons.SET_DECEL)
    self.assertEqual(dat[3], 0x20)
    self.assertEqual(bytes(dat[4:8]), bytes(4))
    self.assertEqual(dat[1] >> 4, 3)


class TestStockAutoCruise(unittest.TestCase):
  def test_accelerator_press_sets(self):
    car = Car()
    car.step(10)
    car.gas = True
    car.step(30)
    self.assertEqual(car.starts(), [hs.SET])
    self.assertEqual(car.copies, [(10, hs.SET), (12, hs.SET), (14, hs.SET)])  # like a driver press
    self.assertTrue(car.cruise_on)

  def test_main_first_when_off(self):
    car = Car(main_on=False)
    car.gas = True
    car.step(300)
    self.assertEqual(car.sac.presses, [(0, hs.MAIN), (int(round(sac.PRESS_GAP_S * 100)), hs.SET)])
    self.assertTrue(car.cruise_on)

  def test_main_ignored_ends_the_start(self):
    car = Car(main_on=False)
    car.camera_reacts = False
    car.gas = True
    car.step(500)
    self.assertEqual(car.starts(), [hs.MAIN])  # one MAIN per start, never a second one (would toggle it back)

  def test_waits_for_speed_or_lead_while_pressed(self):
    car = Car(v_ego=0.0)
    car.gas = True
    car.step(100)
    self.assertEqual(car.starts(), [])
    car.v_ego = 11.0 / 3.6
    car.step(5)
    # KOVA kova_lowspeedlead_1220 (janpoo 12/20 17:26:50 '승인'): 11 km/h without a lead is below the setting 25 (was above 10: SET);
    # the same meaning at 26 km/h and with the setting 10: opendbc/car/tests/test_kova_lowspeedlead_1220.py
    # test_waits_for_speed_or_lead_while_pressed_default_25
    self.assertEqual(car.starts(), [])
    car = Car(v_ego=0.0)
    car.lead = True
    car.gas = True
    car.step(5)
    self.assertEqual(car.starts(), [hs.SET])  # standing behind a lead, like carrot

  def test_release_sets_like_carrot(self):
    car = Car(v_ego=0.0)
    car.gas = True
    car.step(100)
    car.v_ego = 30.0 / 3.6
    car.gas = False  # carrot: Cruise on (gas pressed) at the release
    car.step(5)
    self.assertEqual(car.sac.presses, [(100, hs.SET)])
    # too long after the release nothing more
    car = Car(v_ego=0.0)
    car.gas = True
    car.step(10)
    car.gas = False
    car.step(int(sac.GAS_RELEASE_S * 100) + 2)
    car.v_ego = 30.0 / 3.6
    car.step(50)
    self.assertEqual(car.starts(), [])

  def test_again_after_brake(self):
    car = Car()
    car.gas = True
    car.step(30)
    car.gas = False
    car.step(20)
    self.assertTrue(car.cruise_on)
    car.brake = True
    car.cruise_on = False  # the brake ends the stock cruise
    car.step(20)
    car.brake = False
    car.step(20)
    self.assertEqual(car.starts(), [hs.SET])  # releasing the brake alone does not start
    car.gas = True
    car.step(30)
    self.assertEqual(car.starts(), [hs.SET, hs.SET])
    self.assertTrue(car.cruise_on)

  def test_one_set_per_start(self):
    car = Car()
    car.camera_reacts = False
    car.gas = True
    car.step(400)
    self.assertEqual(car.starts(), [hs.SET])
    car.gas = False
    car.step(5)
    self.assertEqual(car.starts(), [hs.SET, hs.SET])  # the release is a new start, carrot
    car.step(400)
    self.assertEqual(car.starts(), [hs.SET, hs.SET])

  def test_blocked(self):
    def run(**changes):
      car = Car()
      for key, value in changes.items():
        setattr(car, key, value)
      car.gas = True
      car.step(300)
      return car.starts()
    for gear in (GearShifter.reverse, GearShifter.neutral):
      self.assertEqual(run(gear=gear), [], gear)
    self.assertNotIn(hs.SET, run(gear=GearShifter.park))  # Park: only the standby
    self.assertEqual(run(brake=True), [])
    self.assertEqual(run(hold=True), [])
    self.assertEqual(run(cruise_on=True), [])
    self.assertEqual(run(blinker=True), [])
    self.assertEqual(run(angle=sac.MAX_STEERING_ANGLE_DEG), [])
    car = Car()
    car.sac.allowed = False  # the setting turned off
    car.gas = True
    car.step(300)
    self.assertEqual(car.starts(), [])

  def test_driver_cancel_locks_until_set_res_or_park(self):
    car = Car()
    car.button = Buttons.CANCEL
    car.step(3)
    car.button = 0
    car.step(200)
    car.gas = True
    car.step(200)
    self.assertEqual(car.starts(), [])
    car.gas = False
    car.button = Buttons.RES_ACCEL
    car.step(3)
    car.button = 0
    car.cruise_on = False
    car.step(200)
    car.gas = True
    car.step(30)
    self.assertEqual(car.starts(), [hs.SET])
    # MAIN turned off by the driver locks too, Park unlocks
    car = Car()
    car.main_button = 1
    car.step(3)
    car.main_button = 0
    car.main_on = False
    car.step(200)
    car.gas = True
    car.step(200)
    self.assertEqual(car.starts(), [])
    car.gas = False
    car.gear = GearShifter.park
    car.step(5)
    car.gear = GearShifter.drive
    car.step(5)
    car.step(sac._frames(sac.DRIVE_START_WAIT_S))  # KOVA: the 20 s wait in Drive (janpoo 12/07 19:33 1 = A)
    car.gas = True
    car.step(10)
    self.assertEqual(car.starts(), [hs.MAIN])

  def test_driver_main_off_and_on_unlocks(self):
    # rlog 7a4: after a brake the driver turned MAIN off and on again, which engaged; the next brake start is automatic
    car = Car()
    car.main_button = 1
    car.step(3)
    car.main_button = 0
    car.main_on = False
    car.step(100)
    car.main_button = 1
    car.step(3)
    car.main_button = 0
    car.main_on = True
    car.cruise_on = True  # MAIN engaged at once
    car.step(100)
    car.brake = True
    car.cruise_on = False
    car.step(20)
    car.brake = False
    car.gas = True
    car.step(30)
    self.assertEqual(car.starts(), [hs.SET])

  def test_driver_button_holdoff(self):
    car = Car()
    car.button = Buttons.GAP_DIST
    car.step(3)
    car.button = 0
    car.gas = True
    car.step(int(sac.DRIVER_HOLDOFF_S * 100) - 5)
    self.assertEqual(car.starts(), [])
    car.step(10)
    self.assertEqual(car.starts(), [hs.SET])

  def test_driver_press_cancels_copies(self):
    car = Car()
    car.gas = True
    car.step(1)
    car.button = Buttons.SET_DECEL  # the driver presses during our press
    car.step(5)
    self.assertEqual(car.copies, [(0, hs.SET)])


class TestStockAutoCruiseStandby(unittest.TestCase):
  # janpoo 11/29 (a): MAIN and LFA standby in Park after ignition, then SET at the start in Drive
  def _parked(self, **kw):
    car = Car(main_on=False, v_ego=0.0, **kw)
    car.gear = GearShifter.park
    return car

  def test_standby_main_then_lfa_once(self):
    car = self._parked()
    car.step(400)
    gap = int(round(sac.PRESS_GAP_S * 100))
    self.assertEqual(car.sac.presses, [(0, hs.MAIN), (gap, hs.LFA)])
    self.assertTrue(car.main_on and car.lfa_on)
    car.gear = GearShifter.drive
    car.v_ego = 20.0
    car.step(sac._frames(sac.DRIVE_START_WAIT_S))  # KOVA: the 20 s wait in Drive (janpoo 12/07 19:33 1 = A)
    car.gas = True
    car.step(30)
    self.assertEqual(car.starts(), [hs.MAIN, hs.LFA, hs.SET])  # in Drive only SET

  def test_standby_not_against_the_camera_or_driver(self):
    car = self._parked()
    car.main_on = True
    car.lfa_on = True
    car.step(400)
    self.assertEqual(car.starts(), [])  # already on: nothing (never toggles them off)
    car = self._parked()
    car.camera_reacts = False
    car.step(400)
    self.assertEqual(car.starts(), [hs.MAIN, hs.LFA])  # once each per Park stop, also when the camera ignores it
    car = self._parked()
    car.main_button = 1  # the driver presses MAIN in Park: his choice
    car.step(3)
    car.main_button = 0
    car.lda_button = 1
    car.step(3)
    car.lda_button = 0
    car.step(400)
    self.assertEqual(car.starts(), [])

  def test_standby_again_at_the_next_park_stop(self):
    car = self._parked()
    car.camera_reacts = False
    car.step(300)
    car.gear = GearShifter.drive
    car.step(5)
    car.gear = GearShifter.park
    car.step(300)
    self.assertEqual(car.starts(), [hs.MAIN, hs.LFA, hs.MAIN, hs.LFA])

  def test_standby_waits_for_brake_release_and_setting(self):
    car = self._parked()
    car.brake = True
    car.step(200)
    self.assertEqual(car.starts(), [])
    car.brake = False
    car.step(5)
    self.assertEqual(car.starts(), [hs.MAIN])
    car = self._parked()
    car.sac.allowed = False
    car.step(300)
    self.assertEqual(car.starts(), [])

  def test_option_b_no_standby(self):
    car = self._parked()
    car.sac.standby = False
    car.step(300)
    self.assertEqual(car.starts(), [])


class TestStockAutoCruiseCarController(unittest.TestCase):
  def _drive(self, alt_exp, frames=60, allowed=True, long=False):
    from opendbc.car.hyundai.carcontroller import CarController
    from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                                 long, False, False)
    controller = CarController(DBC[CP.carFingerprint], CP)
    CP.alternativeExperience = alt_exp  # card sets the flags after the controller exists
    controller.stock_auto_cruise_allowed = allowed
    CS = SimpleNamespace(
      out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, standstill=False, gearShifter=GearShifter.drive,
                          gasPressed=False, brakePressed=False, brakeHoldActive=False, parkingBrake=False, canValid=True,
                          cruiseState=SimpleNamespace(enabled=False, available=True), vEgo=20.0, leftBlinker=False,
                          rightBlinker=False),
      lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
      cruise_info={"COUNTER": 0x20, "MainMode_ACC": 1}, ccnc_161={"LFA_ICON": 0}, ccnc_161_nanos=5_000_000_000,
      cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6)
    hud_control = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0, leadVisible=False, navigationActive=False,
                                  leftLaneLineSeen=False, rightLaneLineSeen=False, leftLaneChangeAvailable=False,
                                  rightLaneChangeAvailable=False)
    CC = SimpleNamespace(enabled=False, latActive=False, cruiseControl=SimpleNamespace(override=False), hudControl=hud_control)
    sent = []
    wait = sac._frames(sac.DRIVE_START_WAIT_S)  # KOVA: the 20 s wait in Drive first (janpoo 12/07 19:33 1 = A); frames counted after it
    for frame in range(wait + frames):
      controller.frame = frame
      CS.out.gasPressed = frame - wait >= 20
      for address, dat, bus in controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC, CS.ccnc_161_nanos):
        if address == 0x1CF:
          sent.append((frame - wait, bus, bytes(dat)))
    return controller, sent

  def test_carcontroller_sets_only_with_flag(self):
    controller, sent = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)
    self.assertEqual([(frame, dat[2], dat[1] >> 4) for frame, _, dat in sent], [(20, 2, 7), (22, 2, 7), (24, 2, 7)])
    self.assertEqual({bus for _, bus, _ in sent}, {controller.CAN.CAM})
    for alt_exp in (ALTERNATIVE_EXPERIENCE.DEFAULT, ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL):
      _, sent = self._drive(alt_exp)
      self.assertEqual(sent, [], alt_exp)
    _, sent = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE, allowed=False)
    self.assertEqual(sent, [])
    controller, sent = self._drive(ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE, long=True)
    self.assertIsNone(controller.stock_auto_cruise)
    self.assertEqual(sent, [])


if __name__ == "__main__":
  unittest.main()
