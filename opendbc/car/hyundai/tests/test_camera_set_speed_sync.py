"""KOVA camera set speed sync (kova_camsync_1129): RES (+) / SET (-) presses towards the camera step its own cruise set speed
(camera SCC_CONTROL VSetDis) to the openpilot set speed, like carrot-wip befd9965 CameraSetSpeedSync."""
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC
from opendbc.car.hyundai.tests.test_stock_hda_sync import ioniq9_cp

GearShifter = structs.CarState.GearShifter
NS_PER_FRAME = 10_000_000
GAP = int(round(hs.SPEED_PRESS_GAP_S / hs.DT_CTRL))


class SpeedCamera:
  """Engaged camera cruise (MAIN on, ACCMode 1, LFA on). A + while the car is faster than VSetDis sets VSetDis to the
  current speed (rlog 000007b1: 30 -> 55 at 55 km/h), otherwise a press steps by `step` (000007b1 driver -: 55 -> 54);
  the camera reacts `delay` frames after the press (0.2 s in 000007b1)."""
  def __init__(self, vset, step=1, delay=20, reacts=True, acc_mode=1):
    self.vset = vset
    self.step_size = step
    self.delay = delay
    self.reacts = reacts
    self.acc_mode = acc_mode
    self.pending = []

  def press(self, frame, button, v_kph):
    if self.reacts and button in hs.SPEED_BUTTONS:
      self.pending.append((frame + self.delay, button, v_kph))

  def step(self, frame):
    for item in [p for p in self.pending if p[0] <= frame]:
      _, button, v_kph = item
      if button == hs.SPEED_UP:
        self.vset = round(v_kph) if round(v_kph) > self.vset else self.vset + self.step_size
      else:
        self.vset -= self.step_size
      self.pending.remove(item)


class SpeedDrive:
  def __init__(self, ours_kph, camera, v_kph, metric=True):
    self.sync = hs.StockHdaSync(None, False)
    self.camera = camera
    self.frame = 0
    self.ours = ours_kph  # openpilot set speed in the cluster unit
    self.v = v_kph        # car (cluster) speed in the cluster unit
    self.metric = metric
    self.enabled = True
    self.override = False
    self.gas = False
    self.brake = False
    self.gear = GearShifter.drive
    self.main = True
    self.driver = None  # (start, end, cruise button)
    self.presses = []
    self.copies = []

  def unit(self):
    return 1 / 3.6 if self.metric else 0.44704

  def cs(self):
    pressed = self.driver is not None and self.driver[0] <= self.frame < self.driver[1]
    return SimpleNamespace(
      cruise_buttons=[self.driver[2] if pressed else 0], main_buttons=[0], lda_button=0, is_metric=self.metric,
      cruise_info={"MainMode_ACC": int(self.main), "ACCMode": self.camera.acc_mode, "VSetDis": self.camera.vset},
      ccnc_161={"LFA_ICON": 1}, ccnc_161_nanos=self.frame * NS_PER_FRAME,
      out=SimpleNamespace(standstill=False, gearShifter=self.gear, brakePressed=self.brake, steeringPressed=False,
                          gasPressed=self.gas, vEgo=self.v * self.unit(), vEgoCluster=self.v * self.unit(),
                          cruiseState=SimpleNamespace(available=True)))

  def run(self, seconds):
    for _ in range(int(round(seconds * 100))):
      self.frame += 1
      self.camera.step(self.frame)
      CC = SimpleNamespace(enabled=self.enabled, latActive=self.enabled,
                           hudControl=SimpleNamespace(setSpeed=self.ours * self.unit(), lateralOff=False),
                           cruiseControl=SimpleNamespace(override=self.override))
      cs = self.cs()
      button = self.sync.update(self.frame, CC, cs, self.frame * NS_PER_FRAME)
      if button is not None:
        self.presses.append((self.frame, button))
        self.camera.press(self.frame, button, self.v)
      copy = self.sync.press_copy(self.frame, cs)
      if copy is not None:
        self.copies.append((self.frame, copy))
    return self

  def names(self):
    return [b for _, b in self.presses]


class TestCameraSetSpeedSync(unittest.TestCase):
  def assert_gaps(self, drive):
    frames = [f for f, _ in drive.presses]
    for a, b in zip(frames, frames[1:], strict=False):
      self.assertGreaterEqual(b - a, GAP)

  def test_one_jump_press_when_at_our_speed(self):
    # 000007b1: openpilot 78, camera 53, the car at 78 km/h: one + sets the camera to 78
    d = SpeedDrive(78, SpeedCamera(53), 78).run(10)
    self.assertEqual(d.names(), [hs.SPEED_UP])
    self.assertEqual(d.camera.vset, 78)
    # waits TARGET_STABLE_S before the first press
    self.assertEqual(d.presses[0][0], int(hs.TARGET_STABLE_S * 100) + 1)

  def test_steps_up_after_the_jump(self):
    d = SpeedDrive(78, SpeedCamera(53), 70).run(30)
    self.assertEqual(d.camera.vset, 78)
    self.assertEqual(d.names(), [hs.SPEED_UP] * 9)  # jump to 70, then 71 .. 78
    self.assert_gaps(d)
    d.run(30)
    self.assertEqual(len(d.presses), 9)

  def test_steps_down(self):
    d = SpeedDrive(60, SpeedCamera(70), 55).run(30)
    self.assertEqual(d.camera.vset, 60)
    self.assertEqual(d.names(), [hs.SPEED_DOWN] * 10)
    self.assert_gaps(d)

  def test_jump_guard(self):
    # + only when the jump to the current speed cannot pass our speed, - only when no jump can happen
    self.assertEqual(SpeedDrive(78, SpeedCamera(53), 85).run(20).presses, [])
    self.assertEqual(SpeedDrive(60, SpeedCamera(70), 75).run(20).presses, [])
    d = SpeedDrive(60, SpeedCamera(70), 75).run(5)
    d.v = 70
    d.run(5)
    self.assertEqual(d.camera.vset, 69)  # one -, then the car (70) is faster than the camera (69): wait
    d.v = 58
    d.run(20)
    self.assertEqual(d.camera.vset, 60)
    self.assertEqual(set(d.names()), {hs.SPEED_DOWN})

  def test_gates(self):
    cases = {
      "not engaged": lambda d: setattr(d, "enabled", False),
      "override": lambda d: setattr(d, "override", True),
      "gas": lambda d: setattr(d, "gas", True),
      "brake": lambda d: setattr(d, "brake", True),
      "park": lambda d: setattr(d, "gear", GearShifter.park),
      "reverse": lambda d: setattr(d, "gear", GearShifter.reverse),
      "neutral": lambda d: setattr(d, "gear", GearShifter.neutral),
      "camera override": lambda d: setattr(d.camera, "acc_mode", 2),
      "camera standby": lambda d: setattr(d.camera, "acc_mode", 4),
      "camera off": lambda d: setattr(d.camera, "acc_mode", 0),
      "slow": lambda d: setattr(d, "v", 10.7),  # under 3 m/s
      "camera no set speed 255": lambda d: setattr(d.camera, "vset", 255),
      "camera no set speed 0": lambda d: setattr(d.camera, "vset", 0),
      "openpilot unset": lambda d: setattr(d, "ours", 255),
      "below range": lambda d: setattr(d, "ours", 29),
      "above range": lambda d: setattr(d, "ours", 181),
    }
    for name, gate in cases.items():
      d = SpeedDrive(78, SpeedCamera(53), 60)
      gate(d)
      d.run(20)
      self.assertFalse(any(b in hs.SPEED_BUTTONS for b in d.names()), name)
      self.assertFalse(any(b in hs.SPEED_BUTTONS for _, b in d.copies), name)
      self.assertEqual(d.camera.vset, 255 if "255" in name else 0 if "set speed 0" in name else 53, name)

  def test_camera_main_off_presses_main_not_speed(self):
    d = SpeedDrive(78, SpeedCamera(53), 60)
    d.main = False
    d.run(5)
    self.assertEqual(d.names()[0], hs.MAIN)  # this camera never turns MAIN on: MAIN tries only, no speed press
    self.assertFalse(any(b in hs.SPEED_BUTTONS for b in d.names()))

  def test_driver_button_holds_off(self):
    d = SpeedDrive(78, SpeedCamera(53), 70).run(0.4)
    # the driver presses + (it reaches the camera on its own): no sync press while pressed and DRIVER_HOLDOFF_S after
    d.driver = (d.frame + 1, d.frame + 15, 1)
    d.run(0.15 + hs.DRIVER_HOLDOFF_S)
    self.assertEqual(d.presses, [])
    d.run(0.6)
    self.assertEqual(d.names(), [hs.SPEED_UP])
    # the driver frames 41..54, DRIVER_HOLDOFF_S after the last one, then TARGET_STABLE_S of mismatch
    self.assertEqual(d.presses[0][0], 54 + int(hs.DRIVER_HOLDOFF_S * 100) + int(hs.TARGET_STABLE_S * 100))

  def test_driver_press_cancels_copies(self):
    d = SpeedDrive(78, SpeedCamera(53), 78).run(0.51)
    self.assertEqual(d.names(), [hs.SPEED_UP])
    d.driver = (d.frame + 1, d.frame + 20, 2)
    d.run(0.2)
    self.assertEqual(len(d.copies), 1)

  def test_press_copies_like_a_driver_press(self):
    d = SpeedDrive(60, SpeedCamera(70), 55).run(1)
    start = d.presses[0][0]
    # kova_hdasync_1201: the button every frame for the press time, panda puts it into the driver frames (20 ms apart)
    n = hs.PRESS_COPIES * hs.PRESS_INTERVAL_FRAMES
    copies = [c for c in d.copies if c[1] != hs.IDLE]  # then RELEASE_FRAMES idle frames
    self.assertEqual(copies[:n], [(start + k, hs.SPEED_DOWN) for k in range(n)])
    self.assertEqual([c for c in d.copies if c[1] == hs.IDLE][:hs.RELEASE_FRAMES], [(start + n + k, hs.IDLE) for k in range(hs.RELEASE_FRAMES)])
    # kova_camhda_1129 step 2: the next press may follow SPEED_PRESS_GAP_S later (0.35 s), within this second
    self.assertGreaterEqual(copies[n][0] - start, GAP)
    CP = ioniq9_cp()
    can = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    for button, value in ((hs.SPEED_UP, 1), (hs.SPEED_DOWN, 2)):
      addr, dat, bus = hs.create_stock_hda_button(packer, can, 3, button)
      self.assertEqual((addr, bus), (0x1CF, can.CAM))
      self.assertEqual(dat[2], value)  # CRUISE_BUTTONS only: no MAIN, LFA, paddles
      self.assertEqual(dat[1] >> 4, 3)  # counter
      self.assertEqual((dat[1] & 0x0F, dat[3], bytes(dat[4:8])), (0, 0x20, bytes(4)))  # only SET_ME_1

  def test_camera_ignores_presses(self):
    d = SpeedDrive(78, SpeedCamera(53, reacts=False), 70).run(60)
    self.assertEqual(d.names(), [hs.SPEED_UP] * hs.SPEED_MAX_IGNORED)
    # a new openpilot set speed starts again
    d.ours = 80
    d.run(10)
    self.assertEqual(d.names(), [hs.SPEED_UP] * (2 * hs.SPEED_MAX_IGNORED))

  def test_overshoot_stops_without_toggling(self):
    # a camera stepping by 5 passes 78 (75 -> 80): no - press back, no more presses for this target
    d = SpeedDrive(78, SpeedCamera(53, step=5), 70).run(60)
    self.assertEqual(d.names(), [hs.SPEED_UP] * 3)  # 70, 75, 80
    self.assertEqual(d.camera.vset, 80)
    d.ours = 70
    d.run(30)
    self.assertEqual(d.names()[3:], [hs.SPEED_DOWN] * 2)  # 75, 70
    self.assertEqual(d.camera.vset, 70)

  def test_slow_camera_does_not_double_press(self):
    # a camera reacting 0.9 s late still sees one press per step (presses SPEED_PRESS_GAP_S apart)
    d = SpeedDrive(60, SpeedCamera(65, delay=90), 55).run(30)
    self.assertEqual(d.camera.vset, 60)
    self.assertEqual(d.names(), [hs.SPEED_DOWN] * 5)

  def test_mph(self):
    d = SpeedDrive(50, SpeedCamera(40), 45, metric=False).run(30)
    self.assertEqual(d.camera.vset, 50)
    self.assertEqual(d.names(), [hs.SPEED_UP] * 6)  # 45, 46 .. 50

  def test_following_target_changes(self):
    d = SpeedDrive(78, SpeedCamera(78), 78).run(5)
    self.assertEqual(d.presses, [])
    d.ours = 80  # driver + on our side only (e.g. an accelerator raise): camera follows
    d.v = 80
    d.run(5)
    self.assertEqual(d.camera.vset, 80)
    d.ours = 79
    d.run(5)
    self.assertEqual(d.camera.vset, 79)
    self.assertEqual(d.names(), [hs.SPEED_UP, hs.SPEED_DOWN])


if __name__ == "__main__":
  unittest.main()
