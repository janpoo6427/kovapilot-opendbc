"""KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): the camera cruise restart of the
stock HDA sync (stock_hda_sync.py RESTART) with ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO: while openpilot steers with its cruise
engaged and the camera cruise engaged in HDA but its lane change assist off (or asking for OK) for 3 s, moving, without a turn
signal, a brake or a driver cruise button, one MAIN press towards the camera per lane change assist off, restarts 30 s apart, the
first MAIN on after it at the panda press gap; without the flag the presses are the same as before.

KOVA: 크루즈·HDA 켜진 채 차로 변경 보조가 3초 꺼져 있으면 카메라에 MAIN 1번(꺼질 때마다 1번·30초), 다시 켜는 첫 MAIN 은 1.05초에.
비트 없으면 누름이 지금과 같음."""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_cluster_speed import ioniq9_long
from opendbc.car.hyundai.tests.test_stock_hda_sync import NS_PER_FRAME, StandbyCamera, StandbyDrive
from opendbc.safety import ALTERNATIVE_EXPERIENCE

FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO
SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
F = 100  # frames per second
STABLE = int(hs.RESTART_STABLE_S * F)
FIRST_MAIN = int(round(hs.RESTART_FIRST_MAIN_GAP_S * F))
KEEP_GAP = int(hs.KEEP_PRESS_GAP_S * F)


class RestartCamera(StandbyCamera):
  """The camera cruise engaged in HDA (MAIN on, ACCMode 1, HDA_CntrlModSta 2) with its lane change assist off (HDA_MODE2 0): a
  MAIN press turns its cruise off 0.1 s later and the next one on again at once (ACCMode 1, kova_gasset_1129)."""
  def __init__(self, reacts=True, reacts_to_set=True):
    super().__init__(acc_mode=1, reacts_to_set=reacts_to_set, reacts=reacts)
    self.hda = 2
    self.hda_mode2 = 0
    self.text = 0

  def press(self, frame, button):
    super().press(frame, hs.MAIN if button == hs.RESTART else button)

  def step(self, frame):
    was = self.state[hs.MAIN]
    super().step(frame)
    if self.state[hs.MAIN] and not was:
      self.acc_mode = 1


class RestartDrive(StandbyDrive):
  def __init__(self, flag=True, camera=None, cp=True):
    super().__init__(always_on_lateral=True, camera=camera or RestartCamera())
    if cp:
      self.sync = hs.StockHdaSync(SimpleNamespace(alternativeExperience=SYNC | (FLAG if flag else 0)), True)
    self.enabled = self.lat_active = True
    self.left = self.right = False  # the car lamps
    self.cc_left = self.cc_right = False  # our turn signal request
    self.info_display = 0
    self.camera_set_kph = 100  # camera SCC_CONTROL VSetDis
    self.set_kph = 100.0  # openpilot set speed (hudControl.setSpeed)
    self.adrv_fresh = True
    self.hda_fresh = True
    self.copies = []

  def cs(self):
    cs = super().cs()
    cs.cruise_info.update({"ZEROS_9": (self.info_display & 3) << 3, "CRUISE_STANDSTILL": self.info_display >> 2,
                          "VSetDis": self.camera_set_kph})
    cs.lfahda_cam_mode = self.camera.hda
    cs.lfahda_cam_nanos = self.frame * NS_PER_FRAME if self.hda_fresh else 1
    cs.out.leftBlinker, cs.out.rightBlinker = self.left, self.right
    cs.out.gasPressed = False
    return cs

  def adrv(self):
    dat = bytearray(hs.ADRV_1EA_LEN)
    dat[4] = self.camera.hda_mode2 & 0x07
    dat[25] = (self.camera.text & 0x0F) << 4
    return (self.frame * NS_PER_FRAME if self.adrv_fresh else 1, bytes(dat))

  def run(self, seconds):
    for _ in range(int(round(seconds * F))):
      self.frame += 1
      if self.driver is not None and self.frame == self.driver[0]:
        self.camera.press(self.frame, self.driver[2])
      self.camera.step(self.frame)
      CC = SimpleNamespace(enabled=self.enabled, latActive=self.lat_active, leftBlinker=self.cc_left, rightBlinker=self.cc_right,
                           hudControl=SimpleNamespace(lateralOff=self.lateral_off, setSpeed=self.set_kph / 3.6),
                           cruiseControl=SimpleNamespace(override=False))
      self.sync.adrv_1ea = self.adrv()
      cs = self.cs()
      button = self.sync.update(self.frame, CC, cs, self.frame * NS_PER_FRAME)
      if button is not None:
        self.ours.append((self.frame, button))
        self.camera.press(self.frame, button)
      self.copies.append(self.sync.press_copy(self.frame, cs))
    return self

  def restarts(self):
    return [f for f, b in self.ours if b == hs.RESTART]

  def mains(self):
    return [f for f, b in self.ours if b == hs.MAIN]


class Base(unittest.TestCase):
  def setUp(self):
    p = mock.patch.object(hs, "KEEP_CAMERA_HDA", True)
    p.start()
    self.addCleanup(p.stop)


class TestDefaults(Base):
  def test_constants(self):
    self.assertEqual((hs.RESTART_STABLE_S, hs.RESTART_PER_OFF, hs.RESTART_MIN_GAP_S, hs.RESTART_REARM_S), (3.0, 1, 30.0, 2.0))
    self.assertEqual(hs.RESTART_FIRST_MAIN_GAP_S, 1.05)
    self.assertAlmostEqual(hs.RESTART_MIN_SPEED * 3.6, 30.0)  # janpoo 13:43, parent 13:50: faster than 30 km/h
    self.assertEqual(hs.BUTTON_SIGNALS[hs.RESTART], ("ADAPTIVE_CRUISE_MAIN_BTN", 1))  # a MAIN press
    self.assertEqual(hs.TURN_ON_MIN_SPEED, 3.0)  # the turn on presses keep theirs

  def test_flag_read_from_carparams(self):
    self.assertTrue(hs.StockHdaSync(SimpleNamespace(alternativeExperience=SYNC | FLAG), True).restart_enabled)
    self.assertFalse(hs.StockHdaSync(SimpleNamespace(alternativeExperience=SYNC), True).restart_enabled)
    self.assertFalse(hs.StockHdaSync(None, True).restart_enabled)

  def test_raw_frame_fields(self):
    dat = bytearray(32)
    dat[4], dat[25] = 0xFA, 0xC5  # HDA_MODE2 = bits 32-34, AUTOLANECHANGE_MSG = bits 204-207
    self.assertEqual(hs.adrv_1ea_lca(bytes(dat)), (2, 12))
    self.assertEqual(hs.restart_info_display({"ZEROS_9": 0b11000, "CRUISE_STANDSTILL": 1}), 7)
    self.assertEqual(hs.restart_info_display({"ZEROS_9": 0b00111, "CRUISE_STANDSTILL": 1}), 4)
    self.assertEqual(hs.restart_info_display({}), 0)


class TestRestart(Base):
  def test_after_three_seconds_then_main_on_at_the_panda_gap(self):
    d = RestartDrive().run(2.99)
    self.assertEqual(d.ours, [])  # not before 3.0 s
    d.run(0.02)
    self.assertEqual(d.restarts(), [STABLE + 1])
    d.run(5)
    # the camera cruise went off 0.1 s after the press; the first MAIN on only the panda press gap (1.05 s) after the restart
    self.assertEqual(d.mains(), [STABLE + 1 + FIRST_MAIN])
    self.assertLess(FIRST_MAIN, KEEP_GAP)
    self.assertEqual(d.camera.acc_mode, 1)
    self.assertTrue(d.camera.state[hs.MAIN])
    self.assertEqual(d.names(), [hs.RESTART, hs.MAIN])
    # the restart press is a driver-like MAIN press: 3 frames with the button (every frame for 3 x 20 ms) and 3 idle frames
    i = STABLE  # copies[i] is frame STABLE + 1
    self.assertEqual(d.copies[i:i + 9], [hs.RESTART] * 6 + [hs.IDLE] * 3)

  def test_ok_text_with_the_assist_ready_also_restarts(self):
    d = RestartDrive()
    d.camera.hda_mode2, d.camera.text = 2, hs.RESTART_LCA_TEXT
    d.run(3.01)
    self.assertEqual(d.restarts(), [STABLE + 1])

  def test_each_condition_off_no_restart(self):
    def setters():
      yield "lat", lambda d: setattr(d, "lat_active", False)
      yield "cruise", lambda d: setattr(d, "enabled", False)
      yield "acc0", lambda d: setattr(d.camera, "acc_mode", 0)
      yield "acc4", lambda d: setattr(d.camera, "acc_mode", 4)
      yield "info4", lambda d: setattr(d, "info_display", 4)
      yield "hda0", lambda d: setattr(d.camera, "hda", 0)
      yield "hda1", lambda d: setattr(d.camera, "hda", 1)
      yield "assist1", lambda d: setattr(d.camera, "hda_mode2", 1)
      yield "assist2", lambda d: setattr(d.camera, "hda_mode2", 2)
      yield "slow", lambda d: setattr(d, "v_ego", hs.RESTART_MIN_SPEED)
      yield "slow29", lambda d: setattr(d, "v_ego", 29.0 / 3.6)
      yield "left", lambda d: setattr(d, "left", True)
      yield "right", lambda d: setattr(d, "right", True)
      yield "cc_left", lambda d: setattr(d, "cc_left", True)
      yield "cc_right", lambda d: setattr(d, "cc_right", True)
      yield "brake", lambda d: setattr(d, "brake", True)
      yield "adrv_stale", lambda d: setattr(d, "adrv_fresh", False)
      yield "hda_stale", lambda d: setattr(d, "hda_fresh", False)
    for name, setter in setters():
      d = RestartDrive(camera=RestartCamera(reacts_to_set=False))  # a camera cruise kept off or in standby stays so
      setter(d)
      d.run(10)
      self.assertEqual(d.restarts(), [], name)

  def test_condition_must_last_three_seconds(self):
    for name in ("left", "brake", "v_ego"):
      d = RestartDrive()
      d.run(2.5)
      setattr(d, name, 25.0 / 3.6 if name == "v_ego" else True)  # one frame below 30 km/h, a turn signal or a brake
      d.run(0.01)
      setattr(d, name, 20.0 if name == "v_ego" else False)
      d.run(2.99)
      self.assertEqual(d.restarts(), [], name)
      d.run(0.02)
      self.assertEqual(len(d.restarts()), 1, name)

  def test_driver_button_within_three_seconds(self):
    d = RestartDrive()
    d.run(2)
    d.driver = (d.frame + 1, d.frame + 4, "set")  # a driver cruise button (no MAIN or LFA)
    d.run(0.03)
    release = d.frame  # the last frame with the button
    d.run(2.97)
    self.assertEqual(d.restarts(), [])
    d.run(0.1)
    self.assertEqual(d.restarts(), [release + 1 + STABLE])

  def test_once_per_off(self):
    d = RestartDrive().run(120)
    self.assertEqual(d.restarts(), [STABLE + 1])  # the assist never came on: one press only

  def test_just_above_30_kph(self):
    for kph, n in ((29.9, 0), (30.0, 0), (30.1, 1), (31.0, 1)):
      d = RestartDrive()
      d.v_ego = kph / 3.6
      d.run(5)
      self.assertEqual(len(d.restarts()), n, kph)

  def test_only_with_the_camera_set_speed_synced(self):
    # the camera set speed sync still has +/- presses to do: no restart, so it never takes their press turn
    d = RestartDrive()
    d.camera_set_kph = 90
    d.run(10)
    self.assertEqual(d.restarts(), [])
    self.assertIn(hs.SPEED_UP, d.names())  # the sync pressed + as before
    for camera, target, n in ((99, 99.4, 1), (100, 100.6, 0), (0, 100.0, 0), (255, 100.0, 0)):
      d = RestartDrive()
      d.camera_set_kph, d.set_kph = camera, target
      d.run(5)
      self.assertEqual(len(d.restarts()), n, (camera, target))

  def test_rearm_by_assist_on_two_seconds_and_thirty_seconds_apart(self):
    d = RestartDrive().run(5)
    first = d.restarts()[0]
    d.camera.hda_mode2 = 1
    d.run(2.0)  # 200 frames = 1.99 s from the first to the last
    d.camera.hda_mode2 = 0
    d.run(60)
    self.assertEqual(d.restarts(), [first])  # not yet 2.0 s on: not the end of the off
    d.camera.hda_mode2 = 1
    d.run(2.01)
    d.camera.hda_mode2 = 0
    back = d.frame + 1
    d.run(10)
    self.assertEqual(d.restarts(), [first, back + STABLE])

  def test_rearm_within_thirty_seconds_waits(self):
    d = RestartDrive().run(3.01)
    first = d.restarts()[0]
    d.run(2)
    d.camera.hda_mode2 = 1
    d.run(2.01)
    d.camera.hda_mode2 = 0  # a new off 7 s after the restart
    d.run(40)
    self.assertEqual(d.restarts(), [first, first + int(hs.RESTART_MIN_GAP_S * F)])

  def test_rearm_by_a_new_engagement(self):
    d = RestartDrive().run(3.01)
    first = d.restarts()[0]
    d.run(30)
    d.enabled = False
    d.run(1)
    d.enabled = True
    d.run(0.5)
    self.assertEqual(d.restarts(), [first])
    d.run(10)
    self.assertEqual(len(d.restarts()), 2)
    self.assertGreaterEqual(d.restarts()[1] - first, int(hs.RESTART_MIN_GAP_S * F))

  def test_driver_brake_or_turn_signal_ends_the_press_and_the_off_is_used(self):
    for name in ("driver", "brake", "left", "cc_right"):
      d = RestartDrive(camera=RestartCamera(reacts=False))
      d.run(3.01)
      self.assertEqual(d.restarts(), [STABLE + 1], name)
      if name == "driver":
        d.driver = (d.frame + 1, d.frame + 3, "set")
      else:
        setattr(d, name, True)
      d.run(0.02)
      if name != "driver":
        setattr(d, name, False)
      after = d.copies[STABLE + 2:]
      self.assertTrue(all(c is None for c in after), (name, after[:10]))
      d.run(60)
      self.assertEqual(d.restarts(), [STABLE + 1], name)  # the off is used

  def test_ignored_restart_keeps_the_other_gaps(self):
    # a camera that ignores the restart: nothing else is due, nothing else is pressed
    d = RestartDrive(camera=RestartCamera(reacts=False)).run(10)
    self.assertEqual(d.names(), [hs.RESTART])

  def test_other_press_after_a_restart_waits_only_the_panda_gap(self):
    # the openpilot set speed changes 0.8 s after the restart: the +/- press of the set speed sync comes at the same frame as
    # without the flag (its own TARGET_STABLE_S wait is past the panda gap), not KEEP_PRESS_GAP_S after the restart
    runs = {}
    for flag in (True, False):
      d = RestartDrive(flag=flag, camera=RestartCamera(reacts=False))
      d.run(3.01 + 0.8)
      d.set_kph = 110.0
      d.run(3)
      runs[flag] = [f for f, b in d.ours if b == hs.SPEED_UP]
      if flag:
        self.assertEqual(d.restarts(), [STABLE + 1])
    self.assertTrue(runs[False])
    self.assertEqual(runs[True], runs[False])


class TestWithoutFlag(Base):
  """Without the flag the sync presses exactly as before (the same presses and copies as a sync made without CarParams)."""
  def scenarios(self):
    def plain(d):
      d.run(40)

    def standby(d):
      d.camera.acc_mode = 4
      d.run(10)

    def main_off(d):
      d.camera.state[hs.MAIN] = False
      d.camera.acc_mode = 0
      d.run(10)

    def driver_main(d):
      d.run(2)
      d.driver_press(hs.MAIN, lambda: None)
      d.run(10)

    def re_engage(d):
      d.run(5)
      d.enabled = False
      d.brake = True
      d.run(1)
      d.brake = False
      d.enabled = True
      d.run(10)
    return (plain, standby, main_off, driver_main, re_engage)

  def test_same_presses_as_before(self):
    for scenario in self.scenarios():
      old = RestartDrive(cp=False)  # StockHdaSync(None, ...): the sync of 8f4f16c19 tests
      off = RestartDrive(flag=False)
      scenario(old)
      scenario(off)
      self.assertEqual(off.ours, old.ours, scenario.__name__)
      self.assertEqual(off.copies, old.copies, scenario.__name__)
      self.assertNotIn(hs.RESTART, off.names(), scenario.__name__)

  def test_flag_on_without_the_conditions_same_as_before(self):
    for scenario in self.scenarios():
      old = RestartDrive(cp=False)
      on = RestartDrive(flag=True)
      for d in (old, on):
        d.camera.hda_mode2 = 1  # the lane change assist on: no restart
      scenario(old)
      scenario(on)
      self.assertEqual(on.ours, old.ours, scenario.__name__)
      self.assertEqual(on.copies, old.copies, scenario.__name__)


class TestCarSide(unittest.TestCase):
  def _ioniq9(self, alt):
    CP, CI, packer = ioniq9_long()
    CI.CP.alternativeExperience = alt  # card sets the flags after the interface exists
    return CP, CI, packer

  def test_camera_1ea_read_only_with_the_flag(self):
    for alt, kept in ((SYNC | FLAG, True), (SYNC, False)):
      CP, CI, packer = self._ioniq9(alt)
      bus = CanBus(CP)
      dat = bytes(range(32))
      packets = [(5 * STEP_NS, [CanData(0x1EA, dat, bus.CAM), CanData(0x1EA, bytes(32), bus.ECAN),
                                CanData(0x1EA, bytes([1] * 32), bus.CAM + 128)])]
      sends = CI.CC.fast_sends(packets, CI.CS)
      self.assertEqual(CI.CC.adrv_1ea, (5 * STEP_NS, dat) if kept else None, alt)
      self.assertFalse(any(s[0] == 0x1EA for s in sends), alt)  # nothing sent for it

  def test_our_camera_bus_main_copy_is_not_the_driver_main_off(self):
    CP, CI, packer = self._ioniq9(SYNC | FLAG)
    bus = CanBus(CP)
    for i in range(1, 20):
      main = 1 if 5 <= i < 8 else 0  # our restart press: 3 frames with MAIN towards the camera (and their echo)
      msgs = [packer.make_can_msg("SCC_CONTROL", bus.CAM, {"COUNTER": i % 256, "MainMode_ACC": 1, "ACCMode": 1}),
              packer.make_can_msg("TCS", bus.ECAN, {"ACCEnable": 0, "ACC_REQ": 1}),
              packer.make_can_msg("CRUISE_BUTTONS", bus.ECAN, {"COUNTER": i % 15, "SET_ME_1": 1}),
              packer.make_can_msg("CRUISE_BUTTONS", bus.CAM, {"COUNTER": i % 15, "SET_ME_1": 1, "ADAPTIVE_CRUISE_MAIN_BTN": main}),
              packer.make_can_msg("CRUISE_BUTTONS", bus.CAM + 128, {"COUNTER": i % 15, "SET_ME_1": 1, "ADAPTIVE_CRUISE_MAIN_BTN": main})]
      cs = CI.update([(i * STEP_NS, [CanData(*m) for m in msgs])])
      self.assertTrue(cs.cruiseState.available, i)
      self.assertFalse(CI.CS.driver_main_off, i)
      self.assertFalse(any(be.type == structs.CarState.ButtonEvent.Type.mainCruise for be in cs.buttonEvents), i)

  def test_flag_needs_angle_steering_and_the_sync(self):
    CP, CI, packer = self._ioniq9(SYNC | FLAG)
    self.assertTrue(CI.CC.steer_stock_info_enabled())
    self.assertTrue(hs.stock_hda_sync_enabled(CI.CP))
    # a CAN FD car without angle steering or the sync conditions never reads it (the same CarController flag check)
    CI.CC.steer_stock_info = None
    CI.CC.flag_angle_steering = False
    self.assertFalse(CI.CC.steer_stock_info_enabled())


if __name__ == "__main__":
  unittest.main()
