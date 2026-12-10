"""KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): CarParams.kovaAlwaysOnLateralLfaOnly — with the always-on lateral setting
off a Hyundai CAN FD car still gets the panda flag ALWAYS_ON_LATERAL (the LFA button turns comma steering on and off), and the
car controller treats the flag as always-on lateral only while CarControl.kovaAlwaysOnLateralEngaged (the LFA button engaged it).
Setting on (no LfaOnly) = the flag alone, as before; LfaOnly without the new field = no flag, as before; with it = setting on.
KOVA kova_lfabtn_1208: 켬 = 바탕과 같은 출력, 끔 + 새 칸 끔 = 비트 없는 지금 끔과 같은 출력, 끔 + 새 칸 켬 = 켬과 같은 출력."""
import unittest
from types import SimpleNamespace

from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai as th  # module import: its TestCase classes are not collected again here
from opendbc.car.hyundai.tests import test_stock_hda_sync as tsh
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.car.structs import CarControl, CarState
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.car.kova_flags import KovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags

AOL = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
SYNC = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC


def _cp(long, alt, lfa_only):
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, th.TestHyundaiFingerprint._ioniq9_fingerprint(), th.TestHyundaiFingerprint._ioniq9_fw(),
                               long, False, False)
  return CP, alt, lfa_only


def _drive(long, alt, lfa_only, engaged, phases):
  """The angle controller over phases of (frames, enabled, latActive, cruise, request); card sets the flags after the controller
  exists (read at the first frame). Returns every frame's actuators and sent CAN."""
  CP, alt, lfa_only = _cp(long, alt, lfa_only)
  controller = CarController(DBC[CP.carFingerprint], CP)
  CP.alternativeExperience = alt
  CP.kovaFlags = (CP.kovaFlags | KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY.value) if lfa_only else (CP.kovaFlags & ~KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY.value)
  out = CarState()
  out.vEgo = out.vEgoRaw = 20.0
  CS = SimpleNamespace(out=out, lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
                       is_metric=True, cruise_info={"COUNTER": 0x20, "MainMode_ACC": 0}, ccnc_161={"LFA_ICON": 0},
                       ccnc_161_nanos=5_000_000_000, cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6)
  CC = CarControl()
  frames = []
  for n, enabled, lat_active, cruise, request in phases:
    for _ in range(n):
      CC.enabled = enabled
      CC.latActive = lat_active
      CC.kovaAlwaysOnLateralEngaged = engaged
      CC.actuators.steeringAngleDeg = request
      out.cruiseState.enabled = cruise
      out.steeringAngleDeg = controller.apply_angle_last
      actuators, msgs = controller.update(CC.as_reader(), CS, 0)
      frames.append((round(actuators.steeringAngleDeg, 6), actuators.torqueOutputCan,
                     sorted((address, bytes(dat), bus) for address, dat, bus in msgs)))
  return controller, frames


# cruise steers 1 s, cruise ends and steering goes on alone 2 s (always-on lateral), then 1 s without steering
PHASES = ((100, True, True, True, 10.0), (200, False, True, False, 10.0), (100, False, False, False, 0.0))


class TestLfaButtonCarController(unittest.TestCase):
  def test_flag_and_field_read_at_first_frame(self):
    for alt, lfa_only in ((AOL, False), (AOL, True), (0, False)):
      controller, _ = _drive(False, alt, lfa_only, False, ((1, False, False, False, 0.0),))
      self.assertEqual((controller.always_on_lateral, controller.always_on_lateral_lfa_only), (bool(alt), lfa_only))

  def test_always_on_lateral_now(self):
    for alt, lfa_only, engaged, expected in ((AOL, False, False, True), (AOL, False, True, True), (AOL, True, False, False),
                                              (AOL, True, True, True), (0, False, True, False), (0, True, True, False)):
      controller, _ = _drive(False, alt, lfa_only, engaged, ((1, False, False, False, 0.0),))
      cc = SimpleNamespace(enabled=False, latActive=True, kovaAlwaysOnLateralEngaged=engaged)
      self.assertEqual(expected, controller.always_on_lateral_now(cc), (alt, lfa_only, engaged))
      # the cluster LFA green (0x161 LFA_ICON, the 0x1E0 copy, LFAHDA) follows it while openpilot is not engaged
      self.assertEqual(expected, controller.lateral_hud_enabled(cc))
      self.assertTrue(controller.lateral_hud_enabled(SimpleNamespace(enabled=True, latActive=True, kovaAlwaysOnLateralEngaged=False)))
    # a CarControl without the field (an older host, the tests' SimpleNamespace) is the field off
    controller, _ = _drive(False, AOL, True, False, ((1, False, False, False, 0.0),))
    self.assertFalse(controller.always_on_lateral_now(SimpleNamespace(enabled=False, latActive=True)))
    controller, _ = _drive(False, AOL, False, False, ((1, False, False, False, 0.0),))
    self.assertTrue(controller.always_on_lateral_now(SimpleNamespace(enabled=False, latActive=True)))

  def test_outputs_match_setting_on_or_no_flag(self):
    for long in (False, True):
      _, on = _drive(long, AOL, False, False, PHASES)
      _, on_field = _drive(long, AOL, False, True, PHASES)
      _, off = _drive(long, 0, False, False, PHASES)
      _, lfa_engaged = _drive(long, AOL, True, True, PHASES)
      _, lfa_not_engaged = _drive(long, AOL, True, False, PHASES)
      self.assertEqual(on, on_field, long)  # the field does nothing without LfaOnly (setting on)
      self.assertEqual(lfa_engaged, on, long)  # LFA engaged always-on lateral = the setting on
      self.assertEqual(lfa_not_engaged, off, long)  # otherwise = no flag (cruise steering only, as now with the setting off)
      if not long:
        # stock longitudinal: the angle authority after cruise ends differs between the two (the test sees the new rule)
        self.assertNotEqual(on[100:300], off[100:300])
      self.assertEqual(on[:100], off[:100], long)  # with cruise engaged all the same

  def test_stock_hda_sync_holds_only_while_engaged(self):
    class LfaDrive(tsh.Drive):
      def __init__(self, always_on, lfa_only, engaged):
        super().__init__()
        self.sync = hs.StockHdaSync(None, always_on, lfa_only=lfa_only)
        self.engaged = engaged

      def run(self, seconds):
        for _ in range(int(seconds * 100)):
          self.frame += 1
          if self.driver is not None and self.frame == self.driver[0]:
            self.camera.press(self.frame, self.driver[2])
          self.camera.step(self.frame)
          CC = SimpleNamespace(enabled=self.enabled, latActive=self.lat_active, kovaAlwaysOnLateralEngaged=self.engaged,
                               hudControl=SimpleNamespace(lateralOff=self.lateral_off))
          button = self.sync.update(self.frame, CC, self.cs(), self.frame * tsh.NS_PER_FRAME)
          self.targets.append(self.sync.lat_target)
          if button is not None:
            self.ours.append((self.frame, button))
            self.camera.press(self.frame, button)
        return self

    def scenario(d):
      d.targets = []
      d.enabled = d.lat_active = True
      d.run(1.0)
      d.enabled = False
      d.run(0.5)  # cruise ended, always-on lateral steers
      d.brake = True
      d.lat_active = False
      d.run(1.0)  # paused by the brake
      d.brake = False
      d.run(3.0)  # no steering, no pause: the target ends LAT_OFF_HOLD_S later
      return d.targets, d.ours

    on = scenario(LfaDrive(True, False, False))
    off = scenario(LfaDrive(False, False, False))
    self.assertEqual(scenario(LfaDrive(True, True, True)), on)
    self.assertEqual(scenario(LfaDrive(True, True, False)), off)
    self.assertEqual(scenario(LfaDrive(True, False, True)), on)
    self.assertNotEqual(on[0], off[0])
    # the plain constructor (old callers) is the setting on: the flag alone
    self.assertFalse(hs.StockHdaSync(None, True).always_on_lateral_lfa_only)

  def test_carparams_field_default_off(self):
    CP, _, _ = _cp(False, 0, False)
    self.assertFalse(CP.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)
    self.assertFalse(CarControl().kovaAlwaysOnLateralEngaged)
    # Int16 alternativeExperience is not where the setting lives: a CarParams field the panda never sees
    self.assertNotIn("kovaAlwaysOnLateralLfaOnly", dir(ALTERNATIVE_EXPERIENCE))


if __name__ == "__main__":
  unittest.main()
