"""KOVA kova_ev9hud_1231 (janpoo 12/31 16:42:23 '3. A' 1588099993711943712, 17:02:52 '승인' 1588105144787140650): while openpilot
steers the KIA_EV9 and HYUNDAI_IONIQ_9 cluster lane line of a side (CCNC_0x161 LANELINE_LEFT/RIGHT of our copy) blinks orange (4)
and hidden (1), 0.5 s each, with a lane departure warning on that side, else is orange (4) with a car in that blind spot (fresh),
else as before (gray 0, white 2, green 6 after the 1 s LcaIconHold); both at once over the held value. Not steering: the camera's
lines. Every other car, every other bit and the LCA icons: unchanged. No yellow lines (no lane color frame recorded).
KOVA: EV9·아이오닉 9 콤마 조향 중 쪽마다 이탈 = 주황·꺼짐 0.5초 깜빡, 아니면 사각지대 차 = 주황, 아니면 지금대로 — 바로.
조향 안 함·다른 차·다른 비트 = 그대로."""
import random
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GRAY, HIDDEN, WHITE, ORANGE, GREEN = 0, 1, 2, 4, 6
WARNED = (CAR.KIA_EV9, CAR.HYUNDAI_IONIQ_9)
OTHERS = tuple(sorted(c for c in CAR if c.config.flags & HyundaiFlags.CANFD and c not in WARNED))
SIDES = ("LANELINE_LEFT", "LANELINE_RIGHT", "LCA_LEFT_ICON", "LCA_RIGHT_ICON")


def blink(frame):
  return ORANGE if (frame // 50) % 2 == 0 else HIDDEN


def car_control(lat, lanes=(True, True, False, False), depart=(False, False)):
  CC = structs.CarControl()
  CC.enabled = True
  CC.latActive = lat
  CC.longActive = True
  h = CC.hudControl
  h.setSpeed = 60 * CV.KPH_TO_MS
  h.leadDistanceBars = 3
  h.leadVisible = True
  (h.leftLaneLineSeen, h.rightLaneLineSeen, h.leftLaneChangeAvailable, h.rightLaneChangeAvailable) = lanes
  h.leftLaneDepart, h.rightLaneDepart = depart
  return CC.as_reader()


class Drive:
  """One car (the IONIQ 9 camera-SCC angle steering fingerprint with 0x1BA, alpha longitudinal): each 10 ms frame a CAN update
  (camera CCNC_0x161 every 5th frame = 20 Hz with the stock lines, ADAS_CMD_50_50ms with the blind spot on the camera bus every
  5th frame, as on that harness) and CarInterface.apply. Returns [(controller frame, sends)]."""

  def __init__(self, car):
    helper = test_hyundai.TestHyundaiFingerprint
    fingerprint = helper._ioniq9_fingerprint()
    fingerprint[CanBus(None, fingerprint).ECAN][0x1BA] = 24
    fw = helper._ioniq9_fw() if car == CAR.HYUNDAI_IONIQ_9 else []
    self.CP = CarInterface.get_params(car, fingerprint, fw, True, False, False)
    self.CI = CarInterface(self.CP)
    self.CI.CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.DEFAULT
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.bus = CanBus(self.CP)
    self.sigs = self.packer.dbc.name_to_msg["CCNC_0x161"].sigs

  def run(self, frames, lat=True, lanes=(True, True, False, False), depart=(False, False), bsm=(False, False), stock=(GRAY, WHITE)):
    get = lambda v, f: v(f) if callable(v) else v  # noqa: E731
    out = []
    for f in range(frames):
      msgs = [self.packer.make_can_msg("SCC_CONTROL", self.bus.CAM, {"COUNTER": f % 256}),
              self.packer.make_can_msg("CRUISE_BUTTONS", self.bus.ECAN, {"COUNTER": f % 15, "SET_ME_1": 1})]
      if f % 5 == 0:
        s, b = get(stock, f), get(bsm, f)
        msgs.append(self.packer.make_can_msg("CCNC_0x161", self.bus.CAM, {"COUNTER": (f // 5) % 256, "LANELINE_LEFT": s[0],
                                                                           "LANELINE_RIGHT": s[1]}))
        msgs.append(self.packer.make_can_msg("ADAS_CMD_50_50ms", self.bus.CAM, {"BCW_LtIndSta": int(b[0]), "BCW_RtIndSta": int(b[1])}))
      t = (f + 1) * STEP_NS
      self.CI.update([(t, [CanData(*m) for m in msgs])])
      frame = self.CI.CC.frame
      _, sends = self.CI.apply(car_control(get(lat, f), get(lanes, f), get(depart, f)), t)
      out.append((frame, [(s[0], bytes(s[1]), s[2]) for s in sends]))
    return out

  def copies(self, out):
    """{controller frame: (LANELINE_LEFT, LANELINE_RIGHT, LCA_LEFT_ICON, LCA_RIGHT_ICON)} of each CCNC_0x161 copy."""
    return {frame: tuple(self.sigs[n].get_raw_value(s[1]) for n in SIDES) for frame, sends in out for s in sends if s[0] == 0x161}


def old(drive_fn):
  """the same drive with the code before this change (no car in LANE_LINE_WARNING_CARS)"""
  with mock.patch.object(hyundaicanfd, "LANE_LINE_WARNING_CARS", frozenset()):
    return drive_fn()


class TestLaneOrange(unittest.TestCase):
  def test_codes_and_order(self):
    # DBC VAL_ 353 LANELINE_*: 0 GRAY, 1 HIDDEN, 2 WHITE, 4 ORANGE, 6 GREEN
    self.assertEqual((hyundaicanfd.CCNC_LANE_LINE_HIDDEN, hyundaicanfd.CCNC_LANE_LINE_ORANGE), (HIDDEN, ORANGE))
    self.assertAlmostEqual(hyundaicanfd.LANE_LINE_BLINK_FRAMES * DT_CTRL, 0.5)
    self.assertEqual(set(hyundaicanfd.LANE_LINE_WARNING_CARS), set(WARNED))
    warned = hyundaicanfd.ccnc_lane_line_warned
    for line in (GRAY, WHITE, GREEN):
      self.assertEqual(warned(line, False, False, 7), line)
      self.assertEqual(warned(line, False, True, 7), ORANGE)  # a blind spot car wins over gray, white and green
      for frame in range(400):
        self.assertEqual(warned(line, True, False, frame), blink(frame))
        self.assertEqual(warned(line, True, True, frame), blink(frame))  # the departure wins over the blind spot

  def test_blind_spot_orange_at_once(self):
    for car in WARNED:
      for side in (0, 1):
        d = Drive(car)
        on = range(300, 500)
        copies = d.copies(d.run(700, bsm=lambda f, s=side, on=on: (f in on and s == 0, f in on and s == 1)))
        base = d.copies(old(lambda c=car, s=side, on=on: Drive(c).run(700, bsm=lambda k: (k in on and s == 0, k in on and s == 1))))
        self.assertEqual(sorted(copies), sorted(base))
        for f, v in copies.items():
          want = list(base[f])
          if f in on:
            want[side] = ORANGE  # from the copy of the frame the blind spot came on, gone with the one it went off
          self.assertEqual(v, tuple(want), (car, side, f))
        self.assertEqual(copies[300][side], ORANGE)
        self.assertEqual(copies[500][side], WHITE)

  def test_departure_blinks_half_seconds(self):
    for car in WARNED:
      for side in (0, 1):
        d = Drive(car)
        on = range(200, 700)
        copies = d.copies(d.run(900, depart=lambda f, s=side, on=on: (f in on and s == 0, f in on and s == 1),
                                bsm=lambda f, s=side: (s == 0, s == 1)))  # the blind spot too: the departure wins
        shown = [(f, v[side]) for f, v in sorted(copies.items()) if f in on]
        self.assertTrue(all(v == blink(f) for f, v in shown), (car, side))
        runs, last = [], None
        for _, v in shown:
          if v != last:
            runs.append(0)
            last = v
          runs[-1] += 1
        self.assertEqual(runs, [10] * 10)  # 0.5 s each of 20 Hz copies, orange first (frame 200)
        self.assertEqual({v[side] for f, v in copies.items() if f not in on}, {ORANGE})  # the blind spot car outside
        self.assertEqual({v[1 - side] for v in copies.values()}, {WHITE})

  def test_held_lines_and_icons_unchanged(self):
    # the lane change availability flickers on the left (the 1 s hold), a blind spot car on the right comes and goes, then the
    # left departs: the hold, the LCA icons and every other side and frame stay as before
    def lanes(f):
      return (True, True, (f // 150) % 2 == 0, False)

    def drive(c):
      return Drive(c).run(1200, lanes=lanes, bsm=lambda k: (False, 400 <= k < 600), depart=lambda k: (800 <= k < 1000, False))
    for car in WARNED:
      d = Drive(car)
      copies = d.copies(drive(car))
      base = d.copies(old(lambda c=car: drive(c)))
      self.assertEqual(sorted(copies), sorted(base))
      for f in copies:
        want = list(base[f])
        if 400 <= f < 600:
          want[1] = ORANGE
        if 800 <= f < 1000:
          want[0] = blink(f)
        self.assertEqual(copies[f], tuple(want), (car, f))
      self.assertGreater(len({v[0] for f, v in base.items() if f < 800}), 1)  # the held left line did change (2 and 6)

  def test_not_steering_camera_lines(self):
    # openpilot not steering (copies for the openpilot cruise display only): the camera's lines whatever the departure and blind spot
    for car in WARNED:
      d = Drive(car)
      args = dict(lat=False, depart=(True, True), bsm=(True, True), stock=lambda f: ((f // 50) % 3 * 2, 2))
      out = d.run(400, **args)
      copies = d.copies(out)
      self.assertGreater(len(copies), 50, car)
      self.assertTrue(all(v[:2] == ((f // 50) % 3 * 2, 2) for f, v in copies.items()), car)
      self.assertEqual(out, old(lambda c=car, a=args: Drive(c).run(400, **a)), car)

  def test_random_only_the_lane_line_bits(self):
    # 3,000 random frames: every send the same as before except the copy's LANELINE_LEFT/RIGHT (and its checksum), which follow
    # the rule while openpilot steers (lateral_hud = CC.enabled and CC.latActive here)
    lane_bits = {80 + i for i in range(4)} | {88 + 2 + i for i in range(4)}  # byte 10 bits 0-3, byte 11 bits 2-5
    for car in WARNED:
      rng = random.Random(0x1231 + len(car))
      plan = [(rng.random() < 0.8, tuple(rng.random() < 0.6 for _ in range(4)), (rng.random() < 0.1, rng.random() < 0.1),
               (rng.random() < 0.2, rng.random() < 0.2), (rng.choice((0, 2, 6)), rng.choice((0, 2, 6)))) for _ in range(3000)]
      args = dict(lat=lambda f, p=plan: p[f][0], lanes=lambda f, p=plan: p[f][1], depart=lambda f, p=plan: p[f][2],
                  bsm=lambda f, p=plan: p[f][3], stock=lambda f, p=plan: p[f][4])
      d = Drive(car)
      new = d.run(3000, **args)
      base = old(lambda c=car, a=args: Drive(c).run(3000, **a))
      changed = 0
      bsm_now = (False, False)
      for (f, sends), (f0, sends0) in zip(new, base, strict=True):
        self.assertEqual(f, f0)
        if f % 5 == 0:
          bsm_now = plan[f][3]
        self.assertEqual([s for s in sends if s[0] != 0x161], [s for s in sends0 if s[0] != 0x161], (car, f))
        c = [s for s in sends if s[0] == 0x161]
        c0 = [s for s in sends0 if s[0] == 0x161]
        self.assertEqual(len(c), len(c0))
        for (a, x, bus), (a0, y, bus0) in zip(c, c0, strict=True):
          self.assertEqual((a, bus), (a0, bus0))
          diff = {i for i in range(256) if ((x[i // 8] ^ y[i // 8]) >> (i % 8)) & 1}
          self.assertLessEqual(diff, lane_bits | set(range(16)), (car, f))
          lines = (d.sigs["LANELINE_LEFT"].get_raw_value(x), d.sigs["LANELINE_RIGHT"].get_raw_value(x))
          lines0 = (d.sigs["LANELINE_LEFT"].get_raw_value(y), d.sigs["LANELINE_RIGHT"].get_raw_value(y))
          for side in (0, 1):
            want = lines0[side]
            if plan[f][0]:
              want = hyundaicanfd.ccnc_lane_line_warned(lines0[side], plan[f][2][side], bsm_now[side], f)
            self.assertEqual(lines[side], want, (car, f, side))
          changed += lines != lines0
      self.assertGreater(changed, 100, car)

  def test_other_cars_unchanged(self):
    # every other CAN FD car on the same angle steering fingerprint (all of them take the CCNC_0x161 copy): the same sends
    self.assertEqual(len(OTHERS), 24)
    for car in OTHERS:
      rng = random.Random(car)
      plan = [(rng.random() < 0.8, (rng.random() < 0.3, rng.random() < 0.3), (rng.random() < 0.3, rng.random() < 0.3))
              for _ in range(300)]
      args = dict(lat=lambda f, p=plan: p[f][0], depart=lambda f, p=plan: p[f][1], bsm=lambda f, p=plan: p[f][2])
      d = Drive(car)
      self.assertTrue(kova_flags(d.CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING, car)
      out = d.run(300, **args)
      self.assertGreater(len(d.copies(out)), 30, car)
      self.assertEqual(out, old(lambda c=car, a=args: Drive(c).run(300, **a)), car)

  def test_no_yellow_lines(self):
    # lane color frames (carrot CAM_0x362 / CAM_0x2a4 bytes 3-6: both lines yellow, solid) change nothing
    for car in WARNED:
      d = Drive(car)
      base = d.copies(d.run(200))
      d2 = Drive(car)
      orig = d2.CI.update

      def update(can, d2=d2, orig=orig):
        t, frames = can[0]
        extra = [CanData(0x362, bytes([0, 0, 0, 200, 200, 0x11, 0x22]) + bytes(25), b) for b in (0, 1, 2)]
        extra += [CanData(0x2a4, bytes([0, 0, 0, 200, 200, 0x11, 0x22]) + bytes(17), b) for b in (0, 1, 2)]
        return orig([(t, list(frames) + extra)])
      d2.CI.update = update
      self.assertEqual(d2.copies(d2.run(200)), base, car)


if __name__ == "__main__":
  unittest.main()
