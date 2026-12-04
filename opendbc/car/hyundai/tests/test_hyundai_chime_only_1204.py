"""KOVA kova_beepfix_1204 (janpoo 12/04 08:31 "A"): no stock hands-off chime without a text on the cluster.

The CCNC_0x161 copy looks at the chime (SOUNDS_2) after every text removal (hyundaicanfd.create_ccnc_hands_on_cleared), and
the stock hands-off warning counts as going on for LFA_HANDS_OFF_HOLD_NS (0.3 s) after the newest stock LFA frame that asked
for it (stock_hda_road.LfaHandsOffHold), for this copy only. rlog 000007d4 (2026-12-04, comma c973866df, opendbc e875faed):
the copy sent the chime without a text at 07:46:21.56-22.71 (24 frames, camera text 6 'press OK' over the chime),
07:46:28.56 (1 frame) and 07:49:05.58-.63 (2 frames, the stock LFA had taken its request down 14-77 ms before).
"""
import json
import os
import random
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd, stock_hda_road
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS, ioniq9
from opendbc.car.hyundai.tests.test_hyundai_hands_on import (CHECKSUM_BITS, DBC_NAME, SOUNDS_2_BITS, bits, car_control, copy_of,
                                                            random_ccnc)
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ALERTS_2_BITS = set(range(134, 139))
HANDS_OFF = ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR
FRAMES = os.path.join(os.path.dirname(__file__), "chime_only_1204_frames.json")


def changed_bits(dat, out):
  before, after = bits(dat), bits(out)
  return {i for i in range(len(before)) if before[i] != after[i]}


def field(dat, start, size):
  return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)


class TestChimeAfterTexts(unittest.TestCase):
  """create_ccnc_hands_on_cleared: the chime check comes after the text removal."""
  def setUp(self):
    self.packer = CANPacker(DBC_NAME)
    self.rng = random.Random(0x1204)

  def test_hands_off_ok_prompt_and_chime_both_go(self):
    # (1) stock hands-off going on, camera text 6 'press OK' with the chime 3 (07:46:21.56): text and chime 0, nothing else
    for _ in range(300):
      _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_1=0, ALERTS_2=hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT,
                              SOUNDS_2=self.rng.choice([3, 3, 2, 6]))
      _, out, _ = copy_of(self.packer, dat, stock_hands_off=True, clear_lane_change_prompt=True)
      changed = changed_bits(dat, out)
      self.assertTrue(changed <= (ALERTS_2_BITS | SOUNDS_2_BITS | CHECKSUM_BITS), changed - ALERTS_2_BITS - SOUNDS_2_BITS)
      self.assertEqual((field(out, 134, 5), field(out, 164, 4)), (0, 0))
      self.assertEqual(out[2], dat[2])  # stock COUNTER kept

  def test_hands_off_listed_texts_and_chime_go_with_longitudinal(self):
    # the texts openpilot longitudinal removes (ALERTS_2 3, 4, 6) under the stock hands-off chime: the chime goes as well
    for alerts_2 in hyundaicanfd.CCNC_ADAS_TEXTS["ALERTS_2"]:
      for _ in range(100):
        _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_1=0, ALERTS_2=alerts_2, SOUNDS_2=3)
        _, out, _ = copy_of(self.packer, dat, stock_hands_off=True, clear_adas_texts=True)
        self.assertEqual((field(out, 134, 5), field(out, 164, 4)), (0, 0), alerts_2)

  def test_collision_warning_keeps_the_chime(self):
    # (3) a collision warning (ALERTS_1) keeps the chime, also after the text 6 went
    for alerts_1 in (1, 11, 21):
      for _ in range(50):
        _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_1=alerts_1, ALERTS_2=hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT,
                                SOUNDS_2=3)
        _, out, _ = copy_of(self.packer, dat, stock_hands_off=True, clear_lane_change_prompt=True)
        self.assertEqual((field(out, 128, 6), field(out, 134, 5), field(out, 164, 4)), (alerts_1, 0, 3))
        self.assertTrue(changed_bits(dat, out) <= (ALERTS_2_BITS | CHECKSUM_BITS))

  def test_without_hands_off_or_steering_as_before(self):
    # (4) the stock LFA asks for no hands-off warning: the text 6 goes, any other stock chime stays (as before)
    for _ in range(200):
      sounds_2 = self.rng.choice([1, 2, 3, 4, 6])
      _, dat, _ = random_ccnc(self.packer, self.rng, ALERTS_1=0, ALERTS_2=hyundaicanfd.CCNC_LANE_CHANGE_OK_PROMPT,
                              ALERTS_3=0, ALERTS_4=0, ALERTS_5=0, SOUNDS_2=sounds_2)
      _, out, _ = copy_of(self.packer, dat, stock_hands_off=False, clear_lane_change_prompt=True)
      self.assertEqual((field(out, 134, 5), field(out, 164, 4)), (0, sounds_2))
      # openpilot not steering: nothing of the hands-off removal (the frame stays as it is without the listed texts)
      _, out, _ = copy_of(self.packer, dat, clear_hands_on=False, stock_hands_off=True)
      self.assertEqual(out, dat)
      _, out, _ = copy_of(self.packer, dat, clear_hands_on=False, stock_hands_off=True, clear_adas_texts=True)
      self.assertEqual((field(out, 134, 5), field(out, 164, 4)), (0, sounds_2))
      self.assertTrue(changed_bits(dat, out) <= (ALERTS_2_BITS | CHECKSUM_BITS))


class TestLfaHandsOffHold(unittest.TestCase):
  def test_hold(self):
    self.assertEqual(stock_hda_road.LFA_HANDS_OFF_HOLD_NS, 300_000_000)
    hold = stock_hda_road.LfaHandsOffHold()
    self.assertFalse(hold.held(10**9))
    hold.update(10**9, [{"LKA_HndsoffSnd": 1, "LKA_SysWrn": 0}])
    hold.update(10**9 + STEP_NS, [{"LKA_HndsoffSnd": 0, "LKA_SysWrn": 5}])  # LKA_SysWrn 4-6 asks too
    hold.update(10**9 + 2 * STEP_NS, [{"LKA_HndsoffSnd": 0, "LKA_SysWrn": 0}])
    hold.update(10**9 + 2 * STEP_NS, [{"LKA_HndsoffSnd": 1, "LKA_SysWrn": 0}])  # no new frame: not looked at again
    asked = 10**9 + STEP_NS
    self.assertEqual(hold.asked_nanos, asked)
    for dt, held in ((0, True), (50_000_000, True), (300_000_000, True), (300_000_001, False), (-1, False)):
      self.assertEqual(hold.held(asked + dt), held, dt)
    self.assertFalse(hold.held(None))
    # two frames read together: either of them asking counts, at the time of the newest
    hold.update(5 * 10**9, [{"LKA_HndsoffSnd": 1}, {"LKA_HndsoffSnd": 0}])
    self.assertEqual(hold.asked_nanos, 5 * 10**9)


class TestChimeHoldController(unittest.TestCase):
  """carcontroller: the copy clears the chime up to 0.3 s after the stock LFA last asked (rlog 000007d4 07:46:28.56)."""
  def _copies(self, ask_last, ccnc_at, frames, alt_exp=HANDS_OFF, alerts_1=0, ask=True):
    CP, _, packer = ioniq9()
    CP.alternativeExperience |= alt_exp
    CI = CarInterface(CP)
    parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], CanBus(CP).ECAN)
    out = {}
    for frame in range(frames):
      t = (frame + 1) * STEP_NS
      lfa = {"COUNTER": frame % 256, "LKA_HndsoffSnd": 1 if ask and frame <= ask_last else 0}
      msgs = [CanData(*packer.make_can_msg("LFA", CanBus(CP).CAM, lfa))]
      if frame in ccnc_at:
        msgs.append(CanData(*packer.make_can_msg("CCNC_0x161", CanBus(CP).CAM, {"COUNTER": frame % 256, "ALERTS_1": alerts_1,
                                                                                "ALERTS_2": 0, "SOUNDS_2": 3, "LKA_ICON": 4})))
      CI.update([(t, msgs)])
      _, sends = CI.apply(car_control(True), t)
      for s in sends:
        if s[0] == 0x161:
          parser.update([(t, [s])])
          out[frame] = (int(parser.vl["CCNC_0x161"]["SOUNDS_2"]), bytes(s[1]))
    return out

  def test_chime_cleared_for_0_3_s_after_the_last_ask(self):
    # (2) the stock LFA asks up to frame 9; chime-only frames 0.05, 0.1, 0.29 s after it go without the chime, 0.31 s and 1 s
    # after it keep the chime and are the copies the controller sends when the stock LFA never asked (as before)
    after = {5: 0, 10: 0, 29: 0, 31: 3, 100: 3}
    ccnc_at = [9 + d for d in after]
    got = self._copies(9, ccnc_at, 115)
    never = self._copies(9, ccnc_at, 115, ask=False)
    self.assertEqual({d: got[9 + d][0] for d in after}, after)
    for d in (31, 100):
      self.assertEqual(got[9 + d][1], never[9 + d][1], d)

  def test_collision_warning_and_setting_off_keep_the_chime(self):
    # (3) a collision warning keeps the chime within the 0.3 s; (4) the setting off: as if the stock LFA never asked
    ccnc_at = [14, 19, 38]
    self.assertEqual([v[0] for v in self._copies(9, ccnc_at, 40, alerts_1=11).values()], [3, 3, 3])
    off = self._copies(9, ccnc_at, 40, alt_exp=0)
    never = self._copies(9, ccnc_at, 40, alt_exp=0, ask=False)
    self.assertEqual(off, never)
    self.assertEqual([v[0] for v in off.values()], [3, 3, 3])

  def test_no_copy_when_not_steering(self):
    # (4) openpilot not steering: no copy, the stock frame goes to the cluster as before
    CP, _, packer = ioniq9()
    CP.alternativeExperience |= HANDS_OFF
    CI = CarInterface(CP)
    for frame in range(20):
      t = (frame + 1) * STEP_NS
      msgs = [CanData(*packer.make_can_msg("LFA", CanBus(CP).CAM, {"COUNTER": frame, "LKA_HndsoffSnd": 1}))]
      if frame % 5 == 4:
        msgs.append(CanData(*packer.make_can_msg("CCNC_0x161", CanBus(CP).CAM, {"COUNTER": frame, "ALERTS_2": 6, "SOUNDS_2": 3})))
      CI.update([(t, msgs)])
      _, sends = CI.apply(car_control(False), t)
      self.assertEqual([s for s in sends if s[0] == 0x161], [])


class TestChimeOnlyRlog(unittest.TestCase):
  """(5) the camera frames of rlog 000007d4 around the three chimes without a text, read as recorded."""
  def test_no_chime_without_text(self):
    with open(FRAMES) as f:
      windows = json.load(f)["windows"]
    self.assertEqual([len(w["leaked_counters"]) for w in windows], [24, 1, 2])
    for w in windows:
      CP, _, _ = ioniq9()
      CP.alternativeExperience |= HANDS_OFF
      CI = CarInterface(CP)
      parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], CanBus(CP).ECAN)
      t0 = 10**9  # CAN times after 0 (an LFA frame at 0 would not count)
      copies = {}
      for t, frames in w["steps"]:
        msgs = [CanData(addr, bytes.fromhex(dat), CanBus(CP).CAM) for addr, dat in frames]
        CI.update([(t0 + t, msgs)])
        _, sends = CI.apply(car_control(True), t0 + t)
        for s in sends:
          if s[0] == 0x161:
            parser.update([(t0 + t, [s])])
            v = parser.vl["CCNC_0x161"]
            copies[int(v["COUNTER"])] = (int(v["ALERTS_2"]), int(v["SOUNDS_2"]))
      n161 = sum(1 for _, frames in w["steps"] for addr, _ in frames if addr == 0x161)
      self.assertEqual(len(copies), n161, w["wall_first"])
      for counter in w["leaked_counters"]:
        self.assertEqual(copies[counter], (0, 0), (w["wall_first"], counter))
      self.assertEqual([c for c, (a, s) in copies.items() if a == 0 and s != 0], [], w["wall_first"])


if __name__ == "__main__":
  unittest.main()
