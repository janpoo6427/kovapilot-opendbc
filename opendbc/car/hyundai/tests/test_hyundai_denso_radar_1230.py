"""KOVA kova_sorfixb_1230 (janpoo 2026-12-30 16:46:11 message 1587738561023709340 'like the longitudinal decision, look at the CAN
data and use the radar tracks by themselves when the conditions hold', 17:26:47 message 1587748775873609731): the Denso front radar
tracks of the 2018-2019 Kia Sorento UM (0x500-0x507, 8 bytes, bus 1; carrot 86bc2346).

The fingerprint and the frames below are from the 12/30 Sorento drives (rlog 0000006a segment 0: the first 101 CAN packets as card's
can_fingerprint collects them; frames of 00000069 segment 0). Not verified on the car.
KOVA: 12/30 쏘렌토 시동 지문·날 글로 켜는 조건·풀이(0.8)·내용 점검·글 빠짐(트랙 0·레이더 오류 0)을 봄. 차량 미검증."""
import copy
import hashlib
import unittest

from opendbc import get_generated_dbcs
from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import (DENSO_ADDRS, DENSO_BUS, DENSO_CHECK_CYCLES, DENSO_DBC, DENSO_IDLE_FRAMES,
                                                 DENSO_IDLE_PERIOD, RadarInterface)
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiKovaFlags

LOOP_NS = 10_000_000  # 100 Hz card loop
EMPTY_HEX = "00fff80000000000"  # OBJECT_STATE 0, LONG_DIST raw 0xfff8 (409.55 m)

# 0000006a segment 0, the first 101 CAN packets (src < 128, address: length)
SORENTO_1230_FINGERPRINT = {
  0: {0x43: 8, 0x44: 8, 0x7f: 8, 0x130: 8, 0x140: 8, 0x153: 8, 0x164: 4, 0x220: 8, 0x251: 8, 0x260: 8, 0x2b0: 5, 0x329: 8,
      0x340: 8, 0x356: 7, 0x366: 7, 0x367: 8, 0x368: 8, 0x381: 8, 0x386: 8, 0x387: 8, 0x38d: 8, 0x394: 8, 0x410: 8, 0x412: 8,
      0x420: 8, 0x421: 8, 0x436: 4, 0x453: 5, 0x470: 8, 0x47f: 6, 0x484: 8, 0x485: 4, 0x48a: 8, 0x490: 7, 0x492: 8, 0x495: 8,
      0x4a2: 2, 0x4a7: 2, 0x4f1: 4, 0x500: 1, 0x507: 4, 0x50a: 8, 0x50c: 8, 0x50e: 8, 0x520: 8, 0x52a: 8, 0x53e: 6, 0x541: 8,
      0x544: 8, 0x553: 8, 0x559: 8, 0x568: 8, 0x58b: 8, 0x593: 6, 0x5b0: 4, 0x5be: 8, 0x5c7: 8},
  1: {0x310: 8, 0x311: 8, 0x410: 8, 0x420: 8, 0x421: 8, 0x430: 8, 0x4c0: 8, 0x4c1: 8, 0x500: 8, 0x501: 8, 0x502: 8, 0x503: 8,
      0x504: 8, 0x505: 8, 0x506: 8, 0x507: 8, 0x508: 8, 0x509: 8, 0x50a: 8, 0x50b: 8, 0x50c: 8, 0x50d: 8, 0x50e: 8, 0x50f: 8,
      0x510: 8, 0x511: 8, 0x512: 8, 0x513: 8, 0x514: 8, 0x515: 8, 0x516: 8, 0x517: 8, 0x518: 8, 0x519: 8, 0x51a: 8, 0x51b: 8,
      0x51c: 8, 0x51d: 8, 0x51e: 8, 0x51f: 8, 0x520: 8, 0x521: 8, 0x522: 8, 0x523: 8, 0x524: 8, 0x525: 8, 0x526: 8, 0x527: 8,
      0x528: 8, 0x529: 8, 0x52a: 8, 0x52b: 8, 0x52c: 8, 0x52d: 8, 0x52e: 8, 0x52f: 8, 0x530: 8, 0x531: 8, 0x532: 8, 0x533: 8,
      0x534: 8, 0x535: 8, 0x536: 8, 0x537: 8, 0x538: 8, 0x539: 8, 0x53a: 8, 0x53b: 8, 0x53c: 8, 0x53d: 8, 0x53e: 8, 0x53f: 8,
      0x540: 8, 0x541: 8, 0x542: 8, 0x543: 8, 0x738: 8, 0x739: 8, 0x73a: 8, 0x73b: 8, 0x73c: 8, 0x73d: 8, 0x73e: 8, 0x73f: 8,
      0x740: 8, 0x741: 8, 0x742: 8, 0x743: 8, 0x744: 8, 0x745: 8, 0x746: 8, 0x747: 8, 0x748: 8, 0x749: 8, 0x74a: 8, 0x74b: 8,
      0x74c: 8, 0x74d: 8, 0x74e: 8, 0x74f: 8, 0x750: 8, 0x751: 8, 0x752: 8, 0x753: 8, 0x754: 8, 0x755: 8, 0x756: 8, 0x757: 8,
      0x758: 8, 0x759: 8, 0x75a: 8, 0x75b: 8, 0x75c: 8, 0x75d: 8, 0x75e: 8, 0x75f: 8, 0x760: 8, 0x766: 8, 0x767: 8, 0x768: 8,
      0x769: 8, 0x76b: 8, 0x76c: 8, 0x76d: 8, 0x76e: 8, 0x76f: 8, 0x770: 8, 0x771: 8, 0x772: 8},
  2: {0x43: 8, 0x44: 8, 0x7f: 8, 0x130: 8, 0x140: 8, 0x153: 8, 0x164: 4, 0x220: 8, 0x251: 8, 0x260: 8, 0x2b0: 5, 0x329: 8,
      0x340: 8, 0x356: 7, 0x366: 7, 0x367: 8, 0x368: 8, 0x381: 8, 0x386: 8, 0x387: 8, 0x38d: 8, 0x394: 8, 0x410: 8, 0x412: 8,
      0x420: 8, 0x421: 8, 0x436: 4, 0x453: 5, 0x470: 8, 0x47f: 6, 0x484: 8, 0x485: 4, 0x48a: 8, 0x490: 7, 0x492: 8, 0x495: 8,
      0x4a2: 2, 0x4a7: 2, 0x4f1: 4, 0x500: 1, 0x507: 4, 0x50a: 8, 0x50c: 8, 0x50e: 8, 0x520: 8, 0x52a: 8, 0x53e: 6, 0x541: 8,
      0x544: 8, 0x553: 8, 0x559: 8, 0x568: 8, 0x58b: 8, 0x593: 6, 0x5b0: 4, 0x5be: 8, 0x5c7: 8},
}

# 0000006a carParams.carFw: (ecu, address, bus, obdMultiplexing, logging, fwVersion)
_METER = b"\xf1\x00721"
_ABS = b"\xf1\x00UM ESC \t 14 \x18\x04\x11 58910-C5360"
_TCU = b"\xf1\x00bcsh8p54  U0831\x00\x00\x00\x00\x00TUM2V22KL5\xaa`Z\x8c"
_CAM = b"\xf1\x00UM2 LKAS AT KOR LHD 1.00 1.00 95740-C5580 Z62"
_RADAR = b"\xf1\x00UM__ SCC F-CUP      1.00 1.00 96400-C5500         "
SORENTO_1230_FW = [
  ("combinationMeter", 0x7c6, 1, True, True, _METER), ("abs", 0x7d1, 1, True, False, _ABS), ("transmission", 0x7e1, 1, True, False, _TCU),
  ("fwdCamera", 0x7c4, 1, True, False, _CAM), ("fwdRadar", 0x7d0, 1, True, False, _RADAR), ("combinationMeter", 0x7c6, 0, True, True, _METER),
  ("fwdRadar", 0x7d0, 0, True, False, _RADAR), ("fwdCamera", 0x7c4, 0, True, False, _CAM), ("fwdRadar", 0x7d0, 1, False, False, _RADAR),
  ("fwdRadar", 0x7d0, 0, False, False, _RADAR), ("fwdCamera", 0x7c4, 2, False, False, _CAM),
  ("combinationMeter", 0x7c6, 0, True, True, b"\xf1\x8b \x19\x10!"), ("fwdCamera", 0x7c4, 0, True, True, b"\xf1\x8b \x19\x07\""),
]

# 00000069 segment 0 at 22.075 s (one cycle, 0x500-0x507): six confirmed objects, one empty slot
CYCLE_69 = ["b60930f220f90b00", "b620880d60f9db00", "b6189c06e0f9f310", "b608ba0dc0fa4341",
            "b613dcffe1f9c301", "b60b0af580fa0308", "b6fff80000000000", "b627fa1440fa0b00"]
# decoded by hand (Motorola bits of the DBC) with the 0.8 distance and speed scale: (dRel, yRel, vRel) of the kept objects;
# 0x500, 0x501, 0x503 and 0x507 are more than 6 m to the side (6.94, -6.69, -6.88, -10.13 m), 0x506 is empty
CYCLE_69_POINTS = [(31.5, -3.4375, -2.425), (25.42, 0.0625, -2.5), (14.13, 5.25, -2.4)]

CARROT_DBC_SHA256 = "9549626fdbb4eb10817c90ead6af499943e92ecac4490fdc9e27d35a951f0c7a"  # carrot 86bc2346 generated DBC


def sorento_fw():
  return [structs.CarParams.CarFw(ecu=ecu, address=address, subAddress=0, bus=bus, obdMultiplexing=obd, logging=logging, fwVersion=fw,
                                  brand="hyundai") for ecu, address, bus, obd, logging, fw in SORENTO_1230_FW]


def sorento_fingerprint(denso=True, bus=DENSO_BUS, length=8, skip=None):
  fingerprint = copy.deepcopy(SORENTO_1230_FINGERPRINT)
  for addr in DENSO_ADDRS:
    fingerprint[DENSO_BUS].pop(addr, None)
  if denso:
    for addr in DENSO_ADDRS:
      if addr != skip:
        fingerprint[bus][addr] = length
  return fingerprint


def sorento_params(fingerprint, alpha_long=True, moved=True):
  return CarInterface.get_params(CAR.KIA_SORENTO, fingerprint, sorento_fw(), alpha_long, False, False, kova_radar_scc_moved=moved)


def without_radar_fields(CP):
  d = CP.to_dict()
  d["kovaFlags"] = d.get("kovaFlags", 0) & ~HyundaiKovaFlags.DENSO_RADAR.value
  d.pop("radarUnavailable", None)
  return d


def errors_clear(rr) -> bool:
  e = rr.errors
  return not (e.canError or e.radarFault or e.wrongConfig or e.radarUnavailableTemporary)


class DensoFeed:
  """Feeds a RadarInterface like radartracksd does (100 Hz, one radar cycle every 5 frames)."""
  def __init__(self, CP):
    self.RI = RadarInterface(CP)
    self.packer = CANPacker(DENSO_DBC)
    self.t = 0

  def frame(self, addr, slot):
    if isinstance(slot, str):
      return CanData(addr, bytes.fromhex(slot), DENSO_BUS)
    return CanData(*self.packer.make_can_msg(addr, DENSO_BUS, slot))

  def step(self, msgs):
    self.t += LOOP_NS
    return self.RI.update([(self.t, msgs)])

  def cycle(self, slots, skip=()):
    """One radar cycle (5 frames); slots: 8 hex strings or signal dicts. Returns the outputs."""
    msgs = [self.frame(addr, slot) for addr, slot in zip(DENSO_ADDRS, slots, strict=True) if addr not in skip]
    outs = [self.step(msgs)] + [self.step([]) for _ in range(4)]
    return [o for o in outs if o is not None]

  def check(self, n=DENSO_CHECK_CYCLES):
    outs = []
    for _ in range(n):
      outs += self.cycle([EMPTY_HEX] * 8)
    return outs

  def points(self, slots, skip=()):
    outs = self.cycle(slots, skip)
    assert len(outs) == 1
    return outs[0]


def obj(dist, lat=0.0, speed=0.0, state=3):
  """Signal values as the DBC reads them (before the 0.8 scale)."""
  return {"OBJECT_STATE": state, "LONG_DIST": dist, "LAT_DIST": lat, "REL_SPEED": speed}


EMPTY = obj(409.55, state=0)


class TestDensoFingerprint(unittest.TestCase):
  def test_sorento_1230_start_turns_on(self):
    CP = sorento_params(sorento_fingerprint())
    self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.DENSO_RADAR)
    self.assertFalse(CP.radarUnavailable)
    # the rest as the car's recorded CarParams (00000069·0000006a): flags, panda param 12, openpilot longitudinal
    self.assertEqual(CP.flags, 134906240)
    self.assertEqual([(str(c.safetyModel), c.safetyParam) for c in CP.safetyConfigs], [("hyundai", 12)])
    self.assertTrue(CP.openpilotLongitudinalControl)
    self.assertFalse(CP.pcmCruise)
    RI = RadarInterface(CP)
    self.assertTrue(RI.denso)
    self.assertEqual((RI.rcp.dbc_name, RI.rcp.bus, RI.trigger_msg), (DENSO_DBC, 1, 0x507))

  def test_only_the_radar_fields_change(self):
    for alpha_long in (False, True):
      for moved in (False, True):
        with_denso = sorento_params(sorento_fingerprint(), alpha_long, moved)
        without = sorento_params(sorento_fingerprint(denso=False), alpha_long, moved)
        self.assertTrue(with_denso.kovaFlags & HyundaiKovaFlags.DENSO_RADAR)
        self.assertFalse(without.kovaFlags & HyundaiKovaFlags.DENSO_RADAR)
        self.assertTrue(without.radarUnavailable)
        self.assertFalse(with_denso.radarUnavailable)
        self.assertEqual(without_radar_fields(with_denso), without_radar_fields(without))

  def test_off_without_every_slot_with_8_bytes_on_bus_1(self):
    variants = [sorento_fingerprint(denso=False)]
    variants += [sorento_fingerprint(skip=addr) for addr in DENSO_ADDRS]  # one slot missing
    variants += [sorento_fingerprint(length=1), sorento_fingerprint(length=4)]  # as 0x500 / 0x507 on buses 0 and 2
    variants += [sorento_fingerprint(bus=0), sorento_fingerprint(bus=2)]  # 8 bytes, but not on bus 1
    for addr in DENSO_ADDRS:
      fp = sorento_fingerprint()
      fp[DENSO_BUS][addr] = 1
      variants.append(fp)
    for fingerprint in variants:
      CP = sorento_params(fingerprint)
      self.assertFalse(CP.kovaFlags & HyundaiKovaFlags.DENSO_RADAR)
      self.assertTrue(CP.radarUnavailable)
      RI = RadarInterface(CP)
      self.assertFalse(RI.denso)
      self.assertIsNone(RI.rcp)

  def test_mando_dbc_and_canfd_cars_unchanged(self):
    denso_bus1 = {addr: 8 for addr in DENSO_ADDRS}
    for platform in CAR:
      canfd = bool(platform.config.flags & HyundaiFlags.CANFD)
      if not canfd and Bus.radar not in DBC[platform]:
        continue
      for alpha_long in (False, True):
        fingerprint = gen_empty_fingerprint()
        fingerprint[1].update(denso_bus1)
        with_frames = CarInterface.get_params(platform, fingerprint, [], alpha_long, False, False)
        self.assertFalse(with_frames.kovaFlags & HyundaiKovaFlags.DENSO_RADAR, platform)
        # the stock rule as before: with 0x500 on bus 1 the radar is there exactly when the platform has a radar DBC
        self.assertEqual(with_frames.radarUnavailable, Bus.radar not in DBC[platform], platform)
        RI = RadarInterface(with_frames)
        self.assertFalse(RI.denso, platform)
        if Bus.radar in DBC[platform]:
          self.assertEqual(RI.rcp.dbc_name, DBC[platform][Bus.radar], platform)

  def test_can_platforms_without_radar_dbc_follow_the_fingerprint(self):
    for platform in CAR:
      if platform.config.flags & HyundaiFlags.CANFD or Bus.radar in DBC[platform]:
        continue
      for denso in (False, True):
        fingerprint = gen_empty_fingerprint()
        if denso:
          fingerprint[1].update({addr: 8 for addr in DENSO_ADDRS})
        CP = CarInterface.get_params(platform, fingerprint, [], True, False, False)
        self.assertEqual(bool(CP.kovaFlags & HyundaiKovaFlags.DENSO_RADAR), denso, platform)
        self.assertEqual(CP.radarUnavailable, not denso, platform)

  def test_generated_dbc_is_carrots(self):
    content = get_generated_dbcs()[DENSO_DBC]
    self.assertEqual(hashlib.sha256(content.encode()).hexdigest(), CARROT_DBC_SHA256)


class TestDensoDecode(unittest.TestCase):
  def setUp(self):
    self.feed = DensoFeed(sorento_params(sorento_fingerprint()))
    self.feed.check()

  def test_recorded_cycle(self):
    rr = self.feed.points(CYCLE_69)
    self.assertTrue(errors_clear(rr))
    got = sorted((round(p.dRel, 4), round(p.yRel, 4), round(p.vRel, 4)) for p in rr.points)
    self.assertEqual(got, sorted(CYCLE_69_POINTS))

  def test_distance_and_side_limits_after_the_scale(self):
    slots = [obj(409.55),  # an empty slot's distance with state 3: 327.64 m after the scale
             obj(406.25),  # 325.0 m: out
             obj(406.24375, 1.0),  # 324.995 m: in
             obj(0.25, 2.0),  # 0.2 m: out
             obj(0.25625, 3.0),  # 0.205 m: in
             obj(30.0, 6.0, -1.0),  # |yRel| 6 m: in
             obj(30.0, -6.0625),  # out
             obj(50.0, 0.5, 1.25, state=2)]  # not confirmed
    rr = self.feed.points(slots)
    got = sorted((round(p.dRel, 4), round(p.yRel, 4), round(p.vRel, 4)) for p in rr.points)
    self.assertEqual(got, sorted([(324.995, -1.0, 0.0), (0.205, -3.0, 0.0), (24.0, -6.0, -0.8)]))

  def test_track_id_kept_while_the_slot_is_filled(self):
    first = self.feed.points([obj(20.0, 0.5, -1.0)] + [EMPTY] * 7).points[0].trackId
    second = self.feed.points([obj(19.95, 0.5, -1.0)] + [EMPTY] * 7).points[0].trackId
    self.assertEqual(first, second)
    self.assertEqual(len(self.feed.points([EMPTY] * 8).points), 0)
    third = self.feed.points([obj(19.9, 0.5, -1.0)] + [EMPTY] * 7).points[0].trackId
    self.assertNotEqual(third, first)


class TestDensoContentCheck(unittest.TestCase):
  def test_no_points_while_checked_then_points(self):
    feed = DensoFeed(sorento_params(sorento_fingerprint()))
    outs = []
    for _ in range(DENSO_CHECK_CYCLES):
      outs += feed.cycle([obj(20.0)] + [EMPTY] * 7)
    self.assertEqual(len(outs), DENSO_CHECK_CYCLES)
    self.assertTrue(all(len(o.points) == 0 and errors_clear(o) for o in outs))
    self.assertEqual(len(feed.points([obj(20.0)] + [EMPTY] * 7).points), 1)

  def test_other_pattern_in_the_first_2_s_turns_it_off_for_the_drive(self):
    bad_slots = (obj(20.0, state=2),  # a state other than 0 and 3
                 obj(0.0, state=0),  # an empty state with a distance other than raw 0xfff8 (a Mando frame read as Denso)
                 obj(204.7, state=0))
    for bad in bad_slots:
      for at in (0, DENSO_CHECK_CYCLES - 1):
        feed = DensoFeed(sorento_params(sorento_fingerprint()))
        outs = feed.check(at)
        outs += feed.cycle([bad] + [EMPTY] * 7)
        for _ in range(200):
          outs += feed.cycle([obj(20.0)] + [obj(30.0, 1.0)] + [EMPTY] * 6)
        self.assertTrue(feed.RI.denso_off)
        self.assertGreater(len(outs), 200)
        self.assertTrue(all(len(o.points) == 0 and errors_clear(o) for o in outs), (bad, at))

  def test_other_state_after_the_check_is_only_not_an_object(self):
    feed = DensoFeed(sorento_params(sorento_fingerprint()))
    feed.check()
    rr = feed.points([obj(20.0, state=2), obj(30.0)] + [EMPTY] * 6)
    self.assertFalse(feed.RI.denso_off)
    self.assertEqual([round(p.dRel, 3) for p in rr.points], [24.0])


class TestDensoMissing(unittest.TestCase):
  def setUp(self):
    self.feed = DensoFeed(sorento_params(sorento_fingerprint()))
    self.feed.check()
    self.assertEqual(len(self.feed.points([obj(20.0), obj(30.0)] + [EMPTY] * 6).points), 2)

  def test_cycle_without_a_slot_has_no_points(self):
    for skip in DENSO_ADDRS[:-1]:  # the last one ends the cycle
      rr = self.feed.points([obj(20.0), obj(30.0)] + [EMPTY] * 6, skip=(skip,))
      self.assertEqual(len(rr.points), 0)
      self.assertTrue(errors_clear(rr))
      # the next whole cycle has them again
      self.assertEqual(len(self.feed.points([obj(20.0), obj(30.0)] + [EMPTY] * 6).points), 2)

  def test_silent_radar_gives_empty_data_without_errors(self):
    outs = [o for o in (self.feed.step([]) for _ in range(200)) if o is not None]
    self.assertEqual(len(outs), (200 - DENSO_IDLE_FRAMES) // DENSO_IDLE_PERIOD + 1)
    self.assertTrue(all(len(o.points) == 0 and errors_clear(o) for o in outs))
    self.assertEqual(len(self.feed.points([obj(20.0), obj(30.0)] + [EMPTY] * 6).points), 2)

  def test_frames_of_another_bus_do_not_count(self):
    msgs = [CanData(addr, bytes.fromhex(EMPTY_HEX), 0) for addr in DENSO_ADDRS]
    outs = [o for o in (self.feed.step(msgs) for _ in range(50)) if o is not None]
    self.assertTrue(all(len(o.points) == 0 and errors_clear(o) for o in outs))
    self.assertEqual(len(outs), (50 - DENSO_IDLE_FRAMES) // DENSO_IDLE_PERIOD + 1)


if __name__ == "__main__":
  unittest.main()
