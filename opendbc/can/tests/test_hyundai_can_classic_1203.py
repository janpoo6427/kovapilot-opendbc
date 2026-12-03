"""KOVA kova_miciapply_1203: Hyundai classic CAN (hyundai_can_generated) checksums and counters in the packer
(opendbc #3828 91bcc3fa, #4079 1a92e62c). The parser leaves them unchecked on this DBC (some cars do not set them), like
before, and the C (Cython) loops give the Python code's results also when the checks run (split WHL_SPD11 counter)."""
import random
import unittest

from opendbc.can import CANPacker, CANParser, native
from opendbc.can.dbc import DBC, SignalType
from opendbc.car import structs
from opendbc.car.hyundai import hyundaican
from opendbc.car.hyundai.values import CAR

DBC_NAME = "hyundai_can_generated"
EMS16, TCS13, SCC12, WHL_SPD11, CLU11 = 0x260, 0x394, 0x421, 0x386, 0x4F1


def ref_checksum(addr, dat):
  # the 4 bit checksum the safety tests made by hand before #3828 (opendbc/safety/tests/test_hyundai.py checksum()),
  # on a frame whose checksum bits are 0
  chksum = 0
  if addr == WHL_SPD11:
    for i, b in enumerate(dat):
      for j in range(8):
        if (i != 1 or j < 6) and (i != 3 or j < 6) and (i != 5 or j < 6) and (i != 7 or j < 6):
          chksum += (b >> j) & 1
    chksum = (chksum ^ 9) & 0xF
    ret = bytearray(dat)
    ret[5] |= (chksum & 0x3) << 6
    ret[7] |= (chksum & 0xc) << 4
    return bytes(ret)
  for i, b in enumerate(dat):
    if addr in (EMS16, SCC12) and i == 7:
      b &= 0x0F if addr == SCC12 else 0xF0
    elif addr == TCS13 and i == 6:
      b &= 0xF0
    elif addr == TCS13 and i == 7:
      continue
    chksum += sum(divmod(b, 16))
  chksum = (16 - chksum) % 16
  ret = bytearray(dat)
  ret[6 if addr == TCS13 else 7] |= chksum << (4 if addr == SCC12 else 0)
  return bytes(ret)


CHECKSUM_BITS = {EMS16: {7: 0x0F}, TCS13: {6: 0x0F}, SCC12: {7: 0xF0}, WHL_SPD11: {5: 0xC0, 7: 0xC0}}


def cleared(addr, dat):
  out = bytearray(dat)
  for i, m in CHECKSUM_BITS[addr].items():
    out[i] &= ~m & 0xFF
  return bytes(out)


def random_values(rng, msg, skip=()):
  vals = {}
  for name, sig in msg.sigs.items():
    if name in skip or sig.type != SignalType.DEFAULT:
      continue
    if rng.random() < 0.8:
      vals[name] = rng.randint(0, (1 << sig.size) - 1) * sig.factor + sig.offset
  return vals


def counter_of(addr, vl):
  if addr == WHL_SPD11:
    return int(vl["WHL_SPD_AliveCounter_LSB"]) | (int(vl["WHL_SPD_AliveCounter_MSB"]) << 2)
  name = {EMS16: "AliveCounter", TCS13: "AliveCounterTCS", SCC12: "CR_VSM_Alive", CLU11: "CF_Clu_AliveCnt1"}[addr]
  return int(vl[name])


class TestHyundaiCanClassic(unittest.TestCase):
  def test_signal_types(self):
    dbc = DBC(DBC_NAME)
    state = dbc.checksum_state
    assert state is not None
    self.assertTrue(state.ignore_checksum and state.ignore_counter)
    checksums = {(m.address, s.name) for m in dbc.msgs.values() for s in m.sigs.values() if s.calc_checksum}
    self.assertLessEqual({(EMS16, "Checksum"), (TCS13, "CheckSum_TCS3"), (SCC12, "CR_VSM_ChkSum"),
                          (WHL_SPD11, "WHL_SPD_Checksum_LSB"), (WHL_SPD11, "WHL_SPD_Checksum_MSB")}, checksums)
    whl = dbc.addr_to_msg[WHL_SPD11].sigs
    self.assertEqual((whl["WHL_SPD_AliveCounter_LSB"].counter_shift, whl["WHL_SPD_AliveCounter_MSB"].counter_shift), (0, 2))
    self.assertEqual({whl["WHL_SPD_AliveCounter_LSB"].max_counter, whl["WHL_SPD_AliveCounter_MSB"].max_counter}, {15})

  def test_packer_checksums_match_the_safety_tests(self):
    rng = random.Random(1203)
    packer = CANPacker(DBC_NAME)
    dbc = packer.dbc
    for addr in (EMS16, TCS13, SCC12, WHL_SPD11):
      for _ in range(500):
        dat = packer.pack(addr, random_values(rng, dbc.addr_to_msg[addr]))
        with self.subTest(addr=hex(addr)):
          self.assertEqual(bytes(dat), ref_checksum(addr, cleared(addr, dat)))

  def test_packer_counts(self):
    packer = CANPacker(DBC_NAME)
    for addr, max_counter in ((EMS16, 3), (TCS13, 7), (SCC12, 15), (CLU11, 15), (WHL_SPD11, 15)):
      parser = CANParser(DBC_NAME, [(addr, 0)], 0)
      state = parser.message_states[addr]
      state.ignore_checksum = state.ignore_counter = False  # the checks the panda does
      for i in range(3 * (max_counter + 1)):
        updated = parser.update([(i * 10_000_000, [packer.make_can_msg(addr, 0, {})])])
        self.assertEqual(updated, {addr})
        self.assertEqual(counter_of(addr, parser.vl[addr]), i % (max_counter + 1))
      self.assertEqual(state.counter_fail, 0)
      self.assertTrue(parser.can_valid)

  def test_parser_does_not_check_by_default(self):
    # like before #3828: no checksum or counter check on this DBC, bad frames still update the values
    rng = random.Random(4079)
    parser = CANParser(DBC_NAME, [(addr, 0) for addr in (EMS16, TCS13, SCC12, WHL_SPD11, CLU11)], 0)
    for i in range(200):
      frames = [(addr, bytes(rng.getrandbits(8) for _ in range(DBC(DBC_NAME).addr_to_msg[addr].size)), 0)
                for addr in (EMS16, TCS13, SCC12, WHL_SPD11, CLU11)]
      self.assertEqual(parser.update([(i * 10_000_000, frames)]), {EMS16, TCS13, SCC12, WHL_SPD11, CLU11})
    self.assertTrue(all(st.counter_fail == 0 for st in parser.message_states.values()))
    self.assertTrue(parser.can_valid)

  def test_parser_split_counter_checked(self):
    # WHL_SPD11: the 4 bit counter is LSB | MSB << 2, a repeated value is a bad counter
    packer = CANPacker(DBC_NAME)
    parser = CANParser(DBC_NAME, [(WHL_SPD11, 0)], 0)
    state = parser.message_states[WHL_SPD11]
    state.ignore_checksum = state.ignore_counter = False
    t = 0
    for _ in range(20):
      t += 10_000_000
      parser.update([(t, [packer.make_can_msg(WHL_SPD11, 0, {})])])
    self.assertEqual(state.counter_fail, 0)
    stale = packer.make_can_msg(WHL_SPD11, 0, {"WHL_SPD_AliveCounter_LSB": 1, "WHL_SPD_AliveCounter_MSB": 2})
    for _ in range(10):
      t += 10_000_000
      parser.update([(t, [stale])])
    self.assertEqual(state.counter_fail, 5)
    self.assertFalse(parser.can_valid)

  def test_explicit_counter_kept(self):
    packer = CANPacker(DBC_NAME)
    addr, dat, bus = packer.make_can_msg("CLU11", 0, {"CF_Clu_AliveCnt1": 9})
    self.assertEqual((dat[3] >> 4) & 0xF, 9)
    self.assertEqual(packer.counters[CLU11], 9)
    _, dat, _ = packer.make_can_msg("WHL_SPD11", 0, {"WHL_SPD_AliveCounter_LSB": 3, "WHL_SPD_AliveCounter_MSB": 1})
    self.assertEqual(packer.counters[WHL_SPD11], 3 | (1 << 2))

  def test_scc12_checksum_same_as_the_old_hand_formula(self):
    # hyundaican.create_acc_commands made CR_VSM_ChkSum by hand before #3828: 0x10 - (sum of nibbles % 0x10), 4 bits
    rng = random.Random(3828)
    packer = CANPacker(DBC_NAME)
    hud = structs.CarControl().hudControl
    for fp, flags in ((CAR.HYUNDAI_KONA_EV, 0), (CAR.HYUNDAI_IONIQ, 0)):
      CP = structs.CarParams(carFingerprint=fp, flags=flags)
      for _ in range(300):
        hud.leadDistanceBars = rng.randint(0, 3)
        hud.leadVisible = rng.random() < 0.5
        cmds = hyundaican.create_acc_commands(packer, rng.random() < 0.7, rng.uniform(-3.5, 2.0), rng.uniform(0, 3), rng.randint(0, 1000),
                                              hud, rng.randint(0, 200), rng.random() < 0.2, rng.random() < 0.2, rng.random() < 0.5, CP)
        dat = next(d for a, d, b in cmds if a == SCC12)
        base = cleared(SCC12, dat)
        s = sum(sum(divmod(b, 16)) for b in base)
        old = bytearray(base)
        old[7] |= ((0x10 - s % 0x10) & 0xF) << 4
        self.assertEqual(dat, bytes(old))


@unittest.skipIf(native.update is None, f"can_native_pyx not built: {native.IMPORT_ERROR}")
class TestHyundaiCanClassicNative(unittest.TestCase):
  # the C loops and the Python code, frame by frame, with the checks the panda does (the parser default skips them)
  def test_parser_same_as_python_checked(self):
    rng = random.Random("classic")
    dbc = DBC(DBC_NAME)
    addrs = sorted(a for a, m in dbc.addr_to_msg.items() if m.size <= 64)
    pc, pp = CANParser(DBC_NAME, [(a, 0) for a in addrs], 0), CANParser(DBC_NAME, [(a, 0) for a in addrs], 0)
    for p in (pc, pp):
      for st in p.message_states.values():
        st.ignore_checksum = st.ignore_counter = False
    packer = CANPacker(DBC_NAME)
    checked = [a for a in addrs if any(s.type != SignalType.DEFAULT for s in dbc.addr_to_msg[a].sigs.values())]
    t = 0
    for _ in range(3000):
      t += rng.choice([1, 5_000_000, 10_000_000])
      frames = []
      for addr in rng.sample(checked, k=rng.randint(1, len(checked))) + rng.sample(addrs, k=3):
        r = rng.random()
        if r < 0.7:
          dat = bytes(packer.pack_python(addr, random_values(rng, dbc.addr_to_msg[addr])))
        else:
          dat = bytes(rng.getrandbits(8) for _ in range(dbc.addr_to_msg[addr].size))
        frames.append((addr, dat, 0))
      self.assertEqual(pc.update([(t, frames)]), pp.update_python([(t, frames)]))
      for a in addrs:
        sc, sp = pc.message_states[a], pp.message_states[a]
        self.assertEqual(repr((sc.vals, sc.counter, sc.counter_fail, list(sc.timestamps))),
                         repr((sp.vals, sp.counter, sp.counter_fail, list(sp.timestamps))))
      self.assertEqual(pc.can_valid, pp.can_valid)

  def test_packer_same_as_python(self):
    rng = random.Random("classic pack")
    pc, pp = CANPacker(DBC_NAME), CANPacker(DBC_NAME)
    addrs = sorted(pc.dbc.addr_to_msg)
    for _ in range(4000):
      addr = rng.choice(addrs)
      msg = pc.dbc.addr_to_msg[addr]
      vals = random_values(rng, msg)
      for name, sig in msg.sigs.items():
        if sig.type == SignalType.COUNTER and rng.random() < 0.3:
          vals[name] = rng.randint(0, (1 << sig.size) - 1)
      self.assertEqual(bytes(pc.pack(addr, vals)), bytes(pp.pack_python(addr, vals)), (hex(addr), vals))
      self.assertEqual(pc.counters, pp.counters)


if __name__ == "__main__":
  unittest.main()
