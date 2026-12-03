"""KOVA kova_cpu50impl_1202: the C loops (can_native_pyx) give the Python code's results, bit for bit."""
import math
import random

import numpy as np
import pytest

from opendbc.can import CANPacker, CANParser, native
from opendbc.can import parser as parser_mod
from opendbc.can.dbc import DBC

pytestmark = pytest.mark.skipif(native.update is None, reason=f"can_native_pyx not built: {native.IMPORT_ERROR}")

DBCS = [
  ("hyundai_canfd_generated", 0),  # Hyundai CAN-FD CRC16 in C
  ("hyundai_canfd_radar_group3_generated", 0),
  ("toyota_nodsu_pt_generated", 0),  # checksum through the Python function
  ("honda_civic_touring_2016_can_generated", 0),
  ("hyundai_can_generated", 0),  # Hyundai classic CAN: several checksums and a split counter in a message
]


def state_of(p):
  out = {}
  for addr, st in p.message_states.items():
    out[addr] = (st.vals, st.all_vals, list(st.timestamps), st.counter, st.counter_fail, st.first_seen_nanos,
                 st.frequency, st.timeout_threshold, st.last_warning_log_nanos)
  vl = {k: dict(v) for k, v in dict.items(p.vl)}
  vl_all = {k: {s: list(x) for s, x in v.items()} for k, v in p.vl_all.items()}
  ts = {k: dict(v) for k, v in p.ts_nanos.items()}
  return out, vl, vl_all, ts, p.last_nonempty_nanos, p._last_update_nanos


def same_floats(a, b):
  # exact: same bits (NaN payloads included) and same Python types
  assert repr(a) == repr(b)


def random_frames(rng, dbc, packer, addrs, bus, t):
  frames = []
  for addr in rng.sample(addrs, k=min(len(addrs), rng.randint(1, 12))):
    msg = dbc.addr_to_msg[addr]
    r = rng.random()
    if r < 0.6:
      vals = {}
      for name, sig in msg.sigs.items():
        if rng.random() < 0.7:
          span = (1 << min(sig.size, 40)) * sig.factor
          vals[name] = rng.uniform(-span, span) + sig.offset
      dat = bytes(packer.pack_python(addr, vals))
    elif r < 0.8:
      dat = bytes(rng.getrandbits(8) for _ in range(msg.size))
    elif r < 0.9:
      dat = bytes(rng.getrandbits(8) for _ in range(rng.randint(0, msg.size)))  # short frame
    else:
      dat = bytearray(rng.getrandbits(8) for _ in range(msg.size))
    frames.append((addr, dat, bus if rng.random() < 0.9 else bus + 1))
  if rng.random() < 0.05:
    frames.append((0x7ff, b"\x00" * 8, bus))  # not in the parser
  return frames


@pytest.mark.parametrize("dbc_name,bus", DBCS)
def test_parser_same_as_python(dbc_name, bus):
  rng = random.Random(dbc_name)
  dbc = DBC(dbc_name)
  addrs = sorted(a for a, m in dbc.addr_to_msg.items() if m.size <= 64)[:40]
  messages = [(a, rng.choice([0, 10, 50, 100, float('nan')])) for a in addrs]
  pc, pp = CANParser(dbc_name, messages, bus), CANParser(dbc_name, messages, bus)
  for a in addrs[:3]:
    pc.message_states[a].ignore_counter = pp.message_states[a].ignore_counter = True
  packer = CANPacker(dbc_name)
  t = 1_000_000_000
  for _ in range(3000):
    t += rng.choice([0, 1, 5_000_000, 10_000_000, 2_000_000_000])
    strings = [(t + i, random_frames(rng, dbc, packer, addrs, bus, t)) for i in range(rng.choice([0, 1, 1, 1, 2, 3]))]
    if rng.random() < 0.05:
      strings = [(t, [])]
    upd_c = pc.update(strings)
    upd_p = pp.update_python(strings)
    assert upd_c == upd_p
    same_floats(state_of(pc), state_of(pp))
    assert pc.can_valid == pp.can_valid
    assert pc.bus_timeout == pp.bus_timeout


@pytest.mark.parametrize("dbc_name,bus", DBCS)
def test_packer_same_as_python(dbc_name, bus):
  rng = random.Random("pack" + dbc_name)
  pc, pp = CANPacker(dbc_name), CANPacker(dbc_name)
  addrs = sorted(a for a, m in pc.dbc.addr_to_msg.items() if m.sigs)
  kinds = [lambda s: rng.uniform(-1, 1) * (1 << min(s.size + 1, 60)) * s.factor + s.offset,
           lambda s: float(rng.randint(-3, 3)), lambda s: rng.randint(-(1 << 54), 1 << 54), lambda s: rng.random() < 0.5,
           lambda s: np.float64(rng.uniform(-300, 300)), lambda s: np.float32(rng.uniform(-300, 300)),
           lambda s: np.int64(rng.randint(-1000, 1000)), lambda s: rng.choice([0.5, -0.5, 1.5, 2.5, -1e-300, 1e18, -1e18]),
           lambda s: rng.choice([math.nan, math.inf, -math.inf])]
  for _ in range(4000):
    addr = rng.choice(addrs)
    msg = pc.dbc.addr_to_msg[addr]
    names = list(msg.sigs) + (["NOT_A_SIGNAL"] if rng.random() < 0.02 else [])
    vals = {}
    for n in rng.sample(names, k=rng.randint(0, len(names))):
      s = msg.sigs.get(n) or next(iter(msg.sigs.values()))
      vals[n] = rng.choice(kinds if rng.random() < 0.03 else kinds[:-1])(s)
    res = []
    for fn in (pc.pack, pp.pack_python):
      try:
        res.append(("ok", bytes(fn(addr, vals))))
      except Exception as e:  # the same error both ways
        res.append((type(e).__name__, str(e)))
    assert res[0] == res[1], (addr, vals)
    assert pc.counters == pp.counters
  assert pc.pack(0x12345678, {}) == pp.pack_python(0x12345678, {}) == bytearray()


def test_make_can_msg_uses_native():
  p = CANPacker("hyundai_canfd_generated")
  assert native.BACKEND == "cython"
  addr, dat, bus = p.make_can_msg("LKAS", 0, {"LKA_MODE": 2})
  q = CANPacker("hyundai_canfd_generated")
  assert (addr, dat, bus) == (addr, bytes(q.pack_python(addr, {"LKA_MODE": 2})), 0)


def test_constants_match():
  # the C loop hardcodes MAX_BAD_COUNTER
  assert parser_mod.MAX_BAD_COUNTER == 5
