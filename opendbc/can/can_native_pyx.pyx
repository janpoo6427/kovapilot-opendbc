# cython: language_level=3, cdivision=False
# (bounds and negative index checks stay on: Python objects are indexed like Python, e.g. a short `entry` raises IndexError)
"""KOVA kova_cpu50impl_1202: C loops for CANParser.update (parser.py) and CANPacker.pack (packer.py).

Every step is the Python code's step in the same order with the same results:
- raw bits, sign, value = raw * factor + offset in IEEE double (built with -ffp-contract=off: no fused multiply-add)
- checksum (Hyundai CAN-FD CRC16 in C, others call the Python function), counter checks, rate limited logs
- MessageState vals/all_vals/timestamps/counter/counter_fail/first_seen_nanos, frequency learning (its Python method)
- CANParser vl/vl_all/ts_nanos, last_nonempty_nanos, _last_update_nanos, the returned set
- CANPacker bytes, counters, unknown message/signal logs
Anything outside the fast cases (signals over 63 bits, other value types, non-finite or huge values, other data types)
takes the Python code for that part, so errors and results stay the same.
"""
from libc.stdint cimport uint64_t, int64_t, uint8_t, uint16_t
from libc.math cimport floor, isfinite, fabs
from cpython.bytes cimport PyBytes_AS_STRING, PyBytes_GET_SIZE
from cpython.bytearray cimport PyByteArray_AS_STRING, PyByteArray_GET_SIZE
from cpython.list cimport PyList_GET_SIZE
from cpython.dict cimport PyDict_GetItem
from cpython.ref cimport PyObject

import math
import numpy as np

from opendbc.car.carlog import carlog
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

cdef uint16_t CRC16[256]
for _i in range(256):
  CRC16[_i] = CRC16_XMODEM[_i]

cdef object NP_FLOAT64 = np.float64
cdef int COUNTER = 1  # SignalType.COUNTER
cdef object _py_set_value = None
cdef object LIM62 = int("4611686018427387904")  # 2 ** 62 as a Python int
cdef object LIM53 = int("9007199254740992")  # 2 ** 53


cdef uint16_t hkg_crc(const uint8_t* d, Py_ssize_t n, uint64_t address) noexcept:
  # hyundaicanfd.hkg_can_fd_checksum
  cdef unsigned int crc = 0
  cdef Py_ssize_t i
  for i in range(2, n):
    crc = ((crc << 8) ^ CRC16[((crc >> 8) ^ d[i]) & 0xFF]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16[((crc >> 8) ^ (address & 0xFF)) & 0xFF]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16[((crc >> 8) ^ ((address >> 8) & 0xFF)) & 0xFF]) & 0xFFFF
  if n == 8:
    crc ^= 0x5F29
  elif n == 16:
    crc ^= 0x041D
  elif n == 24:
    crc ^= 0x819D
  elif n == 32:
    crc ^= 0x9F5B
  return <uint16_t>crc


cdef class SigPlan:
  cdef object sig, name
  cdef int lsb, msb, size, sig_type
  cdef bint little, is_signed, fast, fast_value, hkg, is_counter_name
  cdef double factor, offset
  cdef object calc_checksum, max_counter
  cdef int counter_shift

  def __init__(self, sig):
    self.sig = sig
    self.name = sig.name
    self.lsb = sig.lsb
    self.msb = sig.msb
    self.size = sig.size
    self.sig_type = sig.type
    self.little = sig.is_little_endian
    self.is_signed = sig.is_signed
    self.calc_checksum = sig.calc_checksum
    self.max_counter = sig.max_counter
    self.counter_shift = sig.counter_shift
    self.hkg = sig.calc_checksum is hkg_can_fd_checksum
    self.is_counter_name = sig.name == "COUNTER"
    # raw value in C: 1..62 bits (sign step stays inside int64) and lsb/msb inside 64 bytes
    self.fast = 0 < sig.size <= 62 and 0 <= sig.lsb < 512 and 0 <= sig.msb < 512
    # value in C: factor and offset are Python floats (DBC parser), so raw * factor + offset is float math in Python too
    self.fast_value = self.fast and type(sig.factor) is float and type(sig.offset) is float
    self.factor = sig.factor if self.fast_value else 0.0
    self.offset = sig.offset if self.fast_value else 0.0


cdef bint raw_bits(const uint8_t* dat, Py_ssize_t n, SigPlan s, uint64_t* out) noexcept:
  # dbc.Signal.get_raw_value; False when a part would need a negative shift (Python raises, let it)
  cdef uint64_t ret = 0, d
  cdef int i = s.msb // 8
  cdef int bits = s.size, lsb, msb, size
  while 0 <= i < n and bits > 0:
    lsb = s.lsb if (s.lsb // 8) == i else i * 8
    msb = s.msb if (s.msb // 8) == i else (i + 1) * 8 - 1
    size = msb - lsb + 1
    if size <= 0 or size > 8 or bits - size < 0 or lsb - i * 8 < 0:
      return False
    d = (dat[i] >> (lsb - i * 8)) & ((1 << size) - 1)
    ret |= d << (bits - size)
    bits -= size
    i = i - 1 if s.little else i + 1
  out[0] = ret
  return True


cdef class StatePlan:
  cdef object state
  cdef list sigs  # SigPlan
  cdef list names
  cdef Py_ssize_t n

  def __init__(self, state):
    self.state = state
    self.sigs = [SigPlan(s) for s in state.signals]
    self.names = [s.name for s in state.signals]
    self.n = len(self.sigs)


cdef StatePlan state_plan(dict plans, object address, object state):
  cdef PyObject* p = PyDict_GetItem(plans, address)
  cdef StatePlan plan
  if p != NULL:
    plan = <StatePlan>p
    if plan.state is state and plan.n == len(state.signals):
      return plan
  plan = StatePlan(state)
  plans[address] = plan
  return plan


cdef object raw_python(SigPlan s, object dat):
  tmp = s.sig.get_raw_value(dat)
  if s.is_signed:
    tmp -= ((tmp >> (s.size - 1)) & 0x1) * ((<object>1) << s.size)
  return tmp


cdef bint parse(object state, StatePlan plan, object nanos, object dat, const uint8_t* buf, Py_ssize_t n) except -1:
  # parser.MessageState.parse
  cdef list tmp_vals = [0.0] * plan.n
  cdef bint checksum_failed = False, counter_failed = False
  cdef bint ignore_checksum = state.ignore_checksum, ignore_counter = state.ignore_counter
  cdef Py_ssize_t i
  cdef SigPlan s
  cdef uint64_t raw
  cdef int64_t tmp_c
  cdef double v
  cdef bint have_c
  cdef object tmp, expected
  cdef object counter = 0
  cdef SigPlan counter_sig = None

  if state.first_seen_nanos == 0:
    state.first_seen_nanos = nanos

  for i in range(plan.n):
    s = <SigPlan>plan.sigs[i]
    have_c = s.fast and raw_bits(buf, n, s, &raw)
    if have_c:
      tmp_c = <int64_t>raw
      if s.is_signed:
        tmp_c -= <int64_t>((raw >> (s.size - 1)) & 0x1) * ((<int64_t>1) << s.size)
      tmp = None
    else:
      tmp = raw_python(s, dat)

    if not ignore_checksum and s.calc_checksum is not None:
      if s.hkg:
        expected = hkg_crc(buf, n, <uint64_t>state.address)
      else:
        expected = s.calc_checksum(state.address, s.sig, bytearray(dat))
      if tmp is None:
        tmp = tmp_c
      if tmp != expected:
        checksum_failed = True
        state.rate_limited_log(nanos, f"checksum failed: received {hex(tmp)}, calculated {hex(expected)}")

    if s.sig_type == COUNTER:  # COUNTER, which may be split across signals (parser.py)
      if tmp is None:
        tmp = tmp_c
      counter = counter | (tmp << s.counter_shift)
      counter_sig = s

    if have_c and s.fast_value:
      v = <double>tmp_c * s.factor
      v = v + s.offset
      tmp_vals[i] = v
    else:
      if tmp is None:
        tmp = tmp_c
      tmp_vals[i] = tmp * s.sig.factor + s.sig.offset

  if not ignore_counter and counter_sig is not None:
    counter_failed = not update_counter(state, counter, counter_sig.max_counter)

  # must have good counter and checksum to update data
  if checksum_failed or counter_failed:
    return False

  vals = state.vals
  if not vals:
    state.vals = vals = [0.0] * len(state.signals)
    state.all_vals = [[] for _ in state.signals]
  cdef list all_vals = state.all_vals
  for i in range(plan.n):
    v_obj = tmp_vals[i]
    vals[i] = v_obj
    all_vals[i].append(v_obj)

  timestamps = state.timestamps
  timestamps.append(nanos)

  if state.frequency < 1e-5 and len(timestamps) >= 3:
    state.learn_frequency()
  return True


cdef inline bint update_counter(object state, object cur_count, object max_counter) except -1:
  # parser.MessageState.update_counter (MAX_BAD_COUNTER = 5)
  cdef object counter_fail = state.counter_fail
  if (state.counter + 1) % (max_counter + 1) != cur_count:
    counter_fail = min(counter_fail + 1, 5)
    state.counter_fail = counter_fail
  elif counter_fail > 0:
    counter_fail = counter_fail - 1
    state.counter_fail = counter_fail
  state.counter = cur_count
  return counter_fail < 5


def update(parser, strings):
  """CANParser.update after `strings` is a list of (nanos, frames)."""
  cdef dict vl_all = parser.vl_all
  vl = parser.vl  # VLDict (dict subclass): read with PyDict_GetItem like dict.__getitem__, the key is there
  cdef dict ts_nanos = parser.ts_nanos
  cdef dict states = parser.message_states
  cdef dict plans
  cdef StatePlan plan
  cdef Py_ssize_t i, n
  cdef const uint8_t* buf
  cdef bint bus_empty
  cdef dict vl_addr, ts_addr
  cdef PyObject* pv
  cdef list vals, all_vals

  plans = parser.__dict__.get('_native_plans')
  if plans is None:
    plans = {}
    parser._native_plans = plans

  for addr in parser.addresses:
    for lst in vl_all[addr].values():
      lst.clear()

  bus = parser.bus
  updated_addrs = set()
  for entry in strings:
    t = entry[0]
    frames = entry[1]
    bus_empty = True
    for address, dat, src in frames:
      if src != bus:
        continue
      bus_empty = False
      state = states.get(address)
      if state is None or len(dat) > 64:
        continue
      if type(dat) is bytes:
        buf = <const uint8_t*>PyBytes_AS_STRING(dat)
        n = PyBytes_GET_SIZE(dat)
      elif type(dat) is bytearray:
        buf = <const uint8_t*>PyByteArray_AS_STRING(dat)
        n = PyByteArray_GET_SIZE(dat)
      else:
        if state.parse(t, dat):
          updated_addrs.add(address)
          store(state, vl[address], vl_all[address], ts_nanos[address])
        continue
      plan = state_plan(plans, address, state)
      if parse(state, plan, t, dat, buf, n):
        updated_addrs.add(address)
        pv = PyDict_GetItem(vl, address)
        vl_addr = <dict>pv if pv != NULL else vl[address]
        vl_all_addr = vl_all[address]
        ts_addr = <dict>ts_nanos[address]
        vals = state.vals
        all_vals = state.all_vals
        ts_last = state.timestamps[-1]
        for i in range(plan.n):
          name = plan.names[i]
          vl_addr[name] = vals[i]
          vl_all_addr[name] = all_vals[i]
          ts_addr[name] = ts_last

    if not bus_empty:
      parser.last_nonempty_nanos = t

    parser._last_update_nanos = t

  return updated_addrs


cdef store(object state, object vl_addr, object vl_all_addr, object ts_addr):
  for i, sig in enumerate(state.signals):
    vl_addr[sig.name] = state.vals[i]
    vl_all_addr[sig.name] = state.all_vals[i]
    ts_addr[sig.name] = state.timestamps[-1]


# ***** packer *****

cdef class MsgPlan:
  cdef object msg
  cdef dict by_name  # name -> SigPlan
  cdef list counter_plans  # a counter may be split across signals (packer.py)
  cdef list checksum_plans  # every signal with a checksum function, in DBC order (packer.py computes all of them)
  cdef Py_ssize_t nsigs

  def __init__(self, msg):
    self.msg = msg
    self.by_name = {name: SigPlan(sig) for name, sig in msg.sigs.items()}
    self.nsigs = len(msg.sigs)
    self.counter_plans = [SigPlan(s) for s in msg.sigs.values() if s.type == COUNTER or s.name == "COUNTER"]
    self.checksum_plans = [SigPlan(s) for s in msg.sigs.values() if s.calc_checksum]


cdef set_value(bytearray msg, SigPlan s, object ival):
  # packer.set_value
  cdef uint8_t* buf
  cdef Py_ssize_t n
  cdef int i, bits, shift, size
  cdef uint64_t v, mask
  global _py_set_value
  if not (s.fast and type(ival) is int and -LIM62 < ival < LIM62):
    if _py_set_value is None:
      from opendbc.can.packer import set_value as py_set_value
      _py_set_value = py_set_value
    _py_set_value(msg, s.sig, ival)
    return
  v = <uint64_t>(<int64_t>ival) & (((<uint64_t>1) << s.size) - 1)
  buf = <uint8_t*>PyByteArray_AS_STRING(msg)
  n = PyByteArray_GET_SIZE(msg)
  i = s.lsb // 8
  bits = s.size
  while 0 <= i < n and bits > 0:
    shift = s.lsb % 8 if (s.lsb // 8) == i else 0
    size = bits if bits < 8 - shift else 8 - shift
    mask = (((<uint64_t>1) << size) - 1) << shift
    buf[i] = <uint8_t>(buf[i] & ~mask)
    buf[i] = <uint8_t>(buf[i] | ((v & (((<uint64_t>1) << size) - 1)) << shift))
    bits -= size
    v >>= size
    i = i + 1 if s.little else i - 1


cdef object to_ival(SigPlan s, object value):
  # int(math.floor((value - sig.offset) / sig.factor + 0.5)) and the negative wrap
  cdef double x, r
  cdef bint c = False
  cdef object tv = type(value)
  if s.fast_value:
    if tv is float or tv is NP_FLOAT64:
      x = value
      c = True
    elif tv is bool:
      x = 1.0 if value else 0.0
      c = True
    elif tv is int and -LIM53 <= value <= LIM53:
      x = <double>(<int64_t>value)
      c = True
  if c:
    r = x - s.offset
    r = r / s.factor
    r = r + 0.5
    r = floor(r)
    if isfinite(r) and fabs(r) < 4.0e18:
      ival = <int64_t>r
    else:
      ival = int(math.floor((value - s.sig.offset) / s.sig.factor + 0.5))
  else:
    ival = int(math.floor((value - s.sig.offset) / s.sig.factor + 0.5))
  if ival < 0:
    ival = ((<object>1) << s.size) + ival
  return ival


cdef MsgPlan msg_plan(dict plans, object address, object msg):
  cdef PyObject* p = PyDict_GetItem(plans, address)
  cdef MsgPlan plan
  if p != NULL:
    plan = <MsgPlan>p
    if plan.msg is msg and plan.nsigs == len(msg.sigs):
      return plan
  plan = MsgPlan(msg)
  plans[address] = plan
  return plan


def pack(packer, address, values):
  """CANPacker.pack"""
  cdef MsgPlan plan
  cdef SigPlan s
  cdef bytearray dat
  cdef dict plans
  cdef bint counter_set = False
  cdef SigPlan cs
  msg = packer.dbc.addr_to_msg.get(address)
  if msg is None:
    carlog.error(f"msg not found for address={address!r}")
    return bytearray()
  plans = packer.__dict__.get('_native_plans')
  if plans is None:
    plans = {}
    packer._native_plans = plans
  plan = msg_plan(plans, address, msg)
  dat = bytearray(msg.size)
  counters = packer.counters
  for name, value in values.items():
    p = plan.by_name.get(name)
    if p is None:
      carlog.error(f"unknown signal name={name!r} in {msg.name}")
      continue
    s = <SigPlan>p
    ival = to_ival(s, value)
    set_value(dat, s, ival)
    if s.sig_type == COUNTER or s.is_counter_name:
      counter_set = True
  if counter_set:
    counter = 0
    for p in plan.counter_plans:
      cs = <SigPlan>p
      counter = counter + (cs.sig.get_raw_value(dat) << cs.counter_shift)
    counters[address] = counter
  elif plan.counter_plans:
    counter = counters.get(address, 0)
    for p in plan.counter_plans:
      cs = <SigPlan>p
      set_value(dat, cs, counter >> cs.counter_shift)
    cs = <SigPlan>plan.counter_plans[0]
    counters[address] = (counter + 1) % (cs.max_counter + 1)
  for p in plan.checksum_plans:
    s = <SigPlan>p
    if s.hkg:
      checksum = hkg_crc(<const uint8_t*>PyByteArray_AS_STRING(dat), PyByteArray_GET_SIZE(dat), <uint64_t>address)
    else:
      checksum = s.calc_checksum(address, s.sig, dat)
    set_value(dat, s, checksum)
  return dat
