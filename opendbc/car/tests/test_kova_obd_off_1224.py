"""KOVA kova_seltosobd_1224 (janpoo 12/24 22:13 '이제 vin 을 안물어볼거니까 오류가 안나지 않나 A로 하고싶긴래' — 정할 것 5 A, 부모 22:23
글 1585649013481410621): the fingerprint of a device that measured the OBD port side flooding panda bus 1 (kova_obd_off, kovapilot
addon/card.py keeps it). A fake bus with the Korean Seltos ECUs of 12/20 on the harness (bus 0, 2, and in one case harness bus 1),
the OBD port behind bus 1 while OBD multiplexing is on, ISO-TP answers, a fake clock:
  ① off (the default): every frame (bus, address, bytes) in the same batches and order, and every set_obd_multiplexing call, as the
     code of before (pinned: the merged version 04336046f without this change, worker 12/24 22:57) — no wait
  ② on: set_obd_multiplexing(True) never, no frame to the OBD port (nor bus 1 frames of the OBD multiplexing requests on the harness
     side), every other frame as off in the same batches and order, one wait of KOVA_OBD_MUX_WAIT before the first query
  ③ ECUs on the harness only (also harness bus 1): the same carFw, candidate and ECU table (C안 car_fw_table) off and on
  ④ an ECU on the OBD port: off asks and gets it, on never sends to the OBD port
  ⑤ get_car / fingerprint pass kova_obd_off on only when on (off: the calls as they were)
  ⑥ every brand's FW and present ECU queries: on = off without the OBD port requests, never switched to the OBD port
KOVA kova_seltosobd_1224: OBD 쪽 오류를 잰 장치는 OBD 다중화를 안 씀 — 끔이면 바탕과 바이트 같음, 켬이면 OBD 쪽 질문만 빠짐."""
import hashlib
import json
from unittest import mock

import pytest

from opendbc.car import car_helpers, fw_versions
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN

Ecu = CarParams.Ecu
# the Korean Seltos of 12/20 (hyundai/fingerprints.py KOVA kova_seltos_engage_1220 lines): tx address -> its 0xF100 answer
SELTOS = {
  0x7d0: b'\xf1\x00SP2_ SCC FHCUP      1.01 1.04 99110-Q5000         ',
  0x7d1: b'\xf1\x00SP ESC \t 101\x19\t\x05 58910-Q5450',
  0x7d4: b'\xf1\x00SP2 MDPS C 1.01 1.05 56300Q5201          ',
  0x7c4: b'\xf1\x00SP2 MFC  AT KOR LHD 1.00 1.00 99210-Q5100 210209',
}
CHEOL = {"h0": {a: SELTOS[a] for a in (0x7d0, 0x7d1, 0x7d4)}, "h2": {0x7c4: SELTOS[0x7c4]}}  # radar, abs, eps on 0; camera on 2
HARNESS_BUS1 = {**CHEOL, "h1": {0x7d1: SELTOS[0x7d1]}}  # and the abs on harness bus 1 too
OBD_ENGINE = {**CHEOL, "obd": {0x7e1: b'\xf1\x00SP2 TCU 1.00 OBD PORT ONLY           '}}  # an ECU behind the OBD port
# sha256 of canon() of the off run on CHEOL with the code of before (04336046f: C안·2 B·4 A merged, without this change — worker 12/24
# 22:57 s/golden.sh: base worktree and this code both 73e75770…, 96 batches, 242 frames, 62 of them to the OBD port = the 62 bus 1
# frames card sent with OBD multiplexing on in each of Cheol's 9 recorded starts)
BASE_OFF_SHA256 = "73e75770fca4fd288374ff04a4eb7f651fa8bb536f51e23e1d7fec9383439fe4"


class FakeBus:
  """panda buses as fingerprint sees them: bus 1 is the OBD port while OBD multiplexing is on, the harness bus 1 while off."""

  def __init__(self, ecus):
    self.ecus = ecus
    self.mux = False
    self.pending: list[CanData] = []
    self.cf: dict = {}
    self.events: list = []  # ("send", ((bus, addr, hex, side), ...)) / ("obd", bool) / ("sleep", s)
    self.heard: dict = {}  # side -> frames the ECUs there got

  def side(self, bus):
    return "obd" if bus % 4 == 1 and self.mux else f"h{bus}"

  def set_obd(self, on):
    self.events.append(("obd", bool(on)))
    self.mux = bool(on)

  def sleep(self, s):
    self.events.append(("sleep", s))

  def can_recv(self, wait_for_one=False):
    out, self.pending = self.pending, []
    return [out]

  def can_send(self, msgs):
    batch = []
    for m in msgs:
      side = self.side(m.src)
      batch.append((m.src, m.address, bytes(m.dat).hex(), side))
      self.heard.setdefault(side, []).append(m)
      self._answer(side, m)
    self.events.append(("send", tuple(batch)))

  def _answer(self, side, m):
    ecu = self.ecus.get(side, {})
    if m.address not in ecu:
      return
    rx, dat = m.address + 8, bytes(m.dat)
    kind = dat[0] >> 4
    if kind == 3:  # flow control: the rest of a long answer
      for i, chunk in enumerate(self.cf.pop((side, m.address), []), start=1):
        self.pending.append(CanData(rx, (bytes([0x20 | (i & 0xf)]) + chunk).ljust(8, b'\x00'), m.src))
      return
    if kind != 0:
      return
    req = dat[1:1 + (dat[0] & 0xf)]
    if req == b'\x3e\x00':
      resp = b'\x7e\x00'
    elif req == b'\x22\xf1\x00':
      resp = b'\x62' + ecu[m.address]
    else:
      return
    if len(resp) <= 7:
      self.pending.append(CanData(rx, (bytes([len(resp)]) + resp).ljust(8, b'\x00'), m.src))
    else:
      self.pending.append(CanData(rx, bytes([0x10 | (len(resp) >> 8), len(resp) & 0xff]) + resp[:6], m.src))
      rest = resp[6:]
      self.cf[(side, m.address)] = [rest[i:i + 7] for i in range(0, len(rest), 7)]


def run(ecus, **kw):
  """fingerprint() on a fake bus and a fake clock; returns (bus, its result)."""
  bus = FakeBus(ecus)
  t = [0.]

  def clock():
    t[0] += 0.0005
    return t[0]

  with mock.patch("time.monotonic", clock), mock.patch("time.sleep", bus.sleep):
    out = car_helpers.fingerprint(bus.can_recv, bus.can_send, bus.set_obd, None, **kw)
  return bus, out


def sends(bus):
  return [e[1] for e in bus.events if e[0] == "send"]


def canon(bus):
  """the events as one JSON: frames of a batch sorted (a batch goes out at once), batches and calls in order."""
  return json.dumps([[e[0], sorted(e[1]) if e[0] == "send" else e[1]] for e in bus.events], separators=(",", ":"))


def fw_rows(car_fw):
  return [(str(f.ecu), f.address, f.subAddress, f.bus, [bytes(r).hex() for r in f.request], f.obdMultiplexing, f.logging,
           bytes(f.fwVersion).hex()) for f in car_fw]


def test_off_is_the_code_of_before():
  bus, (candidate, _, vin, car_fw, source, exact) = run(CHEOL)
  assert hashlib.sha256(canon(bus).encode()).hexdigest() == BASE_OFF_SHA256
  assert not any(e[0] == "sleep" for e in bus.events)
  assert [e[1] for e in bus.events if e[0] == "obd"][0] is True  # the switch first, as before
  assert candidate == "KIA_SELTOS" and vin == VIN_UNKNOWN and source == CarParams.FingerprintSource.fw and exact
  assert any(f[0] == 1 and f[3] == "obd" for b in sends(bus) for f in b)  # off asks the OBD port


@pytest.mark.parametrize("ecus", [CHEOL, HARNESS_BUS1], ids=["cheol", "harness_bus1"])
def test_on_drops_only_the_obd_port(ecus):
  off, _ = run(ecus)
  on, _ = run(ecus, kova_obd_off=True)
  assert [e[1] for e in on.events if e[0] == "obd"] and True not in [e[1] for e in on.events if e[0] == "obd"]
  assert "obd" not in on.heard
  assert not any(f[0] % 4 == 1 and f[3] != "h1" for b in sends(on) for f in b)
  want = [tuple(f for f in b if f[3] != "obd") for b in sends(off)]
  assert sends(on) == [b for b in want if b]
  # the one wait, before the first frame, and the set_obd_multiplexing(False) calls as off
  assert [e for e in on.events if e[0] == "sleep"] == [("sleep", car_helpers.KOVA_OBD_MUX_WAIT)] and on.events[0][0] == "sleep"
  assert car_helpers.KOVA_OBD_MUX_WAIT == 0.1
  assert [e for e in on.events if e[0] == "obd"] == [e for e in off.events if e[0] == "obd" and e[1] is False]


@pytest.mark.parametrize("ecus", [CHEOL, HARNESS_BUS1], ids=["cheol", "harness_bus1"])
def test_harness_ecus_give_the_same_car(ecus):
  from opendbc.car.hyundai.radar_scc_moved import car_fw_table
  (_, off), (_, on) = run(ecus), run(ecus, kova_obd_off=True)
  assert off[0] == on[0] == "KIA_SELTOS" and off[2] == on[2] == VIN_UNKNOWN and off[4] == on[4] and off[5] == on[5]
  assert fw_rows(off[3]) == fw_rows(on[3]) and len(off[3]) >= 4
  assert car_fw_table(off[3]) == car_fw_table(on[3]) is not None
  assert not any(f.bus % 4 == 1 and f.obdMultiplexing for f in on[3])
  if ecus is HARNESS_BUS1:
    assert any(f.bus == 1 and not f.obdMultiplexing for f in on[3])  # the harness bus 1 answer kept


def test_an_obd_port_ecu_is_never_asked_on():
  (bus_off, off), (bus_on, on) = run(OBD_ENGINE), run(OBD_ENGINE, kova_obd_off=True)
  assert any(f.bus == 1 and f.obdMultiplexing and f.address == 0x7e1 for f in off[3])
  assert "obd" in bus_off.heard and "obd" not in bus_on.heard
  assert not any(f.address == 0x7e1 for f in on[3]) and off[0] == on[0] == "KIA_SELTOS"


def test_the_keyword_only_when_on():
  seen = []

  def fp(*args, **kwargs):
    seen.append((len(args), kwargs))
    return "MOCK", {0: {}, 1: {}, 2: {}}, VIN_UNKNOWN, [], CarParams.FingerprintSource.can, True

  with mock.patch.object(car_helpers, "fingerprint", fp):
    car_helpers.get_car(lambda **k: [], lambda m: None, lambda o: None, False, False)
    car_helpers.get_car(lambda **k: [], lambda m: None, lambda o: None, False, False, kova_obd_off=False)
    car_helpers.get_car(lambda **k: [], lambda m: None, lambda o: None, False, False, kova_obd_off=True)
  assert seen == [(4, {}), (4, {}), (4, {"kova_obd_off": True})]
  calls = []
  with mock.patch.object(car_helpers, "get_vin", lambda *a, **k: (calls.append(("vin", a[2], k)), (-1, -1, VIN_UNKNOWN))[1]), \
       mock.patch.object(car_helpers, "get_present_ecus", lambda *a, **k: (calls.append(("ecus", len(a), k)), set())[1]), \
       mock.patch.object(car_helpers, "get_fw_versions_ordered", lambda *a, **k: (calls.append(("fw", len(a), k)), [])[1]), \
       mock.patch.object(car_helpers, "can_fingerprint", lambda can_recv: (None, {})), mock.patch("time.sleep", lambda s: None):
    car_helpers.fingerprint(lambda **k: [[]], None, lambda o: None, None)
    car_helpers.fingerprint(lambda **k: [[]], None, lambda o: None, None, kova_obd_off=True)
  assert calls == [("vin", (0, 1), {}), ("ecus", 3, {}), ("fw", 5, {}),
                   ("vin", (0,), {}), ("ecus", 3, {"kova_obd_off": True}), ("fw", 5, {"kova_obd_off": True})]


def test_harness_send():
  got = []
  send = fw_versions.kova_harness_send(got.append)
  frames = [CanData(0x7d0, b'\x01', 0), CanData(0x7d0, b'\x02', 1), CanData(0x7c4, b'\x03', 2), CanData(0x7e0, b'\x04', 5),
            CanData(0x7e0, b'\x05', 4)]
  send(frames)
  send([CanData(0x7e0, b'\x06', 1)])  # only bus 1: no call (no empty sendcan)
  assert got == [[frames[0], frames[2], frames[4]]]
  assert [fw_versions.kova_obd_port(b, o) for b, o in ((1, True), (5, True), (1, False), (0, True), (2, True))] == \
    [True, True, False, False, False]


@pytest.mark.parametrize("brand", sorted(fw_versions.FW_QUERY_CONFIGS))
def test_every_brand_on_is_off_without_the_obd_port(brand):
  def record(kova_obd_off):
    log = []

    def get_data(self, timeout, total_timeout=60.):
      log.append(("q", self.bus, tuple(sorted(self.msg_addrs)), tuple(bytes(r).hex() for r in self.request)))
      return {}

    with mock.patch("opendbc.car.isotp_parallel_query.IsoTpParallelQuery.get_data", get_data):
      fw_versions.get_fw_versions(lambda **k: [[]], lambda m: None, lambda o: log.append(("obd", o)), brand,
                                  **({"kova_obd_off": True} if kova_obd_off else {}))
    return log

  def present(kova_obd_off):
    log = []

    def get_ecu_addrs(can_recv, can_send, queries, responses, timeout=1):
      can_send([CanData(a, b'', bus) for a, _, bus in queries])
      return set()

    with mock.patch.object(fw_versions, "get_ecu_addrs", get_ecu_addrs):
      fw_versions.get_present_ecus(lambda **k: [[]], lambda msgs: log.append(("send", tuple((m.src, m.address) for m in msgs))),
                                   lambda o: log.append(("obd", o)), **({"kova_obd_off": True} if kova_obd_off else {}))
    return log

  off, on = record(False), record(True)
  assert ("obd", True) not in on
  want, mux = [], False
  for e in off:  # off without the OBD port requests (bus % 4 == 1 asked with the switch on) and their switches
    if e[0] == "obd":
      mux = e[1]
      if not e[1]:
        want.append(e)
    elif not (e[1] % 4 == 1 and mux):
      want.append(e)
  assert on == want
  p_off, p_on = present(False), present(True)
  assert ("obd", True) not in p_on
  want, mux = [], False
  for e in p_off:
    if e[0] == "obd":
      mux = e[1]
      if not e[1]:
        want.append(e)
    else:
      kept = tuple(f for f in e[1] if not (mux and f[0] % 4 == 1))
      if kept:
        want.append(("send", kept))
  assert p_on == want
