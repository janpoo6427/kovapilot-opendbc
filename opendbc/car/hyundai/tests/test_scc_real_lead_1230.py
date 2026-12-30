"""KOVA kova_sorfixa_1230 (janpoo 2026-12-30 17:26:47 글 1587748775873609731 '가. A'): the real lead in SCC11 on the moved-radar path
(scc_real_lead.py, hyundaican.create_acc_commands real_lead, carcontroller scc_real_lead).

(1) the SCC11 lead signals decoded with the DBC: a lead (distance, relative speed), no lead (the stock radar's empty 204.7 m), values
    outside the DBC range clipped into it, a NaN / missing field = no lead / 0.
(2) the moved-radar path (the 12/07 Sorento path and a bound car's moved start, radar_scc_moved) sends them; every other Hyundai/Kia/
    Genesis CAN platform with openpilot longitudinal sends what it did (the close lead of comma) whatever hudControl holds, the KOVA
    function never called.
(3) SCC12, SCC14, FCA11 and the other SCC11 signals are the same with and without real_lead.
KOVA: SCC11 실제 앞차 — DBC 로 풂(있음·없음·자름), 옮긴 꼴만 보냄, 다른 차 모든 장 바이트 같음, SCC12·SCC14·FCA11·다른 칸 같음.
"""
import copy
import math
import random

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import hyundaican
from opendbc.car.hyundai import scc_real_lead as srl
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_scc_moved import BOUND_CARS, RadarSccKept, radar_scc_moved
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import can_fingerprint
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags

LEAD_SIGNALS = ("ObjValid", "ACC_ObjStatus", "ACC_ObjLatPos", "ACC_ObjRelSpd", "ACC_ObjDist")
FRAME_NS = 10_000_000


def hud(distance=0., rel_speed=0., **kw):
  h = structs.CarControl.HUDControl()
  h.leadDistance, h.leadRelSpeed, h.leadDistanceBars, h.leadVisible = distance, rel_speed, 2, distance > 0
  for name, value in kw.items():
    setattr(h, name, value)
  return h


def decode_scc11(dbc, dat):
  parser = CANParser(dbc, [("SCC11", 0)], 0)
  parser.update([(FRAME_NS, [(0x420, bytes(dat), 0)])])
  return dict(parser.vl["SCC11"])


def moved_sorento(alpha_long=True):
  return CarInterface.get_params(str(CAR.KIA_SORENTO), copy.deepcopy(can_fingerprint((2,))), [], alpha_long, False, False,
                                 kova_radar_scc_moved=True)


def moved_bound(platform):
  """a bound car's moved start (this vehicle's own moved record, as get_car keeps it), the Seltos path"""
  return CarInterface.get_params(str(platform), copy.deepcopy(can_fingerprint((2,))), [], True, False, False,
                                 kova_radar_scc_moved=RadarSccKept(str(platform), None, True))


def oplong_not_moved():
  """every Hyundai CAN platform that runs openpilot longitudinal without the move (a bound car with its own 'stock' record)"""
  out = []
  for platform in sorted(CAR, key=str):
    if platform.config.flags & HyundaiFlags.CANFD:
      continue
    kw = {"kova_radar_scc_moved": RadarSccKept(str(platform), None, False)} if str(platform) in BOUND_CARS else {}
    CP = CarInterface.get_params(str(platform), copy.deepcopy(can_fingerprint((0,))), [], True, False, False, **kw)
    if CP.openpilotLongitudinalControl and not CP.dashcamOnly:
      out.append(CP)
  return out


# ---- (1) the values, through the DBC ------------------------------------------------------------------------------------
@pytest.mark.parametrize("distance,rel_speed,expected", [
  (12.34, -1.26, (1, 1, 0.0, -1.3, 12.3)),
  (3.5, 2.04, (1, 1, 0.0, 2.0, 3.5)),
  (0.12, 0.0, (1, 1, 0.0, 0.0, 0.1)),
  (204.7, 0.0, (1, 1, 0.0, 0.0, 204.7)),
  (250.0, 300.0, (1, 1, 0.0, 239.5, 204.7)),       # outside the DBC range: clipped
  (80.0, -250.0, (1, 1, 0.0, -170.0, 80.0)),
  (10.0, math.nan, (1, 1, 0.0, 0.0, 10.0)),        # no relative speed: 0
  (0.0, -5.0, (0, 0, 0.0, 0.0, 204.7)),            # no lead: the stock radar's empty value
  (-3.0, 1.0, (0, 0, 0.0, 0.0, 204.7)),
  (math.nan, 1.0, (0, 0, 0.0, 0.0, 204.7)),
  (math.inf, 1.0, (0, 0, 0.0, 0.0, 204.7)),
])
def test_1_scc11_lead_signals_through_the_dbc(distance, rel_speed, expected):
  CP = moved_sorento()
  dbc = DBC[CP.carFingerprint][Bus.pt]
  packer = CANPacker(dbc)
  msgs = hyundaican.create_acc_commands(packer, True, 0.5, 3.0, 5, hud(distance, rel_speed), 30, False, False, True, CP,
                                        real_lead=True)
  scc11 = [m for m in msgs if m[0] == 0x420]
  assert len(scc11) == 1 and scc11[0][2] == 0
  got = decode_scc11(dbc, scc11[0][1])
  assert tuple(got[name] for name in LEAD_SIGNALS) == pytest.approx(expected, abs=1e-6)


def test_1_values_never_raise_and_missing_fields_are_no_lead():
  assert srl.scc11_lead_values(object()) == srl.NO_LEAD
  assert srl.scc11_lead_values(type("H", (), {"leadDistance": "x"})()) == srl.NO_LEAD
  assert srl.scc11_lead_values(type("H", (), {"leadDistance": 5.0})())["ACC_ObjRelSpd"] == 0.0
  assert srl.NO_LEAD["ACC_ObjDist"] == srl.OBJ_DIST_MAX == 204.7


def test_1_dbc_range_is_the_one_clipped_to():
  CP = moved_sorento()
  dbc = DBC[CP.carFingerprint][Bus.pt]
  packer = CANPacker(dbc)
  # the largest and smallest values pack and decode to themselves (no wrap of the raw bits)
  for distance, rel_speed in ((srl.OBJ_DIST_MAX, srl.OBJ_REL_SPD_MAX), (0.1, srl.OBJ_REL_SPD_MIN)):
    msgs = hyundaican.create_acc_commands(packer, True, 0.0, 1.0, 0, hud(distance, rel_speed), 0, False, False, True, CP, real_lead=True)
    got = decode_scc11(dbc, next(m[1] for m in msgs if m[0] == 0x420))
    assert got["ACC_ObjDist"] == pytest.approx(distance, abs=1e-6) and got["ACC_ObjRelSpd"] == pytest.approx(rel_speed, abs=1e-6)


# ---- (3) the rest stays -------------------------------------------------------------------------------------------------
def test_3_scc12_scc14_fca11_and_the_other_scc11_signals_stay():
  CP = moved_sorento()
  dbc = DBC[CP.carFingerprint][Bus.pt]
  packer = CANPacker(dbc)
  rnd = random.Random(1230)
  for i in range(300):
    h = hud(rnd.choice((0.0, rnd.uniform(0.1, 260.0))), rnd.uniform(-30.0, 30.0), leadVisible=rnd.random() < 0.5)
    args = (packer, rnd.random() < 0.7, rnd.uniform(-3.5, 2.0), rnd.choice((1.0, 3.0)), i, h, rnd.randint(0, 120),
            rnd.random() < 0.3, rnd.random() < 0.2, rnd.random() < 0.5, CP)
    main_on = rnd.random() < 0.8
    before = hyundaican.create_acc_commands(*args, main_on=main_on)
    after = hyundaican.create_acc_commands(*args, main_on=main_on, real_lead=True)
    assert [m[0] for m in before] == [m[0] for m in after]
    for a, b in zip(before, after, strict=True):
      if a[0] != 0x420:
        assert a == b
      else:
        sa, sb = decode_scc11(dbc, a[1]), decode_scc11(dbc, b[1])
        assert {k: v for k, v in sa.items() if k not in LEAD_SIGNALS} == {k: v for k, v in sb.items() if k not in LEAD_SIGNALS}
        assert tuple(sa[k] for k in LEAD_SIGNALS) == pytest.approx((1, 1, 0.0, 0.0, 1.0), abs=1e-6)  # comma's close lead


# ---- (2) which cars ------------------------------------------------------------------------------------------------------
def _drive(CP, leads, monkeypatch=None):
  """CarInterface.apply over the frames with hudControl leadDistance / leadRelSpeed from leads: [(addr, bytes, bus)] a frame"""
  CI = CarInterface(CP)
  out = []
  for i, (distance, rel_speed) in enumerate(leads):
    CI.update([])
    CI.CS.out.vEgo = CI.CS.out.vEgoRaw = 3.0
    CC = structs.CarControl()
    CC.enabled = CC.longActive = CC.latActive = True
    CC.actuators.accel = 0.3
    CC.hudControl.setSpeed = 15.0
    CC.hudControl.leadDistanceBars = 2
    CC.hudControl.leadDistance, CC.hudControl.leadRelSpeed = distance, rel_speed
    _, sends = CI.apply(CC.as_reader(), i * FRAME_NS)
    out.append([(addr, bytes(dat), bus) for addr, dat, bus in sends])
  return CI, out


def _leads(n=120, seed=0):
  rnd = random.Random(seed)
  return [(rnd.choice((0.0, rnd.uniform(0.5, 230.0))), rnd.uniform(-20.0, 20.0)) for _ in range(n)]


@pytest.mark.parametrize("make", ["sorento_12_07", "bound_seltos", "bound_palisade"])
def test_2_moved_path_sends_the_real_lead(make):
  CP = {"sorento_12_07": moved_sorento, "bound_seltos": lambda: moved_bound(CAR.KIA_SELTOS),
        "bound_palisade": lambda: moved_bound(CAR.HYUNDAI_PALISADE)}[make]()
  assert CP.openpilotLongitudinalControl and radar_scc_moved(CP.flags, CP.carFingerprint)
  dbc = DBC[CP.carFingerprint][Bus.pt]
  leads = _leads(seed=7)
  CI, frames = _drive(CP, leads)
  assert CI.CC.scc_real_lead
  seen = 0
  for (distance, rel_speed), sends in zip(leads, frames, strict=True):
    for addr, dat, bus in sends:
      if addr == 0x420 and bus == 0:
        seen += 1
        got = decode_scc11(dbc, dat)
        want = srl.scc11_lead_values(hud(distance, rel_speed))
        for name in LEAD_SIGNALS:
          assert got[name] == pytest.approx(want[name], abs=0.05 + 1e-6), (name, distance, rel_speed)
  assert seen == len(leads) // 2  # 50 Hz


def test_2_every_other_oplong_can_platform_sends_as_before(monkeypatch):
  cars = oplong_not_moved()
  assert len(cars) >= 30
  for CP in cars:
    assert not radar_scc_moved(CP.flags, CP.carFingerprint), CP.carFingerprint
    with monkeypatch.context() as m:
      def never(*args, **kwargs):
        raise AssertionError("the real lead used on a car without the move")
      m.setattr("opendbc.car.hyundai.hyundaican.scc11_lead_values", never)
      CI, with_leads = _drive(copy.deepcopy(CP), _leads(60, seed=3))
      _, without = _drive(copy.deepcopy(CP), [(0.0, 0.0)] * 60)
    assert not CI.CC.scc_real_lead
    assert with_leads == without, CP.carFingerprint
    dbc = DBC[CP.carFingerprint][Bus.pt]
    scc11 = [dat for sends in with_leads for addr, dat, bus in sends if addr == 0x420]
    assert scc11 and all(tuple(decode_scc11(dbc, dat)[k] for k in LEAD_SIGNALS) == pytest.approx((1, 1, 0.0, 0.0, 1.0), abs=1e-6)
                         for dat in scc11)


def test_2_moved_without_openpilot_longitudinal_sends_no_scc11():
  CP = moved_sorento(alpha_long=False)
  assert not CP.openpilotLongitudinalControl
  _, frames = _drive(CP, _leads(40))
  assert not any(addr == 0x420 for sends in frames for addr, _, _ in sends)
