"""KOVA kova_latdelay_1219 (janpoo 12/19 09:14:24 '3.A', 09:19 받음 글 1583639926506004717): the steering torque limit setting on the
Hyundai/Kia CAN cars whose stock limit is 255 (kova_steer_limit.py).

(가) without the bits every Hyundai platform (CAN, CAN FD, angle, ALT, the 255 list) sends what it did: the KOVA lines are never used
    (the cross-process byte comparison with opendbc 1a3a405e8 is in the kova_latdelay_1219 RESULT: 104 variants x 1000 frames).
(나) the 12 cars x 288/320/352/384: |command| <= the limit, 3 up / 7 down a frame, the stock limit while the driver pushes against it,
    and the stock command for |request| <= 1 without the driver against it.
(다) a car that must not take the bits (CAN FD, angle, ALT, ALT_2, another brand, a 255-list car with an ALT bit) gets none and,
    with them forced, runs the stock limit.
(라) the panda safety (libsafety, hyundai/hyundaiLegacy with the car's safetyParam, limit 384) takes every frame (no violation).
KOVA kova_latdelay_1219: 조향 힘 한도 — 비트 없음 = 그대로, 12종 × 4값 한도·오르내림·운전자 반대·같은 요구 같은 힘, 못 받는 차 0, 판다 위반 0.
"""
import random
import zlib

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai import kova_steer_limit
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.kova_steer_limit import (ALL_BITS, BASE_STEER_MAX, RAISED_LIMITS, raisable, raised_torque_limits,
                                                  set_limit_bits, torque_limit)
from opendbc.car.hyundai.values import CAR, CarControllerParams, HyundaiFlags, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.car.lateral import apply_driver_steer_torque_limits

LIST_255 = (CAR.GENESIS_G80, CAR.HYUNDAI_ELANTRA, CAR.HYUNDAI_ELANTRA_GT_I30, CAR.HYUNDAI_IONIQ, CAR.HYUNDAI_IONIQ_EV_LTD,
            CAR.HYUNDAI_SANTA_FE_PHEV_2022, CAR.HYUNDAI_SONATA_LF, CAR.KIA_FORTE, CAR.KIA_NIRO_PHEV, CAR.KIA_OPTIMA_H,
            CAR.KIA_OPTIMA_H_G4_FL, CAR.KIA_SORENTO)  # values.py CarControllerParams, as the stock comment says
RAISABLE = tuple(p for p in LIST_255 if p != CAR.KIA_OPTIMA_H)  # KIA_OPTIMA_H is dashcam only (interface.py: SCC12 checksum)
FRAMES = 1000


def _cp(platform):
  return CarInterface.get_params(str(platform), gen_empty_fingerprint(), [], False, False, False)


def _frames(name, frames=FRAMES, max_request=1.6, max_driver=300.0):
  """(request, driver torque, latActive, steering angle) a frame, the same for a name: segments of 60-300 frames that hold a
  strong request with a light driver, push against it, wander at random or are off."""
  rnd = random.Random(zlib.crc32(name.encode()))
  request, driver, lat = 0.0, 0.0, True
  out = []
  first = 0
  while len(out) < frames:
    mode = ("hold", "against")[first] if first < 2 else rnd.choice(("hold", "hold", "against", "random", "off"))
    sign = rnd.choice((-1.0, 1.0))
    target = sign * (max_request if first < 2 else rnd.uniform(0.8, max_request))
    push = -sign * rnd.uniform(0.2, 1.0) * max_driver
    for _ in range(200 if first < 2 else rnd.randint(60, 300)):
      lat = mode != "off"
      if mode in ("hold", "against"):
        request = max(-max_request, min(max_request, target + rnd.uniform(-0.05, 0.05)))
        aim = push if mode == "against" else rnd.uniform(-0.15, 0.15) * max_driver
        driver = max(-max_driver, min(max_driver, driver + (aim - driver) * 0.1 + rnd.uniform(-5.0, 5.0)))
      else:
        request = max(-max_request, min(max_request, request + rnd.uniform(-0.15, 0.15)))
        if rnd.random() < 0.05:
          request = rnd.uniform(-max_request, max_request)
        driver = max(-max_driver, min(max_driver, driver + rnd.uniform(-30.0, 30.0)))
      out.append((request, float(round(driver)), lat, rnd.uniform(-60.0, 60.0)))
    first += 1
  return out[:frames]


def _step(CI, i, request, driver, lat, angle):
  CI.update([])
  CS = CI.CS
  CS.out.steeringTorque = driver
  CS.out.steeringAngleDeg = angle
  CS.out.vEgo = CS.out.vEgoRaw = 20.0
  CC = structs.CarControl()
  CC.latActive = CC.enabled = lat
  CC.actuators.torque = request
  out, sends = CI.apply(CC.as_reader(), i * 10_000_000)
  # actuatorsOutput (torque, torqueOutputCan, steeringAngleDeg, accel) and the CAN frames, comparable by value
  return (out.torque, out.torqueOutputCan, out.steeringAngleDeg, out.accel), [(addr, bytes(dat), bus) for addr, dat, bus in sends]


def _variants():
  """(name, a function making a fresh CarParams): every Hyundai platform, and the CAN FD ones also with the angle steering bit."""
  for platform in sorted(CAR, key=str):
    yield str(platform), (lambda p=platform: _cp(p))
    if int(_cp(platform).flags) & HyundaiFlags.CANFD:
      def angle(p=platform):
        CP = _cp(p)
        CP.kovaFlags = int(CP.kovaFlags) | int(HyundaiKovaFlags.CANFD_ANGLE_STEERING)
        return CP
      yield f"{platform}+angle", angle


# ---- (가) no bits: the KOVA lines are never used ----------------------------------------------------------------------
def test_a_without_bits_every_hyundai_platform_sends_as_before(monkeypatch):
  names = []
  for name, make in _variants():
    names.append(name)
    CP = make()
    assert torque_limit(CP) is None
    CI = CarInterface(CP)
    assert CI.CC.steer_torque_limit is None
    got = [_step(CI, i, *frame) for i, frame in enumerate(_frames(name, 200))]
    # the same frames with the raised path made impossible: byte for byte the same
    with monkeypatch.context() as m:
      def never(*args, **kwargs):
        raise AssertionError("raised limit used without its bit")
      m.setattr("opendbc.car.hyundai.carcontroller.raised_torque_limits", never)
      m.setattr("opendbc.car.hyundai.carcontroller.torque_limit", lambda CP: None)
      CI2 = CarInterface(make())
      expected = [_step(CI2, i, *frame) for i, frame in enumerate(_frames(name, 200))]
    assert got == expected, name
  assert len(names) >= 90


# ---- which cars ---------------------------------------------------------------------------------------------------------
def test_the_255_list_is_raisable_and_nothing_else():
  raisable_names = {str(p) for p in CAR if raisable(_cp(p))}
  assert raisable_names == {str(p) for p in RAISABLE}
  assert _cp(CAR.KIA_OPTIMA_H).dashcamOnly and not raisable(_cp(CAR.KIA_OPTIMA_H))
  for platform in RAISABLE:
    CP = _cp(platform)
    assert CarControllerParams(CP).STEER_MAX == BASE_STEER_MAX
    assert str(CP.safetyConfigs[-1].safetyModel) in ("hyundai", "hyundaiLegacy")


def test_bits_one_a_value_lowest_wins_and_set_clears():
  CP = _cp(CAR.KIA_SORENTO)
  for value in RAISED_LIMITS:
    assert set_limit_bits(CP, value) == value
    assert int(CP.kovaFlags) & ALL_BITS == int(kova_steer_limit.LIMIT_BITS[value])
    assert torque_limit(CP) == value
  for value in (255, 0, 300, 400, None, "384", 384.0, True):
    assert set_limit_bits(CP, value) is None and int(CP.kovaFlags) & ALL_BITS == 0 and torque_limit(CP) is None
  CP.kovaFlags = int(HyundaiKovaFlags.STEER_TORQUE_LIMIT_384 | HyundaiKovaFlags.STEER_TORQUE_LIMIT_320)
  assert torque_limit(CP) == 320  # the safe side
  # the other KOVA bits stay
  CP.kovaFlags = int(HyundaiKovaFlags.SPAS_BLINKER)
  set_limit_bits(CP, 352)
  assert int(CP.kovaFlags) == int(HyundaiKovaFlags.SPAS_BLINKER | HyundaiKovaFlags.STEER_TORQUE_LIMIT_352)
  set_limit_bits(CP, 255)
  assert int(CP.kovaFlags) == int(HyundaiKovaFlags.SPAS_BLINKER)


def test_the_bits_do_not_overlap_other_kova_flags():
  others = 0
  for flag in HyundaiKovaFlags:
    if not flag.name.startswith("STEER_TORQUE_LIMIT_"):
      others |= int(flag)
  assert others & ALL_BITS == 0 and ALL_BITS < 2 ** 31


# ---- (나) the 12 cars x 4 limits --------------------------------------------------------------------------------------
def _stock_bounds(driver, P):
  driver_max = P.STEER_MAX + (P.STEER_DRIVER_ALLOWANCE + driver * P.STEER_DRIVER_FACTOR) * P.STEER_DRIVER_MULTIPLIER
  driver_min = -P.STEER_MAX + (-P.STEER_DRIVER_ALLOWANCE + driver * P.STEER_DRIVER_FACTOR) * P.STEER_DRIVER_MULTIPLIER
  return max(min(P.STEER_MAX, driver_max), 0), min(max(-P.STEER_MAX, driver_min), 0), driver_max, driver_min


@pytest.mark.parametrize("platform", [str(p) for p in RAISABLE])
@pytest.mark.parametrize("limit", RAISED_LIMITS)
def test_b_limit_rate_and_driver(platform, limit):
  CP = _cp(platform)
  CI = CarInterface(CP)
  assert set_limit_bits(CI.CP, limit) == limit  # set after the controller is made, as card does
  P = CI.CC.params
  last, above, opposed = 0, 0, 0
  for i, (request, driver, lat, angle) in enumerate(_frames(f"{platform}/{limit}")):
    out, _ = _step(CI, i, request, driver, lat, abs(angle) % 80)
    assert CI.CC.steer_torque_limit == limit
    torque = round(out[0] * BASE_STEER_MAX)
    assert abs(torque) <= limit
    if lat:
      if last > 0:
        assert max(last - P.STEER_DELTA_DOWN, -P.STEER_DELTA_UP) <= torque <= last + P.STEER_DELTA_UP
      else:
        assert last - P.STEER_DELTA_UP <= torque <= min(last + P.STEER_DELTA_DOWN, P.STEER_DELTA_UP)
      high, low, driver_max, driver_min = _stock_bounds(driver, P)
      if driver_max < P.STEER_MAX:  # the driver pushes against a positive command: the stock limit (ramping down 7 a frame)
        opposed += 1
        assert torque <= max(high, last - P.STEER_DELTA_DOWN)
      if driver_min > -P.STEER_MAX:
        opposed += 1
        assert torque >= min(low, last + P.STEER_DELTA_DOWN)
    else:
      assert torque == 0
    above += abs(torque) > BASE_STEER_MAX
    last = torque
  assert above > 0 and opposed > 0  # both parts were driven


def test_b_bounds_are_the_stock_ones_while_the_driver_pushes_against():
  P = CarControllerParams(_cp(CAR.KIA_SORENTO))
  for limit in RAISED_LIMITS:
    for driver in range(-400, 401):
      for request in (-500, -384, -300, -256, -255, -100, 0, 100, 255, 256, 300, 384, 500):
        got = raised_torque_limits(request, 0, driver, P, limit)
        stock = apply_driver_steer_torque_limits(request, 0, driver, P)
        high, low, driver_max, driver_min = _stock_bounds(driver, P)
        if (request > 0 and driver_max < P.STEER_MAX) or (request < 0 and driver_min > -P.STEER_MAX) or abs(request) <= 3:
          assert got == stock, (limit, driver, request)
        for last in (-384, -300, -255, -10, 0, 10, 255, 300, 384):
          raised = raised_torque_limits(request, last, driver, P, limit)
          assert abs(raised) <= max(limit, abs(last))
          if abs(request) <= BASE_STEER_MAX and abs(last) <= BASE_STEER_MAX and -50 <= driver <= 50:
            assert raised == apply_driver_steer_torque_limits(request, last, driver, P), (limit, driver, request, last)


@pytest.mark.parametrize("platform", [str(p) for p in RAISABLE])
def test_b_same_command_up_to_one_without_the_driver_against(platform):
  stock, raised = CarInterface(_cp(platform)), CarInterface(_cp(platform))
  set_limit_bits(raised.CP, 384)
  for i, (request, driver, lat, angle) in enumerate(_frames(f"same/{platform}", max_request=1.0, max_driver=50.0)):
    assert _step(stock, i, request, driver, lat, angle) == _step(raised, i, request, driver, lat, angle)
  assert stock.CC.steer_torque_limit is None and raised.CC.steer_torque_limit == 384


# ---- (다) cars that must not take the bits ------------------------------------------------------------------------------
def _not_raisable():
  first = {}
  for platform in sorted(CAR, key=str):
    flags = int(_cp(platform).flags)
    for name, flag in (("canfd", HyundaiFlags.CANFD), ("alt", HyundaiFlags.ALT_LIMITS), ("alt2", HyundaiFlags.ALT_LIMITS_2)):
      if flags & flag and name not in first:
        first[name] = platform
  cars = {name: _cp(platform) for name, platform in first.items()}
  angle = _cp(first["canfd"])
  angle.kovaFlags = int(HyundaiKovaFlags.CANFD_ANGLE_STEERING)
  angle.steerControlType = structs.CarParams.SteerControlType.angle
  cars["angle"] = angle
  cars["default 384"] = _cp(CAR.HYUNDAI_SONATA)
  fake_panda = _cp(CAR.KIA_SORENTO)
  fake_panda.safetyConfigs[-1].safetyParam = int(fake_panda.safetyConfigs[-1].safetyParam) | int(HyundaiSafetyFlags.ALT_LIMITS)
  cars["255 list + panda ALT"] = fake_panda
  fake_panda2 = _cp(CAR.KIA_SORENTO)
  fake_panda2.safetyConfigs[-1].safetyParam = int(fake_panda2.safetyConfigs[-1].safetyParam) | int(HyundaiSafetyFlags.ALT_LIMITS_2)
  cars["255 list + panda ALT_2"] = fake_panda2
  fake_car = _cp(CAR.KIA_SORENTO)
  fake_car.flags = int(fake_car.flags) | int(HyundaiFlags.ALT_LIMITS)
  cars["255 list + car ALT"] = fake_car
  angle_255 = _cp(CAR.KIA_SORENTO)
  angle_255.steerControlType = structs.CarParams.SteerControlType.angle
  cars["255 list + angle"] = angle_255
  other = _cp(CAR.KIA_SORENTO)
  other.brand = "toyota"
  cars["another brand"] = other
  dashcam = _cp(CAR.KIA_SORENTO)
  dashcam.dashcamOnly = True
  cars["255 list + dashcam"] = dashcam
  passive = _cp(CAR.KIA_SORENTO)
  passive.passive = True
  cars["255 list + passive"] = passive
  return cars


@pytest.mark.parametrize("name", list(_not_raisable()))
def test_c_cars_that_cannot_take_it_get_no_bits_and_keep_the_limit(name):
  CP = _not_raisable()[name]
  assert not raisable(CP)
  before = int(CP.kovaFlags)
  for value in RAISED_LIMITS:
    assert set_limit_bits(CP, value) is None and int(CP.kovaFlags) == before & ~ALL_BITS
  if CP.brand != "hyundai":
    return
  plain = CarInterface(CP)
  forced_cp = _not_raisable()[name]
  forced_cp.kovaFlags = int(forced_cp.kovaFlags) | ALL_BITS
  forced = CarInterface(forced_cp)
  for i, frame in enumerate(_frames(f"c/{name}", 300)):
    assert _step(plain, i, *frame) == _step(forced, i, *frame)
  assert forced.CC.steer_torque_limit is None


# ---- (라) the panda takes every frame -----------------------------------------------------------------------------------
@pytest.mark.parametrize("platform", [str(p) for p in RAISABLE])
def test_d_panda_safety_takes_every_frame(platform):
  from opendbc.safety.tests.common import CANPackerSafety
  from opendbc.safety.tests.libsafety import libsafety_py
  safety = libsafety_py.libsafety
  packer = CANPackerSafety("hyundai_can_generated")
  for limit in RAISED_LIMITS:
    CI = CarInterface(_cp(platform))
    set_limit_bits(CI.CP, limit)
    config = CI.CP.safetyConfigs[-1]
    model = {"hyundai": structs.CarParams.SafetyModel.hyundai, "hyundaiLegacy": structs.CarParams.SafetyModel.hyundaiLegacy}[str(config.safetyModel)]
    safety.set_safety_hooks(model, int(config.safetyParam))
    safety.init_tests()
    sent = refused = above = 0
    for i, (request, driver, lat, angle) in enumerate(_frames(f"panda/{platform}/{limit}")):
      safety.set_timer(i * 10_000)
      assert safety.safety_rx_hook(packer.make_can_msg_safety("MDPS12", 0, {"CR_Mdps_StrColTq": driver}))
      safety.set_controls_allowed(True)
      out, sends = _step(CI, i, request, driver, lat, abs(angle) % 80)
      for addr, dat, bus in sends:
        if addr == 0x340 and bus == 0:
          sent += 1
          if not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
            refused += 1
      above += abs(round(out[0] * BASE_STEER_MAX)) > BASE_STEER_MAX
    assert sent == FRAMES and refused == 0, (platform, limit, refused)
    assert above > 0
