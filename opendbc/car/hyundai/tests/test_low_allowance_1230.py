"""KOVA kova_sorfixa_1230 (janpoo 2026-12-30 17:26:47 글 1587748775873609731 '나. A'): the low driver torque allowance of the Hyundai/Kia
CAN torque cars (kova_steer_limit.py low_allowance*, panda_driver_guard; carcontroller after the raised limit).

(1) A = min(100, 50 + (384 - M) // 2): 255 -> 100, 288 -> 98, 320 -> 82, 352 -> 66, 384 -> 50; which cars get it (panda 384 CAN torque
    cars with M < 384: the 255 list without a raised limit) and which do not (384 cars, CAN FD, angle, ALT, ALT_2, another brand, and
    for now a raised limit 288..384 - its 12/19 line stays until janpoo decides: never called).
(2) the torque table: M 255/288/320/352/384 x driver torque -600..+600 x request +-1 (and +-M/255) -> the torque the controller
    settles at, against the rule written again here; under 150 the allowance A, from 150 on 50 (149 / 150 / -149 / -150); a raised
    limit as before.
(3) a 255-list car sends what it did while |driver| >= 150 or the driver does not push against the command.
(4) the guarantee line (panda's check of the frame) never changes a value the allowance made.
(5) panda (libsafety, the safety code as it is, hyundai / hyundaiLegacy with the car's param) takes every LKAS11: steady and moving
    driver torque, several torques before, M five.
KOVA: 저속 운전자 여유 — 식·차·토크 표(−600~+600 × ±1)·150 문턱·그대로인 때·보증 줄 안 걸림·판다 거부 0.
"""
import random
import zlib

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai import kova_steer_limit as ksl
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.kova_steer_limit import (BASE_STEER_MAX, RAISED_LIMITS, low_allowance, low_allowance_params, panda_384_car,
                                                  set_limit_bits)
from opendbc.car.hyundai.values import CAR, CarControllerParams, HyundaiFlags, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.car.hyundai.tests.test_kova_steer_limit_1219 import RAISABLE, _step

LIMITS = (None,) + RAISED_LIMITS  # None = the stock 255
EXPECTED_A = {255: 100, 288: 98, 320: 82, 352: 66, 384: 50}  # the formula


def allowance_now(limit):
  """the allowance this code runs under 150: the formula for the stock 255, 50 (as before) with a raised limit for now"""
  return EXPECTED_A[BASE_STEER_MAX] if limit is None else 50


def _cp(platform):
  return CarInterface.get_params(str(platform), gen_empty_fingerprint(), [], False, False, False)


def _ci(platform, limit):
  CI = CarInterface(_cp(platform))
  if limit is not None:
    assert set_limit_bits(CI.CP, limit) == limit  # after the controller is made, as card does
  return CI


# ---- (1) the formula and the cars ---------------------------------------------------------------------------------------
def test_1_formula():
  assert {m: low_allowance(m) for m in EXPECTED_A} == EXPECTED_A
  assert low_allowance(170) == low_allowance(200) == 100 and low_allowance(400) == 50
  for m in range(170, 385):
    a = low_allowance(m)
    assert 50 <= a <= 100 and m + 2 * a <= ksl.PANDA_STEER_MAX + 2 * ksl.PANDA_DRIVER_ALLOWANCE


@pytest.mark.parametrize("platform", [str(p) for p in RAISABLE])
def test_1_the_255_list_takes_it_with_each_limit(platform):
  for limit in LIMITS:
    CI = _ci(platform, limit)
    CI.update([])
    CI.CC.read_flags()
    low = CI.CC.low_allowance_params
    if limit is not None:
      assert low is None  # a raised limit keeps its line for now
    else:
      assert low.STEER_DRIVER_ALLOWANCE == EXPECTED_A[BASE_STEER_MAX] and CI.CC.params.STEER_DRIVER_ALLOWANCE == 50
      assert (low.STEER_MAX, low.STEER_DELTA_UP, low.STEER_DELTA_DOWN, low.STEER_THRESHOLD) == (255, 3, 7, 150)


def _no_change_cars():
  cars = {}
  for platform in sorted(CAR, key=str):
    CP = _cp(platform)
    if CarControllerParams(CP).STEER_MAX == BASE_STEER_MAX and not int(CP.flags) & HyundaiFlags.CANFD:
      continue
    cars[str(platform)] = CP
    if int(CP.flags) & HyundaiFlags.CANFD:
      angle = _cp(platform)
      angle.kovaFlags = int(angle.kovaFlags) | int(HyundaiKovaFlags.CANFD_ANGLE_STEERING)
      cars[f"{platform}+angle"] = angle
  fake = _cp(CAR.KIA_SORENTO)
  fake.safetyConfigs[-1].safetyParam = int(fake.safetyConfigs[-1].safetyParam) | int(HyundaiSafetyFlags.ALT_LIMITS)
  cars["sorento + panda ALT"] = fake
  other = _cp(CAR.KIA_SORENTO)
  other.brand = "toyota"
  cars["sorento as another brand"] = other
  angle_255 = _cp(CAR.KIA_SORENTO)
  angle_255.steerControlType = structs.CarParams.SteerControlType.angle
  cars["sorento + angle"] = angle_255
  return cars


def test_1_no_other_car_takes_it(monkeypatch):
  cars = _no_change_cars()
  assert len(cars) >= 90
  for name, CP in cars.items():
    assert low_allowance_params(CP, CarControllerParams(CP), None) is None, name
  for name in ("sorento + panda ALT", "sorento as another brand", "sorento + angle"):
    assert not panda_384_car(cars[name])

  def never(*args, **kwargs):
    raise AssertionError("the low allowance used on a car without it")
  monkeypatch.setattr("opendbc.car.hyundai.carcontroller.low_allowance_torque", never)
  rnd = random.Random(30)
  for name, CP in cars.items():
    if CP.brand != "hyundai":
      continue
    CI = CarInterface(CP)
    for i in range(150):
      _step(CI, i, rnd.uniform(-1.6, 1.6), float(rnd.randint(-600, 600)), rnd.random() < 0.9, rnd.uniform(-60, 60))
    assert CI.CC.low_allowance_params is None, name


# ---- (2) the torque table -----------------------------------------------------------------------------------------------
def _expected_steady(request, driver, limit):
  """the rule written again: the torque a constant request and driver torque settle at"""
  base = BASE_STEER_MAX
  a = allowance_now(limit) if abs(driver) < 150 else 50
  new = int(round(request * base))
  driver_max = base + (a + driver) * 2
  driver_min = -base + (-a + driver) * 2
  if limit is None:
    high, low = max(min(base, driver_max), 0), min(max(-base, driver_min), 0)
  else:
    high = limit if driver_max >= base else max(min(base, driver_max), 0)
    low = -limit if driver_min <= -base else min(max(-base, driver_min), 0)
  return int(max(low, min(high, new)))


def _settle(CI, request, driver, frames=260):
  """the torque after frames of a constant request and driver torque (260 frames reach any value from any torque before)"""
  torque = None
  for i in range(frames):
    out, _ = _step(CI, i, request, driver, True, 0.0)
    torque = round(out[0] * BASE_STEER_MAX)
  return torque


@pytest.mark.parametrize("limit", LIMITS)
def test_2_torque_table(limit):
  m = limit or BASE_STEER_MAX
  a = allowance_now(limit)
  drivers = sorted(set(range(-600, 601, 20)) | {s * v for s in (-1, 1) for v in (49, 50, 51, a - 1, a, a + 1, 149, 150, 151)})
  CI = _ci(CAR.KIA_SORENTO, limit)
  table = {}
  for driver in drivers:
    for request in (-m / BASE_STEER_MAX, -1.0, 1.0, m / BASE_STEER_MAX):
      got = _settle(CI, request, float(driver))
      want = _expected_steady(request, driver, limit)
      assert got == want, (limit, driver, request, got, want)
      # inside panda's own driver line for that driver torque
      assert min(-384 + (-50 + driver) * 2, 0) <= got <= max(384 + (50 + driver) * 2, 0)
      table[(driver, request)] = got
  # the threshold: 149 takes A, 150 the stock 50
  for driver, request in ((-149, 1.0), (-150, 1.0), (149, -1.0), (150, -1.0)):
    assert table[(driver, request)] == _expected_steady(request, driver, limit)
  if a > 50:
    # an opposing driver under 150 leaves more torque than before, from 150 on the same as before
    assert CarControllerParams(_cp(CAR.KIA_SORENTO)).STEER_DRIVER_ALLOWANCE == 50
    assert table[(-100, 1.0)] > 255 + (50 - 100) * 2 and table[(-200, 1.0)] == max(255 + (50 - 200) * 2, 0)
    assert table[(100, -1.0)] < -(255 + (50 - 100) * 2) and table[(200, -1.0)] == 0


def test_2_sorento_255_examples():
  # M 255, request 1.0 (255): the driver against it by 60 / 100 / 140 / 149 / 150 / 200
  want = {-60: 255, -100: 255, -140: 175, -149: 157, -150: 55, -200: 0}
  before = {-60: 235, -100: 155, -140: 75, -149: 57, -150: 55, -200: 0}
  CI = _ci(CAR.KIA_SORENTO, None)
  for driver in want:
    assert _settle(CI, 1.0, float(driver)) == want[driver]
    assert max(min(255, 255 + (50 + driver) * 2), 0) == before[driver]


# ---- (3) the same as before where the rule does not act ---------------------------------------------------------------
@pytest.mark.parametrize("platform", [str(p) for p in RAISABLE])
def test_3_same_as_before_from_150_on_or_without_the_driver_against(platform, monkeypatch):
  rnd = random.Random(zlib.crc32(platform.encode()))
  frames = []
  for _ in range(600):
    request = rnd.uniform(-1.0, 1.0)
    if rnd.random() < 0.5:
      driver = float(rnd.choice((-1, 1)) * rnd.randint(150, 600))
    else:  # along the command (or none): the driver limit is never below the command
      driver = float(rnd.randint(0, 600)) * (1 if request >= 0 else -1)
    frames.append((request, driver, rnd.random() < 0.95, rnd.uniform(-60.0, 60.0)))
  new = CarInterface(_cp(platform))
  got = [_step(new, i, *f) for i, f in enumerate(frames)]
  with monkeypatch.context() as m:
    m.setattr("opendbc.car.hyundai.carcontroller.low_allowance_params", lambda *args: None)
    old = CarInterface(_cp(platform))
    want = [_step(old, i, *f) for i, f in enumerate(frames)]
  assert got == want


# ---- (4) the guarantee line changes nothing ---------------------------------------------------------------------------
@pytest.mark.parametrize("limit", LIMITS)
def test_4_guard_never_changes_a_value(limit, monkeypatch):
  seen = []
  guard = ksl.panda_driver_guard

  def spy(apply_torque, last, driver):
    out = guard(apply_torque, last, driver)
    seen.append((apply_torque, out))
    return out
  monkeypatch.setattr(ksl, "panda_driver_guard", spy)
  CI = _ci(CAR.KIA_SORENTO, limit)
  rnd = random.Random(1230 + (limit or 0))
  request, driver = 0.0, 0.0
  for i in range(3000):
    if i % 150 == 0:
      request = rnd.uniform(-1.6, 1.6)
    driver = max(-600.0, min(600.0, driver + rnd.uniform(-40.0, 40.0)))
    _step(CI, i, request, float(round(driver)), rnd.random() < 0.97, rnd.uniform(-60.0, 60.0))
  if allowance_now(limit) == 50:
    assert seen == []
  else:
    assert len(seen) > 2500 and all(a == b for a, b in seen)
  # and the guard itself does clip what panda would refuse
  assert guard(384, 380, -300.0) == 373 and guard(-384, -380, 300.0) == -373 and guard(10, 0, 0.0) == 3 and guard(400, 399, 0.0) == 384


# ---- (5) panda takes every frame ----------------------------------------------------------------------------------------
def _panda_frames(name, a, frames=1500):
  """(request, driver, latActive, angle): first a strong request held against a driver just under the allowance a and under 150
  on each side, then steady driver torque segments (both sides, under and over 150), moving driver torque (ramps and random walk)
  and strong requests of both signs, so the torque before each segment differs."""
  rnd = random.Random(zlib.crc32(name.encode()))
  out = []
  for request, driver in ((1.6, -(a - 2)), (-1.6, a - 2), (1.0, -140.0), (-1.0, 140.0)):
    out += [(request, float(driver), True, 0.0)] * 150
  while len(out) < frames:
    mode = rnd.choice(("steady", "steady", "ramp", "walk"))
    request = rnd.choice((-1, 1)) * rnd.uniform(0.3, 1.6)
    n = rnd.randint(80, 260)
    if mode == "steady":
      driver = float(rnd.choice((-600, -300, -200, -150, -149, -120, -100, -80, -60, -30, 0, 30, 60, 80, 100, 120, 149, 150, 200,
                                 300, 600)))
      seg = [driver] * n
    elif mode == "ramp":
      a, b = rnd.uniform(-600, 600), rnd.uniform(-600, 600)
      seg = [float(round(a + (b - a) * k / n)) for k in range(n)]
    else:
      d, seg = rnd.uniform(-200, 200), []
      for _ in range(n):
        d = max(-600.0, min(600.0, d + rnd.uniform(-25.0, 25.0)))
        seg.append(float(round(d)))
    for driver in seg:
      out.append((request, driver, rnd.random() < 0.98, rnd.uniform(-60.0, 60.0)))
  return out[:frames]


@pytest.mark.parametrize("platform", [str(p) for p in RAISABLE])
def test_5_panda_safety_takes_every_frame(platform):
  from opendbc.safety.tests.common import CANPackerSafety
  from opendbc.safety.tests.libsafety import libsafety_py
  safety = libsafety_py.libsafety
  packer = CANPackerSafety("hyundai_can_generated")
  for limit in LIMITS:
    CI = _ci(platform, limit)
    config = CI.CP.safetyConfigs[-1]
    model = {"hyundai": structs.CarParams.SafetyModel.hyundai, "hyundaiLegacy": structs.CarParams.SafetyModel.hyundaiLegacy}[str(config.safetyModel)]
    safety.set_safety_hooks(model, int(config.safetyParam))
    safety.init_tests()
    frames = _panda_frames(f"low/{platform}/{limit}", allowance_now(limit))
    sent = refused = opposed_low = 0
    for i, (request, driver, lat, angle) in enumerate(frames):
      safety.set_timer(i * 10_000)
      assert safety.safety_rx_hook(packer.make_can_msg_safety("MDPS12", 0, {"CR_Mdps_StrColTq": driver}))
      safety.set_controls_allowed(True)
      out, sends = _step(CI, i, request, driver, lat, abs(angle) % 80)
      torque = round(out[0] * BASE_STEER_MAX)
      opposed_low += lat and abs(driver) < 150 and torque * driver < 0 and abs(torque) > max(0, 255 + (50 - abs(driver)) * 2)
      for addr, dat, bus in sends:
        if addr == 0x340 and bus == 0:
          sent += 1
          if not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
            refused += 1
    assert sent == len(frames) and refused == 0, (platform, limit, refused)
    if allowance_now(limit) > 50:
      assert opposed_low > 0  # frames where the new allowance left more torque than before were driven
