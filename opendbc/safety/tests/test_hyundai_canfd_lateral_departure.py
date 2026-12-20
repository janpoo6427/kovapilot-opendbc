import pytest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE as Alt
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py


@pytest.fixture
def bus():
  safety = libsafety_py.libsafety
  safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC |
                          HyundaiSafetyFlags.LONG)
  safety.init_tests()
  safety.set_alternative_experience(Alt.ALWAYS_ON_LATERAL | Alt.CANFD_LATERAL_DEPARTURE)
  packer = CANPackerSafety("hyundai_canfd_generated")

  def can(name, values, bus=0):
    return packer.make_can_msg_safety(name, bus, values)

  return safety, can


def move_to_drive(safety, can):
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 0}))
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 5}))
  values = {f"WHL_Spd{side}Val": 18. for side in ("FL", "FR", "RL", "RR")}
  assert safety.safety_rx_hook(can("WHEEL_SPEEDS", values))


def steer(safety, can):
  return safety.safety_tx_hook(can("LFA", {"StrTqReqVal": 1, "ActToiSta": 1}))


def test_pedal_never_enables_longitudinal(bus):
  safety, can = bus
  move_to_drive(safety, can)
  safety.set_timer(19_999_999)
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 5, "ACCELERATOR_PEDAL": 15}))
  assert not steer(safety, can)
  safety.set_timer(20_000_000)
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 5, "ACCELERATOR_PEDAL": 15}))
  assert not steer(safety, can)
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 5}))
  assert steer(safety, can)
  assert not safety.get_controls_allowed()
  assert not safety.safety_tx_hook(can("SCC_CONTROL", {"aReqRaw": 0.5, "aReqValue": 0.5}))


@pytest.mark.parametrize("stop", ["reverse", "cancel", "invalid_rx"])
def test_loss_of_departure_permission(bus, stop):
  safety, can = bus
  move_to_drive(safety, can)
  safety.set_timer(20_000_000)
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 5, "ACCELERATOR_PEDAL": 15}))
  assert steer(safety, can)
  if stop == "reverse":
    assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 7}))
  elif stop == "cancel":
    assert safety.safety_rx_hook(can("CRUISE_BUTTONS", {"CRUISE_BUTTONS": 4}))
  else:
    invalid = can("ACCELERATOR", {"GEAR": 5})
    invalid.data[0] ^= 1
    assert not safety.safety_rx_hook(invalid)
  assert not steer(safety, can)
  assert not safety.get_controls_allowed()


@pytest.mark.parametrize("extra", [Alt.PEDAL_RESUME, Alt.STOCK_AUTO_CRUISE])
def test_auto_cruise_flags_inhibit_independent_departure(bus, extra):
  safety, can = bus
  safety.set_alternative_experience(Alt.ALWAYS_ON_LATERAL | Alt.CANFD_LATERAL_DEPARTURE | extra)
  move_to_drive(safety, can)
  safety.set_timer(20_000_000)
  assert safety.safety_rx_hook(can("ACCELERATOR", {"GEAR": 5, "ACCELERATOR_PEDAL": 15}))
  assert not steer(safety, can)
