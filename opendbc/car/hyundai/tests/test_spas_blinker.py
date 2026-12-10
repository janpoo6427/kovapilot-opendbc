"""KOVA steering.auto_blinker on Hyundai CAN-FD camera-SCC cars (spas_blinker.py)."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.spas_blinker import (BLINKER_LEFT, BLINKER_OFF, BLINKER_RIGHT, SPAS1_ADDR, SPAS2_ADDR, STALK_ADDR,
                                              SpasStock, create_spas_blinker_messages, spas_blinker_enabled,
                                              spas_blinker_present, turn_signal_request)
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags

GearShifter = structs.CarState.GearShifter
CANFD_CAMERA = HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC
ECAN_OK = {SPAS1_ADDR: 24, SPAS2_ADDR: 32, STALK_ADDR: 8}
DBC = "hyundai_canfd_generated"


def fingerprint(ecan=None, cam=None):
  fp = gen_empty_fingerprint()
  fp[0].update(ECAN_OK if ecan is None else ecan)
  fp[2].update({} if cam is None else cam)
  return fp


def car_params(fp=None, car=CAR.HYUNDAI_IONIQ_9):
  return CarInterface.get_params(car, fingerprint() if fp is None else fp, [], False, False, False)


def test_present_needs_all_three_frames_and_camera_scc():
  assert spas_blinker_present(CANFD_CAMERA, ECAN_OK)
  for addr, size in ECAN_OK.items():
    assert not spas_blinker_present(CANFD_CAMERA, {**ECAN_OK, addr: size + 8})
    assert not spas_blinker_present(CANFD_CAMERA, {a: s for a, s in ECAN_OK.items() if a != addr})
  assert not spas_blinker_present(HyundaiFlags.CANFD, ECAN_OK)  # radar SCC
  assert not spas_blinker_present(HyundaiFlags.CANFD_CAMERA_SCC, ECAN_OK)  # CAN
  assert not spas_blinker_present(CANFD_CAMERA | HyundaiFlags.CANFD_LKA_STEER_MSG, ECAN_OK)  # the car bus is bus 1
  assert not spas_blinker_present(CANFD_CAMERA, None)


def test_car_params_mark_the_car_only():
  CP = car_params()
  assert CP.kovaFlags & HyundaiKovaFlags.SPAS_BLINKER
  # opendbc never sets the panda flag itself: kovapilot does per session (steering.auto_blinker)
  assert not CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_SPAS_BLINKER
  assert not spas_blinker_enabled(CP)
  assert not car_params(fingerprint(ecan={SPAS1_ADDR: 24, SPAS2_ADDR: 32})).kovaFlags & HyundaiKovaFlags.SPAS_BLINKER
  assert not car_params(fingerprint(cam={0x50: 16})).kovaFlags & HyundaiKovaFlags.SPAS_BLINKER  # LKA steering harness


def test_enabled_needs_flag_and_car():
  CP = car_params()
  CP.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
  assert spas_blinker_enabled(CP)
  CP.kovaFlags &= ~HyundaiKovaFlags.SPAS_BLINKER.value
  assert not spas_blinker_enabled(CP)


def _cs(gear=GearShifter.drive, left=False, right=False, fresh=True):
  CS = structs.CarState.new_message()
  CS.gearShifter = gear
  CS.leftBlinkerStalk, CS.rightBlinkerStalk, CS.blinkerStalkFresh = left, right, fresh
  return CS


def _cc(left=False, right=False):
  CC = structs.CarControl.new_message()
  CC.kovaLeftTurnSignal, CC.kovaRightTurnSignal = left, right
  return CC


def test_request_only_in_drive_with_the_stalk_at_rest():
  assert turn_signal_request(_cc(left=True), _cs()) == BLINKER_LEFT
  assert turn_signal_request(_cc(right=True), _cs()) == BLINKER_RIGHT
  assert turn_signal_request(_cc(), _cs()) == BLINKER_OFF
  assert turn_signal_request(_cc(True, True), _cs()) == BLINKER_OFF
  for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral, GearShifter.unknown):
    assert turn_signal_request(_cc(left=True), _cs(gear=gear)) == BLINKER_OFF
  # the driver's stalk always wins, also the same side; an unknown stalk is not at rest
  assert turn_signal_request(_cc(left=True), _cs(left=True)) == BLINKER_OFF
  assert turn_signal_request(_cc(left=True), _cs(right=True)) == BLINKER_OFF
  assert turn_signal_request(_cc(left=True), _cs(fresh=False)) == BLINKER_OFF


def _stock(counter=7, fresh=(True, True), blinker=0):
  stock = SpasStock()
  stock.counter = {SPAS1_ADDR: counter, SPAS2_ADDR: counter + 20}
  stock.fresh = {SPAS1_ADDR: fresh[0], SPAS2_ADDR: fresh[1]}
  stock.blinker = blinker
  return stock


def test_messages_while_stock_frames_fresh():
  packer, CAN = CANPacker(DBC), CanBus(car_params())
  msgs = create_spas_blinker_messages(packer, CAN, _stock(), BLINKER_LEFT)
  assert [(m[0], len(m[1]), m[2]) for m in msgs] == [(SPAS1_ADDR, 24, CAN.ECAN), (SPAS2_ADDR, 32, CAN.ECAN)]
  (_, spas1, _), (_, spas2, _) = msgs
  assert spas1[2] == 8 and not any(spas1[3:])
  assert spas2[2] == 28 and spas2[16] == 0x60 and not any(spas2[3:16]) and not any(spas2[17:])
  assert create_spas_blinker_messages(packer, CAN, _stock(), BLINKER_RIGHT)[1][1][16] == 0x80
  assert create_spas_blinker_messages(packer, CAN, _stock(counter=255), BLINKER_LEFT)[0][1][2] == 0
  # every call (every frame, 100 Hz) while the stock frame is fresh, not only when a new one came
  stock = _stock()
  assert all(len(create_spas_blinker_messages(packer, CAN, stock, BLINKER_LEFT)) == 2 for _ in range(5))
  assert [m[0] for m in create_spas_blinker_messages(packer, CAN, _stock(fresh=(False, True)), BLINKER_LEFT)] == [SPAS2_ADDR]
  assert create_spas_blinker_messages(packer, CAN, _stock(fresh=(False, False)), BLINKER_LEFT) == []


def test_no_messages_without_request_or_with_stock_use():
  packer, CAN = CANPacker(DBC), CanBus(car_params())
  assert create_spas_blinker_messages(packer, CAN, _stock(), BLINKER_OFF) == []
  assert create_spas_blinker_messages(packer, CAN, _stock(), 2) == []
  # the parking ECU uses BLINKER_CONTROL itself (parking assist): leave it
  assert create_spas_blinker_messages(packer, CAN, _stock(blinker=3), BLINKER_LEFT) == []


def _frames(packer, counter, stalk_left=0, stalk_right=0):
  return [packer.make_can_msg("SPAS1", 0, {"COUNTER": counter}), packer.make_can_msg("SPAS2", 0, {"COUNTER": counter}),
          packer.make_can_msg("BLINKER_STALKS", 0, {"LEFT_BLINKER": stalk_left, "RIGHT_BLINKER": stalk_right})]


def test_car_state_reads_stalk_and_stock_frames():
  CP = car_params()
  CI = CarInterface(CP)
  packer = CANPacker(DBC)
  t = 10_000_000_000
  CS = CI.update([(t, list(_frames(packer, 7, stalk_left=1)))])
  car_state = CI.CS
  assert isinstance(car_state, CarState)
  assert CS.leftBlinkerStalk and not CS.rightBlinkerStalk and CS.blinkerStalkFresh
  assert car_state.spas_stock.fresh == {SPAS1_ADDR: True, SPAS2_ADDR: True}
  assert car_state.spas_stock.counter == {SPAS1_ADDR: 7, SPAS2_ADDR: 7}
  # an update without SPAS frames: still fresh for 100 ms (panda keeps our frame that long), the stalk for 0.5 s
  CS = CI.update([(t + 10_000_000, [])])
  assert car_state.spas_stock.fresh == {SPAS1_ADDR: True, SPAS2_ADDR: True}
  assert CS.blinkerStalkFresh
  CI.update([(t + 99_000_000, [])])
  assert car_state.spas_stock.fresh == {SPAS1_ADDR: True, SPAS2_ADDR: True}
  CI.update([(t + 100_000_000, [])])
  assert car_state.spas_stock.fresh == {SPAS1_ADDR: False, SPAS2_ADDR: False}
  CS = CI.update([(t + 400_000_000, [])])
  assert CS.blinkerStalkFresh
  CS = CI.update([(t + 600_000_000, [])])
  assert not CS.blinkerStalkFresh


def test_rejected_frames_counted_as_copies():
  CP = car_params()
  CI = CarInterface(CP)
  src = CanBus(CP).ECAN + 192
  CS = CI.update([(10_000_000_000, [(SPAS2_ADDR, b"\x00" * 32, src), (SPAS1_ADDR, b"\x00" * 24, src), (0x2A4, b"\x00" * 24, src)])])
  assert CS.copyTxRejected == 2


def test_other_cars_unchanged():
  # no SPAS frames in the fingerprint: nothing parsed, nothing counted
  CP = car_params(fingerprint(ecan={}))
  assert not CP.kovaFlags & HyundaiKovaFlags.SPAS_BLINKER
  CI = CarInterface(CP)
  CS = CI.update([(10_000_000_000, [(SPAS2_ADDR, b"\x00" * 32, CanBus(CP).ECAN + 192)])])
  assert not CS.blinkerStalkFresh
  assert CS.copyTxRejected == 0


class TestSpasBlinker(unittest.TestCase):
  pass


for _name, _check in list(globals().items()):
  if _name.startswith("test_") and callable(_check):
    setattr(TestSpasBlinker, _name, staticmethod(_check))


if __name__ == "__main__":
  unittest.main()
