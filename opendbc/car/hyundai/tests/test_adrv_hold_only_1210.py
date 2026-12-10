#!/usr/bin/env python3
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11 '1EA가 없다면 운전자가 켠 방향지시등 유지는 하지 않고, 네비, 램프 방향지시등만 spas로
#켜는거지 만약 spas도 없다면 둘다 안하는거야.', 10:17 '가로 진행해'): the car side of '가'.
#  1 the start fingerprint marks the car (CarParams.kovaFlags CANFD_ADRV_HOLD_FP) only with the camera ADRV_0x1ea of 32 bytes on
#    the camera bus of a CAN-FD camera SCC angle steering car; nothing else of CarParams changes with it;
#  3·4 on a 0x1EA hold session (panda flags CANFD_SPAS_BLINKER and CANFD_ADRV_BLINK_HOLD) a driver's turn signal
#    (CarControl.kovaTurnSignalHold) never goes by SPAS: by the ADRV_0x1ea copy while the camera frame is fresh, nothing while it is
#    lost (more than ADRV_CAM_FRESH_NS), the copy again when it is back; the navigation turn signal stays SPAS; the driver's other
#    stalk ends it in that frame. New tests only.
# KOVA kova_adrvonly2_1210: '가' 차 쪽 새 시험 — 시동 지문 0x1EA 표시, 0x1EA 유지 세션의 운전자 깜빡이 = SPAS 0(신선하면 사본, 끊기면 0).
import unittest
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.interface import CarInterface, adrv_hold_fp_present
from opendbc.car.hyundai.spas_blinker import ADRV_CAM_FRESH_NS, BLINKER_LEFT, BLINKER_OFF, BLINKER_RIGHT, SPAS1_ADDR, SPAS2_ADDR, SpasStock
from opendbc.car.hyundai.values import (CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, DBC, HyundaiKovaFlags,
                                       HyundaiSafetyFlags)

SPAS = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
HOLD = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value
FP = int(HyundaiKovaFlags.CANFD_ADRV_HOLD_FP)
LEFT, RIGHT, BOTH = 0x20, 0x40, 0x60
GearShifter = structs.CarState.GearShifter
T0 = 10**9
STEP = 10_000_000


def ioniq9_fingerprint(adrv=32, adrv_bus=None, lka=False):
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config in (CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE):
    for requirement in config.required_messages:
      fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  fingerprint[CAN.ECAN].update({0x165: 24, 0x16A: 32, 0x3C1: 8})
  if adrv is not None:
    fingerprint[CAN.CAM if adrv_bus is None else adrv_bus][0x1EA] = adrv
  if lka:
    fingerprint[CAN.CAM][0x50] = 16
  return fingerprint


def ioniq9_fw():
  return [structs.CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0])
          for (ecu, address, _), versions in FW_VERSIONS[CAR.HYUNDAI_IONIQ_9].items()]


def adrv_1ea(counter, hold=0, seed=3):
  d = bytearray((i * 11 + seed) & 0xFF for i in range(32))
  d[2] = counter & 0xFF
  d[3] = (d[3] & ~BOTH & 0xFF) | hold
  chk = hkg_can_fd_checksum(0x1EA, None, d)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class TestAdrvHoldFingerprint(unittest.TestCase):
  def test_flag_only_with_the_camera_frame(self):
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(), ioniq9_fw(), False, False, False)
    self.assertTrue(CP.kovaFlags & FP)
    self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING and CP.kovaFlags & HyundaiKovaFlags.SPAS_BLINKER)
    for kw in ({"adrv": None}, {"adrv": 24}, {"adrv": 8}, {"adrv_bus": 0}, {"adrv_bus": 1}, {"lka": True}):
      with self.subTest(**kw):
        other = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(**kw), ioniq9_fw(), False, False, False)
        self.assertFalse(other.kovaFlags & FP)

  def test_only_the_bit_changes(self):
    for alpha_long in (False, True):
      a = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(), ioniq9_fw(), alpha_long, False, False).to_dict()
      b = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(adrv=None), ioniq9_fw(), alpha_long, False, False).to_dict()
      self.assertEqual(a.pop("kovaFlags"), b.pop("kovaFlags") | FP)
      self.assertEqual(a, b)  # the panda safety param and every other field as without the frame

  def test_not_on_can_cars(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[2][0x1EA] = 32
    fingerprint[0][0x1EA] = 32
    CP = CarInterface.get_params(CAR.HYUNDAI_SONATA, fingerprint, [], False, False, False)
    self.assertFalse(CP.kovaFlags & FP)

  def test_present_helper(self):
    self.assertTrue(adrv_hold_fp_present({0x1EA: 32}))
    for cam in ({0x1EA: 24}, {}, None, {0x1EB: 32}):
      self.assertFalse(adrv_hold_fp_present(cam))


class TestAdrvHoldOnlyCar(unittest.TestCase):
  def setUp(self, flags=SPAS | HOLD):
    CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, ioniq9_fingerprint(), ioniq9_fw(), False, False, False)
    CP.safetyConfigs[-1].safetyParam |= flags
    self.controller = CarController(DBC[CP.carFingerprint], CP)
    out = structs.CarState.new_message()
    out.vEgo = out.vEgoRaw = 60 / 3.6
    out.cruiseState.enabled = True
    out.gearShifter = GearShifter.drive
    out.blinkerStalkFresh = True
    stock = SpasStock()
    stock.counter = {SPAS1_ADDR: 7, SPAS2_ADDR: 27}
    stock.fresh = {SPAS1_ADDR: True, SPAS2_ADDR: True}
    stock.blinker = 0
    self.CS = SimpleNamespace(out=out, lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
                              is_metric=True, spas_stock=stock)
    self.CC = structs.CarControl.new_message()
    self.CC.enabled = True
    self.CC.latActive = True
    self.CAN = self.controller.CAN
    self.now = T0

  def _step(self, left=False, right=False, hold=False, stalk_left=False, stalk_right=False, camera=True):
    """One controller frame (10 ms): the camera ADRV_0x1ea in this step's CAN (fast_sends) when camera, then update.
    Returns (SPAS2 BLINKER_CONTROL sent or None, the ADRV_0x1ea copies of fast_sends)."""
    self.now += STEP
    self.CC.kovaLeftTurnSignal, self.CC.kovaRightTurnSignal, self.CC.kovaTurnSignalHold = left, right, hold
    self.CS.out.leftBlinkerStalk, self.CS.out.rightBlinkerStalk = stalk_left, stalk_right
    packets = [(self.now, [(0x1EA, adrv_1ea(self.now // STEP), self.CAN.CAM)])] if camera else [(self.now, [])]
    copies = [s for s in self.controller.fast_sends(packets, self.CS) if s[0] == 0x1EA]
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, self.now)
    spas2 = [dat for address, dat, _ in msgs if address == SPAS2_ADDR]
    return ((spas2[0][16] >> 5) if spas2 else None), copies

  def _warm(self):
    self._step()
    self._step()

  def test_fresh_camera_copy_and_no_spas(self):
    self._warm()
    for left, right, bits in ((True, False, LEFT), (False, True, RIGHT)):
      self._step(left=left, right=right, hold=True)
      blinker, copies = self._step(left=left, right=right, hold=True)
      self.assertIsNone(blinker)
      self.assertEqual(self.controller.adrv_hold_side, BLINKER_LEFT if left else BLINKER_RIGHT)
      self.assertEqual([c[1][3] & BOTH for c in copies], [bits])

  def test_lost_camera_holds_nothing_no_spas_then_back(self):
    self._warm()
    self._step(left=True, hold=True)
    lost = int(ADRV_CAM_FRESH_NS // STEP) + 1
    seen = []
    for i in range(lost + 40):  # 0.5 s without the camera frame
      blinker, copies = self._step(left=True, hold=True, camera=False)
      seen.append((blinker, self.controller.adrv_hold_side, len(copies)))
      if i >= lost:
        self.assertIsNone(blinker, i)  # '가' 4: no SPAS while the camera frame is lost
        self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF, i)
    self.assertTrue(all(b is None for b, _, _ in seen))  # never SPAS for a driver's turn signal, fresh or not
    self.assertEqual(sum(n for _, _, n in seen), 0)  # no camera frame, no copy
    blinker, copies = self._step(left=True, hold=True)  # back: the copy of this frame still carries the side of the frame before
    self.assertIsNone(blinker)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_LEFT)
    blinker, copies = self._step(left=True, hold=True)
    self.assertEqual([c[1][3] & BOTH for c in copies], [LEFT])

  def test_navigation_turn_signal_stays_spas(self):
    self._warm()
    for left, right, spas in ((True, False, 3), (False, True, 4)):
      for camera in (True, False):
        with self.subTest(left=left, camera=camera):
          self.setUp()
          self._warm()
          for _ in range(15):
            blinker, copies = self._step(left=left, right=right, hold=False, camera=camera)
          self.assertEqual(blinker, spas)
          self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF)
          self.assertTrue(all(c[1][3] & BOTH == 0 for c in copies))

  def test_other_stalk_ends_it_in_that_frame(self):
    self._warm()
    self._step(left=True, hold=True)
    blinker, _ = self._step(left=True, hold=True, stalk_right=True)
    self.assertIsNone(blinker)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_OFF)
    blinker, _ = self._step(left=True, hold=True, stalk_left=True)  # the driver's same stalk keeps it (janpoo 12/10 00:58)
    self.assertIsNone(blinker)
    self.assertEqual(self.controller.adrv_hold_side, BLINKER_LEFT)

  def test_session_without_the_hold_flag_as_before(self):
    # kovapilot sends no hold value there; were one sent, it goes by SPAS as before (and no copy)
    self.setUp(flags=SPAS)
    self._warm()
    for _ in range(15):
      blinker, copies = self._step(left=True, hold=True)
    self.assertEqual(blinker, 3)
    self.assertEqual(copies, [])


if __name__ == "__main__":
  unittest.main()
