"""KOVA: rejected stock-frame copies in carState.copyTxRejected (11/29 drive, Ioniq 9).

panda drops an LFA 0x12A (also CCNC_0x161, navigation 0x4A3) copy by design when its stock frame was already
forwarded; pandad marks the dropped frame with src = bus + 192. In the 11/29 drive (7a4, 7a5) these rejections
alone turned always-on steering off 8 times ("TAKE CONTROL"), so the interface counts them separately from the
steering frames.

KOVA: 판다가 일부러 버린 순정 프레임 사본(0x12A·0x161·0x4A3) 수를 carState.copyTxRejected에 센다. 11/29 주행에서
이 거절만으로 항시 조향이 8번 꺼졌기 때문에, 조향 프레임 거절과 나눠 볼 수 있게 한다."""
import unittest

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface, REJECTED_SRC_OFFSET
from opendbc.car.hyundai.values import CAR
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.tests import test_hyundai


def ioniq9():
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint(),
                               test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)
  return CP, CarInterface(CP)


def frame(addr, src, length=16):
  return CanData(addr, bytes(length), src)


class TestCopyTxRejected(unittest.TestCase):
  def test_counts_only_rejected_copies_on_the_car_bus(self):
    CP, CI = ioniq9()
    ecan = CanBus(CP).ECAN
    rejected = ecan + REJECTED_SRC_OFFSET
    packets = [(1_000_000, [
      frame(0x12A, rejected), frame(0x161, rejected, 32), frame(0x4A3, rejected, 8),  # 3 rejected copies
      frame(0xCB, rejected, 24),            # a rejected steering frame is not a copy
      frame(0x12A, ecan + 128),             # a sent (returned) copy
      frame(0x12A, 2),                      # the stock frame from the camera
      frame(0x12A, CanBus(CP).CAM + REJECTED_SRC_OFFSET),  # rejected on another bus
    ])]
    self.assertEqual(CI.update(packets).copyTxRejected, 3)
    self.assertEqual(CI.update(packets).copyTxRejected, 6)  # cumulative
    self.assertEqual(CI.update([]).copyTxRejected, 6)

  def test_counts_rejected_copies_towards_the_camera(self):
    # 000007b0 (11/29 20:4x): late camera MDPS mirror copies (0xEA, bus 2) dropped by panda turned always-on steering off
    # twice; button press copies (0x1CF) and navigation copies (0x4A3) towards the camera are copies as well.
    # 000007b0: 늦은 0xEA 거울 사본을 판다가 버린 것만으로 항시 조향이 2번 꺼졌다.
    CP, CI = ioniq9()
    cam_rejected = CanBus(CP).CAM + REJECTED_SRC_OFFSET
    ecan_rejected = CanBus(CP).ECAN + REJECTED_SRC_OFFSET
    packets = [(1_000_000, [
      frame(0xEA, cam_rejected, 24), frame(0x1CF, cam_rejected, 8), frame(0x4A3, cam_rejected, 8),  # 3 camera copies
      frame(0xEA, ecan_rejected, 24),       # 0xEA is never a copy towards the car
      frame(0xCB, cam_rejected, 24),        # nor a steering frame on any bus
      frame(0xEA, CanBus(CP).CAM + 128, 24),  # a sent (returned) mirror frame
    ])]
    self.assertEqual(CI.update(packets).copyTxRejected, 3)

  def test_other_cars_do_not_count(self):
    CP, CI = ioniq9()
    self.assertTrue(CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING)
    CP2 = CarInterface.get_non_essential_params(CAR.HYUNDAI_SONATA)
    CI2 = CarInterface(CP2)
    self.assertIsNone(CI2.copy_rejected_src)
    self.assertIsNone(CI2.copy_rejected_cam_src)
    self.assertEqual(CI2.update([(1, [frame(0x12A, 192)])]).copyTxRejected, 0)

  def test_plain_tuples_from_card(self):
    # card.py gives CarInterface.update plain (address, dat, src) tuples (can_capnp_to_list), not CanData.
    # card.py는 CanData가 아니라 그냥 튜플을 넘긴다. 11/29 콤마에서 card가 이것 때문에 죽었다.
    CP, CI = ioniq9()
    rejected = CanBus(CP).ECAN + REJECTED_SRC_OFFSET
    packets = [(1_000_000, [(0x12A, bytes(16), rejected), (0x12A, bytes(16), 2)])]
    self.assertEqual(CI.update(packets).copyTxRejected, 1)


if __name__ == "__main__":
  unittest.main()
