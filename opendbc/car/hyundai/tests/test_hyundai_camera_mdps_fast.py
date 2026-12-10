import unittest

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.values import HyundaiKovaFlags  # KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags

# KOVA kova_clusflash_1201: the camera MDPS mirror goes out as soon as card receives the stock MDPS frame
# (CarController.fast_sends), not at the end of the step, so panda does not reject it as two stock frames late
# (IONIQ 9 drive 000007c4: 14 % rejected, camera 'check driver assistance' faults on the cluster).

STOCK = {
  "MDPS_EstStrAnglVal": 12.3,
  "MDPS_StrTqSnsrVal": 0.0,
  "MDPS_ADASAciActvSta_Lv2": 2,
  "MDPS_ADAS_AciFltSig_Lv2": 0,
  "MDPS_LkaToiActvSta": 1,
  "MDPS_LkaToiUnblSta": 0,
}
PAYLOAD = [i for i in range(3, 24) if i not in (6, 18)]  # the bytes panda compares with the stock frame


class TestHyundaiCameraMdpsFast(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.stock_packer = CANPacker("hyundai_canfd_generated")

  def _stock(self, counter, **values):
    return self.stock_packer.make_can_msg("MDPS", self.CAN.ECAN, STOCK | {"COUNTER": counter} | values)

  def _lfa(self, counter, state):
    return self.stock_packer.make_can_msg("LFA_ALT", self.CAN.CAM, {"COUNTER": counter, "ADAS_ActvACILvl2Sta": state})

  def _step(self):
    # end of the step: CS from the last stock frame, like card
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, 0)
    return msgs

  @staticmethod
  def _mirrors(msgs, bus):
    return [dat for address, dat, b in msgs if address == 0xEA and b == bus]

  def test_mirror_goes_out_at_once_and_not_again_in_the_step(self):
    stock = self._stock(5, MDPS_EstStrAnglVal=-3.2)
    sends = self.controller.fast_sends([(1, [stock, self._lfa(9, 1)])], self.CS)
    self.assertEqual(len(sends), 1)
    address, dat, bus = sends[0]
    self.assertEqual((address, bus, len(dat)), (0xEA, self.CAN.CAM, 24))
    self.assertEqual([dat[i] for i in PAYLOAD], [stock[1][i] for i in PAYLOAD])
    self.assertEqual(dat[6] & 0xF, 0x4)
    self.assertEqual(dat[18] & 0xF, 1)  # the camera LFA request (1) while the MDPS is active (2)
    self.assertEqual((dat[18] >> 4) & 0x7, 4)  # stock 0 goes to the camera as 4
    self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0xEA, None, bytearray(dat)))
    # the same step sends no second mirror; the next one without fast_sends does (as before)
    self.assertEqual(self._mirrors(self._step(), self.CAN.CAM), [])
    self.assertEqual(len(self._mirrors(self._step(), self.CAN.CAM)), 1)

  def test_one_mirror_per_stock_frame_oldest_first_last_two(self):
    frames = [self._stock(c, MDPS_EstStrAnglVal=float(c)) for c in (10, 11, 12)]
    sends = self.controller.fast_sends([(1, frames[:2])], self.CS)
    self.assertEqual([[d[i] for i in PAYLOAD] for _, d, _ in sends], [[f[1][i] for i in PAYLOAD] for f in frames[:2]])
    counters = [d[2] for _, d, _ in sends]
    self.assertEqual(counters[1], (counters[0] + 1) & 0xFF)
    self._step()
    # three stock frames in one CAN packet (card was late): only the last two, the oldest would be rejected anyway
    more = [self._stock(c, MDPS_EstStrAnglVal=float(c)) for c in (13, 14, 15)]
    sends = self.controller.fast_sends([(2, more)], self.CS)
    self.assertEqual([[d[i] for i in PAYLOAD] for _, d, _ in sends], [[f[1][i] for i in PAYLOAD] for f in more[1:]])
    self.assertEqual(sends[0][1][2], (counters[1] + 1) & 0xFF)
    # no stock frame in the CAN packet: nothing, and the step sends none either
    self._step()
    self.assertEqual(self.controller.fast_sends([(3, [self._lfa(1, 1)])], self.CS), [])
    self.assertEqual(self._mirrors(self._step(), self.CAN.CAM), [])

  def test_short_external_fault_hidden_like_the_step(self):
    # openpilot steers: an external-only fault (2) reaches the camera as 4 at once, the MDPS fault bit (3) never
    self.CS.mdps = self.CS.mdps | {"MDPS_ADASAciActvSta_Lv2": 2}
    self.CS.mdps_lv2_state = 2
    for _ in range(60):
      self._step()
    self.assertTrue(self.controller.angle_active)
    sends = self.controller.fast_sends([(1, [self._stock(20, MDPS_ADAS_AciFltSig_Lv2=2, MDPS_ADASAciActvSta_Lv2=1)])], self.CS)
    self.assertEqual((sends[0][1][18] >> 4) & 0x7, 4)
    sends = self.controller.fast_sends([(2, [self._stock(21, MDPS_ADAS_AciFltSig_Lv2=3, MDPS_ADASAciActvSta_Lv2=1)])], self.CS)
    self.assertEqual((sends[0][1][18] >> 4) & 0x7, 3)

  def test_fault_not_hidden_when_openpilot_did_not_steer(self):
    self.assertFalse(self.controller.angle_active)
    sends = self.controller.fast_sends([(1, [self._stock(30, MDPS_ADAS_AciFltSig_Lv2=2, MDPS_ADASAciActvSta_Lv2=1)])], self.CS)
    self.assertEqual((sends[0][1][18] >> 4) & 0x7, 2)

  def test_other_steering_sends_nothing_early(self):
    self.controller.CP = self.controller.CP.copy() if hasattr(self.controller.CP, "copy") else self.controller.CP
    self.controller.CP.kovaFlags &= ~HyundaiKovaFlags.CANFD_ANGLE_STEERING.value
    self.assertEqual(self.controller.fast_sends([(1, [self._stock(1)])], self.CS), [])


if __name__ == "__main__":
  unittest.main()
