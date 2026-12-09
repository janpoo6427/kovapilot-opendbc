#!/usr/bin/env python3
# KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21, 13:33, 13:37, 14:27): panda checks of the stock LFA green flag
# (ALT_EXP_STOCK_LFA_GREEN, Hyundai CAN FD angle steering, the carrot form). New tests only; the old safety tests are unchanged.
# KOVA kova_lfagreen3_1208: 순정 LFA 초록 비트의 판다 검사 새 시험(옛 safety 시험은 안 고침).
import unittest

from opendbc.car.hyundai.hyundaicanfd import touch_crc8
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

TOUCH_HOST_MAX_AGE_US = 250000
LFAHDA_HOST_MAX_AGE_US = 150000


def touch_bytes(counter, touch=0, byte3=0x05):
  dat = bytearray([0, counter & 0xFF, touch, byte3, 0x00, 0x00, 0x11, 0x22])
  dat[0] = touch_crc8(dat[1:8])
  return bytes(dat)


def touch_window(dat):
  out = bytearray(dat)
  out[2], out[4], out[5] = 3, 50, 50
  out[0] = touch_crc8(out[1:8])
  return bytes(out)


def lfahda_icon(dat):
  return ((dat[5] >> 7) & 1) | ((dat[6] & 1) << 1)


class StockLfaGreenBase(base_tests.TestHyundaiCanfdAngleSteering):
  GREEN = True

  def setUp(self):
    super().setUp()
    if self.GREEN:
      self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)
    self.mirror_counter = 0

  # *** helpers ***

  def _green_mirror(self, state=1, template=None, **values):
    """The carrot form mirror: the stock frame with only the state as the camera asks (and values)."""
    stock = self.stock_mdps if template is None else template
    self.mirror_counter = (self.mirror_counter + 1) & 0xFF
    return self.packer.make_can_msg_safety("MDPS", 2, stock | {"COUNTER": self.mirror_counter,
                                                              "MDPS_ADASAciActvSta_Lv2": state, **values})

  def _rx_mdps(self, **values):
    """A stock MDPS frame (self.stock_mdps with values), the packer counter (no repeated counters)."""
    self.stock_mdps |= values
    self._rx(self.packer.make_can_msg_safety("MDPS", self.PT_BUS, {k: v for k, v in self.stock_mdps.items() if k != "COUNTER"}))

  def _steer_with_stock(self):
    """openpilot steers, then the stock MDPS frame twice (the newest and the one before are the stock frame)."""
    steering = self._steer_active()
    self._rx_mdps()
    self._rx_mdps()
    return steering

  def _rx_touch(self, dat):
    self._rx(libsafety_py.make_CANPacket(0x2AF, 0, dat))

  def _tx_touch(self, dat):
    return self._tx(libsafety_py.make_CANPacket(0x2AF, 2, dat))

  def _lfahda_msg(self, counter, bus, **values):
    return self.packer.make_can_msg_safety("LFAHDA_CLUSTER", bus, {"COUNTER": counter, "HDA_ICON": 1, "NEW_SIGNAL_1": 3,
                                                                    **values})

  def _lfahda_forward(self, t_us, counter, **values):
    """A camera LFAHDA_CLUSTER on its way to the cluster: (bytes the cluster gets, camera bytes, replaced)."""
    self.safety.set_timer(t_us)
    msg = self._lfahda_msg(counter, 2, **values)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1E0), 0)
    self._rx(msg)
    stock = bytes(msg[0].data[0:16])
    out = libsafety_py.make_CANPacket(0x1E0, 2, stock)
    replaced = self.safety.safety_fwd_replace(msg, out)
    return bytes(out[0].data[0:16]), stock, replaced

  def _lfahda_keep(self, t_us, counter, **values):
    """A host LFAHDA_CLUSTER copy like the firmware: the TX hook, then safety_tx_kept (kept, never sent itself)."""
    self.safety.set_timer(t_us)
    msg = self._lfahda_msg(counter, 0, **values)
    accepted = self._tx(msg)
    if accepted:
      self.assertTrue(self.safety.safety_tx_kept(msg))
      self.assertTrue(self.safety.safety_fwd_replace_source(msg))
    return accepted


class TestStockLfaGreenOn(StockLfaGreenBase):
  """ALT_EXP_STOCK_LFA_GREEN set."""

  # *** the camera MDPS mirror (0xEA bus 2) ***

  def test_mirror_keeps_stock_fault_and_lka_toi(self):
    self.assertTrue(self._steer_with_stock())
    # the stock frame as it is: fault 0, LkaToiActvSta 1, LkaToiUnblSta 0 (stock), state as the camera asks
    self.assertTrue(self._tx(self._green_mirror(1)))
    for lka_toi in ({"MDPS_LkaToiActvSta": 0}, {"MDPS_LkaToiUnblSta": 1}, {"MDPS_LkaToiActvSta": 0, "MDPS_LkaToiUnblSta": 1}):
      self.assertFalse(self._tx(self._green_mirror(1, **lka_toi)), lka_toi)
    # a real 0 sent as 4 (the old form) is refused with the flag
    self.assertFalse(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=4)))
    self.assertTrue(self._tx(self._green_mirror(1)))

  def test_mirror_byte6_follows_stock(self):
    self.assertTrue(self._steer_with_stock())
    self._rx_mdps(MDPS_LkaToiActvSta=0, MDPS_LkaToiUnblSta=1)
    self._rx_mdps()
    self.assertTrue(self._tx(self._green_mirror(1)))
    self.assertFalse(self._tx(self._green_mirror(1, MDPS_LkaToiUnblSta=0)))

  def test_mirror_driver_torque_spoof(self):
    self.assertTrue(self._steer_with_stock())
    for stock_torque in (0, 35, -120, 3000):
      self._rx_mdps(MDPS_StrTqSnsrVal=stock_torque)
      self._rx_mdps()
      self.assertTrue(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=stock_torque)), stock_torque)
      self.assertTrue(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=stock_torque + 220)), stock_torque)
      for other in (221, 219, -220, 440, 1):
        self.assertFalse(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=stock_torque + other)), (stock_torque, other))

  def test_mirror_torque_spoof_only_in_valid_range(self):
    self.assertTrue(self._steer_with_stock())
    # raw 0x1FFD - 220 = 7969 (physical 3874): + 220 stays valid; one more and it is refused
    self._rx_mdps(MDPS_StrTqSnsrVal=3874)
    self._rx_mdps()
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=3874 + 220)))
    self._rx_mdps(MDPS_StrTqSnsrVal=3875)
    self._rx_mdps()
    self.assertFalse(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=3875 + 220)))
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=3875)))

  def test_mirror_other_bytes_still_checked(self):
    self.assertTrue(self._steer_with_stock())
    for values in ({"MDPS_PaStrAnglVal": 1.0}, {"MDPS_EstStrAnglVal": 1.0}, {"MDPS_OutTqVal": 1.0}, {"MDPS_LkaToiFltSta": 1},
                   {"MDPS_ADASAciActvSta_Lv2": 2}, {"MDPS_StrTqSnsrVal": 220, "MDPS_PaStrAnglVal": 1.0}):
      self.assertFalse(self._tx(self._green_mirror(**({"state": 1} | values))), values)
    self.assertTrue(self._tx(self._green_mirror(1)))

  def test_mirror_one_frame_lag(self):
    self._steer_with_stock()
    self._rx_mdps(MDPS_EstStrAnglVal=1.0, MDPS_StrTqSnsrVal=10)
    previous = dict(self.stock_mdps)
    self._rx_mdps(MDPS_EstStrAnglVal=2.0, MDPS_StrTqSnsrVal=20)
    current = dict(self.stock_mdps)
    self.assertTrue(self._tx(self._green_mirror(1, template=previous, MDPS_StrTqSnsrVal=230)))
    self.assertTrue(self._tx(self._green_mirror(1, template=current, MDPS_StrTqSnsrVal=240)))
    # the torque of one frame with the bytes of the other is refused
    self.assertFalse(self._tx(self._green_mirror(1, template=current, MDPS_StrTqSnsrVal=230)))

  def test_mirror_real_fault_unchanged(self):
    self._rx_mdps(MDPS_ADAS_AciFltSig_Lv2=1, MDPS_ADASAciActvSta_Lv2=3)
    self._rx_mdps()
    self.assertTrue(self._tx(self._green_mirror(3)))
    for fault in (0, 4, 5):
      self.assertFalse(self._tx(self._green_mirror(3, MDPS_ADAS_AciFltSig_Lv2=fault)), fault)

  def test_mirror_hides_short_external_fault_as_no_fault(self):
    self.assertTrue(self._steer_with_stock())
    t0 = 10_000_000
    self.safety.set_timer(t0)
    self._rx_mdps(MDPS_ADAS_AciFltSig_Lv2=0, MDPS_EstStrAnglVal=1.0)
    self._rx_mdps(MDPS_ADAS_AciFltSig_Lv2=2, MDPS_EstStrAnglVal=2.0)
    self.safety.set_timer(t0 + 1000)
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=0)))  # decision 3 A: 0 in the first 0.5 s
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=2)))
    self.assertFalse(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=4)))  # the old hidden value is refused
    self.safety.set_timer(t0 + 400_000)
    self._rx_mdps()
    self.safety.set_timer(t0 + 499_999)
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=0)))
    self.safety.set_timer(t0 + 500_000)
    self.assertFalse(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=0)))
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=2)))

  def test_mirror_external_fault_without_steering_not_hidden(self):
    self.assertTrue(self._steer_with_stock())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    t0 = 10_000_000
    self.safety.set_timer(t0)
    self._rx_mdps(MDPS_ADAS_AciFltSig_Lv2=2, MDPS_EstStrAnglVal=3.0)
    self._rx_mdps()
    self.assertFalse(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=0)))
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_ADAS_AciFltSig_Lv2=2)))

  def test_mirror_while_openpilot_rests(self):
    # decision 2 A: also without openpilot steering the mirror is the stock frame (state as the camera asks)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._green_mirror(1)))
    self.assertTrue(self._tx(self._green_mirror(1, MDPS_StrTqSnsrVal=220)))

  # *** the hands-on frame 0x2AF ***

  def test_touch_copy_of_car_frame(self):
    car = touch_bytes(0x10)
    self._rx_touch(car)
    self.assertTrue(self._tx_touch(car))
    self.assertTrue(self._tx_touch(touch_window(car)))

  def test_touch_copy_refused_otherwise(self):
    car = touch_bytes(0x20)
    self._rx_touch(car)
    bad_checksum = bytearray(touch_window(car))
    bad_checksum[0] ^= 0x01
    other_touch = bytearray(touch_window(car))
    other_touch[2] = 4
    other_touch[0] = touch_crc8(other_touch[1:8])
    other_byte = bytearray(car)
    other_byte[3] ^= 0x01
    other_byte[0] = touch_crc8(other_byte[1:8])
    window_other_byte = bytearray(touch_window(car))
    window_other_byte[6] ^= 0x01
    window_other_byte[0] = touch_crc8(window_other_byte[1:8])
    for dat in (bad_checksum, other_touch, other_byte, window_other_byte, touch_bytes(0x21)):
      self.assertFalse(self._tx_touch(bytes(dat)), bytes(dat).hex())
    self.assertTrue(self._tx_touch(car))

  def test_touch_copy_needs_a_car_frame(self):
    self.assertFalse(self._tx_touch(touch_bytes(0x30)))

  def test_touch_copy_newest_or_one_before(self):
    first, second, third = touch_bytes(1), touch_bytes(2, touch=1), touch_bytes(3)
    self._rx_touch(first)
    self._rx_touch(second)
    self.assertTrue(self._tx_touch(first))
    self.assertTrue(self._tx_touch(touch_window(second)))
    self._rx_touch(third)
    self.assertFalse(self._tx_touch(first))
    self.assertTrue(self._tx_touch(second))
    self.assertTrue(self._tx_touch(third))

  def test_touch_car_frame_blocked_while_copy_fresh(self):
    car = touch_bytes(0x40)
    self.safety.set_timer(1_000_000)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x2AF), 2)  # no copy yet: the car frame goes to the camera
    self._rx_touch(car)
    self.assertTrue(self._tx_touch(car))
    for t in (1_000_000, 1_100_000, 1_000_000 + TOUCH_HOST_MAX_AGE_US - 1):
      self.safety.set_timer(t)
      self.assertEqual(self.safety.safety_fwd_hook(0, 0x2AF), -1, t)
    # copies stop: the car frame goes again
    self.safety.set_timer(1_000_000 + TOUCH_HOST_MAX_AGE_US)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x2AF), 2)
    # also without openpilot steering (janpoo 13:33: always)
    self.safety.set_controls_allowed(False)
    self.safety.set_timer(2_000_000)
    self.assertTrue(self._tx_touch(car))
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x2AF), -1)
    # the camera's other way and other frames are not touched
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x2AF), 0)

  def test_touch_refused_copy_does_not_block(self):
    self.safety.set_timer(1_000_000)
    self._rx_touch(touch_bytes(0x50))
    self.assertFalse(self._tx_touch(touch_bytes(0x51)))
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x2AF), 2)

  # *** LFAHDA_CLUSTER 0x1E0 LFA_ICON ***

  def test_lfahda_camera_green_gray_without_host(self):
    self.safety.set_controls_allowed(True)
    dat, stock, replaced = self._lfahda_forward(1_000_000, 1, LFA_ICON=2)
    self.assertTrue(replaced)
    self.assertEqual(lfahda_icon(stock), 2)
    self.assertEqual(lfahda_icon(dat), 1)
    self.assertEqual(dat[2], stock[2])  # the camera counter
    # 2 (bit 48) to 1 (bit 47): byte 5 bit 7 and byte 6 bit 0, and the checksum
    self.assertEqual([i for i in range(16) if dat[i] != stock[i]], [0, 1, 5, 6])
    for icon in (0, 1):
      dat, stock, replaced = self._lfahda_forward(1_050_000, 2, LFA_ICON=icon)
      self.assertFalse(replaced, icon)
      self.assertEqual(dat, stock)
    # KOVA kova_lfamatch2_1209: old test expectation changed (janpoo 12/09 21:03 '판다 A'): the camera green blink (3) shows gray (1)
    # KOVA kova_lfamatch2_1209: 옛 시험 기대값 바꿈(janpoo 12/09 21:03 '판다 A'): 카메라 초록 깜빡임(3)도 회색(1)
    dat, stock, replaced = self._lfahda_forward(1_050_000, 2, LFA_ICON=3)
    self.assertTrue(replaced, 3)
    self.assertEqual(lfahda_icon(dat), 1)

  def test_lfahda_green_only_with_lateral_control(self):
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
    self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=1))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._lfahda_keep(1_010_000, 2, LFA_ICON=2))
    dat, stock, replaced = self._lfahda_forward(1_020_000, 3, LFA_ICON=1, HDA_ICON=0, NEW_SIGNAL_1=5)
    self.assertTrue(replaced)
    self.assertEqual(lfahda_icon(dat), 2)
    # every other field is the camera's (not the copy's HDA_ICON 1 / NEW_SIGNAL_1 3)
    for i in range(2, 16):
      mask = {5: 0x7F, 6: 0xFE}.get(i, 0xFF)
      self.assertEqual(dat[i] & mask, stock[i] & mask, i)
    # the camera green stays green while openpilot steers
    dat, _, _ = self._lfahda_forward(1_030_000, 4, LFA_ICON=2)
    self.assertEqual(lfahda_icon(dat), 2)
    # lateral control ends: gray again at once, also with the copy still fresh
    self.safety.set_controls_allowed(False)
    dat, _, replaced = self._lfahda_forward(1_040_000, 5, LFA_ICON=2)
    self.assertTrue(replaced)
    self.assertEqual(lfahda_icon(dat), 1)

  def test_lfahda_old_host_copy_not_used(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
    dat, _, _ = self._lfahda_forward(1_000_000 + LFAHDA_HOST_MAX_AGE_US - 1, 2, LFA_ICON=1)
    self.assertEqual(lfahda_icon(dat), 2)
    dat, stock, replaced = self._lfahda_forward(1_000_000 + LFAHDA_HOST_MAX_AGE_US, 3, LFA_ICON=1)
    self.assertFalse(replaced)
    self.assertEqual(dat, stock)

  def test_lfahda_host_gray_copy_keeps_camera_value(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=1))
    # KOVA kova_lfamatch2_1209: old test expectation changed (janpoo 12/09 21:03 '판다 A'): (3, 3) -> (3, 1)
    # KOVA kova_lfamatch2_1209: 옛 시험 기대값 바꿈(janpoo 12/09 21:03 '판다 A'): (3, 3) → (3, 1)
    for icon, shown in ((0, 0), (1, 1), (2, 1), (3, 1)):
      dat, _, _ = self._lfahda_forward(1_010_000, 2, LFA_ICON=icon)
      self.assertEqual(lfahda_icon(dat), shown, icon)

  def test_lfahda_invalid_copy_refused_and_ends_kept(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
    msg = self._lfahda_msg(2, 0, LFA_ICON=2)
    msg[0].data[0] ^= 0x01  # bad checksum
    self.safety.set_timer(1_010_000)
    self.assertFalse(self._tx(msg))
    dat, _, _ = self._lfahda_forward(1_020_000, 3, LFA_ICON=2)
    self.assertEqual(lfahda_icon(dat), 1)

  # *** CCNC_0x161 LFA_ICON ***

  def test_ccnc_camera_green_gray_without_host_copy(self):
    self.safety.set_controls_allowed(True)
    for icon, shown in ((2, 1), (1, 1), (0, 0)):
      dat, stock, replaced = self._ccnc_frame(1_000_000, 1, 2, LFA_ICON=icon)
      self.assertEqual(dat[28] & 0xF, shown, icon)
      self.assertEqual(replaced, icon == 2)
      if replaced:
        self.assertEqual([i for i in range(32) if dat[i] != stock[i]], [0, 1, 28])

  def test_ccnc_green_from_host_copy_with_control(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._ccnc_keep(1_000_000, self._ccnc_stock_msg(1, 0, **self.CCNC_ENGAGED)))
    dat, _, replaced = self._ccnc_frame(1_020_000, 2, 2, LFA_ICON=1)
    self.assertTrue(replaced)
    self.assertEqual(dat[28] & 0xF, 2)
    # without lateral control the copy can only show gray (the old display-only check), a camera green goes gray
    self.safety.set_controls_allowed(False)
    dat, _, _ = self._ccnc_frame(1_040_000, 3, 2, LFA_ICON=2)
    self.assertEqual(dat[28] & 0xF, 1)


class TestStockLfaGreenOff(StockLfaGreenBase):
  """Without ALT_EXP_STOCK_LFA_GREEN everything is as before."""
  GREEN = False

  def test_mirror_old_form_only(self):
    self.assertTrue(self._tx(self._camera_mdps_msg(1, {"COUNTER": 1})))
    self.assertFalse(self._tx(self._camera_mdps_msg(1, {"COUNTER": 2, "MDPS_StrTqSnsrVal": 220})))
    self.assertFalse(self._tx(self._green_mirror(1, COUNTER=3)))

  def test_touch_copy_refused_and_never_blocks(self):
    car = touch_bytes(0x60)
    self.safety.set_timer(1_000_000)
    self._rx_touch(car)
    self.assertFalse(self._tx_touch(car))
    self.assertFalse(self._tx_touch(touch_window(car)))
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x2AF), 2)

  def test_lfahda_copy_refused_camera_unchanged(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1_000_000)
    self.assertFalse(self._tx(self._lfahda_msg(1, 0, LFA_ICON=2)))
    self.assertFalse(self._tx(self._lfahda_msg(1, 0, LFA_ICON=1)))
    for icon in range(4):
      dat, stock, replaced = self._lfahda_forward(1_010_000, 2, LFA_ICON=icon)
      self.assertFalse(replaced, icon)
      self.assertEqual(dat, stock)

  def test_ccnc_camera_green_unchanged(self):
    self.safety.set_controls_allowed(True)
    dat, stock, replaced = self._ccnc_frame(1_000_000, 1, 2, LFA_ICON=2)
    self.assertFalse(replaced)
    self.assertEqual(dat, stock)


# only the classes above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (StockLfaGreenBase, TestStockLfaGreenOn, TestStockLfaGreenOff):
  for _name in dir(base_tests.TestHyundaiCanfdAngleSteering):
    if _name.startswith("test") and _name not in _cls.__dict__:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
