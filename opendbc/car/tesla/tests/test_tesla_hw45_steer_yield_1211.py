#!/usr/bin/env python3
"""KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A / 2. A / 3.A', '구현하는데 자동 차선 변경과 동작 충돌이 되지 않게',
글 1580882925530914840): carState.kovaSteerPause, the Tesla Model Y HW4.5 steering pause for selfdrived (the 'Yielding Steering'
alert) and modeld (the lane change). It is the carstate pause itself (CarState.steer_pause) on the Gen2 layout with panda param + 8,
and false on every other car: other Teslas, the Gen2 layout with the bit off, other brands.
KOVA kova_teslasoftovimpl_1211: carState 새 칸 kovaSteerPause = 테슬라 HW4.5 핸들 쉼 그대로(화면 글·차선 변경이 읽음) · 다른 테슬라·비트 끔·
다른 차 = 늘 거짓."""
import unittest

from opendbc.car import structs
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import (CLEAR, FAST, HANDS_ON_3, OVERRIDES, PAUSE, RESUME_UPDATES,
                                                                       Drive, hw45_CP)
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import CanHarness
from opendbc.car.tesla.values import CAR


class TestHW45SteerPauseField(unittest.TestCase):
  def test_field(self):
    field = structs.CarState.schema.fields["kovaSteerPause"]
    self.assertEqual(field.proto.ordinal.explicit, 72)
    self.assertFalse(structs.CarState().kovaSteerPause)

  def test_follows_the_pause(self):
    for name, override in OVERRIDES.items():
      with self.subTest(override=name):
        d = Drive()
        rows = d.run(20, CLEAR) + d.run(30, override) + d.run(RESUME_UPDATES + 10, CLEAR)
        self.assertEqual([row[0].kovaSteerPause for row in rows], [row[1] for row in rows])
        self.assertEqual([row[0].kovaSteerPause for row in rows],
                         [False] * 20 + [True] * (30 + RESUME_UPDATES - 1) + [False] * 11)

  def test_without_steering_too(self):
    # the carstate pause does not depend on openpilot steering (selfdrived and modeld read it with carControl.latActive)
    d = Drive()
    d.run(10, CLEAR, lat_active=False)
    rows = d.run(10, HANDS_ON_3, lat_active=False)
    self.assertTrue(all(row[0].kovaSteerPause for row in rows))

  def test_fast_override_is_no_pause(self):
    d = Drive()
    d.run(10, CLEAR)
    rows = d.run(10, FAST)
    self.assertTrue(all(row[0].steeringDisengage for row in rows))
    self.assertFalse(any(row[0].kovaSteerPause for row in rows))

  def test_bit_off_false(self):
    CP = hw45_CP()
    CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
    for name, override in OVERRIDES.items():
      with self.subTest(override=name):
        d = Drive(CP)
        rows = d.run(10, CLEAR) + d.run(10, override) + d.run(RESUME_UPDATES + 5, CLEAR)
        self.assertFalse(any(row[0].kovaSteerPause for row in rows))

  def test_other_tesla_false(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      with self.subTest(candidate=candidate):
        h = CanHarness(get_params(candidate, gen1_fingerprint()))
        for torque, level in ((0.0, 0), (8.0, 3), (0.0, 0)):
          ret = h.run(20, {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": torque, "EPAS3S_handsOnLevel": level}})
          self.assertFalse(ret.kovaSteerPause)


if __name__ == "__main__":
  unittest.main()
