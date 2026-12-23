"""kova_curvefix_1223 (janpoo 12/23 09:23:52 message 1585090531250278553 '2. A'): the CAN-FD angle command without the vehicle model's
lateral accel clip (carcontroller.apply_hyundai_angle_step_limits_vm). The lateral jerk step of HyundaiCanFDAngleParams, 1.2 degrees a
frame, 175 degrees and the measured angle while inactive stay; the lateral acceleration is bounded by the panda limit minus
ANGLE_SAFETY_MARGIN (get_hyundai_angle_safety_limits, the same sum as panda's) only.
1 every active command inside the panda limit minus 0.5 degrees and one panda jerk step from the last, 10 to 130 km/h
2 0851--18 07:26: 57.2 km/h asking -47.4 degrees was cut to -46.2 (the old clip, 46.3); now it is sent, inside the panda 52.0 - 0.5
3 a request and a last command inside the old vehicle model limit: the same command as before (bytes)
4 the unchanged panda safety (libsafety) passes every command of the controller on a 07:26 like bend (57 to 43 km/h, -40 to -76 deg)
The old behaviour is the same controller with the step of before (apply_steer_angle_limits_vm with HyundaiCanFDAngleParams).
KOVA: 차 포트 옆 가속 자름 뺌 — 판다 한도 -0.5° 안·한 장 저크 안 · 07:26 숫자 · 옛 한도 안이면 같음 · 판다(바꾸지 않음) 막힘 0.
"""
from contextlib import nullcontext
from unittest.mock import patch

import numpy as np
import pytest

from opendbc.car.hyundai import carcontroller as cc
from opendbc.car.hyundai.carcontroller import (ANGLE_SAFETY_MARGIN, HyundaiCanFDAngleParams, apply_hyundai_angle_limits,
                                               get_hyundai_angle_safety_limits)
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai as car_tests
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests import test_hyundai_canfd as safety_tests
from opendbc.safety.tests.libsafety import libsafety_py

KPH = 1 / 3.6
VM = VehicleModel(CarInterface.get_non_essential_params("HYUNDAI_IONIQ_9"))
EPS = 1e-6
# 0851--18 07:26 (kova_curveassist_1223b 1 table): time s, km/h, the controls command (deg) - the steering at its limit 09.63 to 13.73
TRACE_0726 = ((8.00, 61.3, -39.6), (9.00, 59.1, -43.7), (9.75, 57.2, -47.4), (10.50, 55.0, -50.9), (11.00, 53.3, -53.8),
              (11.25, 52.5, -55.2), (12.00, 49.7, -60.8), (12.50, 48.0, -64.8), (13.00, 46.4, -68.9), (13.75, 44.5, -73.9),
              (14.25, 43.4, -75.5))


def old_step(apply_angle, apply_angle_last, v_ego_raw, steering_angle, lat_active, VM):
  # the step of before kova_curvefix_1223: apply_steer_angle_limits_vm with its lateral accel clip
  return apply_steer_angle_limits_vm(apply_angle, apply_angle_last, v_ego_raw, steering_angle, lat_active, HyundaiCanFDAngleParams, VM)


def old_rule(new=False):
  return nullcontext() if new else patch.object(cc, "apply_hyundai_angle_step_limits_vm", old_step)


@pytest.mark.parametrize("kph", [10.0, 20.0, 30.0, 40.0, 50.0, 57.2, 60.0, 70.0, 80.0, 90.0, 100.0, 110.0, 120.0, 130.0])
def test_active_commands_stay_inside_the_panda_limit(kph):
  v = kph * KPH
  max_angle, max_delta = get_hyundai_angle_safety_limits(v)
  edge = min(170.0, max_angle + 5.0)
  actives = 0
  for last in np.linspace(-edge, edge, 41):
    for request in (-175.0, -120.0, -80.0, -50.0, -20.0, -5.0, 0.0, 5.0, 20.0, 50.0, 80.0, 120.0, 175.0, last + 3.0, last - 3.0):
      for measured in (last, last + 3.0, last - 3.0):
        angle, active = apply_hyundai_angle_limits(request, last, v, measured, True, True, VM)
        if active:
          actives += 1
          assert abs(angle) <= max_angle - ANGLE_SAFETY_MARGIN + EPS, (kph, last, request, angle)
          assert abs(angle - last) <= max_delta + EPS, (kph, last, request, angle)
          step = min(get_max_angle_delta_vm(max(v, 1), VM, HyundaiCanFDAngleParams), HyundaiCanFDAngleParams.ANGLE_LIMITS.MAX_ANGLE_RATE)
          assert abs(angle - last) <= step + EPS
        else:
          assert angle == pytest.approx(measured)
  assert actives > 0


def test_0726_command_is_sent_inside_the_panda_limit():
  v = 57.2 * KPH
  max_angle, _ = get_hyundai_angle_safety_limits(v)
  old_max = get_max_angle_vm(v, VM, HyundaiCanFDAngleParams)
  assert max_angle == pytest.approx(52.0, abs=0.1)
  assert old_max == pytest.approx(46.3, abs=0.15)
  assert 47.4 < max_angle - ANGLE_SAFETY_MARGIN
  for new, expected in ((False, -old_max), (True, -47.4)):
    with old_rule(new):
      last = -45.0
      for _ in range(40):
        last, active = apply_hyundai_angle_limits(-47.4, last, v, last, True, True, VM)
        assert active
      assert last == pytest.approx(expected, abs=1e-6)
  # past the panda limit minus 0.5 it is held there (5th step), not sent past it
  last = -51.0
  for _ in range(40):
    last, active = apply_hyundai_angle_limits(-60.0, last, v, last, True, True, VM)
    assert active
  assert last == pytest.approx(-(max_angle - ANGLE_SAFETY_MARGIN), abs=1e-6)


@pytest.mark.parametrize("kph", [5.0, 10.0, 20.0, 30.0, 45.0, 57.2, 70.0, 90.0, 110.0, 130.0])
def test_inside_the_old_limit_the_same_command(kph):
  v = kph * KPH
  old_max = min(get_max_angle_vm(max(v, 1), VM, HyundaiCanFDAngleParams), 175.0)
  grid = np.linspace(-old_max * 0.999, old_max * 0.999, 31)
  for last in grid:
    for request in grid[::3]:
      for measured in (last, last + 2.0, last - 2.0):
        for lat_active in (True, False):
          new = apply_hyundai_angle_limits(request, last, v, measured, lat_active, True, VM)
          with old_rule():
            old = apply_hyundai_angle_limits(request, last, v, measured, lat_active, True, VM)
          assert new == old, (kph, last, request, measured, lat_active)
  # no vehicle model: the path without it, unchanged
  with old_rule():
    no_vm_old = apply_hyundai_angle_limits(50.0, 40.0, v, 40.0, True, True)
  assert apply_hyundai_angle_limits(50.0, 40.0, v, 40.0, True, True) == no_vm_old


def drive_bend(new):
  """The IONIQ 9 controller on a 07:26 like bend into the unchanged panda safety: frames blocked, frames past the old clip."""
  case = safety_tests.TestHyundaiCanfdAngleSteering("test_driver_torque_does_not_block_active_angle")
  case.setUp()
  trace = np.array(TRACE_0726)
  start = float(trace[0, 2])
  first_kph = float(trace[0, 1])
  with old_rule(new):
    controller, CS, CC = car_tests.TestHyundaiCanFDAngleCommand._angle_controller(first_kph * KPH)
    case._reset_speed_measurement(first_kph * KPH)
    case._reset_angle_measurement(start)
    case.safety.set_controls_allowed(True)
    case._set_prev_desired_angle(start)
    measured, blocked, past_old, sent_all = start, [], 0, []
    frames = int((trace[-1, 0] - trace[0, 0]) * 100) + 150
    for frame in range(frames):
      t = float(trace[0, 0]) + max(frame - 150, 0) / 100  # engage first (150 frames at the start)
      kph = float(np.interp(t, trace[:, 0], trace[:, 1]))
      request = float(np.interp(t, trace[:, 0], trace[:, 2]))
      case.safety.set_timer(frame * 10000)
      case._rx(case._speed_msg(kph * KPH))
      case._rx(case._angle_meas_msg(measured))
      CS.out.vEgo = CS.out.vEgoRaw = kph * KPH
      CS.out.steeringAngleDeg = round(measured, 1)
      CS.out.steeringTorque = 0.0
      CS.out.steeringPressed = False
      CC.actuators.steeringAngleDeg = request
      _, msgs = controller.update(CC.as_reader(), CS, 0)
      lfa = next(dat for address, dat, _ in msgs if address == 0xCB)
      if not case._tx(libsafety_py.make_CANPacket(0xCB, 0, lfa)):
        blocked.append(frame)
      sent = controller.apply_angle_last
      if abs(sent) > get_max_angle_vm(kph * KPH, VM, HyundaiCanFDAngleParams) + 0.05:
        past_old += 1
      sent_all.append(sent)
      measured += (sent - measured) * 0.08  # the wheel follows about 0.12 s behind (07:26: 0.12 s)
  case.tearDown()
  return blocked, past_old, sent_all


def test_panda_passes_every_command_on_the_0726_bend():
  blocked, past_old, sent = drive_bend(True)
  assert blocked == []
  assert past_old > 100  # the commands the old clip cut are sent now
  old_blocked, old_past, old_sent = drive_bend(False)
  assert old_blocked == []
  assert old_past == 0
  more = [abs(a) - abs(b) for a, b in zip(sent, old_sent, strict=True)]
  assert max(more) > 0.9  # about a degree more wheel at the limit (kova_curveassist_1223b: +1.4 deg)
  assert min(more) > -1e-6  # never less
