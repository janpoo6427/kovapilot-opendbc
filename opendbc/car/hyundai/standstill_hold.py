"""KOVA kova_hillhold_fix_1201: the standstill hold frame openpilot sends while CarControl.kovaStandstillHold is set.

janpoo 12/01 08:26: on a slope the car must not roll back, whatever the cruise and longitudinal state; 08:31: the maker's
standard, the safe side. kovapilot decides when to hold and when to let go (openpilot/kovapilot/longitudinal/
standstill_hold.py), also while openpilot cruise is off or in standby; this does not engage openpilot cruise (cruise rule 7).

Here, on Hyundai CAN-FD angle steering cars with openpilot longitudinal (the replacement SCC_CONTROL frame):
- while held: ACCMode 1, StopReq 1 and the deceleration request goes to the hold value (CarParams.stopAccel, -2.0) within the
  frame's jerk step at once, also right after a re-engage at standstill (longcontrol's stopping state starts at 0 there and
  needs 2 s to reach -2.0),
- when kovapilot lets go with openpilot longitudinal active on an uphill (slope_accel above 0): StopReq stays until the sent
  acceleration reaches the slope's share of gravity (9.81 sin(pitch), at most LAUNCH_ACCEL_MAX), and at least that is sent
  meanwhile (decision 3 B: the brake lets go once the drive force holds the slope); at most LAUNCH_MAX_FRAMES.
  Without openpilot longitudinal (cruise off, standby or the driver's accelerator) the frame goes back to the normal one at
  once, kovapilot already waited for the accelerator.
  Since kova_stopgo2_1223 (janpoo 2026-12-23 16:42:17 message 1585200864056975502 '추천대로' 3 A, 'the hill hold works like the
  car's own'): no launch frames - the normal frame goes in the frame kovapilot lets go, also on an uphill (StopReq as
  openpilot's, the jerk step from the held value); kovapilot no longer starts a hold with cruise off or in standby.
  KOVA: (kova_stopgo2_1223, 장푸님 12/23 16:42:17 '추천대로' ③ A) 출발 때 '경사만큼 될 때까지 StopReq 더 쥠(최대 1초)' 뺌 — 놓는
  그 장부터 보통 프레임(잡는 동안 −2.0+StopReq·판다 받는 범위 그대로).
panda (safety/modes/hyundai_canfd.h hyundai_canfd_hold_frame_allowed) accepts the held frame without controls only while
the car stands or rolls slower than 1.0 m/s, with StopReq and never with an acceleration above 0.

Measured (Ioniq 9 rlogs 2026-11-30, 000007b5 segments 19/47/50~53/68): StopReq with a deceleration while engaged holds the
car hydraulically (ESP_STATUS AVH_Sta 1, AVH_LAMP stays 3); after StopReq ends the hold lets go within 0.42 s and the
wheels roll 0.4~1.1 s later (on flat ground). Whether the car takes the held frame while openpilot cruise is off is not
measured (vehicle unverified).
"""
import math
from dataclasses import dataclass

import numpy as np

GRAVITY = 9.81
HOLD_MIN_PITCH_DEG = 1.5      # same uphill limit as kovapilot (janpoo 12/01 08:31)
LAUNCH_ACCEL_MAX = 2.0        # m/s^2, CarControllerParams.ACCEL_MAX
LAUNCH_MAX_FRAMES = 50        # SCC_CONTROL frames (50 Hz, every second 100 Hz loop): 1.0 s
JERK_STEP = 5 / 50            # the same step as create_acc_control (jerk 5 m/s^3 at 50 Hz)


def slope_accel(orientation_ned) -> float:
  """The acceleration that holds the car on its uphill: 9.81 sin(pitch) at HOLD_MIN_PITCH_DEG and up, at most
  LAUNCH_ACCEL_MAX; 0 on flat ground, downhill or without a calibrated pitch (CarControl.orientationNED [roll, pitch, yaw],
  pitch above 0 = nose up)."""
  if len(orientation_ned) != 3:
    return 0.0
  pitch = float(orientation_ned[1])
  if not math.isfinite(pitch) or math.degrees(pitch) < HOLD_MIN_PITCH_DEG:
    return 0.0
  return min(GRAVITY * math.sin(pitch), LAUNCH_ACCEL_MAX)


@dataclass(frozen=True)
class HoldFrame:
  accel_raw: float   # aReqRaw
  accel: float       # aReqValue (within the jerk step of the last sent value)
  stop_req: bool


class StandstillHold:
  """One state for the hold frame: idle, held (kovapilot asks) or launching (kovapilot let go, uphill, longitudinal active)."""

  def __init__(self, hold_accel: float):
    self.hold_accel = min(float(hold_accel), 0.0)
    self.held = False
    self.launch_frames = 0

  def update(self, hold_request: bool, long_active: bool, accel: float, accel_last: float, slope: float) -> HoldFrame | None:
    """None: send the normal SCC frame. accel: openpilot's request, accel_last: the last sent aReqValue."""
    if hold_request:
      self.held = True
      self.launch_frames = 0
      value = float(np.clip(self.hold_accel, accel_last - JERK_STEP, accel_last + JERK_STEP))
      return HoldFrame(self.hold_accel, value, True)

    # KOVA kova_stopgo2_1223 ③(ㄴ) (janpoo 12/23 16:42:17 '추천대로'): no launch frames any more (until then, held, longitudinal
    # active, an uphill and openpilot accelerating: StopReq stayed until the sent value reached the slope, at most
    # LAUNCH_MAX_FRAMES) - the normal frame at once. KOVA: 경사만큼 StopReq 더 쥠 뺌, 놓는 장부터 보통 프레임.
    self.held = False
    self.launch_frames = 0
    return None
