"""KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A' 글 1583760594555904041, 17:27:18 '추천대로 진행해봐' 글 1583762639761444874 =
plan 1583761776565293089 ①-⑦ and 'up only'): the cruise accelerator sync on the Tesla Model Y HW4.5 (the Gen2 layout with vehicle CAN)
with openpilot longitudinal - the car's own TACC set speed is raised by copies of one right scroll wheel tick up, closed loop.

kovapilot holds the sync target (cruise.accelerator_sync, bridges/cruise_accelerator_sync.py) in carState.vCruiseCluster, so
CarControl.hudControl.setSpeed (controlsd) carries it here. While that target is more than ABOVE_KPH above the TACC number
(cruiseState.speed = DI_digitalSpeed) this sends one UP_FRAME on the vehicle bus (bus 1) in an update a real idle page 1 frame came in,
then waits up to WAIT_S for the TACC number to change (the driver's ticks moved it 0.15-0.44 s later in the 12/09-12/14 logs of this
car): a change lets the next tick go TICK_GAP_S after the last one, no change sends the same tick once more, no change again gives the
target up (release_count: kovapilot drops it). MAX_FAILS targets in a row given up turn the ticks off for this start (one log line).
Only when all hold: the setting (ALTERNATIVE_EXPERIENCE flag TICK_FLAG at the start, card's allowed now), a car whose tick form was
measured (TICK_PLATFORMS), openpilot longitudinal, openpilot engaged, the real TACC ENABLED or OVERRIDE (the accelerator held too), no
brake, Drive, CAN valid, no autopark, this update's real page 1 frames all the idle form, DRIVER_HOLDOFF_S after a real page 1 frame
that is not the idle form (the driver's wheel: press, ticks, tilt, other buttons - that also stops the current target), PRESS_HOLDOFF_S
after the automatic cruise press (stock_auto_cruise.py) and TICK_GAP_S after our last tick. Never a tick down (janpoo 'up only': a
step of 5 may set up to 4 km/h above the target). Without the flag there is no controller: the sent frames are as before.
panda (tesla.h tesla_set_speed_tick_ok) lets only UP_FRAME through with the flag, Gen2, openpilot longitudinal, controls allowed,
DI_cruiseState ENABLED or OVERRIDE, no brake, 0.5 s after our last 0x3C2 and 1.0 s after a real driver frame that is not the idle form.
The UP_FRAME constant: the 12/09, 12/10 and 12/14 logs of this car (VIN and device the same as 12/19) have two +1 forms, byte 6
0x21 (20 frames) and 0x31 (7 frames), both followed by +1 km/h; UP_FRAME is the idle frame with VCLEFT_swcRightScrollTicks +1 (the DBC
form, byte 6 as idle = the 0x31 one) - to be compared with the 12/19 logs (tick_form_check.py) before it goes out. Car not verified.
KOVA kova_teslatick_1219: 테슬라 HW4.5 크루즈 악셀 동기화 — 콤마 종방향·설정 켬(시동 때 판다 비트)일 때, kovapilot 목표(hudControl.setSpeed)가 TACC 숫자보다
0.5 넘게 높으면 버스 1 에 '휠 한 칸 올림' 장 하나(진짜 쉼 장이 온 갱신에) → TACC 숫자 바뀜을 1.0 s 기다림 → 바뀌면 0.6 s 뒤 다음 칸, 안 바뀌면 한 번 더,
또 안 바뀌면 그 목표 풂(이어 3번이면 이 시동 끔). TACC 켜짐(ENABLED·OVERRIDE)·브레이크 0·D·운전자 휠(쉼 꼴 아닌 진짜 장) 뒤 1.05 s·누름 뒤 1 s.
내림 0. 비트 없으면 컨트롤러 0 = 보내는 장 그대로. 올림 꼴 = 쉼 장 + 틱 +1(DBC 꼴, 옛 기록 두 꼴 중 바이트 6 0x31 쪽) — 오늘 rlog 대조 남음.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, SWC_ADDR, tesla_auto_cruise_supported
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

GearShifter = structs.CarState.GearShifter

# one right scroll wheel tick up: IDLE_FRAME (2955000000003100) with VCLEFT_swcRightScrollTicks (bits 24-29) +1 - the DBC form,
# the byte 6 0x31 one of the two +1 forms in the logs (tick_form_check.py compares it with new logs; change it here only)
# KOVA kova_teslatick_1219: 올림 한 칸 꼴(쉼 장 + 틱 +1, 바이트 6 = 쉼 그대로 0x31) — 꼴은 여기 한 곳
UP_FRAME = bytes.fromhex("2955000100003100")
# the Hyundai STOCK_HDA_SYNC bit (Hyundai CAN FD only there): its Tesla meaning is this setting, only on the Gen2 layout (one safety mode
# at a time; panda tesla.h reads it the same way) - every bit below 32768 has a meaning already
# KOVA kova_teslatick_1219: 현대 STOCK_HDA_SYNC(4096) 비트를 테슬라 Gen2 에서만 이 뜻으로 같이 씀(빈 비트 없음, 512·128 앞선 예)
TICK_FLAG = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
TICK_PLATFORMS = (CAR.TESLA_MODEL_Y_HW45,)  # the tick form was measured on this car (the Model Y L not: no tick, as before)
ENABLED, OVERRIDE = 2, 4  # DI_cruiseState: TACC on (OVERRIDE = the driver's accelerator held)
ABOVE_KPH = 0.5           # the target is more than half a step above the TACC number
WAIT_S = 1.0              # the TACC number answers a tick within this (0.15-0.44 s in the logs)
TICK_GAP_S = 0.6          # after our last tick (panda 0.5 s, 0.1 s to spare like stock_auto_cruise's 1.05 / 1.5 s)
PRESS_HOLDOFF_S = 1.0     # after the automatic cruise press (panda 0.5 s after any of our 0x3C2)
DRIVER_HOLDOFF_S = 1.05   # after a real page 1 frame that is not the idle form (panda 1.0 s)
MAX_FAILS = 3             # targets given up in a row: no more ticks this start


def tesla_set_speed_tick_car(CP) -> bool:
  """the Gen2 car whose tick form was measured (any longitudinal: the setting's condition reads it)"""
  return bool(tesla_auto_cruise_supported(CP) and CP.carFingerprint in TICK_PLATFORMS)


def tesla_set_speed_tick_supported(CP) -> bool:
  """that car with openpilot longitudinal (stock TACC keeps its own set speed: unsupported)"""
  return bool(tesla_set_speed_tick_car(CP) and CP.openpilotLongitudinalControl)


def tesla_set_speed_tick_enabled(CP) -> bool:
  return tesla_set_speed_tick_supported(CP) and bool(CP.alternativeExperience & TICK_FLAG)


def _frames(seconds: float) -> int:
  return int(round(seconds / DT_CTRL))


class TeslaSetSpeedTick:
  def __init__(self):
    self.page1_frames: list[bytes] = []  # the real page 1 frames of bus 1 in this update (observe)
    self.driver_frame: int | None = None  # the last real page 1 frame that was not the idle form
    self.tick_frame: int | None = None    # our last tick
    self.tacc_at_tick: float | None = None  # the TACC number (km/h) the current step waits to change; None = not waiting
    self.attempts = 0                     # ticks sent for the current step (1, then the one more)
    self.fails = 0                        # targets given up in a row
    self.disabled = False                 # MAX_FAILS in a row: no ticks for this start
    self.abandoned_kph: float | None = None  # the target given up, until the target changes
    self.release_count = 0                # +1 when a target is given up or the driver's wheel stops it (kovapilot drops its target)
    self.ticks: list[int] = []            # frames of our ticks, for tests and replay

  def observe(self, can_packets) -> None:
    """the raw frames of this update, before carstate: every real page 1 frame of the vehicle bus (our own come back as src 129)"""
    frames = []
    for _nanos, packets in can_packets:
      for address, dat, src in packets:
        if address == SWC_ADDR and src == CANBUS.vehicle and len(dat) == 8 and dat[0] & 0x03 == 1:
          frames.append(bytes(dat))
    self.page1_frames = frames

  def _stop(self) -> None:
    self.tacc_at_tick = None
    self.attempts = 0

  def _give_up(self, target_kph: float) -> None:
    self._stop()
    self.fails += 1
    self.release_count += 1
    self.abandoned_kph = target_kph
    if self.fails >= MAX_FAILS and not self.disabled:
      self.disabled = True
      carlog.warning({"event": "tesla_set_speed_tick_off", "fails": self.fails})

  def update(self, frame: int, CC, CS, allowed: bool, press_frame: int | None) -> bytes | None:
    """Returns UP_FRAME to send on the vehicle bus in this frame, or None."""
    frames, self.page1_frames = self.page1_frames, []
    out = CS.out
    target_kph = float(CC.hudControl.setSpeed) * CV.MS_TO_KPH
    tacc_kph = float(out.cruiseState.speed) * CV.MS_TO_KPH
    want = target_kph > tacc_kph + ABOVE_KPH

    if any(dat != IDLE_FRAME for dat in frames):
      # the driver's wheel (or another button of that frame): stop, kovapilot drops a target it holds
      if want or self.tacc_at_tick is not None:
        self.release_count += 1
      self.driver_frame = frame
      self._stop()
      return None
    if self.tacc_at_tick is not None and abs(tacc_kph - self.tacc_at_tick) > 0.05:
      self.fails = 0  # the car took the step
      self._stop()
    if self.abandoned_kph is not None and abs(target_kph - self.abandoned_kph) > 0.05:
      self.abandoned_kph = None  # another target

    tacc_on = bool(CS.gen2_tacc_engaged) and CS.gen2_cruise_state in (ENABLED, OVERRIDE) and not CS.autopark
    if not (want and allowed and not self.disabled and CC.enabled and tacc_on and not out.brakePressed and out.canValid and
            out.gearShifter == GearShifter.drive) or self.abandoned_kph is not None:
      self._stop()  # reached (TACC >= target), released or a stop condition
      return None
    if self.tacc_at_tick is not None:
      if frame - self.tick_frame < _frames(WAIT_S):
        return None  # waiting for the TACC number
      if self.attempts >= 2:
        self._give_up(target_kph)  # no change after the tick and the one more
        return None
    if not frames or (self.tick_frame is not None and frame - self.tick_frame < _frames(TICK_GAP_S)):
      return None
    if press_frame is not None and frame - press_frame < _frames(PRESS_HOLDOFF_S):
      return None
    if (self.driver_frame is not None and frame - self.driver_frame < _frames(DRIVER_HOLDOFF_S)) or \
       CS.gen2_swc_driver_age < _frames(DRIVER_HOLDOFF_S):
      return None
    if self.tacc_at_tick is None:
      self.tacc_at_tick = tacc_kph
    self.attempts += 1
    self.tick_frame = frame
    self.ticks.append(frame)
    return UP_FRAME
