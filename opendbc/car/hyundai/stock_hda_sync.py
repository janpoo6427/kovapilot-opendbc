"""KOVA: keep the stock camera's own cruise MAIN and LFA in step with openpilot.

Hyundai/Kia CAN-FD angle steering with camera SCC and openpilot longitudinal (CANFD, CANFD_CAMERA_SCC,
CANFD_ANGLE_STEERING, CANFD_LONGITUDINAL_CANDIDATE, without CANFD_LKA_STEER_MSG and CANFD_ALT_BUTTONS) when
the host sets ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC. panda forwards the driver's CRUISE_BUTTONS (0x1CF) to the
camera, but openpilot engages without them (automatic engage, pedal resume), so the camera's own MAIN
(SCC_CONTROL MainMode_ACC on the camera bus) and LFA (CCNC_0x161 LFA_ICON on the camera bus) stay off and the
camera never shows stock HDA. When the camera state differs from openpilot for a while, press the matching
button once towards the camera, as if the driver had pressed it.

Measured in Ioniq 9 rlogs 798, 79b, 79c (2026-11-27/28): each MAIN press toggles the camera MAIN about 0.1 s
later and each LFA (LDA_BTN) press toggles the camera LFA 0.2 to 0.4 s later. Both are off after ignition.
The camera LFA turns on without the camera MAIN (1,815 frames camera MAIN off with LFA on) and turning the
camera MAIN off leaves the camera LFA on, so MAIN follows openpilot cruise and LFA follows openpilot lateral.

A disengagement is not a MAIN off (11/29 drive 000007b0, janpoo 20:48 "계기판 표시가 아예 안 맞아", "set을 누르면 한 박자
늦게"): the MAIN target is on while openpilot cruise is engaged, off only while the openpilot cruise MAIN is off
(cruiseState.available, the driver MAIN off, CarState.driver_main_off), and otherwise none: the camera MAIN stays as the
driver left it (carrot never presses the camera MAIN off: carcontroller.py canfd_toggle_adas only turns MAIN or LFA on,
ajouatom/openpilot carrot-wip befd9965, and the stock MAIN stays on in standby). Before (MAIN followed the engagement
with a MAIN_OFF_HOLD_S hold, janpoo 11/29 01:45) the sync pressed the driver's MAIN on off again 1.6 s later (000007b0
32.3 s and 106.8 s), pressed MAIN off at each brake, and the next engagement needed a MAIN on press that the camera
ignored at low speed. MAIN on and SET are pressed only above TURN_ON_MIN_SPEED (carrot: vEgo > 3 m/s): in 000007b0 the
camera ignored all 5 MAIN on presses at 0 to 5 km/h, 3 of them followed by the cluster popup "SMART CRUISE CONTROL
CONDITIONS NOT MET" (CCNC_0x161 ALERTS_5 4) for 4 s, and followed every MAIN on press at 16 km/h or more. The cluster
cruise icons of an engaged openpilot do not wait for the camera MAIN (carcontroller.py).

Press, like a driver press: the idle driver CRUISE_BUTTONS frame with one button bit, PRESS_COPIES frames
PRESS_INTERVAL_FRAMES apart (20 ms, one per driver frame), each with the counter one past the last driver frame. A driver
MAIN press is 3 frames 20 ms apart (all 14 driver MAIN presses in the 11/29 rlogs 7a4/7a5), carrot presses LFA the same
way (carcontroller.py canfd_toggle_adas trigger 6 frames, hyundaicanfd.py forward_button_message every 2nd frame,
ajouatom/openpilot carrot-wip befd9965). panda holds back the driver frames between the copies and the one after the
last copy (ALT_EXP_STOCK_HDA_SYNC, hyundai_canfd.h), so the camera sees the copies in a row; the next forwarded driver
frame (no button) is the release. Before (one burst of 20 copies in one frame) every press in 7a5 (51) was followed
1.6 to 21.8 ms later by a driver frame without a button (49 with the copy's counter), and the camera followed 8 of 33
MAIN presses. A driver button cancels the remaining copies. The driver counter runs 0 to 14 (7a4/7a5), so the copy
after 14 has counter 0. Only presses are sent. ButtonPress and create_button_copy take any CRUISE_BUTTONS signal;
panda allows only MAIN and LFA copies here (hyundai_canfd_stock_hda_button_press), and SET or MAIN with stock
longitudinal for stock_auto_cruise.py (hyundai_canfd_stock_auto_cruise_press).

Never presses while the driver uses any cruise button and for DRIVER_HOLDOFF_S after (the real press reaches
the camera first and toggles both sides), one press at a time with VERIFY_S to see the camera react,
MAX_TRIES presses per round, one BACKOFF_S pause and one more round, then nothing until the openpilot target
changes. The count belongs to one openpilot target value: driver presses and camera changes do not reset it, so a
driver who keeps turning the camera MAIN or LFA on while openpilot is off gets at most MAX_TRIES * MAX_ROUNDS
presses back and the two never keep toggling. No turn-on presses in P or R. The presses go to the camera bus only, so neither
this CarState (car bus buttons) nor panda (car bus rx) reads them as driver buttons.

The camera LFA follows openpilot lateral, also while openpilot cruise is engaged. A driver LFA press turns the steering
off, also with cruise engaged (kovapilot hudControl.lateralOff, janpoo 11/29 22:06; before, cruise kept steering and the
sync pressed the camera LFA on again), and the next LFA press turns it on again. Before 11/29 22:06, with the camera LFA off
the camera leaves the cluster surrounding cars, the HDA icon and the LCA icons off (rlog 000007ab 2026-11-29: driver LFA
presses at 109.6 s and 184.3 s with openpilot engaged, camera LFA, HDA and LCA off until the driver pressed LFA again).
A driver MAIN press is the driver choice (CarState.driver_main_off makes the cruise unavailable, so openpilot disengages).

After a brake the camera cruise goes to standby (SCC_CONTROL ACCMode 4, MAIN on) and draws the HDA icon gray; with openpilot
cruise engaged again (pedal resume, automatic cruise, SET) it stayed in standby until a driver SET or MAIN press (rlog
000007ab: brake at 304.3 s, pedal resume at 305.1 s, camera ACCMode 4 and HDA gray for 282 s, until the driver pressed
MAIN off and on again at 586.6 s; a driver SET at 58.2 s brought ACCMode 1 and HDA green 0.2 s later). While openpilot cruise is engaged and the camera
MAIN is on in standby, press SET (CRUISE_BUTTONS 2) towards the camera, like that driver SET. With openpilot longitudinal
panda sends its own SCC_CONTROL to the car, so the camera cruise state only draws the cluster.

Keep the camera in HDA (KEEP_CAMERA_HDA, on since kova_camhda_1129).
janpoo 11/29 22:17 "계기판 표시만 그렇게 하고 내부적으로는 hda를 콤마가 온로드 상태면 계속 켜게 ...
주변 차량은 계속 보고 싶은데", 23:33 "응" (panda allows a 10-copy LFA press, the cluster hides HDA and the lead without
control authority): while the sync runs (openpilot onroad with openpilot longitudinal, KEEP_CAMERA_HDA, keep_camera) the
MAIN and LFA targets are on, whatever the engagement, the openpilot MAIN, a brake or the driver LFA off: the camera keeps its
HDA state and the side and rear cells (the rear cells only with camera MAIN, LFA and road class 1, kova_lcfollow_1129; the road
class copy is on with the kept camera, kovapilot stock_hda_road.py). An LFA press has LFA_PRESS_COPIES copies (0.2 s) like a
driver LFA press (the camera ignored all 19 of our 3-copy LFA presses in 000007b0 and followed all 8 driver presses of 8 to 11
frames in 000007ab); panda allows them with openpilot longitudinal (HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES). On the Ioniq 9 a MAIN
press turns the camera cruise on at once at the current speed (ACCMode 1, 000007b1 623.8 s and 805.5 s, kova_gasset_1129):
with openpilot longitudinal its SCC_CONTROL never reaches the car (panda sends ours, relay checked) and the camera's own accel
limit band is not copied into ours (create_acc_control_from_stock, 483ec319); its set speed is stepped to ours by the camera
set speed sync where present (kova_camsync_1129). MAIN on is pressed only above TURN_ON_MIN_SPEED (no popup at low speed).
The cluster icons are drawn from the openpilot state (carcontroller.py), not from the camera; without control authority the
copy hides the camera's HDA icon and lead (panda allows only clearing them then). A driver MAIN or LFA press still reaches the
camera (panda decides the forwarding before it reads the frame, so it cannot hold back only the driver MAIN and LFA frames;
see kova_camhda_1129 RESULT), so after DRIVER_HOLDOFF_S the camera button is pressed back on with a new press budget for that
driver press, and every new openpilot engagement re-arms the budget. No SET press towards the camera any more
(PRESS_SET, 22:43): a SET takes the camera cruise out of standby into its own engaged cruise with its own set speed
(000007b1, kova_gasset_1129); the green HDA icon while engaged is drawn from the openpilot state (carcontroller.py).

Camera set speed (kova_camsync_1129, janpoo 11/29 23:07 "carrot처럼 +/- 버튼 신호를 보내서 설정 속도를 우리쪽에 맞춰주자"): the
engaged camera cruise keeps its own set speed (camera SCC_CONTROL VSetDis), which only follows the driver's +/- presses.
It starts with the speed of our or the driver MAIN press and stays there while openpilot raises its own set speed with
the accelerator (rlog 000007b1 2026-11-29: camera 30 and 53 km/h, openpilot 78 to 80 km/h for minutes). CameraSetSpeedSync
presses RES (+) or SET (-) towards the camera until the two agree, like carrot-wip befd9965 hyundaicanfd.py
CameraSetSpeedSync / CameraSync: only while openpilot cruise is engaged and the camera cruise is engaged (ACCMode 1, never in
standby: a press there starts the camera cruise, PRESS_SET), the
car moves (vEgo > 3 m/s), no pedal is pressed and no driver cruise button within DRIVER_HOLDOFF_S; target and camera speed
in 30..180 (camera VSetDis 0 or 255 = no set speed); the jump guard: a stock + while the car is faster than VSetDis sets
VSetDis to the current speed (000007b1: driver + at 55 km/h, camera 30 -> 55 in 0.2 s), so + only when the current speed
cannot pass the target and - only when it cannot jump; an overshoot ends the sync for that target (no toggling). Each
press is one driver-like press (PRESS_COPIES copies) at most every SPEED_PRESS_GAP_S (0.35 s; carrot presses every 0.3 s and
panda allows a new +/- press 0.3 s after the last +/- one, janpoo 11/30 00:22), the next one only after the camera VSetDis
moved or SPEED_REACT_WAIT_S (the camera moved 0.2 s after a driver +/- in 000007b1, so a camera that is late or ignores a
press is not pressed twice), and when the camera did not follow SPEED_MAX_IGNORED presses in a row the sync stops for that
target. MAIN, LFA and SET presses wait OTHER_AFTER_SPEED_S after a +/- press (panda: 1 s for every other new press).
Our SCC_CONTROL VSetDis to the car and the cluster set speed (CCNC_0x161 SETSPEED_SPEED) are ours
already (hyundaicanfd.py), so the camera speed is not shown to the driver. panda allows RES only while controls are
allowed and the car moves (hyundai_canfd_stock_hda_set_press).

Presses inside the driver frames (kova_hdasync_1201, janpoo 12/01 20:53 "너의 추천대로 해줘"): the camera followed none of our
293 LFA presses of 11/30 to 12/01 (rlogs 7b5 to 7c4) and every evenly spaced driver LFA press. Our copies went out between the
driver frames (91% of the presses had copies closer than 15 ms, 73% a repeated or skipped counter: driver and host frames mixed
towards the camera). Now panda never sends our frame itself: it keeps our button and puts it into the next idle driver frames
it forwards to the camera, with the driver counter and timing (hyundai_canfd.h hyundai_canfd_fwd_replace_hook), a driver
frame with a button goes out unchanged, and panda counts the press limits on those frames. So a press here is the idle driver
frame with the button, sent every control frame (10 ms) for the press time (copies x 20 ms), then RELEASE_FRAMES idle frames
(panda uses a host button at most 45 ms old). With KEEP_CAMERA_HDA a press that reached its target re-arms its press budget
(a camera that drops MAIN or LFA later in the drive is pressed again), presses wait KEEP_PRESS_GAP_S (carrot: every 2 s,
hyundaicanfd.py frame % 200), and SET goes before LFA while the camera cruise is in standby (STANDBY_SET).

SET in standby (STANDBY_SET, kova_hdasync_1201 plan 2, on; one switch here to turn it off again if the presses inside the
driver frames alone keep the camera in HDA): while openpilot cruise is engaged without override, the brake released, in D
above TURN_ON_MIN_SPEED and the camera MAIN on with its cruise in standby (SCC_CONTROL ACCMode 4; carrot also presses at 0,
`elif CS.ACCMode in [0, 4]`, but rlogs 79c, 7c0 and 7c4 show the camera MAIN on only with ACCMode 1, 2 or 4), press SET every
KEEP_PRESS_GAP_S. Of our 293 LFA presses 233 came while the camera was in standby (kova_camhdakeep_1201); a driver SET brought
the camera out of standby 0.2 s later (000007ab). Our SCC_CONTROL still replaces the camera's towards the car.

The driver choice and no SET in standby (kova_txfix_1202, janpoo 12/02 05:16, plan 1B and 2B): with the camera kept in HDA a
camera MAIN or LFA the driver turned off himself stays off until he turns it on again or a new cruise engagement turns the
steering on (targets: the driver MAIN off, CarState.driver_main_off, and the steering off with the LFA button,
hudControl.lateralOff, are the openpilot state of that choice); a driver press that leaves openpilot on is still pressed back.
STANDBY_SET is off again and panda accepts SET and RES towards the camera only while its own cruise is engaged.

Camera cruise kept engaged behind openpilot (kova_hdaset_1202, janpoo 12/02 10:16, 10:21, 10:27 "B로 가자", plan 1A, CAMERA_SET_KEEP):
while openpilot cruise is engaged (panda allows controls), the camera MAIN on with its own cruise off or in standby (ACCMode 0
or 4), above TURN_ON_MIN_SPEED, the brake released, in D and no driver cruise button within DRIVER_HOLDOFF_S, SET is pressed
towards the camera every CAMERA_SET_GAP_S (carrot: every 2 s), and the first SET of each openpilot engagement (after a brake,
a pedal resume) at once, without that wait. panda accepts SET towards the camera with controls allowed in every camera cruise
state again (hyundai_canfd_stock_hda_set_press); its SCC_CONTROL still never reaches the car. The camera MAIN is pressed on
only while openpilot cruise is engaged (MAIN_ONLY_ENGAGED); a camera MAIN or LFA the driver turned off stays off (1B).

LFA presses only with openpilot cruise engaged (kova_lfapress_1202, janpoo 12/02 07:04, LFA_ONLY_ENGAGED): the camera LFA target is
on only while openpilot cruise is engaged and the driver did not turn the steering off with the LFA button, one round of MAX_TRIES
presses per engagement and a new round at most every LFA_ROUND_GAP_S; a driver LFA press gives no new budget. In the rlogs the
camera followed no LFA press of ours in any state (see LFA_ONLY_ENGAGED), so this bounds the presses, it is not a fix that makes
the camera follow.
"""
from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

DT_CTRL = 0.01
TARGET_STABLE_S = 0.5      # openpilot target and camera mismatch must last this long
LAT_OFF_HOLD_S = 2.0       # always-on lateral pauses (brake, steering, standstill) are not an off
TURN_ON_MIN_SPEED = 3.0    # m/s: MAIN on and SET presses only faster (carrot canfd_toggle_adas vEgo > 3, rlog 000007b0)
DRIVER_HOLDOFF_S = 1.0     # after the last driver cruise button frame
VERIFY_S = 1.5             # camera reacts in 0.1 s (MAIN) and 0.2-0.4 s (LFA) in rlogs
MAX_TRIES = 3              # presses per round for one unchanged target
BACKOFF_S = 30.0           # pause before the second (last) round
MAX_ROUNDS = 2
CAMERA_MAX_AGE_NS = 300_000_000
PRESS_COPIES = 3           # frames per press, like a driver press (panda allows at most 3 per press)
# frames per LFA press here (0.2 s), like a driver LFA press (8 to 11 frames, 000007ab); panda allows 10 with openpilot
# longitudinal (HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES), stock_auto_cruise.py keeps 3
LFA_PRESS_COPIES = 10
PRESS_INTERVAL_FRAMES = 2  # 20 ms, one copy per driver frame (driver CRUISE_BUTTONS at 50 Hz)
DRIVER_COUNTER_MAX = 14    # the driver CRUISE_BUTTONS counter runs 0 to 14 (Ioniq 9 rlogs 7a4/7a5)
# camera set speed sync (CameraSetSpeedSync)
SPEED_PRESS_GAP_S = 0.35   # panda starts a new +/- press 0.3 s after the last +/- one (HYUNDAI_CANFD_HDA_SPEED_PRESS_GAP_US)
SPEED_REACT_WAIT_S = 1.1   # without a camera VSetDis change the next +/- press waits this long (camera: 0.2 s, 000007b1)
OTHER_AFTER_SPEED_S = 1.05  # MAIN, LFA and SET after a +/- press: panda keeps 1 s (HYUNDAI_CANFD_HDA_PRESS_GAP_US)
SPEED_MAX_IGNORED = 3      # presses in a row without a camera VSetDis change: the camera does not follow, stop
SPEED_SET_MIN, SPEED_SET_MAX = 30, 180  # camera set range (30: the lowest camera VSetDis in 000007b1; 180: carrot)
CAMERA_ENGAGED = 1         # SCC_CONTROL ACCMode 1: camera cruise engaged (2 = accelerator override, 4 = standby)

# Always-on lateral keeps openpilot steering after a brake cancel. False: only the camera MAIN is pressed off
# then (camera LFA stays with openpilot steering). True: the camera LFA is also turned off whenever openpilot
# longitudinal is off.
LFA_OFF_WITH_LONG = False

# KOVA 11/29 22:17 and 23:33: keep the camera MAIN and LFA on while openpilot runs (see the module doc). Was off until panda
# allowed a longer LFA press: the camera ignored all 19 of our LFA presses in 000007b0 (3 copies, 0.04 s, also with its MAIN on
# at 35 km/h) and followed all 8 driver LFA presses in 000007ab (8 to 11 frames, 0.14 to 0.20 s, the same bytes, 0.37 to 0.44 s
# later). Without the camera LFA there are no rear cells (camera MAIN, LFA and road class 1, kova_lcfollow_1129).
KEEP_CAMERA_HDA = True
# KOVA 11/29 22:43: no SET press towards the camera (it started the camera's own cruise with its own set speed)
PRESS_SET = False
# KOVA kova_hdasync_1201: presses wait this long with the kept camera (carrot presses MAIN, SET and LFA every 2 s)
KEEP_PRESS_GAP_S = 2.0
# idle frames after a press (panda keeps a host button at most 45 ms, HYUNDAI_CANFD_HDA_HOST_MAX_AGE_US)
RELEASE_FRAMES = 3
# camera SCC_CONTROL ACCMode with the camera MAIN on: not engaged. carrot also presses at ACCMode 0 (hyundaicanfd.py ACCMode in
# [0, 4]), but the camera MAIN on came only with ACCMode 1, 2 or 4 in rlogs 79c, 7c0 and 7c4 (kova_hdasync_1201)
CAMERA_STANDBY_MODES = (4,)
IDLE = "idle"  # press_copy(): the idle driver frame after a press
# KOVA kova_hdasync_1201 (janpoo 12/01 20:53, plan 2 A): SET towards the camera while its cruise is in standby (module doc).
# Off since kova_txfix_1202 (janpoo 12/02 05:16, plan 2B): a SET there started the camera's own cruise (rlog 000007c8: 12 SETs,
# each camera standby to engaged, often back to standby 0.14 to 10 s later). Replaced by CAMERA_SET_KEEP (kova_hdaset_1202).
STANDBY_SET = False
# KOVA kova_hdaset_1202 (janpoo 12/02 10:16 to 10:27, plan B = 1A + the cluster curvature): keep the camera's own cruise engaged
# while openpilot cruise is engaged, so the camera keeps its HDA and with it the lane curvature, the side and the rear cells
# (kova_hdakeep_1202: camera HDA 0 = curvature in 0 to 5% and rear cells in 0% of the curved road frames; HDA 1 standby on the
# highway 82% and 97%; rlog 000007cb after 07:26, f64af162d with the standby SET: all 15 camera HDA 1 -> 2 came 0.15 to 0.24 s
# after our SET). SET towards the camera every CAMERA_SET_GAP_S while openpilot cruise is engaged and the camera MAIN is on with
# its cruise off or in standby (CAMERA_SET_MODES), above TURN_ON_MIN_SPEED, the brake released, in D and no driver cruise
# button within DRIVER_HOLDOFF_S; the first SET of each openpilot engagement at once (CAMERA_SET_FIRST_GAP_S: only the panda
# press gap). With openpilot longitudinal panda sends our SCC_CONTROL to the car (relay checked), the camera cruise only draws.
CAMERA_SET_KEEP = True
CAMERA_SET_GAP_S = 2.0
CAMERA_SET_FIRST_GAP_S = 1.05  # panda starts a new press 1 s after the start of the last one (HYUNDAI_CANFD_HDA_PRESS_GAP_US)
CAMERA_SET_MODES = (0, 4)      # camera SCC_CONTROL ACCMode with the camera MAIN on: 0 cruise off, 4 standby (1 engaged, 2 override)
# kova_hdaset_1202: the camera MAIN is pressed on only while openpilot cruise is engaged (before: whenever the sync ran)
MAIN_ONLY_ENGAGED = True
# KOVA kova_lfapress_1202 (janpoo 12/02 07:04 "시동 후 콤마가 LFA버튼을 먹힐 수 있게 ... 정차 상태에서 눌러 안되는거라면 크루즈가
# enabled될때 켜지게 해줘"): with the kept camera the LFA is pressed only while openpilot cruise is engaged (CC.enabled), one round
# of MAX_TRIES presses KEEP_PRESS_GAP_S apart per engagement, a new round at most every LFA_ROUND_GAP_S, and a driver LFA press
# gives no new budget. Before, the LFA target was on whenever the sync ran (also openpilot off, always-on lateral alone) and
# every driver LFA press re-armed it. Measured (rlogs 000007c8 0-13 and 000007ca 0-11, judgement f64af162d, presses inside the
# driver frames): the camera LFA followed 22 of 22 driver LFA presses (0.29 to 0.48 s) and none of our 92 (2 more were followed
# by a driver press 0.32 and 0.48 s later), at 0 to 54 km/h, with openpilot cruise engaged (51) or not (39), the camera cruise
# engaged (ACCMode 1: 29), with the same bytes and counter towards the camera; the only difference found is the LFA bit in the
# car bus frame (CRUISE_BUTTONS src 0), which only the driver press has. So the press at engagement is not expected to make the
# camera follow; it limits our presses to the engaged cruise (cruise rules 4 and 5 of janpoo 11/30 kept: kova_txfix_1202 1B).
LFA_ONLY_ENGAGED = True
LFA_ENGAGE_ROUNDS = 1      # rounds of MAX_TRIES LFA presses per engagement (a camera that ignored 3 presses 2 s apart ignores more)
LFA_ROUND_GAP_S = 30.0     # a new engagement re-arms ignored LFA presses only this long after the last round started (BACKOFF_S)

MAIN = "main"
LFA = "lfa"

GearShifter = structs.CarState.GearShifter


# KOVA kova_cpu50_1202: card asks this up to 12 times in every 100 Hz step (carstate, carcontroller, stock_hda_road), and it
# depends only on these CarParams fields, which are fixed once the interface is made: worked out once per combination.
_SYNC_SUPPORTED: dict[tuple, bool] = {}


def stock_hda_sync_supported(CP) -> bool:
  key = (CP.brand, CP.flags, kova_flags(CP), CP.openpilotLongitudinalControl)  # KOVA kova_adrvonly2_1210: + CarParams.kovaFlags
  supported = _SYNC_SUPPORTED.get(key)
  if supported is None:
    supported = _SYNC_SUPPORTED[key] = _stock_hda_sync_supported(CP)
  return supported


def _stock_hda_sync_supported(CP) -> bool:
  flags = CP.flags
  return bool(CP.brand == "hyundai" and flags & HyundaiFlags.CANFD and flags & HyundaiFlags.CANFD_CAMERA_SCC and
              kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING and
              kova_flags(CP) & HyundaiKovaFlags.CANFD_LONGITUDINAL_CANDIDATE and
              not flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not flags & HyundaiFlags.CANFD_ALT_BUTTONS and
              CP.openpilotLongitudinalControl)


def driver_main_off_supported(CP) -> bool:
  """The cars where a driver MAIN press turns openpilot cruise off (CarState.driver_main_off): the same cars as the sync."""
  return stock_hda_sync_supported(CP)


def stock_hda_sync_enabled(CP) -> bool:
  return stock_hda_sync_supported(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)


def next_button_counter(counter):
  return 0 if counter >= DRIVER_COUNTER_MAX else counter + 1


SET = "set"
# SET: CRUISE_BUTTONS SET_DECEL (2), used by stock_auto_cruise.py with stock longitudinal and here for the camera standby
CAMERA_STANDBY = 4  # SCC_CONTROL ACCMode 4: camera cruise MAIN on, not engaged (after a brake)
BUTTON_SIGNALS = {MAIN: ("ADAPTIVE_CRUISE_MAIN_BTN", 1), LFA: ("LDA_BTN", 1), SET: ("CRUISE_BUTTONS", 2)}
SPEED_UP = "speed_up"      # CRUISE_BUTTONS RES_ACCEL (1): camera set speed +
SPEED_DOWN = "speed_down"  # CRUISE_BUTTONS SET_DECEL (2): camera set speed -
BUTTON_SIGNALS[SPEED_UP] = ("CRUISE_BUTTONS", 1)
BUTTON_SIGNALS[SPEED_DOWN] = ("CRUISE_BUTTONS", 2)
SPEED_BUTTONS = (SPEED_UP, SPEED_DOWN)

# KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'):
# the camera cruise restart (carrot form, ajouatom/openpilot carrot-wip hyundaicanfd.py 'if corner radar is disabled, send main
# btn'): with ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO (card: the cars of the stock HDA sync, always on, no setting, from the next
# start), while openpilot steers with its cruise engaged and the camera cruise engaged in HDA but the camera lane change assist
# off (ADRV_0x1ea HDA_MODE2 0) or asking for OK (AUTOLANECHANGE_MSG 12) for RESTART_STABLE_S, faster than RESTART_MIN_SPEED,
# no turn signal and no driver cruise button or brake in that time: one MAIN press towards the camera (RESTART, a driver-like
# MAIN press, panda puts it into the idle driver frames). The camera cruise turns off (a MAIN on the engaged camera cruise: 8/8
# within 0.1 s, kova_carrotmain_1209) and the MAIN on press of the kept camera turns it on again (MAIN_ONLY_ENGAGED), the first
# one after the restart only the panda press gap later (RESTART_FIRST_MAIN_GAP_S, janpoo 13:29 'it may blink'). RESTART_PER_OFF
# presses per lane change assist off (decision 1 A: 1; B would be 3, RESTART_RETRY_GAP_S apart); the off ends with the lane
# change assist on (HDA_MODE2 >= 1 without the OK text) for RESTART_REARM_S or a new openpilot cruise engagement, and restarts
# are at least RESTART_MIN_GAP_S apart. A brake or a turn signal ends the rest of the press like a driver button (the off is
# used). Our press goes to the camera bus only, so CarState (car bus buttons, driver_main_off) never reads it.
# Only while the camera set speed already equals ours (the camera set speed sync has nothing to press, RESTART_SPEED_SYNCED), so
# the restart never takes the press turn of a +/- press of the sync.
# KOVA kova_stockinfo_1209: 크루즈·HDA 켜진 채 차로 변경 보조가 3초 꺼져 있으면(또는 글 12) 카메라에 MAIN 1번(꺼질 때마다 1번·30초 간격),
# 다시 켜는 첫 MAIN 은 판다 최소 간격(1.05초)에. 비트(지원 차면 늘 켬)일 때만 — 끔 차는 지금과 같음.
RESTART = "restart"
BUTTON_SIGNALS[RESTART] = ("ADAPTIVE_CRUISE_MAIN_BTN", 1)
RESTART_STABLE_S = 3.0          # all restart conditions this long
# KOVA kova_stockinfo_1209 (janpoo 13:43, parent 13:50): faster than 30 km/h for the whole RESTART_STABLE_S (11/29 000007b0: the
# camera ignored all 5 MAIN on presses at 0 to 5 km/h and followed every one at 16 km/h or more; TURN_ON_MIN_SPEED unchanged)
# KOVA kova_stockinfo_1209: 다시 시작은 시속 30 km 넘음이 3초 이어질 때만(지금 켜기 갈래의 시속 11 km 는 그대로).
RESTART_MIN_SPEED = 30. / 3.6   # m/s
RESTART_PER_OFF = 1             # restart presses per lane change assist off (decision 1: A 1, B 3)
RESTART_RETRY_GAP_S = 10.0      # between the presses of one off (B only)
RESTART_MIN_GAP_S = 30.0        # between restarts
RESTART_REARM_S = 2.0           # the lane change assist on this long ends the off
RESTART_FIRST_MAIN_GAP_S = 1.05  # the first MAIN on after a restart: panda starts a new press 1 s after the last one (HYUNDAI_CANFD_HDA_PRESS_GAP_US)
RESTART_CAMERA_OFF_MODES = (0, 4)  # camera SCC_CONTROL ACCMode not engaged (0 off, 4 standby)
RESTART_CAMERA_HDA = 2          # camera LFAHDA_CLUSTER HDA_CntrlModSta 2 (HDA on)
RESTART_INFO_STANDSTILL = 4     # camera SCC_CONTROL InfoDisplay 4
RESTART_LCA_TEXT = 12           # ADRV_0x1ea AUTOLANECHANGE_MSG 12 (press OK for the lane change assist)
ADRV_1EA_ADDR = 0x1EA
ADRV_1EA_LEN = 32
ADRV_1EA_MAX_AGE_NS = 300_000_000


def restart_info_display(info) -> int:
  """KOVA kova_stockinfo_1209: the camera SCC_CONTROL InfoDisplay (bits 74-76, carrot DBC) from the kova DBC signals ZEROS_9
  (bits 71-75) and CRUISE_STANDSTILL (bit 76)."""
  return ((int(info.get("ZEROS_9", 0)) >> 3) & 0x3) | ((int(info.get("CRUISE_STANDSTILL", 0)) & 0x1) << 2)


def adrv_1ea_lca(dat):
  """KOVA kova_stockinfo_1209: (HDA_MODE2, AUTOLANECHANGE_MSG) of a raw camera ADRV_0x1ea (carrot DBC 32|3@1+, 207|4@0+)."""
  return dat[4] & 0x07, (dat[25] >> 4) & 0x0F


# KOVA kova_surround_1130: byte 0 of CRUISE_BUTTONS (DBC _CHECKSUM, not filled by the packer) is a CRC-8, polynomial 0x1D,
# over bytes 1 to 7, xor BUTTONS_CHECKSUM_XOR: all 6,047 driver frames of rlog 000007b5 segments 0 and 2 (2026-11-30, with
# 22 MAIN and LFA press frames) and all 6,000 of 00000798 segments 14 and 41 (2026-11-27) match. Our copies had 0 there:
# the camera followed our MAIN and RES copies, but none of our LFA copies (000007b5: 14 presses of 10 copies, 0.2 s, camera
# LFA_ICON stayed 0 the whole drive, so its HDA stayed off and it left the side and rear cells empty), while it followed the
# driver LFA presses with the checksum (000007b5 2:13.0, 000007ab). The copies now carry it like a driver frame. panda
# leaves byte 0 free (hyundai_canfd_buttons_other_bits_idle).
BUTTONS_CHECKSUM_POLY = 0x1D
BUTTONS_CHECKSUM_XOR = 0x97


def cruise_buttons_checksum(dat) -> int:
  crc = 0
  for byte in dat[1:8]:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ BUTTONS_CHECKSUM_POLY) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ BUTTONS_CHECKSUM_XOR


def create_button_copy(packer, CAN, counter, signal, value=1):
  """The idle driver CRUISE_BUTTONS frame (only SET_ME_1) with one button signal set, towards the camera, with the driver
  frame checksum (cruise_buttons_checksum)."""
  values = {"COUNTER": counter % 0x10, "SET_ME_1": 1, signal: value}
  addr, dat, bus = packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)
  if len(dat) != 8:
    return addr, dat, bus
  dat = bytearray(dat)
  dat[0] = cruise_buttons_checksum(dat)
  return addr, bytes(dat), bus


def create_stock_hda_button(packer, CAN, counter, button):
  signal, value = BUTTON_SIGNALS[button]
  return create_button_copy(packer, CAN, counter, signal, value)


class ButtonPress:
  """Copies of one button press like a driver press: PRESS_COPIES frames PRESS_INTERVAL_FRAMES apart from start(),
  lfa_copies for LFA. A driver button cancels the remaining copies of the press. every_frame (the stock HDA sync, panda puts
  the button into the driver frames): the button in every frame for the press time, then RELEASE_FRAMES IDLE frames."""
  def __init__(self, lfa_copies=PRESS_COPIES, every_frame=False):
    self.frame = None
    self.button = None
    self.canceled = False
    self.lfa_copies = lfa_copies
    self.every_frame = every_frame

  def copies(self, button):
    return self.lfa_copies if button == LFA else PRESS_COPIES

  def start(self, frame, button):
    self.frame = frame
    self.button = button
    self.canceled = False

  def copy(self, frame, driver_pressed):
    """Returns the button of the copy to send in this frame, IDLE, or None."""
    if self.frame is None or self.canceled:
      return None
    if driver_pressed:
      self.canceled = True
      return None
    since = frame - self.frame
    press_frames = self.copies(self.button) * PRESS_INTERVAL_FRAMES
    if self.every_frame:
      if 0 <= since < press_frames:
        return self.button
      if press_frames <= since < press_frames + RELEASE_FRAMES:
        return IDLE
      return None
    if 0 <= since < press_frames and since % PRESS_INTERVAL_FRAMES == 0:
      return self.button
    return None


class _Button:
  def __init__(self):
    self.target = None
    self.target_frame = 0
    self.mismatch_frame = None
    self.tries = 0
    self.rounds = 0
    self.next_frame = 0
    self.driver_check = False
    self.driver_owned = False

  def reset(self):
    self.tries = 0
    self.rounds = 0
    self.next_frame = 0


class CameraSetSpeedSync:
  """Steps the engaged camera cruise set speed (camera SCC_CONTROL VSetDis) to the openpilot set speed with RES (+) and
  SET (-) presses, like carrot-wip befd9965 hyundaicanfd.py CameraSetSpeedSync (see the module docstring). button() is
  called by StockHdaSync only while no other press is due; ready carries the StockHdaSync gates."""
  def __init__(self):
    self.target = None
    self.direction = 0
    self.done = False
    self.mismatch_frame = None
    self.press_frame = None
    self.press_camera = None
    self.ignored = 0

  def observe(self, frame, target_speed, camera_speed, ready):
    """KOVA kova_stockinfo_1209: the start of button() without a press: the mismatch time keeps running while the camera cruise
    restart (StockHdaSync RESTART) holds the press turn, so a +/- press comes when it would without the restart."""
    target = int(round(target_speed))
    camera = int(round(camera_speed))
    if target != self.target:
      self.target, self.direction, self.done, self.ignored = target, 0, False, 0
      self.mismatch_frame, self.press_camera = None, None
    if camera == target:
      self.direction, self.ignored, self.mismatch_frame, self.press_camera = 0, 0, None, None
      return
    if not ready or self.done or not SPEED_SET_MIN <= target <= SPEED_SET_MAX or not 0 < camera < 255:
      self.mismatch_frame = None
      return
    if self.mismatch_frame is None:
      self.mismatch_frame = frame

  def button(self, frame, target_speed, camera_speed, v_cluster, ready):
    """Speeds in the cluster unit (km/h or mph). Returns SPEED_UP, SPEED_DOWN or None."""
    target = int(round(target_speed))
    camera = int(round(camera_speed))
    if target != self.target:
      self.target, self.direction, self.done, self.ignored = target, 0, False, 0
      self.mismatch_frame, self.press_camera = None, None
    if camera == target:
      # reached: a later mismatch (driver press, new openpilot speed) is a new approach, not an overshoot
      self.direction, self.ignored, self.mismatch_frame, self.press_camera = 0, 0, None, None
      return None
    if not ready or self.done or not SPEED_SET_MIN <= target <= SPEED_SET_MAX or not 0 < camera < 255:
      self.mismatch_frame = None
      return None
    if self.mismatch_frame is None:
      self.mismatch_frame = frame
    if frame - self.mismatch_frame < StockHdaSync._frames(TARGET_STABLE_S):
      return None
    if self.press_frame is not None:
      since = frame - self.press_frame
      moved = self.press_camera is not None and camera != self.press_camera
      if since < StockHdaSync._frames(SPEED_PRESS_GAP_S) or (not moved and since < StockHdaSync._frames(SPEED_REACT_WAIT_S)):
        return None
    direction = 1 if target > camera else -1
    if self.direction and direction != self.direction:
      self.done = True  # overshot: this camera's press is not a single step; stop instead of toggling +/-
      return None
    if self.press_camera is not None:
      # the camera reacts 0.2 s after a press (000007b1 driver +/-); unchanged a gap later = the press was ignored
      self.ignored = self.ignored + 1 if camera == self.press_camera else 0
      self.press_camera = None
      if self.ignored >= SPEED_MAX_IGNORED:
        self.done = True
        return None
    # jump guard: a stock press while the car is faster than VSetDis sets VSetDis to the current speed
    if round(v_cluster) > (target if direction > 0 else camera):
      return None
    self.direction = direction
    self.press_frame = frame
    self.press_camera = camera
    return SPEED_UP if direction > 0 else SPEED_DOWN


class StockHdaSync:
  def __init__(self, CP, always_on_lateral: bool, lfa_only: bool = False):
    self.always_on_lateral = always_on_lateral
    # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY (setting off, CAN FD): the flag is the panda permission
    # only, always-on lateral holds the target only while CarControl.kovaAlwaysOnLateralEngaged (the LFA button turned it on).
    # KOVA kova_lfabtn_1208: LFA 로만 켜는 차는 LFA 로 켠 항시 조향 동안만 항시 조향으로 봄(아니면 비트 그대로 = 지금과 같음).
    self.always_on_lateral_lfa_only = lfa_only
    self.buttons = {MAIN: _Button(), LFA: _Button(), SET: _Button()}
    self.lat_target = False
    self.keep_camera = False  # KEEP_CAMERA_HDA: the camera MAIN and LFA are kept on now
    self.lat_off_frame = None
    self.driver_frame = None
    self.driver_start = 0
    self.press_frame = None
    self.last_button = None
    self.press = ButtonPress(lfa_copies=LFA_PRESS_COPIES, every_frame=True)
    self.standby_set = STANDBY_SET
    self.enabled_prev = False
    self.speed = CameraSetSpeedSync()
    self.presses = []  # (frame, button, turn_on) for tests and replay; (frame, SPEED_UP/SPEED_DOWN, target) for the speed
    self.lfa_round_frame = None  # LFA_ONLY_ENGAGED: the first press of the last LFA round
    self.camera_set_first = False  # CAMERA_SET_KEEP: no SET yet in this openpilot engagement
    # KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): the camera cruise restart
    # (RESTART) only with ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO in this start's CarParams; adrv_1ea = (nanos, raw bytes) of the
    # newest camera ADRV_0x1ea (carcontroller fast_sends, only with the flag)
    # KOVA kova_stockinfo_1209: 카메라 크루즈 다시 켜기(비트 켬일 때만, 처음 만들 때 읽음)·가장 새 카메라 0x1EA
    self.restart_enabled = bool(CP is not None and int(getattr(CP, "alternativeExperience", 0)) & ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO)
    self.adrv_1ea = None
    self.restart_cond_frame = None  # the first frame of the current run of all restart conditions
    self.restart_count = 0  # restart presses in this lane change assist off
    self.restart_last_frame = None
    self.restart_lca_frame = None  # the first frame of the current lane change assist on run (ends the off)
    self.restart_enabled_prev = False
    self.restart_cc_blinker = False
    self.restart_info = None
    self.restarts = []  # (frame, vEgo, HDA_MODE2, AUTOLANECHANGE_MSG) for tests and replay

  @staticmethod
  def _frames(seconds):
    return int(round(seconds / DT_CTRL))

  def _driver_pressed(self, CS):
    return bool(CS.cruise_buttons[-1] or CS.main_buttons[-1] or CS.lda_button)

  def _camera(self, CS, now_nanos):
    ccnc_nanos = getattr(CS, "ccnc_161_nanos", 0)
    if now_nanos is None or not ccnc_nanos or not 0 <= now_nanos - ccnc_nanos <= CAMERA_MAX_AGE_NS:
      return None
    if "MainMode_ACC" not in CS.cruise_info or "LFA_ICON" not in CS.ccnc_161:
      return None
    main = int(CS.cruise_info["MainMode_ACC"]) == 1
    # SET: the camera cruise is not in standby (MAIN off, engaged or overridden); only standby is pressed (see targets)
    return {MAIN: main, LFA: int(CS.ccnc_161["LFA_ICON"]) != 0,
            SET: not (main and int(CS.cruise_info.get("ACCMode", 0)) in CAMERA_STANDBY_MODES)}

  def targets(self, frame, CC, CS, driver_recent=False):
    # MAIN (KOVA 11/29 drive 000007b0, carrot): on while openpilot cruise is engaged, off only when the openpilot cruise MAIN is
    # off (cruiseState.available, the driver MAIN off), otherwise (MAIN on, not engaged: after ignition, a brake, a driver
    # MAIN press) None: the camera MAIN stays as the driver left it. Pressing it off at every disengagement undid the driver
    # MAIN press 1.6 s later (32.3 s, 106.8 s) and the camera then ignored the MAIN on press at low speed.
    if CC.enabled:
      main_target = True
    elif getattr(getattr(CS.out, "cruiseState", None), "available", True):
      main_target = None
    else:
      main_target = False
    # KOVA: steering turned off with the LFA button (hudControl.lateralOff, janpoo 11/29 22:06): openpilot cruise drives
    # without steering, so the camera LFA stays off with it (the driver press already turned it off)
    lateral_off = bool(getattr(getattr(CC, "hudControl", None), "lateralOff", False))
    # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): always-on lateral now (the flag, or the LFA-only car while engaged)
    # KOVA kova_lfabtn_1208: 항시 조향이 지금 켜짐 = 비트(LFA 로만 켜는 차는 CarControl 새 칸까지)
    always_on = self.always_on_lateral and (not self.always_on_lateral_lfa_only or
                                            bool(getattr(CC, "kovaAlwaysOnLateralEngaged", False)))
    lat_on = bool((CC.enabled and not lateral_off) or (always_on and CC.latActive))
    # always-on lateral pauses while braking, while the driver steers and at standstill: keep the target over the pause,
    # and turn it off only after LAT_OFF_HOLD_S without lateral and without a pause reason. A driver button (LFA off, cancel)
    # within LAT_OFF_HOLD_S ends the hold: the real press already went to the camera.
    paused = always_on and bool(CS.out.standstill or getattr(CS.out, "brakePressed", False) or
                                getattr(CS.out, "steeringPressed", False))
    if lat_on or paused:
      self.lat_off_frame = None
    if not lat_on and self.lat_target and always_on and not driver_recent and not lateral_off:
      if paused:
        lat_on = True
      else:
        if self.lat_off_frame is None:
          self.lat_off_frame = frame
        lat_on = frame - self.lat_off_frame < self._frames(LAT_OFF_HOLD_S)
    self.lat_target = lat_on
    if LFA_OFF_WITH_LONG:
      lat_on = lat_on and bool(CC.enabled)
    # KOVA 11/29 23:33: kept whenever the sync runs (openpilot onroad with openpilot longitudinal), also with the openpilot MAIN
    # off; the cluster draws the openpilot state and hides the camera HDA icon and lead without control authority
    self.keep_camera = KEEP_CAMERA_HDA
    if self.keep_camera:
      # kova_txfix_1202 (janpoo 12/02 05:16, plan 1B; cruise rules 4 and 5 of janpoo 11/30): a camera MAIN or LFA the driver
      # turned off himself is not pressed back on. The openpilot state already holds the driver choice: the driver MAIN off
      # (CarState.driver_main_off, until his next MAIN press) and the steering off with the LFA button (hudControl.lateralOff,
      # until his next LFA press or a new cruise engagement, kovapilot always_lateral_runtime.py). While it holds, the target is
      # None (the camera stays as the driver left it); afterwards it is on again. Before, every driver MAIN or LFA off was pressed
      # back on DRIVER_HOLDOFF_S later (rlog 000007c8: the 4 driver MAIN offs at 23:11:33 to 23:11:48 each 1.5 to 1.6 s later).
      main_keep = None if bool(getattr(CS, "driver_main_off", False)) else True
      # kova_hdaset_1202: the camera MAIN only while openpilot cruise is engaged (MAIN_ONLY_ENGAGED)
      if MAIN_ONLY_ENGAGED and not CC.enabled:
        main_keep = None
      lfa_keep = None if lateral_off else True
      # kova_lfapress_1202: the LFA only while openpilot cruise is engaged (LFA_ONLY_ENGAGED, see there)
      if LFA_ONLY_ENGAGED and not CC.enabled:
        lfa_keep = None
      # STANDBY_SET (kova_hdasync_1201, off since kova_txfix_1202): SET while openpilot cruise is engaged without override
      override = bool(getattr(getattr(CC, "cruiseControl", None), "override", False))
      return {MAIN: main_keep, LFA: lfa_keep, SET: self.standby_set and bool(CC.enabled) and not override}
    return {MAIN: main_target, LFA: lat_on, SET: bool(CC.enabled) and PRESS_SET}

  def update(self, frame, CC, CS, now_nanos):
    """Returns MAIN, LFA or None: the button to press towards the camera in this frame."""
    driver_pressed = self._driver_pressed(CS)
    # KOVA kova_stockinfo_1209: the restart conditions run in every frame (RESTART); never without the flag
    restart_due = self._restart_track(frame, CC, CS, now_nanos) if self.restart_enabled else False
    driver_recent = driver_pressed or (self.driver_frame is not None and frame - self.driver_frame < self._frames(LAT_OFF_HOLD_S))
    targets = self.targets(frame, CC, CS, driver_recent)
    for name, b in self.buttons.items():
      if targets[name] != b.target:
        b.target = targets[name]
        b.target_frame = frame
        b.mismatch_frame = None
        b.driver_owned = False
        b.reset()
    # KEEP_CAMERA_HDA: the targets stay on, so a new openpilot engagement re-arms the press budget (a camera that ignored the
    # presses before, e.g. at low speed or without lanes, gets new ones)
    enabled = bool(CC.enabled)
    if self.keep_camera and enabled and not self.enabled_prev:
      for b in self.buttons.values():
        b.reset()
      self.camera_set_first = True  # kova_hdaset_1202: the first camera SET of this engagement at once
    if not enabled:
      self.camera_set_first = False
    self.enabled_prev = enabled

    if driver_pressed:
      if self.driver_frame is None or frame - self.driver_frame > 1:
        self.driver_start = frame
        for b in self.buttons.values():
          b.mismatch_frame = None
      # only the MAIN or LFA button the driver pressed becomes the driver choice (SET, RES, CANCEL, GAP do not)
      self.buttons[MAIN].driver_check |= bool(CS.main_buttons[-1])
      self.buttons[LFA].driver_check |= bool(CS.lda_button)
      self.driver_frame = frame
      self.speed.mismatch_frame = None
      return None
    if self.driver_frame is not None and frame - self.driver_frame < self._frames(DRIVER_HOLDOFF_S):
      return None
    # A driver MAIN or LFA press that did not change the openpilot target: while the target is on (openpilot drives or
    # steers), a camera button the driver turned off is the driver choice and stays alone until the target changes.
    # While the target is off (openpilot off; for MAIN only the openpilot MAIN off), a camera MAIN or LFA the driver turned on
    # is turned off again after DRIVER_HOLDOFF_S, within the per-target press limit.
    for b in self.buttons.values():
      if b.driver_check:
        if self.keep_camera and b.target and not (b is self.buttons[LFA] and LFA_ONLY_ENGAGED):
          b.reset()  # KEEP_CAMERA_HDA: the driver press reached the camera, press it back on (a new budget per driver press)
        elif b is not self.buttons[LFA] and b.target and b.target_frame < self.driver_start - self._frames(DRIVER_HOLDOFF_S):
          b.driver_owned = True
        b.driver_check = False

    camera = self._camera(CS, now_nanos)
    if camera is None:
      return None

    for b_name, b in self.buttons.items():
      if b.target is None or camera[b_name] == b.target:
        b.mismatch_frame = None
        if self.keep_camera and b.target:
          b.reset()  # kova_hdasync_1201: reached, a later drop gets a new press budget
          if b is self.buttons[LFA]:
            self.lfa_round_frame = None  # kova_lfapress_1202: the camera follows, no LFA_ROUND_GAP_S wait
      elif b.mismatch_frame is None:
        b.mismatch_frame = frame

    # kova_hdaset_1202: SET towards a camera cruise off or in standby (CAMERA_SET_KEEP), before LFA and the speed sync
    camera_set = self._camera_set_press(frame, CC, CS)
    if camera_set is not None:
      return camera_set

    # KOVA kova_stockinfo_1209: the camera cruise restart (one MAIN press) when due; nothing else changes without it
    if restart_due:
      restart = self._restart_press(frame)
      if restart is not None:
        return restart

    gap = SPEED_PRESS_GAP_S if self.last_button in SPEED_BUTTONS else (KEEP_PRESS_GAP_S if self.keep_camera else VERIFY_S)
    # KOVA kova_stockinfo_1209 (janpoo 13:29 ①): right after our restart press the next press waits only the panda press gap
    # (RESTART_FIRST_MAIN_GAP_S): the MAIN on that turns the camera cruise on again comes sooner, and a press of the other branches
    # does not lose its turn longer than panda needs. Without a restart press: as before.
    # KOVA kova_stockinfo_1209: 다시 시작 바로 뒤 다음 누름은 판다 간격(1.05초)만 기다림(첫 MAIN 켬 앞당김, 다른 누름 차례도 덜 밀림)
    if self.last_button == RESTART:
      gap = RESTART_FIRST_MAIN_GAP_S
      if self.press_frame is not None and frame - self.press_frame < self._frames(gap):
        self._speed_observe(frame, CC, CS)  # the set speed sync keeps its mismatch time while our restart holds the turn
        return None
    if self.press_frame is not None and frame - self.press_frame < self._frames(gap):
      return None

    stable = self._frames(TARGET_STABLE_S)
    turn_on_blocked = CS.out.gearShifter in (GearShifter.park, GearShifter.reverse)
    # MAIN, LFA and SET wait OTHER_AFTER_SPEED_S after a +/- press (panda allows only +/- 0.3 s after +/-)
    others_wait = self.last_button in SPEED_BUTTONS and self.press_frame is not None and \
                  frame - self.press_frame < self._frames(OTHER_AFTER_SPEED_S)
    # the other button first after a press, so a camera that ignores one button does not starve the other; SET before LFA
    # (kova_hdasync_1201: the camera in standby followed none of our LFA presses)
    for name in ((SET, LFA, MAIN) if self.last_button == MAIN else (MAIN, SET, LFA)):
      b = self.buttons[name]
      if others_wait:
        continue
      if b.mismatch_frame is None or frame - b.target_frame < stable or frame - b.mismatch_frame < stable:
        continue
      if b.target and turn_on_blocked:
        continue
      # MAIN on and SET only above TURN_ON_MIN_SPEED (carrot: vEgo > 3 m/s): in 000007b0 the camera ignored all 5 MAIN on
      # presses at 0 to 5 km/h and showed "SMART CRUISE CONTROL CONDITIONS NOT MET" (CCNC_0x161 ALERTS_5 4) for 4 s after
      # 3 of them; it followed every MAIN on press at 16 km/h or more.
      if b.target and name in (MAIN, SET) and getattr(CS.out, "vEgo", TURN_ON_MIN_SPEED + 1.) <= TURN_ON_MIN_SPEED:
        continue
      # SET only brings the camera cruise out of standby while openpilot cruise is engaged, never turns anything off
      if name == SET and (not b.target or not camera[MAIN] or getattr(CS.out, "brakePressed", False) or
                          CS.out.gearShifter != GearShifter.drive):
        continue
      # kova_hdasync_1201: LFA waits while a SET press for the camera standby is due
      if name == LFA and self._set_due(frame, camera, CS, stable):
        continue
      lfa_engaged = name == LFA and self.keep_camera and LFA_ONLY_ENGAGED
      max_rounds = LFA_ENGAGE_ROUNDS if lfa_engaged else MAX_ROUNDS
      if frame < b.next_frame or b.rounds >= max_rounds or b.driver_owned:
        continue
      # kova_lfapress_1202: a new LFA round (a new engagement) at most every LFA_ROUND_GAP_S
      if lfa_engaged and b.tries == 0 and self.lfa_round_frame is not None and \
         frame - self.lfa_round_frame < self._frames(LFA_ROUND_GAP_S):
        continue
      if lfa_engaged and b.tries == 0:
        self.lfa_round_frame = frame
      b.tries += 1
      if b.tries >= MAX_TRIES:
        b.tries = 0
        b.rounds += 1
        b.next_frame = frame + self._frames(BACKOFF_S)
      self.press_frame = frame
      self.last_button = name
      self.press.start(frame, name)
      self.presses.append((frame, name, b.target))
      return name
    return self._speed_press(frame, CC, CS, turn_on_blocked)

  def camera_set_due(self, CC, CS):
    """CAMERA_SET_KEEP: openpilot cruise engaged, the camera MAIN on with its cruise off or in standby, moving in D without the
    brake (the driver button wait and the press gaps are in _camera_set_press)."""
    info = CS.cruise_info
    out = CS.out
    if not (CAMERA_SET_KEEP and self.keep_camera and CC.enabled) or "MainMode_ACC" not in info or "ACCMode" not in info:
      return False
    return bool(int(info["MainMode_ACC"]) == 1 and int(info["ACCMode"]) in CAMERA_SET_MODES and
                getattr(out, "vEgo", 0.) > TURN_ON_MIN_SPEED and not getattr(out, "brakePressed", False) and
                out.gearShifter == GearShifter.drive)

  def _camera_set_press(self, frame, CC, CS):
    """The CAMERA_SET_KEEP SET press in this frame (SET or None): every CAMERA_SET_GAP_S after the last press, the first one of
    an engagement CAMERA_SET_FIRST_GAP_S after the last press (panda press gap), OTHER_AFTER_SPEED_S after a +/- press."""
    if not self.camera_set_due(CC, CS):
      return None
    if self.press_frame is not None:
      gap = CAMERA_SET_FIRST_GAP_S if self.camera_set_first else CAMERA_SET_GAP_S
      if self.last_button in SPEED_BUTTONS:
        gap = max(gap, OTHER_AFTER_SPEED_S)
      if frame - self.press_frame < self._frames(gap):
        return None
    self.camera_set_first = False
    self.press_frame = frame
    self.last_button = SET
    self.press.start(frame, SET)
    self.presses.append((frame, SET, True))
    return SET

  def _set_due(self, frame, camera, CS, stable):
    """A SET press for the camera standby would be pressed now or soon (its budget not used up)."""
    b = self.buttons[SET]
    return bool(b.target and camera[MAIN] and not camera[SET] and b.mismatch_frame is not None and
                frame >= b.next_frame and b.rounds < MAX_ROUNDS and not b.driver_owned and
                getattr(CS.out, "vEgo", TURN_ON_MIN_SPEED + 1.) > TURN_ON_MIN_SPEED and
                not getattr(CS.out, "brakePressed", False) and CS.out.gearShifter == GearShifter.drive)

  def _speed_press(self, frame, CC, CS, turn_on_blocked):
    """The camera set speed press (CameraSetSpeedSync) when no MAIN, LFA or SET press is due."""
    out = CS.out
    info = CS.cruise_info
    if "VSetDis" not in info or "ACCMode" not in info:
      return None
    cruise_control = getattr(CC, "cruiseControl", None)
    ready = bool(CC.enabled and not getattr(cruise_control, "override", False) and not turn_on_blocked and
                 out.gearShifter == GearShifter.drive and not out.gasPressed and not out.brakePressed and
                 out.vEgo > TURN_ON_MIN_SPEED and int(info.get("MainMode_ACC", 0)) == 1 and
                 int(info["ACCMode"]) == CAMERA_ENGAGED)
    to_unit = 3.6 if getattr(CS, "is_metric", True) else 2.2369362920544
    target = CC.hudControl.setSpeed * to_unit
    button = self.speed.button(frame, target, float(info["VSetDis"]), getattr(out, "vEgoCluster", out.vEgo) * to_unit, ready)
    if button is None:
      return None
    self.press_frame = frame
    self.last_button = button
    self.press.start(frame, button)
    self.presses.append((frame, button, int(round(target))))
    return button

  # KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): the camera cruise restart (RESTART)
  # KOVA kova_stockinfo_1209: 카메라 크루즈 다시 켜기 판단(비트 켬일 때만 부름)
  def _restart_camera(self, CS, now_nanos):
    """(camera HDA_CntrlModSta, ADRV_0x1ea HDA_MODE2, AUTOLANECHANGE_MSG) of fresh camera frames, or None."""
    if now_nanos is None or self.adrv_1ea is None:
      return None
    nanos, dat = self.adrv_1ea
    if len(dat) != ADRV_1EA_LEN or not 0 <= now_nanos - nanos <= ADRV_1EA_MAX_AGE_NS:
      return None
    mode_nanos = getattr(CS, "lfahda_cam_nanos", 0)
    if not mode_nanos or not 0 <= now_nanos - mode_nanos <= CAMERA_HDA_MAX_AGE_NS:
      return None
    hda_mode2, text = adrv_1ea_lca(dat)
    return int(getattr(CS, "lfahda_cam_mode", 0)), hda_mode2, text

  def _restart_cancel(self, CS):
    """A brake or a turn signal (the car lamps, or our own turn signal request) now."""
    out = CS.out
    return bool(getattr(out, "brakePressed", False) or getattr(out, "leftBlinker", False) or getattr(out, "rightBlinker", False) or
                self.restart_cc_blinker)

  def _speed_observe(self, frame, CC, CS):
    """The inputs of _speed_press for CameraSetSpeedSync.observe (no press), while our restart holds the press turn."""
    out = CS.out
    info = CS.cruise_info
    if "VSetDis" not in info or "ACCMode" not in info:
      return
    turn_on_blocked = out.gearShifter in (GearShifter.park, GearShifter.reverse)
    cruise_control = getattr(CC, "cruiseControl", None)
    ready = bool(CC.enabled and not getattr(cruise_control, "override", False) and not turn_on_blocked and
                 out.gearShifter == GearShifter.drive and not out.gasPressed and not out.brakePressed and
                 out.vEgo > TURN_ON_MIN_SPEED and int(info.get("MainMode_ACC", 0)) == 1 and
                 int(info["ACCMode"]) == CAMERA_ENGAGED)
    to_unit = 3.6 if getattr(CS, "is_metric", True) else 2.2369362920544
    self.speed.observe(frame, CC.hudControl.setSpeed * to_unit, float(info["VSetDis"]), ready)

  def _restart_speed_synced(self, CC, CS):
    """The camera set speed (SCC_CONTROL VSetDis) equals ours in the cluster unit, as the camera set speed sync rounds them (it has
    nothing to press): the restart never takes the press turn of a +/- press of the sync."""
    info = CS.cruise_info
    if "VSetDis" not in info:
      return False
    to_unit = 3.6 if getattr(CS, "is_metric", True) else 2.2369362920544
    target = getattr(getattr(CC, "hudControl", None), "setSpeed", None)
    return target is not None and int(round(float(info["VSetDis"]))) == int(round(target * to_unit))

  def _restart_track(self, frame, CC, CS, now_nanos):
    """Whether a restart press is due in this frame: all conditions for RESTART_STABLE_S, RESTART_PER_OFF presses per lane change
    assist off, RESTART_MIN_GAP_S between restarts (the press gap is in _restart_press)."""
    self.restart_cc_blinker = bool(getattr(CC, "leftBlinker", False) or getattr(CC, "rightBlinker", False))
    enabled = bool(CC.enabled)
    if enabled and not self.restart_enabled_prev:
      self.restart_count = 0  # a new openpilot cruise engagement ends the off
    self.restart_enabled_prev = enabled
    camera = self._restart_camera(CS, now_nanos)
    if camera is not None and camera[1] >= 1 and camera[2] != RESTART_LCA_TEXT:
      if self.restart_lca_frame is None:
        self.restart_lca_frame = frame
      if frame - self.restart_lca_frame >= self._frames(RESTART_REARM_S):
        self.restart_count = 0  # the lane change assist on for RESTART_REARM_S ends the off
    else:
      self.restart_lca_frame = None
    info = CS.cruise_info
    cond = bool(camera is not None and enabled and CC.latActive and "MainMode_ACC" in info and "ACCMode" in info and
                int(info["MainMode_ACC"]) == 1 and int(info["ACCMode"]) not in RESTART_CAMERA_OFF_MODES and
                restart_info_display(info) != RESTART_INFO_STANDSTILL and camera[0] == RESTART_CAMERA_HDA and
                (camera[1] == 0 or camera[2] == RESTART_LCA_TEXT) and getattr(CS.out, "vEgo", 0.) > RESTART_MIN_SPEED and
                not self._restart_cancel(CS) and not self._driver_pressed(CS) and self._restart_speed_synced(CC, CS))
    if not cond:
      self.restart_cond_frame = None
      return False
    if self.restart_cond_frame is None:
      self.restart_cond_frame = frame
    if frame - self.restart_cond_frame < self._frames(RESTART_STABLE_S) or self.restart_count >= RESTART_PER_OFF:
      return False
    if self.restart_last_frame is not None:
      gap = RESTART_RETRY_GAP_S if self.restart_count > 0 else RESTART_MIN_GAP_S
      if frame - self.restart_last_frame < self._frames(gap):
        return False
    self.restart_info = (float(getattr(CS.out, "vEgo", 0.)), camera[1], camera[2])
    return True

  def _restart_press(self, frame):
    """The restart MAIN press in this frame (RESTART) KEEP_PRESS_GAP_S after our last press of any button, or None."""
    if self.press_frame is not None and frame - self.press_frame < self._frames(KEEP_PRESS_GAP_S):
      return None
    self.restart_count += 1
    self.restart_last_frame = frame
    self.restart_cond_frame = None
    self.press_frame = frame
    self.last_button = RESTART
    self.press.start(frame, RESTART)
    self.presses.append((frame, RESTART, True))
    self.restarts.append((frame, *self.restart_info))
    return RESTART

  def press_copy(self, frame, CS):
    """Returns MAIN, LFA, SET, SPEED_UP, SPEED_DOWN, IDLE or None: the frame to send towards the camera in this frame (after
    update() in the same frame)."""
    # KOVA kova_stockinfo_1209: a brake or a turn signal also ends the rest of our restart press (a driver button ends every press)
    if self.press.button == RESTART and not self.press.canceled and self._restart_cancel(CS):
      self.press.canceled = True
    return self.press.copy(frame, self._driver_pressed(CS))


# KOVA kova_hdasync_1201 (plan 3, janpoo 12/01 20:53): carrot-wip 2c380c9b hyundaicanfd.py NEW_MSG_4B9 sends these two 0x4B9
# frames towards the camera while the camera HDA is off (LFAHDA_CLUSTER HDA_CntrlModSta 0), three of each 0.1 s apart every
# 5 s (frame % 500 in 10, 20, 30 and 40, 50, 60), with its corner radar setting on ("may be corner radar enabler"). Here with
# the stock HDA sync. In rlogs 7c0 and 7c4 (12/01, camera HDA off) HDA_CntrlModSta was 0, in 79c (11/27, camera HDA on) 1.
# The car sends its own short 0x4B9 bursts (3 frames of a varying value, then 3 of 0xFF; rlogs 79c, 7c0, 7c4), which panda
# forwards unchanged: no frame within CAR_4B9_QUIET_NS of one (panda refuses ours within 1 s, hyundai_canfd_4b9_allowed).
WAKE_4B9 = bytes([0x00, 0x00, 0x80, 0x8A, 0x32, 0x30, 0x01, 0x00])
FF_4B9 = bytes([0xFF] * 8)
WAKE_4B9_FRAMES = (10, 20, 30)
FF_4B9_FRAMES = (40, 50, 60)
PERIOD_4B9_FRAMES = 500
CAMERA_HDA_MAX_AGE_NS = 200_000_000  # the camera sends LFAHDA_CLUSTER at 20 Hz (panda: 0.2 s)
CAR_4B9_QUIET_NS = 1_200_000_000


def camera_4b9(frame, CS, now_nanos, CAN):
  """(0x4B9, data, camera bus) to send in this frame, or None."""
  mode_nanos = getattr(CS, "lfahda_cam_nanos", 0)
  if now_nanos is None or not mode_nanos or not 0 <= now_nanos - mode_nanos <= CAMERA_HDA_MAX_AGE_NS:
    return None
  if getattr(CS, "lfahda_cam_mode", None) != 0:
    return None
  car_nanos = getattr(CS, "car_4b9_nanos", 0)
  if car_nanos and 0 <= now_nanos - car_nanos < CAR_4B9_QUIET_NS:
    return None
  k = frame % PERIOD_4B9_FRAMES
  if k in WAKE_4B9_FRAMES:
    return 0x4B9, WAKE_4B9, CAN.CAM
  if k in FF_4B9_FRAMES:
    return 0x4B9, FF_4B9, CAN.CAM
  return None
