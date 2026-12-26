#ifndef SAFETY_MODES_HYUNDAI_CANFD_H
#define SAFETY_MODES_HYUNDAI_CANFD_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, (bus), 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  (a_can), 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, (a_can), 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, (a_can), 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, (a_can), 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, (e_can), 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, (e_can), 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, (e_can), 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// *** Addresses checked in rx hook ***
// EV, ICE, HYBRID: ACCELERATOR (0x35), ACCELERATOR_BRAKE_ALT (0x100), ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                          \
  {.msg = {{0x35, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                  \
           {0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                 \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},               \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus)                                                                                            \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                       \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus)                                                                                              \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                         \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return safety_setup.hyundai_canfd_lka_steer_msg_alt ? 0x110U : 0x50U;
}

// A host CCNC_0x161 copy older than this no longer replaces the stock camera frame
#define HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US 150000U
// The car sends 0x4A3 (navigation road info) at 5 Hz: a host copy older than this no longer replaces the stock frame
#define HYUNDAI_CANFD_NAV_HOST_MAX_AGE_US 300000U
// The stock camera sends LFA 0x12A at 100 Hz: a host copy older than this no longer replaces the stock frame
#define HYUNDAI_CANFD_LFA_HOST_MAX_AGE_US 50000U
// At most this many newest stock LFA 0x12A frames wait for their host copies: the camera can send two frames before
// the host copy of the first arrives (two frames in one pandad read), and the copy can also come after the next two
// stock frames (rlog 000007bf segment 13, 2026-12-01: stock 58 and 59 before the copy of 58). With three, copies 25 ms
// late were lost (replay of rlog 000007bf segment 9: 291 stock frames missing), four keep up to about 40 ms late. A held
// frame reaches the car up to about 40 ms late. The host is alive while its copies match one of the newest
// HYUNDAI_CANFD_LFA_MAX_HELD stock frames.
#define HYUNDAI_CANFD_LFA_MAX_HELD 4U
// ALT_EXP_STOCK_HDA_SYNC press, like a driver press: a driver MAIN press is 3 CRUISE_BUTTONS frames 20 ms apart (all 14
// driver MAIN presses in the Ioniq 9 rlogs 7a4/7a5, 2026-11-29). The host sends one copy of the idle driver frame with the
// button bit per driver frame, at most 3 copies of one button per press and a new press at most once a second. Driver
// frames towards the camera are held back only within this time after an accepted copy (carrot: 1/50 Hz + 20 ms after
// each host 0x1CF, ajouatom/openpilot carrot-wip befd9965 safety_hyundai_canfd.h canfd_tx_states and hyundai_canfd_init):
// all of them while more copies of the press may follow, only the next one (the release with the counter of the last
// copy) after the last copy, and never a driver frame after a non idle one (the driver presses a button).
#define HYUNDAI_CANFD_HDA_PRESS_HOLD_US 40000U
#define HYUNDAI_CANFD_HDA_PRESS_COPIES 3U
// ALT_EXP_STOCK_HDA_SYNC with openpilot longitudinal: an LFA (LDA_BTN) press may have up to this many copies (0.2 s at one
// copy per driver frame), like a driver LFA press: the camera followed all 8 driver LFA presses of 8 to 11 frames
// (0.14 to 0.20 s, rlog 000007ab 2026-11-29) and none of our 19 LFA presses of 3 copies (000007b0, kova_clustate_1129).
// janpoo 11/29 23:33 (keep the camera in HDA). MAIN and SET presses and the stock longitudinal automatic cruise keep 3.
#define HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES 10U
#define HYUNDAI_CANFD_HDA_PRESS_GAP_US 1000000U
// ALT_EXP_STOCK_HDA_SYNC with openpilot longitudinal: a new SET (-) or RES (+) press may start this soon after the start of the
// last press when that one was a SET or RES press too: the camera set speed steps (stock_hda_sync.py CameraSetSpeedSync), one
// short press every 0.3 s like carrot-wip befd9965 hyundaicanfd.py CameraSetSpeedSync (frame % 30 window), janpoo 11/30 00:22.
// Every other new press (MAIN, LFA, the first SET or RES after them, stock longitudinal automatic cruise) keeps the 1 s gap.
#define HYUNDAI_CANFD_HDA_SPEED_PRESS_GAP_US 300000U
// ALT_EXP_STOCK_AUTO_CRUISE: a SET or MAIN copy only while the driver presses the accelerator or released it this recently
// (the host presses at the accelerator press or release, carrot starts the stock cruise at the release)
#define HYUNDAI_CANFD_AUTO_CRUISE_GAS_US 500000U

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = GET_BYTES_LE(msg, 0, 2);
  return chksum;
}

static uint8_t hyundai_canfd_camera_mdps_state(uint8_t camera_state, uint8_t mdps_state) {
  const bool camera_operational = (camera_state == 1U) || (camera_state == 2U);
  const bool mdps_operational = (mdps_state == 1U) || (mdps_state == 2U);
  return (camera_operational && mdps_operational) ? camera_state : mdps_state;
}

// KOVA kova_mdpsrel_1130 (janpoo 11/30 22:14 "B"): a driver who turns the wheel fast at low speed while openpilot steers makes
// the MDPS report an external-only fault (ADAS_AciFltSig_Lv2 = 2, "Fault Except MDPS"), and the camera shows the ADAS check
// message while it reads that value in the camera MDPS mirror (0xEA on bus 2). The host lets go of the wheel at once and the
// fault clears about 0.12 s later (IONIQ 9 drive 7ba, segment 2). For such a fault that began while openpilot steered, the
// mirror may carry the no-fault value (4, see hyundai_canfd_camera_mdps_fault_ok) in place of 2 for the first
// HYUNDAI_CANFD_EXT_FAULT_HIDE_US only. A longer fault, a fault that began without openpilot steering and every other fault
// value reach the camera unchanged.
#define HYUNDAI_CANFD_EXT_FAULT_HIDE_US 500000U

// The mirror sends 4 (temporarily unavailable) for a stock 0 so the isolated camera does not start its own LFA, and every
// other stock fault value unchanged, apart from the short external-only fault above.
static bool hyundai_canfd_camera_mdps_fault_ok(uint8_t requested_fault, uint8_t stock_fault, bool ext_fault_hide) {
  const uint8_t expected_fault = (stock_fault == 0U) ? 4U : stock_fault;
  const bool hidden_fault = ext_fault_hide && (stock_fault == 2U) && (requested_fault == 4U);
  return (requested_fault == expected_fault) || hidden_fault;
}

// KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21 'carrot way', 13:33 'we keep sending it', 13:37 'while openpilot steers', 14:27):
// stock LFA green while openpilot steers (ALT_EXP_STOCK_LFA_GREEN), the carrot form (carrot 2c380c9be hyundaicanfd.py 156-191:
// the camera MDPS mirror keeps the stock fault, driver torque + 220 and a hands-on copy 0x2AF in frame % 1000 < 40; carrot
// safety_hyundai_canfd.h 263-291: the host 0xEA and 0x2AF replace the car frames towards the camera). Angle steering only; without
// the flag every check below is the one before, byte for byte.
// KOVA kova_lfagreen3_1208: 순정 LFA 초록(carrot 꼴). 각도 조향 + 비트일 때만, 비트가 꺼지면 아래 검사는 모두 지금 그대로.
static bool hyundai_canfd_stock_lfa_green_enabled(void) {
  return safety_setup.hyundai_canfd_angle_steering &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_LFA_GREEN) != 0U);
}

// The driver torque in the mirror (MDPS_StrTqSnsrVal 80|13 raw, byte 10 and byte 11 bits 0-4) is the stock one or the stock one
// + 220 (carrot STEERING_COL_TORQUE += 220, the same field), only while that stays in the valid range (0x1FFD); the other bits
// of byte 11 stay stock. KOVA kova_lfagreen3_1208: 운전자 토크는 차 값 또는 차 값 + 220(유효 범위 안일 때만).
#define HYUNDAI_CANFD_TORQUE_SPOOF 220U
#define HYUNDAI_CANFD_TORQUE_VALID_MAX 0x1FFDU
static uint32_t hyundai_canfd_mdps_driver_torque(const uint8_t *data) {
  return ((uint32_t)data[10]) | (((uint32_t)data[11] & 0x1FU) << 8U);
}

static bool hyundai_canfd_camera_mdps_torque_ok(const uint8_t *sent_data, const uint8_t *stock_data) {
  const uint32_t sent = hyundai_canfd_mdps_driver_torque(sent_data);
  const uint32_t stock = hyundai_canfd_mdps_driver_torque(stock_data);
  const bool other_bits = (sent_data[11] & 0xE0U) == (stock_data[11] & 0xE0U);
  const bool spoof = ((stock + HYUNDAI_CANFD_TORQUE_SPOOF) <= HYUNDAI_CANFD_TORQUE_VALID_MAX) &&
                     (sent == (stock + HYUNDAI_CANFD_TORQUE_SPOOF));
  return other_bits && ((sent == stock) || spoof);
}

// With the flag the stock fault goes unchanged (0 stays 0), and a short external-only fault that began while openpilot steered
// may go as 0 (no fault) for its first HYUNDAI_CANFD_EXT_FAULT_HIDE_US (janpoo 14:27, decision 3 A).
// KOVA kova_lfagreen3_1208: 고장은 차 값 그대로, 짧은 밖 고장(2)의 처음 0.5초는 0(고장 없음)도 허락.
static bool hyundai_canfd_camera_mdps_fault_green_ok(uint8_t requested_fault, uint8_t stock_fault, bool ext_fault_hide) {
  const bool hidden_fault = ext_fault_hide && (stock_fault == 2U) && (requested_fault == 0U);
  return (requested_fault == stock_fault) || hidden_fault;
}

// The car's hands-on frame 0x2AF (HOD_FD_01_100ms, 8 bytes, 10 Hz, bus 0; carrot DBC STEER_TOUCH_2AF): a host copy towards the
// camera (bus 2) is the newest or the one before car frame unchanged, or that frame with only TOUCH_DETECT (byte 2) 3, TOUCH1
// (byte 4) 50, TOUCH2 (byte 5) 50 and CHECKSUM_ (byte 0) the carrot crc8 of bytes 1-7 (poly 0x2F, init 0xFF, out xor 0xFF).
// While a host copy came within HYUNDAI_CANFD_TOUCH_HOST_MAX_AGE_US (2.5 car frames) the car frame does not go to the camera
// (hyundai_canfd_fwd_hook), always, not only while openpilot steers (janpoo 13:33); without host copies it goes again.
// KOVA kova_lfagreen3_1208: 손 닿음 0x2AF 사본 = 차 최신(또는 바로 앞) 그대로, 또는 창에서 바이트 2·4·5·0 만 carrot 값. 사본이 새 것이면 차 것은 안 넘김.
#define HYUNDAI_CANFD_TOUCH_HOST_MAX_AGE_US 250000U
static uint8_t hyundai_canfd_touch_crc8(const uint8_t *data) {
  uint8_t crc = 0xFFU;
  for (uint8_t i = 1U; i < 8U; i++) {
    crc ^= data[i];
    for (uint8_t j = 0U; j < 8U; j++) {
      if ((crc & 0x80U) != 0U) {
        crc = (uint8_t)(((uint32_t)crc << 1U) ^ 0x2FU);
      } else {
        crc = (uint8_t)((uint32_t)crc << 1U);
      }
    }
  }
  return (uint8_t)(crc ^ 0xFFU);
}

static bool hyundai_canfd_touch_copy_of(const uint8_t *sent_data, const uint8_t *stock_data) {
  bool same = true;
  bool window = true;
  for (uint8_t i = 0U; i < 8U; i++) {
    same = same && (sent_data[i] == stock_data[i]);
    if ((i == 1U) || (i == 3U) || (i == 6U) || (i == 7U)) {
      window = window && (sent_data[i] == stock_data[i]);
    }
  }
  window = window && (sent_data[2] == 3U) && (sent_data[4] == 50U) && (sent_data[5] == 50U) &&
           (sent_data[0] == hyundai_canfd_touch_crc8(sent_data));
  return same || window;
}

static bool hyundai_canfd_touch_copy_ok(const CANPacket_t *msg) {
  const bool current = safety.hyundai_touch_stock_valid && hyundai_canfd_touch_copy_of(msg->data, safety.hyundai_touch_stock);
  const bool previous = safety.hyundai_touch_stock_prev_valid &&
                        hyundai_canfd_touch_copy_of(msg->data, safety.hyundai_touch_stock_prev);
  return hyundai_canfd_stock_lfa_green_enabled() && (current || previous);
}

static bool hyundai_canfd_touch_host_fresh(void) {
  return safety.hyundai_touch_host_seen &&
         (safety_get_ts_elapsed(safety_ts, safety.hyundai_touch_host_ts) < HYUNDAI_CANFD_TOUCH_HOST_MAX_AGE_US);
}

// The cluster LFA icons: CCNC_0x161 LFA_ICON (byte 28 bits 0-3) and LFAHDA_CLUSTER 0x1E0 LFA_ICON (47|2, carrot DBC
// HDA_LFA_SymSta: byte 5 bit 7 and byte 6 bit 0), 1 gray, 2 green. With the flag green only from a kept host copy with lateral
// control (the host draws it while openpilot steers); otherwise the camera's value with green (2) shown gray (1).
// The host LFAHDA_CLUSTER copy (bus 0) never goes out itself: panda keeps its LFA_ICON for HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US
// and puts it into the camera frames it forwards to the cluster, with the camera counter and the checksum redone; every other
// field (HDA_CntrlModSta, the sound HDA_LFA_WrnSnd, ...) stays the camera's (KOVA kova_handsoffpop_1213: but the hands-off
// popup and the sound HDA_LFA_WrnSnd while openpilot steers, hyundai_canfd_lfahda_hands_off_popup).
// KOVA kova_lfagreen3_1208: 계기판 LFA 두 아이콘은 조향 허락 + 호스트 사본이 초록일 때만 초록, 아니면 카메라 값에서 초록만 회색.
#define HYUNDAI_CANFD_LFA_ICON_GREEN 2U
#define HYUNDAI_CANFD_LFA_ICON_GRAY 1U
static uint8_t hyundai_canfd_lfahda_icon(const uint8_t *data) {
  return (uint8_t)((((uint32_t)data[5] >> 7U) & 0x1U) | (((uint32_t)data[6] & 0x1U) << 1U));
}

static uint8_t hyundai_canfd_lfa_icon_shown(uint8_t camera_icon, bool host_green) {
  uint8_t icon = camera_icon;
  if (host_green && lateral_controls_allowed()) {
    icon = HYUNDAI_CANFD_LFA_ICON_GREEN;
  } else if (camera_icon == HYUNDAI_CANFD_LFA_ICON_GREEN) {
    icon = HYUNDAI_CANFD_LFA_ICON_GRAY;
  } else {
    // the camera's value
  }
  return icon;
}

// KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 21:03 판다 A): LFAHDA_CLUSTER 0x1E0 only,
// the LFA_ICON 3 (green blink, carrot DBC HDA_LFA_SymSta) the camera sends while openpilot does not steer also shows gray (1),
// like its green (2). CCNC_0x161 keeps hyundai_canfd_lfa_icon_shown (its LFA_ICON 3 is white).
// KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 21:03 판다 A): 0x1E0 만, 콤마가 조향 안 할 때
// 카메라의 LFA_ICON 3(초록 깜빡임)도 초록(2)처럼 회색(1)으로. 0x161 은 그대로(그 칸의 3 = 흰색).
#define HYUNDAI_CANFD_LFAHDA_ICON_GREEN_BLINK 3U
static uint8_t hyundai_canfd_lfahda_icon_shown(uint8_t camera_icon, bool host_green) {
  uint8_t icon = hyundai_canfd_lfa_icon_shown(camera_icon, host_green);
  if (icon == HYUNDAI_CANFD_LFAHDA_ICON_GREEN_BLINK) {
    icon = HYUNDAI_CANFD_LFA_ICON_GRAY;
  }
  return icon;
}

static bool hyundai_canfd_lfahda_host_valid(const CANPacket_t *msg) {
  const bool green = hyundai_canfd_lfahda_icon(msg->data) == HYUNDAI_CANFD_LFA_ICON_GREEN;
  return hyundai_canfd_stock_lfa_green_enabled() && (!green || lateral_controls_allowed()) &&
         (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
}

// safety_tx_kept (LFAHDA_CLUSTER part): keeps an accepted host copy (the check runs again here)
static bool hyundai_canfd_lfahda_tx_kept(const CANPacket_t *msg) {
  const bool lfahda = safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x1E0U, 0U, 16U);
  if (lfahda && hyundai_canfd_lfahda_host_valid(msg)) {
    safety.hyundai_lfahda_host_icon = hyundai_canfd_lfahda_icon(msg->data);
    safety.hyundai_lfahda_host_seen = true;
    safety.hyundai_lfahda_host_ts = safety_ts;
  }
  return lfahda;
}

// KOVA kova_handsoffpop_1213 (janpoo 12/13 23:46:07 'ㄱ만 적용해도 될것같은데?', 12/14 00:02:27 '좋아', 00:40:51 '추천대로하자' = decision 3 B):
// while openpilot steers (the LFA_ICON condition above: a fresh host green copy with lateral control) the camera hands-off popup
// HDA_InfoPUDis (32|3, byte 4 bits 0-2; carrot DBC names, our DBC NEW_SIGNAL_1) 5 'Hands-off pop up' and 6 '... w/ sound' goes to
// the cluster as 0, and the additional chime HDA_LFA_WrnSnd (49|2, byte 6 bits 1-2) always as 0, with or without the popup. Every
// other field, and every frame while openpilot does not steer, as before (the camera counter, the checksum redone).
// KOVA kova_handsoffpop_1213: 코바 조향 중(LFA 초록 조건)엔 카메라 손 놓음 팝업 5·6 → 0, 추가 경고음은 팝업과 상관없이 늘 0(정할 것 3 B).
// 그 밖은 그대로.
#define HYUNDAI_CANFD_LFAHDA_POPUP_HANDS_OFF 5U
#define HYUNDAI_CANFD_LFAHDA_POPUP_HANDS_OFF_SOUND 6U
static bool hyundai_canfd_lfahda_hands_off_popup(const uint8_t *data) {
  const uint8_t popup = (uint8_t)(data[4] & 0x07U);
  return (popup == HYUNDAI_CANFD_LFAHDA_POPUP_HANDS_OFF) || (popup == HYUNDAI_CANFD_LFAHDA_POPUP_HANDS_OFF_SOUND);
}

// safety_fwd_replace (LFAHDA_CLUSTER part): the camera frame on its way to the cluster, only with the flag
static bool hyundai_canfd_lfahda_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced = false;
  if (hyundai_canfd_stock_lfa_green_enabled() && msg_matches(msg, 0x1E0U, 2U, 16U)) {
    const bool host_fresh = safety.hyundai_lfahda_host_seen &&
                            (safety_get_ts_elapsed(safety_ts, safety.hyundai_lfahda_host_ts) < HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US);
    const uint8_t camera_icon = hyundai_canfd_lfahda_icon(msg->data);
    // KOVA kova_handsoffpop_1213: the host green copy, named (it also says openpilot steers for the popup below)
    const bool host_green = host_fresh && (safety.hyundai_lfahda_host_icon == HYUNDAI_CANFD_LFA_ICON_GREEN);
    // KOVA kova_lfamatch2_1209 (janpoo 12/09 21:03 판다 A): the 0x1E0 rule (the green blink also gray)
    // KOVA kova_lfamatch2_1209 (janpoo 12/09 21:03 판다 A): 0x1E0 규칙(초록 깜빡임도 회색)
    const uint8_t icon = hyundai_canfd_lfahda_icon_shown(camera_icon, host_green);
    // KOVA kova_handsoffpop_1213: openpilot steers = the green LFA_ICON condition (hyundai_canfd_lfa_icon_shown)
    const bool steering = host_green && lateral_controls_allowed();
    const bool popup_cleared = steering && hyundai_canfd_lfahda_hands_off_popup(msg->data);
    // KOVA kova_handsoffpop_1213 (decision 3 B): the chime HDA_LFA_WrnSnd (byte 6 bits 1-2) as 0 while openpilot steers
    const bool chime_cleared = steering && ((msg->data[6] & 0x06U) != 0U);
    if ((icon != camera_icon) || popup_cleared || chime_cleared) {
      CANPacket_t out = *to_send;
      out.data[5] = (uint8_t)((out.data[5] & 0x7FU) | (uint8_t)((icon & 0x1U) << 7U));
      out.data[6] = (uint8_t)((out.data[6] & 0xFEU) | (uint8_t)((icon >> 1U) & 0x1U));
      if (popup_cleared) {
        // KOVA kova_handsoffpop_1213: HDA_InfoPUDis (byte 4 bits 0-2) as 0
        out.data[4] = (uint8_t)(out.data[4] & 0xF8U);
      }
      if (chime_cleared) {
        // KOVA kova_handsoffpop_1213 (decision 3 B): HDA_LFA_WrnSnd (byte 6 bits 1-2) as 0
        out.data[6] = (uint8_t)(out.data[6] & 0xF9U);
      }
      const uint32_t chksum = hyundai_common_canfd_compute_checksum(&out);
      out.data[0] = (uint8_t)(chksum & 0xFFU);
      out.data[1] = (uint8_t)((chksum >> 8U) & 0xFFU);
      for (uint8_t i = 0U; i < 16U; i++) {
        to_send->data[i] = out.data[i];
      }
      replaced = true;
    }
  }
  return replaced;
}

// KOVA kova_ldwvib_1209 (janpoo 12/09 07:29, 08:08 '1. A 2. 30 3. A'): lane departure haptic
// (ALT_EXP_LANE_DEPARTURE_HAPTIC, Hyundai CAN FD angle steering only). The stock camera cluster frame CCNC_0x162 (bus 2) goes to
// the car with VIBRATE (DBC 52|3, byte 6 bits 4-6), and at 1 the car shakes the wheel (carrot 40d6e529a hyundaicanfd.py 1574-1575,
// the same bit). The host copy (bus 0) never goes out itself: panda keeps only its VIBRATE for HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US
// and, while that copy is fresh and at 1 and the camera's VIBRATE is 0, sets byte 6 bit 4 of the camera frame it forwards, with
// the camera counter and the checksum redone. Panda only turns that bit on: every other byte stays the camera's, a camera
// vibration (1-7) is never cleared, and no lateral control is needed (it warns while openpilot does not steer, decision 1 A).
// Without the flag the copy is refused and the camera frame forwarded as before.
// KOVA kova_ldwvib_1209: 차선 이탈 진동(각도 조향 + 비트일 때만). 카메라 0x162 를 차로 넘길 때 사본이 새 것·1 이고 카메라 0 이면
// 바이트 6 비트 4 만 켬(체크섬 다시), 그 밖 바이트는 카메라 것, 카메라 진동은 안 끔, 조향 허락 없어도 됨. 비트 끔이면 사본 거절·지금 그대로.
#define HYUNDAI_CANFD_CCNC_162_VIBRATE_BIT 0x10U
static bool hyundai_canfd_lane_departure_haptic_enabled(void) {
  return safety_setup.hyundai_canfd_angle_steering &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_LANE_DEPARTURE_HAPTIC) != 0U);
}

static uint8_t hyundai_canfd_ccnc_162_vibrate(const uint8_t *data) {
  return (uint8_t)(((uint32_t)data[6] >> 4U) & 0x7U);
}

static bool hyundai_canfd_ldw_host_valid(const CANPacket_t *msg) {
  return hyundai_canfd_lane_departure_haptic_enabled() && (hyundai_canfd_ccnc_162_vibrate(msg->data) <= 1U) &&
         (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
}

// safety_tx_kept (CCNC_0x162 part): keeps the VIBRATE of an accepted host copy (the check runs again here)
static bool hyundai_canfd_ldw_tx_kept(const CANPacket_t *msg) {
  const bool ldw = safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x162U, 0U, 32U);
  if (ldw && hyundai_canfd_ldw_host_valid(msg)) {
    safety.hyundai_ldw_host_vibrate = hyundai_canfd_ccnc_162_vibrate(msg->data);
    safety.hyundai_ldw_host_seen = true;
    safety.hyundai_ldw_host_ts = safety_ts;
  }
  return ldw;
}

// KOVA kova_caricons_1223b (janpoo 12/23 14:14:25 글 1585163651411615745 '앞차·옆 앞뒤 차가 네모로만 보임 → 최소 승용 형태',
// 14:55:38 글 1585174023539789946 'D', 15:56:39 글 1585189378257461290 '사용자 설정없이 카메라에서 전달되는 데이터가 흰색 네모인
// 경우는 바꿔서 보내게'): with CANFD_CCNC_CAR_ICONS (angle steering only; no setting - kovapilot sets it every start on a supported
// car) the camera CCNC_0x162 (bus 2, 32 bytes) on its way to the car shows a white box (2, the car the camera follows) in its five
// cluster cells as a white car (4) and, since kova_caricons_1223d, a gray box (1) as a gray car (3). The cells (5 bits each, our DBC BO_ 354): LEAD 64|5 (byte 8
// bits 0-4), LEAD_LEFT 112|5 (byte 14 bits 0-4), LEAD_RIGHT 136|5 (byte 17 bits 0-4), LEAD_LEFT_REAR_STATUS 167|5@0 (byte 20 bits
// 3-7), LEAD_RIGHT_REAR_STATUS 196|5@0 (byte 24 bits 0-4). Every other value (0 hidden, 3-29 - a shape the camera already sends -, 30, 31) stays, LEAD_ALT
// (88|5: its 3 and 4 are cones) is not touched, and so are the distances, lateral positions, faults, VIBRATE, speed limit, the
// counter and every other bit; the checksum is redone only when a cell changed. No host value goes in; without the flag or on any
// other car the bytes are as before.
// KOVA kova_caricons_1223b: 비트(각도 조향만, 설정 없이 지원 차면 kovapilot 이 시동마다 세움)면 차로 넘기는 카메라 0x162 다섯 칸의
// KOVA kova_caricons_1223b·1223d: 흰 네모(2, 카메라가 따라가는 앞차) → 흰 승용(4) · 회색 네모(1) → 회색 승용(3)(1223d). 그 밖 값·ALT 칸·거리·옆 위치·경고·
// KOVA kova_caricons_1223b: 진동·카운터·나머지 비트 그대로, 바뀐 칸이 있을 때만 체크섬 다시. 호스트 값 0.
// KOVA kova_caricons_1223d (janpoo 12/23 21:43:07 글 1585276571076268043 '사용자 설정에서 다시 빼자 앞차 옆차 다 흰색 승용 잘 나와
// 원래대로. 흰색 네모는 흰색 승용 회색 네모는 회색 승용으로 표시하고 만약 카메라에서 데이터가 차량모양에 맞게 나온다면 그대로 쓰고'):
// back to this panda-only way (the kova_caricons_1223c host copy with the picture numbers and its two app settings are gone),
// plus the gray box (1) -> gray car (3); a cell the camera already sends as a car shape (any value but 1 and 2) is used as it is.
// KOVA kova_caricons_1223d: 앱 설정·콤마 사본 번호(1223c) 없이 판다 혼자, 회색 네모(1) → 회색 승용(3) 한 덩이 더함. 카메라가 이미 차 모양 등으로 보낸 칸은 그대로.
#define HYUNDAI_CANFD_CCNC_162_CELLS 5U
#define HYUNDAI_CANFD_CCNC_162_TYPE_MASK 0x1FU
#define HYUNDAI_CANFD_CCNC_162_WHITE_BOX 2U  // DBC VAL_ 354 LEAD: 2 white box (the car the camera follows)
#define HYUNDAI_CANFD_CCNC_162_WHITE_CAR 4U  // DBC VAL_ 354 LEAD: 4 white car
#define HYUNDAI_CANFD_CCNC_162_GRAY_BOX 1U  // DBC VAL_ 354 LEAD: 1 gray box (KOVA kova_caricons_1223d)
#define HYUNDAI_CANFD_CCNC_162_GRAY_CAR 3U  // DBC VAL_ 354 LEAD: 3 gray car (KOVA kova_caricons_1223d)
static bool hyundai_canfd_ccnc_162_car_icons_enabled(void) {
  return safety_setup.hyundai_canfd_ccnc_car_icons;
}

// the five cells of out (5 bits from cell_shift in byte cell_byte): 2 white box -> 4 white car, 1 gray box -> 3 gray car
// (kova_caricons_1223d), every other value as is; true if one changed
static bool hyundai_canfd_ccnc_162_car_icons(CANPacket_t *out) {
  static const uint8_t cell_byte[HYUNDAI_CANFD_CCNC_162_CELLS] = {8U, 14U, 17U, 20U, 24U};
  static const uint8_t cell_shift[HYUNDAI_CANFD_CCNC_162_CELLS] = {0U, 0U, 0U, 3U, 0U};
  bool changed = false;
  for (uint8_t i = 0U; i < HYUNDAI_CANFD_CCNC_162_CELLS; i++) {
    const uint32_t b = out->data[cell_byte[i]];
    const uint32_t mask = ((uint32_t)HYUNDAI_CANFD_CCNC_162_TYPE_MASK) << cell_shift[i];
    const uint32_t type = (b & mask) >> cell_shift[i];
    if (type == HYUNDAI_CANFD_CCNC_162_WHITE_BOX) {
      out->data[cell_byte[i]] = (uint8_t)((b & ~mask) | (((uint32_t)HYUNDAI_CANFD_CCNC_162_WHITE_CAR) << cell_shift[i]));
      changed = true;
    }
    if (type == HYUNDAI_CANFD_CCNC_162_GRAY_BOX) {  // KOVA kova_caricons_1223d: 회색 네모 → 회색 승용
      out->data[cell_byte[i]] = (uint8_t)((b & ~mask) | (((uint32_t)HYUNDAI_CANFD_CCNC_162_GRAY_CAR) << cell_shift[i]));
      changed = true;
    }
  }
  return changed;
}

// safety_fwd_replace (CCNC_0x162 part): the camera frame on its way to the car, only with a flag
// KOVA kova_caricons_1223b: one function for both changes of this frame: (1) the VIBRATE bit (kova_ldwvib_1209, its condition and
// change as before), (2) the white boxes - and since kova_caricons_1223d the gray boxes - of the five object cells (CANFD_CCNC_CAR_ICONS,
// also without (1)), then one checksum if either changed.
// KOVA kova_caricons_1223b: 0x162 한 함수 — ① 진동 비트(조건·동작 그대로) ② 흰·회색(1223d) 네모 칸(진동 꺼져 있어도) → 하나라도 바뀌면 체크섬 한 번.
static bool hyundai_canfd_ldw_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced = false;
  if (msg_matches(msg, 0x162U, 2U, 32U)) {
    CANPacket_t out = *to_send;
    if (hyundai_canfd_lane_departure_haptic_enabled()) {
      const bool host_fresh = safety.hyundai_ldw_host_seen &&
                              (safety_get_ts_elapsed(safety_ts, safety.hyundai_ldw_host_ts) < HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US);
      if (host_fresh && (safety.hyundai_ldw_host_vibrate == 1U) && (hyundai_canfd_ccnc_162_vibrate(msg->data) == 0U)) {
        out.data[6] = (uint8_t)(out.data[6] | HYUNDAI_CANFD_CCNC_162_VIBRATE_BIT);
        replaced = true;
      }
    }
    if (hyundai_canfd_ccnc_162_car_icons_enabled()) {
      if (hyundai_canfd_ccnc_162_car_icons(&out)) {
        replaced = true;
      }
    }
    if (replaced) {
      const uint32_t chksum = hyundai_common_canfd_compute_checksum(&out);
      out.data[0] = (uint8_t)(chksum & 0xFFU);
      out.data[1] = (uint8_t)((chksum >> 8U) & 0xFFU);
      for (uint8_t i = 0U; i < 32U; i++) {
        to_send->data[i] = out.data[i];
      }
    }
  }
  return replaced;
}

// KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the driver's turn signal held by the camera ADRV_0x1ea
// (CANFD_ADRV_BLINK_HOLD with CANFD_SPAS_BLINKER on angle steering; labs steering.driver_blinker_adrv_hold). Byte 3 bit 5 is the
// left and bit 6 the right blink hold (carrot DBC LEFT_BLINK_HOLD 29|1, RIGHT_BLINK_HOLD 30|1; the camera set bit 5 for one frame
// at a one-touch in the IONIQ 9 rlogs, kova_adrvhold_1209). The host copy (bus 0: the camera bytes with only our side in those
// bits, the checksum redone) never goes out itself: panda keeps only its two bits for HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US and ORs
// them into byte 3 of the camera frame it forwards to the car, with the checksum redone; every other bit stays the camera's and
// a camera bit is never cleared. A copy is taken only with the flag, a camera ADRV_0x1ea within HYUNDAI_CANFD_ADRV_CAM_US, its
// checksum and at most one side, without lateral control as the SPAS turn signal; an invalid one is refused and ends the kept
// one. Without the flag the copy is refused and the camera frame forwarded as before.
// KOVA kova_adrvhold2_1209: 운전자 깜빡이 유지를 0x1EA 로. 사본(나가지 않음)의 byte 3 비트 5·6 만 들고 150 ms 안이면 넘기는 카메라 장에 OR
// (체크섬 다시), 다른 비트는 카메라 것·카메라 비트는 안 지움. 비트·카메라 0x1EA 100 ms 안·체크섬·한 쪽만일 때만 받음. 비트 끔 = 지금 그대로.
#define HYUNDAI_CANFD_ADRV_HOLD_BITS 0x60U
#define HYUNDAI_CANFD_ADRV_CAM_US 100000U
static bool hyundai_canfd_adrv_hold_host_valid(const CANPacket_t *msg) {
  const uint8_t hold = (uint8_t)(msg->data[3] & HYUNDAI_CANFD_ADRV_HOLD_BITS);
  return safety_setup.hyundai_canfd_adrv_blink_hold && safety.hyundai_adrv_cam_seen &&
         (safety_get_ts_elapsed(safety_ts, safety.hyundai_adrv_cam_ts) < HYUNDAI_CANFD_ADRV_CAM_US) &&
         (hold != HYUNDAI_CANFD_ADRV_HOLD_BITS) &&
         (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
}

// safety_tx_kept (ADRV_0x1ea part): keeps the hold bits of an accepted host copy (the check runs again here); with the flag
// every host ADRV_0x1ea on bus 0 is kept and only gives bytes (hyundai_canfd_adrv_hold_source), none goes out
static bool hyundai_canfd_adrv_hold_tx_kept(const CANPacket_t *msg) {
  const bool adrv = safety_setup.hyundai_canfd_adrv_blink_hold && msg_matches(msg, 0x1EAU, 0U, 32U);
  if (adrv && hyundai_canfd_adrv_hold_host_valid(msg)) {
    safety.hyundai_adrv_host_hold = (uint8_t)(msg->data[3] & HYUNDAI_CANFD_ADRV_HOLD_BITS);
    safety.hyundai_adrv_host_seen = true;
    safety.hyundai_adrv_host_ts = safety_ts;
  }
  return adrv;
}

// the kept hold bits while that copy is fresh, 0 otherwise (always 0 without the flag)
static uint8_t hyundai_canfd_adrv_hold_bits(void) {
  uint8_t hold = 0U;
  if (safety_setup.hyundai_canfd_adrv_blink_hold && safety.hyundai_adrv_host_seen &&
      (safety_get_ts_elapsed(safety_ts, safety.hyundai_adrv_host_ts) < HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US)) {
    hold = safety.hyundai_adrv_host_hold;
  }
  return hold;
}

// safety_fwd_replace_source (hooks fwd_replace_host3): with the flag a kept host ADRV_0x1ea (bus 0) only gives bytes
static bool hyundai_canfd_adrv_hold_source(const CANPacket_t *msg) {
  return safety_setup.hyundai_canfd_adrv_blink_hold && msg_matches(msg, 0x1EAU, 0U, 32U);
}

// KOVA steering.auto_blinker (CANFD_SPAS_BLINKER, opendbc/car/hyundai/spas_blinker.py): the car lamp follows SPAS2 0x16A
// BLINKER_CONTROL, and the parking ECU sends SPAS1 0x165 and SPAS2 itself every 20 ms on the car bus, so a second sender
// with the same id must not start together with it. A host frame therefore never goes out when it arrives: panda keeps it
// (safety_tx_kept, kovapilot-panda board/drivers/can_common.h) and sends it right behind the next stock frame of the same
// id (safety_rx_tx_hook, fdcan.h receive; carrot safety_hyundai_canfd.h 422-425, 825-866). The TX hook accepts it only
// while a stock frame came within HYUNDAI_CANFD_SPAS_STOCK_US, with a valid checksum, zero apart from checksum, counter and
// SPAS2 byte 16 BLINKER_CONTROL (bits 5..7: 0, 3 left, 4 right); a newer host frame replaces the kept one. A stock frame
// (bus 0, its length, valid checksum) releases the kept frame if it was kept less than HYUNDAI_CANFD_SPAS_KEEP_US ago,
// with the stock counter + 1 and the checksum redone (the receiver takes ours as the next frame and the following stock
// frame as a repeat); an older kept frame is dropped. One host frame per stock frame. No diagnostic request (0x7B1)
// passes. Camera SCC harness only (the car bus is bus 0).
#define HYUNDAI_CANFD_SPAS_STOCK_US 100000U
#define HYUNDAI_CANFD_SPAS_KEEP_US 50000U
#define HYUNDAI_CANFD_SPAS_NONE 2U

// 0 SPAS1, 1 SPAS2 on the car bus with their lengths, HYUNDAI_CANFD_SPAS_NONE otherwise
static uint8_t hyundai_canfd_spas_index(const CANPacket_t *msg) {
  uint8_t index = HYUNDAI_CANFD_SPAS_NONE;
  if (msg_matches(msg, 0x165U, 0U, 24U)) {
    index = 0U;
  } else if (msg_matches(msg, 0x16AU, 0U, 32U)) {
    index = 1U;
  } else {
    // not a SPAS frame on the car bus
  }
  return index;
}

// A stock SPAS frame: the index above with the flag and a valid checksum, HYUNDAI_CANFD_SPAS_NONE otherwise
static uint8_t hyundai_canfd_spas_stock_index(const CANPacket_t *msg) {
  uint8_t index = safety_setup.hyundai_canfd_spas_blinker ? hyundai_canfd_spas_index(msg) : HYUNDAI_CANFD_SPAS_NONE;
  if ((index != HYUNDAI_CANFD_SPAS_NONE) && (hyundai_canfd_get_checksum(msg) != hyundai_common_canfd_compute_checksum(msg))) {
    index = HYUNDAI_CANFD_SPAS_NONE;
  }
  return index;
}

// The parking ECU's own frames (rx_unchecked hook: not part of RX validity, the parking ECU is not needed to drive), and
// (kova_hdasync_1201) the camera LFAHDA_CLUSTER HDA_CntrlModSta and the car's own 0x4B9 (hyundai_canfd_4b9_allowed)
static void hyundai_canfd_rx_unchecked_hook(const CANPacket_t *msg) {
  const uint8_t index = hyundai_canfd_spas_stock_index(msg);
  if (index != HYUNDAI_CANFD_SPAS_NONE) {
    safety.hyundai_spas_stock_seen[index] = true;
    safety.hyundai_spas_stock_ts[index] = safety_ts;
  }
  if (safety_setup.hyundai_canfd_angle_steering) {
    // kova_hdasync_1201: one id check for the other frames
    const uint32_t addr = msg->addr;
    if ((addr == 0x1E0U) && msg_matches(msg, 0x1E0U, 2U, 16U) &&
        (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg))) {
      safety.hyundai_cam_hda_seen = true;
      safety.hyundai_cam_hda_ts = safety_ts;
      safety.hyundai_cam_hda_mode = (uint8_t)((msg->data[3] >> 6U) & 0x3U);
    } else if ((addr == 0x4B9U) && (msg->bus == 0U)) {
      safety.hyundai_4b9_car_seen = true;
      safety.hyundai_4b9_car_ts = safety_ts;
    } else if ((addr == 0x1EAU) && safety_setup.hyundai_canfd_adrv_blink_hold && msg_matches(msg, 0x1EAU, 2U, 32U)) {
      // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the camera ADRV_0x1ea time, only with CANFD_ADRV_BLINK_HOLD
      // KOVA kova_adrvhold2_1209: 카메라 0x1EA 온 때(비트 켬 때만, hyundai_canfd_adrv_hold_host_valid)
      safety.hyundai_adrv_cam_seen = true;
      safety.hyundai_adrv_cam_ts = safety_ts;
    } else if ((addr == 0x2AFU) && msg_matches(msg, 0x2AFU, 0U, 8U) && hyundai_canfd_stock_lfa_green_enabled()) {
      // KOVA kova_lfagreen3_1208: the car's hands-on frame, only with ALT_EXP_STOCK_LFA_GREEN (hyundai_canfd_touch_copy_ok)
      // KOVA kova_lfagreen3_1208: 차 손 닿음 0x2AF 최신·바로 앞 장(비트 켬 때만)
      for (uint8_t i = 0U; i < 8U; i++) {
        safety.hyundai_touch_stock_prev[i] = safety.hyundai_touch_stock[i];
        safety.hyundai_touch_stock[i] = msg->data[i];
      }
      safety.hyundai_touch_stock_prev_valid = safety.hyundai_touch_stock_valid;
      safety.hyundai_touch_stock_valid = true;
    } else {
      // not read here
    }
  } else if (msg->addr == 0x12AU) {
    // KOVA kova_ioniq5mdpslka_1226 (janpoo 12/26 16:00:04 글 1586277401766395997, 16:10:36 글 1586280052583305287 '승인'): without
    // angle steering the newest camera LFA 0x12A (bus 2): valid (16 bytes, checksum), its time and whether its ActToiSta (bits 52-53)
    // is 0, in the CAN fields of declarations.h (hyundai_can_host_main_seen) for hyundai_canfd_mdps_fwd_replace. An invalid one ends
    // the last valid one. Not an RX check: a car without this frame steers as before.
    // KOVA kova_ioniq5mdpslka_1226: 각도 아닌 꼴 — 카메라 0x12A(버스 2) 최신 장이 맞는지(16 B·검사값)·시각·요청(ActToiSta) 0 인지. 틀린 장이면
    // 앞 장도 안 씀. rx check 아님(이 장이 없는 차도 조향 그대로).
    if (msg->bus == 2U) {
      const bool valid = msg_matches(msg, 0x12AU, 2U, 16U) &&
                         (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
      safety.hyundai_can_host_main_seen = valid;
      if (valid) {
        safety.hyundai_can_host_main_ts = safety_ts;
        safety.hyundai_can_cluster_idle = ((msg->data[6] >> 4U) & 0x3U) == 0U;
      }
    }
  } else {
    // not read here
  }
}

// The host turn signal frame (see above); false also for a SPAS frame without the flag
static bool hyundai_canfd_spas_host_allowed(const CANPacket_t *msg, uint8_t index) {
  bool allowed = safety_setup.hyundai_canfd_spas_blinker && safety.hyundai_spas_stock_seen[index] &&
                 (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas_stock_ts[index]) < HYUNDAI_CANFD_SPAS_STOCK_US) &&
                 (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
  const uint32_t len = GET_LEN(msg);
  for (uint32_t i = 3U; i < len; i++) {
    const uint8_t b = msg->data[i];
    const uint8_t blink = b >> 5U;
    const bool blinker = (index == 1U) && (i == 16U) && ((b & 0x1FU) == 0U) && ((blink == 3U) || (blink == 4U));
    if ((b != 0U) && !blinker) {
      allowed = false;
    }
  }
  return allowed;
}

// safety_tx_kept (SPAS part): a SPAS frame never goes out when the host sends it. One the TX hook accepts is kept for the next stock
// frame, the newest replacing an older one; the check runs again here, so only an allowed frame is ever kept.
static bool hyundai_canfd_spas_tx_kept(const CANPacket_t *msg) {
  const uint8_t index = safety_setup.hyundai_canfd_spas_blinker ? hyundai_canfd_spas_index(msg) : HYUNDAI_CANFD_SPAS_NONE;
  const bool spas = index != HYUNDAI_CANFD_SPAS_NONE;
  if (spas && hyundai_canfd_spas_host_allowed(msg, index)) {
    const uint32_t len = GET_LEN(msg);
    for (uint32_t i = 0U; i < len; i++) {
      safety.hyundai_spas_kept_data[index][i] = msg->data[i];
    }
    safety.hyundai_spas_kept[index] = true;
    safety.hyundai_spas_kept_ts[index] = safety_ts;
  }
  return spas;
}

// safety_rx_tx_hook: a stock SPAS frame releases the frame kept for it (less than HYUNDAI_CANFD_SPAS_KEEP_US old) with the
// stock counter + 1 and the checksum redone; an older one is dropped, and each stock frame releases at most one.
static bool hyundai_canfd_rx_tx_hook(const CANPacket_t *msg, CANPacket_t *to_send) {
  const uint8_t index = hyundai_canfd_spas_stock_index(msg);
  bool send = false;
  if (index != HYUNDAI_CANFD_SPAS_NONE) {
    send = safety.hyundai_spas_kept[index] &&
           (safety_get_ts_elapsed(safety_ts, safety.hyundai_spas_kept_ts[index]) < HYUNDAI_CANFD_SPAS_KEEP_US);
    safety.hyundai_spas_kept[index] = false;
  }
  if (send) {
    to_send->fd = msg->fd;
    to_send->bus = msg->bus;
    to_send->data_len_code = msg->data_len_code;
    to_send->rejected = 0U;
    to_send->returned = 0U;
    to_send->extended = msg->extended;
    to_send->addr = msg->addr;
    const uint32_t len = GET_LEN(msg);
    for (uint32_t i = 0U; i < len; i++) {
      to_send->data[i] = safety.hyundai_spas_kept_data[index][i];
    }
    to_send->data[2] = (uint8_t)((msg->data[2] + 1U) & 0xFFU);
    const uint32_t chksum = hyundai_common_canfd_compute_checksum(to_send);
    to_send->data[0] = (uint8_t)(chksum & 0xFFU);
    to_send->data[1] = (uint8_t)((chksum >> 8U) & 0xFFU);
  }
  return send;
}

// ALT_EXP_STOCK_HDA_SYNC: CRUISE_BUTTONS (0x1CF) towards the camera. Only the angle steering TX lists have 0x1CF (bus 2
// only) and only the angle steering branch of the TX hook asks for this flag, with openpilot longitudinal.
static bool hyundai_canfd_stock_hda_sync_enabled(void) {
  return (((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_HDA_SYNC) != 0U;
}

// The idle driver frame has only SET_ME_1 (bit 29): no CRUISE_BUTTONS (bits 16-18, SET/RES/CANCEL/GAP), no MAIN,
// NORMAL_CRUISE_MAIN_BTN, LDA_BTN, paddles or other bits (all 43,121 driver frames without a button in the Ioniq 9 rlogs
// 7a4/7a5). Byte 0 checksum and the counter (bits 12-15) are free.
static bool hyundai_canfd_buttons_other_bits_idle(const CANPacket_t *msg) {
  return ((msg->data[1] & 0x0FU) == 0U) && (msg->data[3] == 0x20U) &&
         (msg->data[4] == 0U) && (msg->data[5] == 0U) && (msg->data[6] == 0U) && (msg->data[7] == 0U);
}

// the idle driver frame with exactly one of ADAPTIVE_CRUISE_MAIN_BTN (bit 19) or LDA_BTN (bit 23)
static bool hyundai_canfd_stock_hda_button_press(const CANPacket_t *msg) {
  return hyundai_canfd_buttons_other_bits_idle(msg) && ((msg->data[2] == 0x08U) || (msg->data[2] == 0x80U));
}

// ALT_EXP_STOCK_HDA_SYNC with openpilot longitudinal: the idle driver frame with SET (CRUISE_BUTTONS 2) only while controls
// are allowed. Until kova_txfix_1202 it also took the camera cruise out of standby (ACCMode 4 after a brake, rlog 000007ab
// 2026-11-29: a driver SET did this in 0.2 s); see below. With openpilot longitudinal panda sends
// its own SCC_CONTROL to the car (relay checked), so the camera cruise state only draws the cluster; the copy goes to the
// camera bus only and is not a driver button for the rx hook (car bus).
// The same SET (-) and, only while the car moves, RES (+, CRUISE_BUTTONS 1) also step the camera's own set speed
// (camera SCC_CONTROL VSetDis) to the openpilot set speed (stock_hda_sync.py CameraSetSpeedSync, like carrot-wip befd9965
// hyundaicanfd.py CameraSetSpeedSync). The camera cruise started by our or the driver MAIN press keeps the speed it started
// with while openpilot raises its own (rlog 000007b1 2026-11-29: camera 30 and 53 km/h, openpilot 78 to 80 km/h). Same
// copy rules as every press here (hyundai_canfd_stock_hda_press_copy); never at standstill, where a stock + is a resume.
// KOVA kova_txfix_1202 (janpoo 12/02 05:16, plan 2B): no SET towards a camera cruise in standby (a SET there started
// the camera's own cruise: rlog 000007c8 12 SETs, each camera standby to engaged, often back to standby 0.14 to 10 s later).
// KOVA kova_hdaset_1202 (janpoo 12/02 10:16 to 10:27, plan 1A): SET again in every camera cruise state (off, standby, engaged)
// while controls are allowed, so the host keeps the camera's own cruise engaged behind openpilot and the camera keeps its HDA
// (stock_hda_sync.py CAMERA_SET_KEEP); with openpilot longitudinal its SCC_CONTROL never reaches the car (ours is sent, relay
// checked) and our SCC_CONTROL without controls only has accel 0. RES only while the camera's own cruise is engaged (camera
// SCC_CONTROL MainMode_ACC 1 and ACCMode 1, hyundai_cam_cruise_engaged) and the car moves, where it only steps its set speed.
static bool hyundai_canfd_stock_hda_set_press(const CANPacket_t *msg) {
  const bool set_press = msg->data[2] == HYUNDAI_BTN_SET;
  const bool resume_press = (msg->data[2] == HYUNDAI_BTN_RESUME) && safety.vehicle_moving && safety.hyundai_cam_cruise_engaged;
  return hyundai_canfd_buttons_other_bits_idle(msg) && (set_press || resume_press) && safety.controls_allowed;
}

// ALT_EXP_STOCK_AUTO_CRUISE: only with stock longitudinal (angle steering, see hyundai_canfd_tx_hook)
static bool hyundai_canfd_stock_auto_cruise_enabled(void) {
  return !safety_setup.hyundai_longitudinal &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_AUTO_CRUISE) != 0U);
}

// The idle driver frame with SET (CRUISE_BUTTONS 2) while the camera cruise MAIN is on and the driver presses the accelerator
// or released it within HYUNDAI_CANFD_AUTO_CRUISE_GAS_US; with ADAPTIVE_CRUISE_MAIN_BTN while the camera MAIN is off, at that
// accelerator moment or standing still (MAIN standby after ignition, janpoo 11/29); with LDA_BTN (LFA standby) only standing
// still. Only while the camera cruise is off and the brake is released.
static bool hyundai_canfd_stock_auto_cruise_press(const CANPacket_t *msg) {
  const bool gas_recent = safety.gas_pressed ||
                          (safety.hyundai_gas_seen &&
                           (safety_get_ts_elapsed(safety_ts, safety.hyundai_gas_ts) < HYUNDAI_CANFD_AUTO_CRUISE_GAS_US));
  const bool standstill = !safety.vehicle_moving;
  const bool set_press = (msg->data[2] == HYUNDAI_BTN_SET) && safety.hyundai_scc_main_on && gas_recent;
  const bool main_press = (msg->data[2] == 0x08U) && !safety.hyundai_scc_main_on && (gas_recent || standstill);
  const bool lfa_press = (msg->data[2] == 0x80U) && standstill;
  return hyundai_canfd_buttons_other_bits_idle(msg) && (set_press || main_press || lfa_press) && !safety.cruise_engaged_prev &&
         !safety.brake_pressed;
}

// Copies allowed for the current press: HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES for an LFA press with openpilot longitudinal
// (ALT_EXP_STOCK_HDA_SYNC, the only LFA copy with openpilot longitudinal), else HYUNDAI_CANFD_HDA_PRESS_COPIES.
static uint8_t hyundai_canfd_hda_press_copies_max(void) {
  const bool long_lfa = safety_setup.hyundai_longitudinal && (safety.hyundai_hda_press_button == 0x80U);
  return long_lfa ? HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES : HYUNDAI_CANFD_HDA_PRESS_COPIES;
}

// The gap from the start of the last press to a new press: HYUNDAI_CANFD_HDA_SPEED_PRESS_GAP_US between two SET or RES presses
// with openpilot longitudinal, else HYUNDAI_CANFD_HDA_PRESS_GAP_US.
static uint32_t hyundai_canfd_hda_press_gap_us(const CANPacket_t *msg) {
  const bool speed_last = (safety.hyundai_hda_press_button == HYUNDAI_BTN_SET) || (safety.hyundai_hda_press_button == HYUNDAI_BTN_RESUME);
  const bool speed_new = (msg->data[2] == HYUNDAI_BTN_SET) || (msg->data[2] == HYUNDAI_BTN_RESUME);
  return (safety_setup.hyundai_longitudinal && speed_last && speed_new) ? HYUNDAI_CANFD_HDA_SPEED_PRESS_GAP_US :
                                                                          HYUNDAI_CANFD_HDA_PRESS_GAP_US;
}

// A press copy goes out only while the last driver frame was idle (the driver is not pressing), at most
// hyundai_canfd_hda_press_copies_max() copies of one button per press and a new press hyundai_canfd_hda_press_gap_us() after
// the start of the last one. An accepted copy lets the forwarding hook hold back driver frames (hyundai_canfd_fwd_hook).
static bool hyundai_canfd_stock_hda_press_copy(const CANPacket_t *msg) {
  bool ok = safety.hyundai_hda_driver_seen && !safety.hyundai_hda_driver_pressed;
  if (ok) {
    const bool new_press = (safety.hyundai_hda_press_copies == 0U) ||
                           (safety_get_ts_elapsed(safety_ts, safety.hyundai_hda_press_start_ts) >= hyundai_canfd_hda_press_gap_us(msg));
    if (new_press) {
      safety.hyundai_hda_press_copies = 0U;
      safety.hyundai_hda_press_start_ts = safety_ts;
      safety.hyundai_hda_press_button = msg->data[2];
    }
    ok = (safety.hyundai_hda_press_copies < hyundai_canfd_hda_press_copies_max()) &&
         (msg->data[2] == safety.hyundai_hda_press_button);
  }
  if (ok) {
    safety.hyundai_hda_press_copies++;
    safety.hyundai_hda_press_ts = safety_ts;
    safety.hyundai_hda_press_pending = true;
  }
  return ok;
}

// KOVA kova_hdasync_1201 (janpoo 12/01 20:53, plan A): with ALT_EXP_STOCK_HDA_SYNC and openpilot longitudinal our MAIN, LFA
// and SET presses reach the camera inside the driver's own CRUISE_BUTTONS frames. Before, our copies went out between the
// driver frames: of our 293 LFA presses (rlogs 11/30 to 12/01) 91% had copies closer than 15 ms and 73% a repeated or
// skipped counter (driver and host 0x1CF mixed towards the camera), and the camera followed none of them while it followed
// every evenly spaced driver LFA press (kova_camhdakeep_1201). Now a host frame towards the camera never goes out itself:
// panda keeps its button (safety_tx_kept) and puts it into the next idle driver frames it forwards to the camera
// (safety_fwd_replace), with the driver's counter and timing and the CRUISE_BUTTONS checksum redone. A driver frame with any
// button or other bit, or a checksum we do not know, goes out unchanged (the driver first) and ends our press. A host button
// older than HYUNDAI_CANFD_HDA_HOST_MAX_AGE_US (two driver frames and 5 ms) is not used. The press limits count the frames
// that reach the camera (at most hyundai_canfd_hda_press_copies_max() of one button per press, a new press
// hyundai_canfd_hda_press_gap_us() after the start of the last one), and the TX check runs again for each frame (SET and RES
// only while controls are allowed). The stock longitudinal automatic cruise keeps the copies of
// hyundai_canfd_stock_hda_press_copy.
#define HYUNDAI_CANFD_HDA_HOST_MAX_AGE_US 45000U

static bool hyundai_canfd_hda_replace_enabled(void) {
  return safety_setup.hyundai_canfd_angle_steering && safety_setup.hyundai_longitudinal && hyundai_canfd_stock_hda_sync_enabled();
}

// CRUISE_BUTTONS byte 0: CRC-8, polynomial 0x1D, over bytes 1 to 7, xor 0x97 (all 12,047 driver frames of the Ioniq 9 rlogs
// 000007b5 segments 0 and 2 and 00000798 segments 14 and 41, opendbc/car/hyundai/stock_hda_sync.py cruise_buttons_checksum)
static uint8_t hyundai_canfd_buttons_checksum(const CANPacket_t *msg) {
  uint32_t crc = 0U;
  for (int i = 1; i < 8; i++) {
    crc ^= (uint32_t)msg->data[i];
    for (int j = 0; j < 8; j++) {
      crc = ((crc & 0x80U) != 0U) ? (((crc << 1U) ^ 0x1DU) & 0xFFU) : ((crc << 1U) & 0xFFU);
    }
  }
  return (uint8_t)((crc ^ 0x97U) & 0xFFU);
}

// a host frame for the driver frames towards the camera: the idle driver frame alone, or with one press button the host may
// press (hyundai_canfd_stock_hda_button_press, hyundai_canfd_stock_hda_set_press)
static bool hyundai_canfd_hda_host_frame_ok(const CANPacket_t *msg) {
  const bool idle = hyundai_canfd_buttons_other_bits_idle(msg) && (msg->data[2] == 0U);
  return idle || hyundai_canfd_stock_hda_button_press(msg) || hyundai_canfd_stock_hda_set_press(msg);
}

// safety_tx_kept (CRUISE_BUTTONS part): keeps the button of an accepted host frame towards the camera, the newest one
// replacing an older one; the check runs again here
static bool hyundai_canfd_hda_tx_kept(const CANPacket_t *msg) {
  const bool hda = hyundai_canfd_hda_replace_enabled() && msg_matches(msg, 0x1CFU, 2U, 8U);
  if (hda && hyundai_canfd_hda_host_frame_ok(msg)) {
    safety.hyundai_hda_host_seen = true;
    safety.hyundai_hda_host_ts = safety_ts;
    safety.hyundai_hda_host_button = msg->data[2];
  }
  return hda;
}

static bool hyundai_canfd_tx_kept_hda_spas(const CANPacket_t *msg) {
  const bool spas = hyundai_canfd_spas_tx_kept(msg);
  const bool hda = hyundai_canfd_hda_tx_kept(msg);
  return spas || hda;
}

// one forwarded driver frame with our button counts against the press limits (like hyundai_canfd_stock_hda_press_copy, here
// per frame that reaches the camera)
static bool hyundai_canfd_hda_press_frame(const CANPacket_t *msg) {
  const bool new_press = (safety.hyundai_hda_press_copies == 0U) ||
                         (safety_get_ts_elapsed(safety_ts, safety.hyundai_hda_press_start_ts) >= hyundai_canfd_hda_press_gap_us(msg));
  if (new_press) {
    safety.hyundai_hda_press_copies = 0U;
    safety.hyundai_hda_press_start_ts = safety_ts;
    safety.hyundai_hda_press_button = msg->data[2];
  }
  const bool ok = (safety.hyundai_hda_press_copies < hyundai_canfd_hda_press_copies_max()) &&
                  (msg->data[2] == safety.hyundai_hda_press_button);
  if (ok) {
    safety.hyundai_hda_press_copies++;
  }
  return ok;
}

// safety_fwd_replace: a driver CRUISE_BUTTONS frame on its way to the camera (to_send, the copy of msg) gets the kept host
// button (see above)
static bool hyundai_canfd_hda_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced = false;
  if (hyundai_canfd_hda_replace_enabled() && msg_matches(msg, 0x1CFU, 0U, 8U)) {
    const bool driver_idle = hyundai_canfd_buttons_other_bits_idle(msg) && (msg->data[2] == 0U) &&
                             (msg->data[0] == hyundai_canfd_buttons_checksum(msg));
    const bool host_fresh = safety.hyundai_hda_host_seen &&
                            (safety_get_ts_elapsed(safety_ts, safety.hyundai_hda_host_ts) < HYUNDAI_CANFD_HDA_HOST_MAX_AGE_US);
    if (!driver_idle) {
      // the driver presses: his frame goes out unchanged and our press ends (a new one only after the press gap)
      if (safety.hyundai_hda_press_copies > 0U) {
        safety.hyundai_hda_press_copies = HYUNDAI_CANFD_HDA_LFA_PRESS_COPIES;
      }
    } else if (host_fresh && (safety.hyundai_hda_host_button != 0U)) {
      to_send->data[2] = safety.hyundai_hda_host_button;
      if (hyundai_canfd_hda_host_frame_ok(to_send) && hyundai_canfd_hda_press_frame(to_send)) {
        to_send->data[0] = hyundai_canfd_buttons_checksum(to_send);
        replaced = true;
      } else {
        to_send->data[2] = msg->data[2];
      }
    } else {
      // idle driver frame and no fresh host button: unchanged
    }
  }
  return replaced;
}

// KOVA kova_hdasync_1201 (plan 3, like carrot-wip 2c380c9b hyundaicanfd.py NEW_MSG_4B9): while the camera HDA is off
// (LFAHDA_CLUSTER 0x1E0 HDA_CntrlModSta 0, rlogs 7c0 and 7c4; 1 in 79c where the camera HDA was on) the host may send the two
// 0x4B9 frames carrot sends towards the camera, three of each 0.1 s apart every 5 s. Only those bytes, at most
// HYUNDAI_CANFD_4B9_WINDOW_CNT frames per HYUNDAI_CANFD_4B9_WINDOW_US, at least HYUNDAI_CANFD_4B9_GAP_US apart, with a camera
// frame newer than HYUNDAI_CANFD_CAM_HDA_MAX_AGE_US (the camera sends it at 20 Hz), and not within
// HYUNDAI_CANFD_4B9_CAR_QUIET_US of a car 0x4B9 (the car sends its own short bursts of 3 + 3 frames, forwarded unchanged).
#define HYUNDAI_CANFD_CAM_HDA_MAX_AGE_US 200000U
#define HYUNDAI_CANFD_4B9_GAP_US 50000U
#define HYUNDAI_CANFD_4B9_WINDOW_US 4500000U
#define HYUNDAI_CANFD_4B9_WINDOW_CNT 6U
#define HYUNDAI_CANFD_4B9_CAR_QUIET_US 1000000U

static bool hyundai_canfd_4b9_allowed(const CANPacket_t *msg) {
  static const uint8_t wake[8] = {0x00U, 0x00U, 0x80U, 0x8AU, 0x32U, 0x30U, 0x01U, 0x00U};
  bool is_wake = true;
  bool is_ff = true;
  for (int i = 0; i < 8; i++) {
    is_wake = is_wake && (msg->data[i] == wake[i]);
    is_ff = is_ff && (msg->data[i] == 0xFFU);
  }
  const bool cam_off = safety.hyundai_cam_hda_seen && (safety.hyundai_cam_hda_mode == 0U) &&
                       (safety_get_ts_elapsed(safety_ts, safety.hyundai_cam_hda_ts) < HYUNDAI_CANFD_CAM_HDA_MAX_AGE_US);
  const bool car_quiet = !safety.hyundai_4b9_car_seen ||
                         (safety_get_ts_elapsed(safety_ts, safety.hyundai_4b9_car_ts) >= HYUNDAI_CANFD_4B9_CAR_QUIET_US);
  const bool gap_ok = !safety.hyundai_4b9_host_seen ||
                      (safety_get_ts_elapsed(safety_ts, safety.hyundai_4b9_host_ts) >= HYUNDAI_CANFD_4B9_GAP_US);
  const bool new_window = !safety.hyundai_4b9_host_seen ||
                          (safety_get_ts_elapsed(safety_ts, safety.hyundai_4b9_window_ts) >= HYUNDAI_CANFD_4B9_WINDOW_US);
  const uint8_t cnt = new_window ? 0U : safety.hyundai_4b9_window_cnt;
  const bool allowed = hyundai_canfd_hda_replace_enabled() && (is_wake || is_ff) && cam_off && car_quiet && gap_ok &&
                       (cnt < HYUNDAI_CANFD_4B9_WINDOW_CNT);
  if (allowed) {
    if (new_window) {
      safety.hyundai_4b9_window_ts = safety_ts;
    }
    safety.hyundai_4b9_window_cnt = (uint8_t)(cnt + 1U);
    safety.hyundai_4b9_host_seen = true;
    safety.hyundai_4b9_host_ts = safety_ts;
  }
  return allowed;
}

// ALT_EXP_STOCK_HDA_ROAD: 0x4A3 towards the camera. Only the angle steering longitudinal TX list has 0x4A3 (bus 2 only).
static bool hyundai_canfd_stock_hda_road_enabled(void) {
  return (((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_HDA_ROAD) != 0U;
}

// ALT_EXP_STOCK_HANDS_OFF_CLEAR: LFA 0x12A towards the car (bus 0 only), angle steering TX lists only.
static bool hyundai_canfd_stock_hands_off_clear_enabled(void) {
  return (((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_HANDS_OFF_CLEAR) != 0U;
}

// The host 0x4A3 copy has the highway road class (byte 0 bits 0-2 = 1) or is the no road info frame (all bits set).
// panda cannot compare the other bits with the stock frame: the mode RX hook only sees RX checked messages, and 0x4A3
// (5 Hz, from the car) cannot be one (RX checks are 10 Hz or more and their loss stops controls). The host copies them.
static bool hyundai_canfd_nav_road_copy(const CANPacket_t *msg) {
  bool no_road_info = true;
  for (uint8_t i = 0U; i < 8U; i++) {
    no_road_info = no_road_info && (msg->data[i] == 0xFFU);
  }
  return ((msg->data[0] & 0x7U) == 1U) || no_road_info;
}

// The host LFA 0x12A copy may differ from its stock camera frame only in CHECKSUM (bytes 0-1, checked on its own),
// LKA_HndsoffSnd (byte 4 bits 2-3), only cleared to 0, and LKA_SysWrn (byte 7 bits 4-7), only cleared to 0 from a
// hands-off warning (4-6). The COUNTER, the steering torque request, lane, FCA and ELK signals stay stock.
// ref selects the stock frame: 0 the newest.
static bool hyundai_canfd_lfa_copy_of(const CANPacket_t *msg, uint8_t ref) {
  uint8_t diff = 0U;
  for (uint8_t i = 2U; i < 16U; i++) {
    uint8_t mask = 0xFFU;
    if (i == 4U) {
      mask = 0xF3U;
    }
    if (i == 7U) {
      mask = 0x0FU;
    }
    diff |= (uint8_t)((msg->data[i] ^ safety.hyundai_lfa_stock[ref][i]) & mask);
  }
  const uint8_t sound = (msg->data[4] >> 2U) & 0x3U;
  const uint8_t stock_sound = (safety.hyundai_lfa_stock[ref][4] >> 2U) & 0x3U;
  const uint8_t warning = msg->data[7] >> 4U;
  const uint8_t stock_warning = safety.hyundai_lfa_stock[ref][7] >> 4U;
  const bool sound_ok = (sound == stock_sound) || (sound == 0U);
  const bool warning_ok = (warning == stock_warning) || ((warning == 0U) && (stock_warning >= 4U) && (stock_warning <= 6U));
  return (safety.hyundai_lfa_stock_count > ref) && (diff == 0U) && sound_ok && warning_ok;
}

// The host is alive while its copy matches one of the newest HYUNDAI_CANFD_LFA_MAX_HELD stock frames, also when no frame
// is held. Before only the newest frame counted when none was held: once the held frames were dropped, the next copies
// came after the next stock frame and were all rejected until one came early by chance, and the stock hands-off warning
// went to the car meanwhile (rlog 000007c0 segment 4, 2026-12-01: 99.8% of the copies rejected for a minute, the
// hands-off sound for 11.1 s). An alive copy only lets the next stock frames wait for their copies, it is not sent.
static bool hyundai_canfd_lfa_host_alive(const CANPacket_t *msg) {
  bool alive = false;
  for (uint8_t ref = 0U; ref < HYUNDAI_CANFD_LFA_MAX_HELD; ref++) {
    if (hyundai_canfd_lfa_copy_of(msg, ref)) {
      alive = true;
    }
  }
  return alive;
}

// The host copy goes out only for the oldest held-back frame (the held frames are always the newest ones, so copies go
// out in the stock order).
static bool hyundai_canfd_lfa_hands_off_copy(const CANPacket_t *msg) {
  const uint8_t held = safety.hyundai_lfa_stock_held;
  return (held > 0U) && hyundai_canfd_lfa_copy_of(msg, (uint8_t)(held - 1U));
}

static bool hyundai_canfd_pedal_resume_enabled(void) {
  return safety_setup.hyundai_longitudinal &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_PEDAL_RESUME) != 0U);
}

// ALT_EXP_PEDAL_RESUME (automatic cruise) on angle steering with openpilot longitudinal: the MAIN start. On the Ioniq 9
// the stock cruise engages with the driver MAIN press alone (rlog 7a4, 2026-11-29); with openpilot longitudinal the
// same press starts openpilot cruise (janpoo 11/29 19:50). The driver MAIN press toggles the openpilot MAIN whatever the
// camera MAIN shows (opendbc carstate driver_main_off since f493d05a, like carrot and sunnypilot; the camera is kept in
// HDA, so its MAIN no longer tells the openpilot MAIN). Panda keeps the same toggle from the driver's own frames on the
// car bus, starting on like the host; host copies go to the camera bus and are never seen here.
// A press while openpilot is engaged (heartbeat) is always a MAIN off. A press that turns the MAIN off exits controls at
// once (the driver MAIN off always wins). A press that turns it on while openpilot is not engaged allows controls at
// its release like SET, with the brake released, cruise available and no other cruise or LFA button in the press.
// If the two toggles ever differ, the next press while engaged lines them up again; a disagreeing press allows
// nothing the host does not ask for (heartbeat check), or the host start gets no authority and waits.
// (angle steering is only set up with camera SCC and the standard buttons, see hyundai_canfd_init; the same cars as the
// host driver_main_off_supported)
static bool hyundai_canfd_main_cruise_enabled(void) {
  return hyundai_canfd_pedal_resume_enabled() && safety_setup.hyundai_canfd_angle_steering;
}

// The openpilot MAIN turned off by the driver (the MAIN start toggle above). KOVA 11/30 (janpoo 14:13: the driver turned
// it off, so it does not come on again by itself): while it is off neither a pedal moment nor the SET or RES release
// allows controls, like the host (carstate driver_main_off makes cruiseState.available false, so the host never engages
// then; before, panda allowed controls on those moments and only the heartbeat check took them back). Only the driver MAIN
// press that turns it on again allows (at its release), then pedal resume and SET/RES work as before. Always-on lateral
// keeps its own driver engagement (lateral_engaged, see lateral_controls_allowed): the steering stays while the MAIN is
// off, and the LFA button still turns it on there.
static bool hyundai_canfd_driver_main_off(void) {
  return hyundai_canfd_main_cruise_enabled() && safety.hyundai_driver_main_off;
}

// KOVA kova_safety_1203: a driver moment that allows controls without the host asking (pedal resume, the MAIN start
// release) also starts the heartbeat check count again, so the host gets the same 3 checks from that moment as from its
// own engagement. The threshold (3) and the 1 Hz check stay: if the host does not engage, controls still end after
// 3 checks without the engaged heartbeat (2 to 3 s after the last driver moment).
// kova_miciapply_1203: enter_controls() does both (opendbc #4102: every engagement starts the count again).
static void hyundai_canfd_driver_allows(void) {
  enter_controls();
}

// ALT_EXP_PEDAL_RESUME: the driver's own pedal input seen here on the car bus, a brake release or
// an accelerator press, hold or release, re-allows controls while cruise is available and the driver did not turn the
// openpilot MAIN off (hyundai_canfd_driver_main_off). The host decides whether to engage.
// KOVA kova_safety_1203 (janpoo 12/03 09:27, cruise fault plan A): each such allow also starts the heartbeat check count
// again (heartbeat_engaged_mismatches 0, see hyundai_canfd_driver_allows). Before, the count kept running while the
// held accelerator allowed controls again and again without the host engaged (rlog 000007cf segment 78: 5.3 s held), so
// the first 1 Hz check after the release, less than 0.07 s after the host engaged and before its first engaged heartbeat
// (0.1 s), ended controls: the SCC_CONTROL frames were refused for 0.5 s and the car turned cruise off (TCS ACCEnable 3).
static void hyundai_canfd_pedal_resume(bool pedal_edge) {
  if (pedal_edge && safety.acc_main_on && !safety.hyundai_pedal_resume_blocked && !safety.brake_pressed &&
      !hyundai_canfd_driver_main_off()) {
    hyundai_canfd_driver_allows();
  }
}

static void hyundai_canfd_main_cruise(const bool main_button, const uint8_t cruise_button, const bool lfa_button) {
  if (main_button && !safety.hyundai_main_button_prev) {
    safety.hyundai_driver_main_off = safety.heartbeat_engaged || !safety.hyundai_driver_main_off;
    if (safety.hyundai_driver_main_off) {
      exit_controls();
    }
    safety.hyundai_main_on_press = !safety.hyundai_driver_main_off;
  }
  if ((cruise_button != 0U) || lfa_button) {
    safety.hyundai_main_on_press = false;
  }
  if (!main_button && safety.hyundai_main_button_prev) {
    if (safety.hyundai_main_on_press && safety.acc_main_on && !safety.brake_pressed) {
      hyundai_canfd_driver_allows();
    }
    safety.hyundai_main_on_press = false;
  }
  safety.hyundai_main_button_prev = main_button;
}

// CCNC_0x161 bits a copy may change without control authority, per byte: CHECKSUM (bytes 0-1, checked on its own),
// SETSPEED_HUD (byte 22 bits 5-7), DISTANCE_CAR (byte 23 bits 5-7), DISTANCE gap bars (byte 24 bits 4-7), SETSPEED_SPEED
// (byte 25), SETSPEED (byte 26 bits 0-3), NAV_ICON (byte 27 bits 4-7), LFA_ICON (byte 28 bits 0-3); with ALT_EXP_STOCK_HDA_SYNC
// also DISTANCE_LEAD (byte 23 bits 0-4), DISTANCE_SPACING (byte 24 bits 0-3) and HDA_ICON (byte 26 bits 4-7), see below
static uint8_t hyundai_canfd_ccnc_display_bits(uint8_t i) {
  static const uint8_t HYUNDAI_CANFD_CCNC_DISPLAY_BITS[32] = {
    0xFFU, 0xFFU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
    0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0xE0U, 0xE0U, 0xF0U, 0xFFU, 0x0FU, 0xF0U, 0x0FU, 0x00U, 0x00U, 0x00U,
  };
  const bool hide_hda = hyundai_canfd_stock_hda_sync_enabled();
  uint8_t free_bits = HYUNDAI_CANFD_CCNC_DISPLAY_BITS[i];
  if (hide_hda && (i == 23U)) {
    free_bits |= 0x1FU;
  }
  if (hide_hda && (i == 24U)) {
    free_bits |= 0x0FU;
  }
  if (hide_hda && (i == 26U)) {
    free_bits |= 0xF0U;
  }
  return free_bits;
}

// KOVA kova_advmsg_1203 (janpoo 12/03 10:31 'the cruise, lane change and other longitudinal prompts all go while openpilot
// longitudinal is on', 'the warnings', 10:52 plan A): with openpilot longitudinal (HyundaiSafetyFlags.LONG, chosen at the
// start) on the angle steering harness the stock camera's own cruise, lane change assist and HDA/LFA off texts never reach
// the cluster, with or without control and a host copy: panda forwards every camera CCNC_0x161 with a listed value of its
// text fields ALERTS_2 to ALERTS_5 written as 0 (hyundai_canfd_ccnc_texts_clear) and every camera ADRV_0x1ea with byte 25
// bits 5-7 as 0 (bits 6-7 the lane change assist OK prompt, kova_safety_1203; bit 5 with ALERTS_3 19 conditions not met,
// kova_advmsg3_1203; hyundai_canfd_adrv_fwd_replace). Only 0 is written, only over a listed value (DBC VAL_ 353):
//   ALERTS_2: 3 LFA deactivated, 4 HDA deactivated, 6 press OK to enable lane change assist
//   ALERTS_3: 1 and 3 adjusting to the posted speed limit, 2 and 4 set speed changed, 7 to 10 distance 1 to 4, 19 conditions
//             not met, 20 to 25, 27 and 28 lane change assist not available (lanes not detected, curve too sharp, lane too
//             narrow, road type, hazard lights on, speed too low, lane type) or canceled by a steering input
//   ALERTS_4: 1 and 2 take the foot off the accelerator or the brake pedal, 16 set speed changed, 19 to 21 and 29 to 31 the
//             stock cruise's vehicle speed reduced or limited (merging lanes ahead, construction zone, sensor detection range
//             limited, temporarily for safety; kova_advmsg2_1203, janpoo 12/03 12:37 '2. A', not seen in these rlogs)
//   ALERTS_5: 3 smart cruise deactivated, 4 smart cruise conditions not met, 5 use the switch or the pedal to accelerate,
//             KOVA kova_trailerwarnfix_1211 (janpoo 12/11 14:29 '1. A', '3. A'): 6 driver assistance limited, trailer attached
//             (IONIQ 9 rlog 00000808 segments 16 to 27 with a trailer: 8 times, 10 s when it was attached and 4 s about 2 s
//             after the cruise came on, SOUNDS_1 to SOUNDS_4 0 in all of them; like carrot _suppress_trailer_mode_warning)
//             KOVA kova_trailerwarnfix_1211: 트레일러 연결 '주행보조 제한' 글(6)도 콤마 종방향일 때 지움.
// Every other value (the ALERTS_1 collision and emergency warnings, take control, hands on, faults; ALERTS_3 17 and 18 and
// ALERTS_5 2, 11 and 12 stay by decision, janpoo 12/03 12:37 '3. A'), the sounds, every other
// bit and frame, the counter and the number of frames stay stock; the checksum is redone. The host copy clears the same list
// (opendbc/car/hyundai/hyundaicanfd.py CCNC_ADAS_TEXTS, test_hyundai_canfd.py checks both are equal). rlogs 000007cf, 000007cb
// and 000007c8: ALERTS_2 6 37 times (ADRV_0x1ea byte 25 0xC0 in exactly those frames), ALERTS_3 8, 9 and 10 33 times, 19 4
// times (about 0.1 s after the turn signal came on; ADRV_0x1ea byte 25 bit 5 on and off with it all 4 times and at no other
// time), ALERTS_5 3 twice, none of them with a sound. Without openpilot
// longitudinal nothing here changes (as in 0980ac4e). Only called on the angle steering harness (hyundai_canfd_ccnc_display_only,
// hyundai_canfd_ccnc_fwd_replace and hyundai_canfd_adrv_fwd_replace check hyundai_canfd_angle_steering first).
static bool hyundai_canfd_adas_texts_clear_enabled(void) {
  return safety_setup.hyundai_longitudinal;
}

#define HYUNDAI_CANFD_CCNC_TEXT_FIELDS 4U

// CCNC_0x161 ALERTS_2 (134|5), ALERTS_3 (139|5), ALERTS_4 (144|8) and ALERTS_5 (152|5): the start bit and the value mask
static uint8_t hyundai_canfd_ccnc_text_start(uint8_t field) {
  static const uint8_t HYUNDAI_CANFD_CCNC_TEXT_START[HYUNDAI_CANFD_CCNC_TEXT_FIELDS] = {134U, 139U, 144U, 152U};
  return HYUNDAI_CANFD_CCNC_TEXT_START[field];
}

static uint32_t hyundai_canfd_ccnc_text_mask(uint8_t field) {
  static const uint32_t HYUNDAI_CANFD_CCNC_TEXT_MASK[HYUNDAI_CANFD_CCNC_TEXT_FIELDS] = {0x1FU, 0x1FU, 0xFFU, 0x1FU};
  return HYUNDAI_CANFD_CCNC_TEXT_MASK[field];
}

// the listed values of each text field (see above), bit v for the value v; every listed value is below 32
static bool hyundai_canfd_ccnc_text_listed(uint8_t field, uint8_t value) {
  static const uint32_t HYUNDAI_CANFD_CCNC_TEXT_LISTED[HYUNDAI_CANFD_CCNC_TEXT_FIELDS] = {
    0x00000058U,  // ALERTS_2: 3, 4, 6
    0x1BF8079EU,  // ALERTS_3: 1, 2, 3, 4, 7, 8, 9, 10, 19, 20, 21, 22, 23, 24, 25, 27, 28
    0xE0390006U,  // ALERTS_4: 1, 2, 16, 19, 20, 21, 29, 30, 31
    0x00000078U,  // ALERTS_5: 3, 4, 5, 6 (KOVA kova_trailerwarnfix_1211: + 6 trailer attached)
  };
  return (value < 32U) && (((HYUNDAI_CANFD_CCNC_TEXT_LISTED[field] >> value) & 1U) != 0U);
}

// the byte a text field starts in; it ends in that byte or the next one
static uint8_t hyundai_canfd_ccnc_text_byte(uint8_t field) {
  return (uint8_t)(hyundai_canfd_ccnc_text_start(field) / 8U);
}

// the bits of a text field over its first byte (bits 0-7) and the next one (bits 8-15)
static uint32_t hyundai_canfd_ccnc_text_bits(uint8_t field) {
  return hyundai_canfd_ccnc_text_mask(field) << (hyundai_canfd_ccnc_text_start(field) % 8U);
}

// the value of a text field from its first byte and the next one
static uint8_t hyundai_canfd_ccnc_text_value(uint8_t field, uint8_t first, uint8_t next) {
  const uint32_t window = (uint32_t)first | ((uint32_t)next << 8U);
  return (uint8_t)((window & hyundai_canfd_ccnc_text_bits(field)) >> (hyundai_canfd_ccnc_text_start(field) % 8U));
}

// the text field bits in byte i (hyundai_canfd_ccnc_display_only checks those fields one by one)
static uint8_t hyundai_canfd_ccnc_text_byte_bits(uint8_t i) {
  uint8_t bits = 0U;
  for (uint8_t field = 0U; field < HYUNDAI_CANFD_CCNC_TEXT_FIELDS; field++) {
    const uint8_t byte = hyundai_canfd_ccnc_text_byte(field);
    if (i == byte) {
      bits |= (uint8_t)(hyundai_canfd_ccnc_text_bits(field) & 0xFFU);
    }
    if (i == (byte + 1U)) {
      bits |= (uint8_t)((hyundai_canfd_ccnc_text_bits(field) >> 8U) & 0xFFU);
    }
  }
  return bits;
}

// a listed text in the frame panda forwards goes 0 (only that field's bits); true if one did
static bool hyundai_canfd_ccnc_texts_clear(CANPacket_t *out) {
  bool cleared = false;
  for (uint8_t field = 0U; field < HYUNDAI_CANFD_CCNC_TEXT_FIELDS; field++) {
    const uint8_t byte = hyundai_canfd_ccnc_text_byte(field);
    const uint8_t value = hyundai_canfd_ccnc_text_value(field, out->data[byte], out->data[byte + 1U]);
    if (hyundai_canfd_ccnc_text_listed(field, value)) {
      const uint32_t bits = hyundai_canfd_ccnc_text_bits(field);
      out->data[byte] = (uint8_t)(out->data[byte] & (uint8_t)(~(bits & 0xFFU)));
      out->data[byte + 1U] = (uint8_t)(out->data[byte + 1U] & (uint8_t)(~((bits >> 8U) & 0xFFU)));
      cleared = true;
    }
  }
  return cleared;
}

// with openpilot longitudinal a text field of the copy is the stock one, or 0 where panda clears the stock value anyway (the
// host clears the same list, see above)
static bool hyundai_canfd_ccnc_copy_texts_ok(const CANPacket_t *msg) {
  bool texts_ok = true;
  for (uint8_t field = 0U; field < HYUNDAI_CANFD_CCNC_TEXT_FIELDS; field++) {
    const uint8_t byte = hyundai_canfd_ccnc_text_byte(field);
    const uint8_t copy = hyundai_canfd_ccnc_text_value(field, msg->data[byte], msg->data[byte + 1U]);
    const uint8_t stock = hyundai_canfd_ccnc_text_value(field, safety.hyundai_ccnc_stock[byte], safety.hyundai_ccnc_stock[byte + 1U]);
    const bool stock_cleared = hyundai_canfd_ccnc_text_listed(field, stock);
    if ((copy != stock) && !((copy == 0U) && stock_cleared)) {
      texts_ok = false;
    }
  }
  return texts_ok;
}

// Without control authority the host may still show the openpilot cruise as ready on the cluster: the copy must be
// the held stock camera frame with only the display bits below changed, and those icons only hidden or gray (0 or 1),
// so warnings, sounds and every other camera signal stay stock and nothing looks engaged.
// With ALT_EXP_STOCK_HDA_SYNC the copy may also hide (only clear to 0) HDA_ICON (byte 26 bits 4-7) and the lead,
// DISTANCE_LEAD (byte 23 bits 0-4) and DISTANCE_SPACING (byte 24 bits 0-3): the host keeps the camera in HDA while
// openpilot runs (janpoo 11/29 23:33), so without control authority the camera's own HDA icon and lead are hidden.
// HDA_ICON may also be gray (1) there (janpoo 11/30 05:58: with the openpilot MAIN ready the HDA icon stays gray),
// the same display-only gray as the cruise and LFA icons; green or other values still need control authority.
// KOVA kova_advmsg_1203: with openpilot longitudinal the listed stock texts may also come as 0 (hyundai_canfd_ccnc_copy_texts_ok).
static bool hyundai_canfd_ccnc_display_only(const CANPacket_t *msg) {
  const bool texts_clear = hyundai_canfd_adas_texts_clear_enabled();
  uint8_t diff = 0U;
  for (uint8_t i = 0U; i < 32U; i++) {
    uint8_t free_bits = hyundai_canfd_ccnc_display_bits(i);
    if (texts_clear) {
      free_bits |= hyundai_canfd_ccnc_text_byte_bits(i);
    }
    diff |= (uint8_t)((msg->data[i] ^ safety.hyundai_ccnc_stock[i]) & (uint8_t)(~free_bits));
  }
  bool texts_ok = true;
  if (texts_clear) {
    texts_ok = hyundai_canfd_ccnc_copy_texts_ok(msg);
  }
  // the hidden bits are either stock or 0
  const bool lead_ok = ((msg->data[23] & 0x1FU) == 0U) || ((msg->data[23] & 0x1FU) == (safety.hyundai_ccnc_stock[23] & 0x1FU));
  const bool spacing_ok = ((msg->data[24] & 0x0FU) == 0U) || ((msg->data[24] & 0x0FU) == (safety.hyundai_ccnc_stock[24] & 0x0FU));
  // KOVA 11/30: the HDA icon may also be gray (1), like the other ready icons, so the ready cluster keeps a steady gray HDA
  const bool hda_ok = ((msg->data[26] & 0xF0U) == 0U) || ((msg->data[26] & 0xF0U) == 0x10U) ||
                      ((msg->data[26] & 0xF0U) == (safety.hyundai_ccnc_stock[26] & 0xF0U));
  const uint8_t setspeed_hud = (msg->data[22] >> 5U) & 0x7U;
  const uint8_t distance_car = (msg->data[23] >> 5U) & 0x7U;
  const uint8_t setspeed = msg->data[26] & 0xFU;
  const uint8_t nav_icon = (msg->data[27] >> 4U) & 0xFU;
  const uint8_t lfa_icon = msg->data[28] & 0xFU;
  const bool gray_icons = (setspeed_hud <= 1U) && (distance_car <= 1U) && (setspeed <= 1U) && (nav_icon <= 1U) &&
                          (lfa_icon <= 1U);
  return safety.hyundai_ccnc_stock_valid && (diff == 0U) && texts_ok && gray_icons && lead_ok && spacing_ok && hda_ok;
}

// KOVA kova_txfix_1202 (janpoo 12/02 05:16, plan C, like carrot safety_hyundai_canfd_cluster.h): the host CCNC_0x161 copy
// never goes out itself. panda keeps the newest valid one (safety_tx_kept) and puts its cluster bits into every stock camera
// frame it forwards to the cluster while the copy is less than HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US old (safety_fwd_replace),
// with the stock counter and the checksum redone. Before, panda held back a stock frame for its one copy: a copy that came
// later than the next stock frame or not at all let the stock frame (no cruise, LFA or HDA icon) through for 50 ms and the
// next copy was refused (rlog 000007c8: 222 stock frames without a copy, 228 copies refused, LFA icon changes on the cluster
// 495 against 24 in our copies, kova_txstall_1202). Better than carrot, which copies the bytes: only the cluster fields the
// host draws (HYUNDAI_CANFD_CCNC_HOST_BITS, hyundaicanfd.py create_ccnc_hands_on_cleared) come from the copy, every other bit
// (other warnings and sounds, the camera's lane and lead drawing) from the stock frame forwarded now, and without control
// authority only the display bits, rechecked against this stock frame (hyundai_canfd_ccnc_display_only); otherwise stock.
// CCNC_0x161 cluster fields the host draws, per byte: LKA_ICON (byte 3 bits 6-7 and byte 4 bit 0, kova_lanemode2_1202),
// LCA_LEFT_ARROW and LCA_RIGHT_ARROW (byte 7 bits 1-3 and 4-6, kova_lcdisplay_1205), LANELINE_LEFT (byte 10 bits 0-3),
// LANELINE_RIGHT (byte 11 bits 2-5), LANELINE_CURVATURE (byte 12 bits 4-7 size and byte 13 bit 0 direction, kova_hdaset_1202),
// LANE_LEFT and LANE_RIGHT (byte 15 bits 0-2 and 3-5, the target lane, kova_lcdisplay_1205),
// ALERTS_2 (byte 16 bits 6-7, byte 17 bits 0-2), SOUNDS_2 (byte 20 bits 4-7), SETSPEED_HUD (byte 22 bits 5-7), DISTANCE_LEAD and
// DISTANCE_CAR (byte 23), DISTANCE_SPACING and DISTANCE (byte 24), SETSPEED_SPEED (byte 25), SETSPEED and HDA_ICON (byte 26),
// NAV_ICON (byte 27 bits 4-7), LFA_ICON and LCA_LEFT_ICON (byte 28), LCA_RIGHT_ICON (byte 29 bits 0-3)
// KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B'): the lane change arrows and the target lane are host bits like the LKA
// icon (only with lateral control, not display bits: a copy without control that changes them is refused); the IONIQ 9 stock
// camera sent 0 in them in every rlog while openpilot steered (kova_ccnchud2_1205), and a copy keeps the stock value there
// unless kovapilot draws it (hyundaicanfd.py ccnc_lane_change_display)
static uint8_t hyundai_canfd_ccnc_host_bits(uint8_t i) {
  static const uint8_t HYUNDAI_CANFD_CCNC_HOST_BITS[32] = {
    0x00U, 0x00U, 0x00U, 0xC0U, 0x01U, 0x00U, 0x00U, 0x7EU, 0x00U, 0x00U, 0x0FU, 0x3CU, 0xF0U, 0x01U, 0x00U, 0x3FU,
    0xC0U, 0x07U, 0x00U, 0x00U, 0xF0U, 0x00U, 0xE0U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xF0U, 0xFFU, 0x0FU, 0x00U, 0x00U,
  };
  return HYUNDAI_CANFD_CCNC_HOST_BITS[i];
}

// a host CCNC_0x161 copy panda may keep: with lateral control or display only, valid checksum
static bool hyundai_canfd_ccnc_host_valid(const CANPacket_t *msg) {
  return (lateral_controls_allowed() || hyundai_canfd_ccnc_display_only(msg)) &&
         (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
}

// safety_tx_kept (CCNC part): keeps an accepted host copy (the check runs again here)
static bool hyundai_canfd_ccnc_tx_kept(const CANPacket_t *msg) {
  const bool ccnc = safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x161U, 0U, 32U);
  if (ccnc && hyundai_canfd_ccnc_host_valid(msg)) {
    for (uint8_t i = 0U; i < 32U; i++) {
      safety.hyundai_ccnc_host[i] = msg->data[i];
    }
    safety.hyundai_ccnc_host_seen = true;
    safety.hyundai_ccnc_host_ts = safety_ts;
  }
  return ccnc;
}

// KOVA kova_stocklfachime_1209 (janpoo 12/09 00:39, 01:26 'A'): CCNC_0x161 SOUNDS_4 (172|3, byte 21 bits 4-6) and its DOUBLE
// CHIME value (DBC VAL_ 353 SOUNDS_4 2)
// KOVA kova_stocklfachime_1209: 카메라 '두 번 울림' 칸(바이트 21 비트 4-6)과 그 값 2.
#define HYUNDAI_CANFD_CCNC_SOUNDS_4_MASK 0x70U
#define HYUNDAI_CANFD_CCNC_DOUBLE_CHIME 2U

// KOVA kova_stocklfachime_1209: no text in the frame the cluster gets: ALERTS_1 (128|6) and ALERTS_2 (134|5) in byte 16, ALERTS_2
// and ALERTS_3 (139|5) in byte 17, ALERTS_4 (144|8) in byte 18, ALERTS_5 (152|5) in byte 19 bits 0-4 (bits 5-7 are MUTE)
// KOVA kova_stocklfachime_1209: 계기판으로 갈 장에 글 칸 다섯이 모두 0.
static bool hyundai_canfd_ccnc_alerts_hidden(const CANPacket_t *out) {
  return (out->data[16] == 0U) && (out->data[17] == 0U) && (out->data[18] == 0U) && ((out->data[19] & 0x1FU) == 0U);
}

// KOVA kova_stocklfachime_1209: the camera frame chimes twice, the kept host copy took that chime down to 0 and the cluster gets
// no text. Only this 2 to 0: a copy with any other value, or a camera frame without the double chime, keeps the camera value
// (the host can never make a sound or change another one).
// KOVA kova_stocklfachime_1209: 카메라 2 ∧ 사본 0 ∧ 글 없음일 때만(사본이 소리를 만들거나 다른 값을 못 바꿈).
static bool hyundai_canfd_ccnc_double_chime_cleared(const CANPacket_t *msg, const CANPacket_t *out) {
  const uint8_t camera_sound = (uint8_t)((msg->data[21] & HYUNDAI_CANFD_CCNC_SOUNDS_4_MASK) >> 4U);
  const uint8_t host_sound = (uint8_t)((safety.hyundai_ccnc_host[21] & HYUNDAI_CANFD_CCNC_SOUNDS_4_MASK) >> 4U);
  return (camera_sound == HYUNDAI_CANFD_CCNC_DOUBLE_CHIME) && (host_sound == 0U) && hyundai_canfd_ccnc_alerts_hidden(out);
}

// KOVA kova_hands26_1214 (janpoo 12/14 09:23:06 'A'): CCNC_0x161 ALERTS_3 (139|5, byte 17 bits 3-7, text field 1 above) and its
// KEEP_HANDS_ON_STEERING_WHEEL value (DBC VAL_ 353 ALERTS_3 26)
// KOVA kova_hands26_1214: 카메라 글 칸 ALERTS_3(바이트 17 비트 3-7)과 그 '핸들을 잡으세요' 값 26.
#define HYUNDAI_CANFD_CCNC_ALERTS_3 1U
#define HYUNDAI_CANFD_CCNC_KEEP_HANDS_ON 26U

// KOVA kova_hands26_1214: ALERTS_3 26 in the frame panda forwards goes 0 (only that field's bits, all in byte 17); every other
// ALERTS_3 value and every other bit stays. True if it did.
// KOVA kova_hands26_1214: 차로 갈 장의 ALERTS_3 가 26 일 때만 그 칸 0(다른 값·다른 비트 그대로).
static bool hyundai_canfd_ccnc_keep_hands_on_clear(CANPacket_t *out) {
  const uint8_t byte = hyundai_canfd_ccnc_text_byte(HYUNDAI_CANFD_CCNC_ALERTS_3);
  const uint8_t value = hyundai_canfd_ccnc_text_value(HYUNDAI_CANFD_CCNC_ALERTS_3, out->data[byte], out->data[byte + 1U]);
  const bool cleared = (value == HYUNDAI_CANFD_CCNC_KEEP_HANDS_ON);
  if (cleared) {
    const uint32_t bits = hyundai_canfd_ccnc_text_bits(HYUNDAI_CANFD_CCNC_ALERTS_3);
    out->data[byte] = (uint8_t)(out->data[byte] & (uint8_t)(~(bits & 0xFFU)));
  }
  return cleared;
}

// safety_fwd_replace (CCNC part): the stock camera frame on its way to the cluster gets the kept host bits (see above)
// KOVA kova_advmsg_1203: and with openpilot longitudinal never a listed stock text (hyundai_canfd_ccnc_texts_clear), also
// without control or a host copy; the counter stays stock, the checksum is redone
static bool hyundai_canfd_ccnc_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced = false;
  const bool host_fresh = safety.hyundai_ccnc_host_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.hyundai_ccnc_host_ts) < HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US);
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x161U, 2U, 32U)) {
    CANPacket_t out = *to_send;
    bool host_applied = false;  // KOVA kova_lfagreen3_1208
    if (host_fresh) {
      const bool control = lateral_controls_allowed();
      for (uint8_t i = 2U; i < 32U; i++) {
        const uint8_t host_bits = control ? hyundai_canfd_ccnc_host_bits(i) : hyundai_canfd_ccnc_display_bits(i);
        out.data[i] = (uint8_t)((msg->data[i] & (uint8_t)(~host_bits)) | (safety.hyundai_ccnc_host[i] & host_bits));
      }
      if (control || hyundai_canfd_ccnc_display_only(&out)) {
        replaced = true;
        host_applied = control;
      } else {
        out = *to_send;
      }
    }
    if (hyundai_canfd_adas_texts_clear_enabled()) {
      const bool cleared = hyundai_canfd_ccnc_texts_clear(&out);
      replaced = replaced || cleared;
    }
    // KOVA kova_hands26_1214 (janpoo 12/14 09:23:06 'A'): with ALT_EXP_STOCK_LFA_GREEN (like the double chime below) and while
    // openpilot steers by the green LFA_ICON condition (host_applied: lateral control and a fresh kept host copy, and the LFA_ICON
    // in this frame green: with host_applied byte 28 is the copy's, HYUNDAI_CANFD_CCNC_HOST_BITS, and the LFA_ICON rule below keeps
    // it, so it reads the same here; the host draws it green only while openpilot steers, as for the LFAHDA_CLUSTER hands-off
    // popup) the camera's ALERTS_3 26 'keep hands on steering wheel' goes 0, with or without openpilot longitudinal (rlog
    // 00000819 seg66 08:30:40.45: 80 frames, 3.96 s, with the double chime, at a lane change start while openpilot steered).
    // With no text left the double chime check below then works as before; without the flag, host_applied or a green copy
    // every frame is as before.
    // KOVA kova_hands26_1214: 초록 비트 켬 + 코바 조향 중(조향 허락 + 새 사본 + 사본 LFA 초록)이면 카메라 ALERTS_3 26('핸들을 잡으세요')만 0, 아니면 그대로.
    if (hyundai_canfd_stock_lfa_green_enabled() && host_applied && ((out.data[28] & 0xFU) == HYUNDAI_CANFD_LFA_ICON_GREEN)) {
      const bool cleared = hyundai_canfd_ccnc_keep_hands_on_clear(&out);
      replaced = replaced || cleared;
    }
    // KOVA kova_lfagreen3_1208: with ALT_EXP_STOCK_LFA_GREEN the LFA_ICON (byte 28 bits 0-3) is green only from the kept host
    // copy with lateral control (hyundai_canfd_lfa_icon_shown); a camera green otherwise goes gray.
    // KOVA kova_lfagreen3_1208: 비트 켬이면 LFA_ICON 초록은 조향 허락 + 호스트 사본일 때만, 카메라 초록은 회색으로.
    if (hyundai_canfd_stock_lfa_green_enabled()) {
      const uint8_t lfa_icon = out.data[28] & 0xFU;
      const uint8_t shown = host_applied ? lfa_icon : hyundai_canfd_lfa_icon_shown(lfa_icon, false);
      if (shown != lfa_icon) {
        out.data[28] = (uint8_t)((out.data[28] & 0xF0U) | shown);
        replaced = true;
      }
    }
    // KOVA kova_stocklfachime_1209 (janpoo 12/09 00:39, 01:26 'A'): with ALT_EXP_STOCK_LFA_GREEN the stock camera believes it
    // steers and sometimes chimes twice with no text (kova_chime2_1209: all 8 chimes of 14 IONIQ 9 segments with the flag on,
    // none in 16 with it off; why is not known). With lateral control and a fresh kept host copy (host_applied) that took the
    // chime down to 0, and no text in this frame after hyundai_canfd_ccnc_texts_clear, SOUNDS_4 goes 0; nothing else changes and
    // HYUNDAI_CANFD_CCNC_HOST_BITS stays (byte 21 0x00), so without the flag every frame is as before.
    // KOVA kova_stocklfachime_1209: 초록 켬 + 조향 허락 + 새 사본, 카메라 2 ∧ 사본 0 ∧ 계기판에 보일 글 없음이면 SOUNDS_4 2→0 만.
    if (hyundai_canfd_stock_lfa_green_enabled() && host_applied && hyundai_canfd_ccnc_double_chime_cleared(msg, &out)) {
      out.data[21] = (uint8_t)(out.data[21] & (uint8_t)(~HYUNDAI_CANFD_CCNC_SOUNDS_4_MASK));
      replaced = true;
    }
    if (replaced) {
      const uint32_t chksum = hyundai_common_canfd_compute_checksum(&out);
      out.data[0] = (uint8_t)(chksum & 0xFFU);
      out.data[1] = (uint8_t)((chksum >> 8U) & 0xFFU);
      for (uint8_t i = 0U; i < 32U; i++) {
        to_send->data[i] = out.data[i];
      }
    }
  }
  return replaced;
}

static bool hyundai_canfd_tx_kept_hook(const CANPacket_t *msg) {
  const bool kept = hyundai_canfd_tx_kept_hda_spas(msg);
  const bool ccnc = hyundai_canfd_ccnc_tx_kept(msg);
  const bool lfahda = hyundai_canfd_lfahda_tx_kept(msg);  // KOVA kova_lfagreen3_1208 (ALT_EXP_STOCK_LFA_GREEN)
  const bool ldw = hyundai_canfd_ldw_tx_kept(msg);  // KOVA kova_ldwvib_1209 (ALT_EXP_LANE_DEPARTURE_HAPTIC). KOVA: 0x162 사본
  const bool adrv = hyundai_canfd_adrv_hold_tx_kept(msg);  // KOVA kova_adrvhold2_1209 (CANFD_ADRV_BLINK_HOLD). KOVA: 0x1EA 사본
  return kept || ccnc || lfahda || ldw || adrv;
}

// KOVA kova_hdaset_1202 (janpoo 12/02 10:27, plan B): the stock camera ADRV_0x1ea on its way to the cluster carries the same
// lane curvature bits as CCNC_0x161 (byte 26 bits 0-4 equal CCNC_0x161 bits 100-104 in 59,169 of 59,582 frame pairs, rlogs
// 00000798 and 0000079c of 2026-11-27). With lateral control and a kept host CCNC_0x161 copy less than
// HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US old (the copy whose curvature panda puts into CCNC_0x161, HYUNDAI_CANFD_CCNC_HOST_BITS),
// those 5 bits come from that copy, with the stock counter and the checksum redone; every other bit stays stock. There is no
// host ADRV_0x1ea frame, and without lateral control the stock frame goes out unchanged.
// KOVA kova_safety_1203 (janpoo 12/03 09:27, OK prompt plan A): byte 25 bits 6-7 are the stock 'press OK to enable lane
// change assist' prompt: the camera sets them (0 to 0xC0) exactly while the cluster shows that text (rlog 000007cf
// 2026-12-03, 4 segments: 9 of 9 starts, its 18 changes all on and off; kova_advmsg_1203: 000007cf and 000007cb, 37 of 37
// starts and 36 of 36 ends, 0xC0 in exactly the 5,714 frames with CCNC_0x161 ALERTS_2 6), and the host CCNC_0x161 copy
// already sent that text as 0 (all 28 times in 16 segments), so these bits are what is left of it (expected, not checked on
// the car). KOVA kova_advmsg_1203 (janpoo 12/03 10:52 plan A): they go 0 with openpilot longitudinal
// (hyundai_canfd_adas_texts_clear_enabled), with or without control and a host copy; before (kova_safety_1203,
// kova_lcflag_1203) only while openpilot steered with the session flag CANFD_LC_PROMPT_CLEAR, which is gone. Every other bit
// of byte 25 and of the frame stays stock, a frame without those bits goes out unchanged; without openpilot longitudinal
// byte 25 always stays stock (as in 0980ac4e).
// KOVA kova_advmsg3_1203 (janpoo 12/03 14:44 'clear it too', plan 1 A): byte 25 bit 5 goes with bits 6-7, under the same
// condition (openpilot longitudinal, with or without control and a host copy). The camera sets it exactly while the cluster
// shows CCNC_0x161 ALERTS_3 19 'conditions not met' (rlogs 000007cf and 000007cb: on with it 4 of 4 times and off with it 4
// of 4 times, 320 frames, never at another time; kova_advmsg_1203, kova_cond19_1203), so it may draw that text on the
// cluster like bits 6-7 draw the OK prompt (expected, not checked on the car). Bits 0-4 of byte 25 stay stock.
static bool hyundai_canfd_adrv_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced = false;
  const bool host_fresh = safety.hyundai_ccnc_host_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.hyundai_ccnc_host_ts) < HYUNDAI_CANFD_CCNC_HOST_MAX_AGE_US);
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x1EAU, 2U, 32U)) {
    CANPacket_t out = *to_send;
    if (host_fresh && lateral_controls_allowed()) {
      const uint8_t curvature = (uint8_t)(((safety.hyundai_ccnc_host[12] >> 4U) & 0x0FU) |
                                          ((uint8_t)(safety.hyundai_ccnc_host[13] & 0x01U) << 4U));
      out.data[26] = (uint8_t)((msg->data[26] & 0xE0U) | curvature);
      replaced = true;
    }
    if (hyundai_canfd_adas_texts_clear_enabled() && ((msg->data[25] & 0xE0U) != 0U)) {
      out.data[25] = (uint8_t)(msg->data[25] & 0x1FU);
      replaced = true;
    }
    // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the kept hold bits ORed into byte 3 (the camera
    // bits stay; hyundai_canfd_adrv_hold_bits). KOVA kova_adrvhold2_1209: 들고 있는 유지 비트를 byte 3 에 OR(카메라 비트 그대로).
    const uint8_t hold = hyundai_canfd_adrv_hold_bits();
    if ((uint8_t)(msg->data[3] | hold) != msg->data[3]) {
      out.data[3] = (uint8_t)(msg->data[3] | hold);
      replaced = true;
    }
    if (replaced) {
      const uint32_t chksum = hyundai_common_canfd_compute_checksum(&out);
      out.data[0] = (uint8_t)(chksum & 0xFFU);
      out.data[1] = (uint8_t)((chksum >> 8U) & 0xFFU);
      for (uint8_t i = 0U; i < 32U; i++) {
        to_send->data[i] = out.data[i];
      }
    }
  }
  return replaced;
}

// KOVA kova_ioniq5mdpslka_1226 (janpoo 12/26 15:06:08 글 1586263830898671617 '1. A', 16:00:04 글 1586277401766395997 '차량에 특정
// 짓지 않고 이 신호가 나오면 적용하는걸로 안되나?', 16:10:36 글 1586280052583305287 '승인'): while openpilot steers, the car MDPS frame
// (0xEA, bus 0, 24 bytes) that panda forwards to the camera (ADRV, bus 2) says 'LKA steering active' (MDPS_LkaToiActvSta, bits
// 48-49, 1) although the camera asked for no steering (its LFA 0x12A ActToiSta 0); the camera then shows 'lane change assist
// check' (ADRV_0x1ea HDA_MODE2 5) 0.6 s later (IONIQ 5 rlog 00000006: 10 of 11 steering starts, off 0.1 s after the steering ends,
// kova_ioniq5lca3_1226). For every car without angle steering (that mode sends its own mirror and does not forward this frame):
// only when the car frame has the value 1 and a valid checksum and the newest camera LFA 0x12A is valid, less than
// HYUNDAI_CANFD_MDPS_CAM_LFA_MAX_AGE_US old and asks no steering, the copy towards the camera gets 0 in those two bits and a new
// checksum; the counter and every other byte stay the car's. Any other value (0, 2, 3), a camera request, no, an old or an invalid
// camera frame, another id, bus or length, a relay malfunction (safety.h fwd_replace_copy): the car's bytes. Never 0 to 1.
// KOVA kova_ioniq5mdpslka_1226: 콤마가 조향하면 MDPS 가 'LKA 조향 중'(1)을 알리고 판다가 그대로 카메라(ADRV)로 넘겨, 조향을 안 시킨
// 카메라가 0.6초 뒤 '차로 변경 보조 점검'을 냄(아이오닉5 6번 주행 11번 중 10번). 각도 아닌 모든 차에서, 차 장이 1·검사값 맞음 ∧ 카메라
// 0x12A 최신 장이 맞고 0.1초 안 ∧ 요청 0 일 때만 카메라로 가는 사본의 그 2비트를 0·검사값 다시(카운터·다른 바이트 그대로). 그 밖엔 차 것 그대로.
#define HYUNDAI_CANFD_MDPS_CAM_LFA_MAX_AGE_US 100000U
static bool hyundai_canfd_mdps_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced = false;
  const bool cam_fresh = safety.hyundai_can_host_main_seen &&
                         (safety_get_ts_elapsed(safety_ts, safety.hyundai_can_host_main_ts) < HYUNDAI_CANFD_MDPS_CAM_LFA_MAX_AGE_US);
  if (!safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0xEAU, 0U, 24U) && cam_fresh &&
      safety.hyundai_can_cluster_idle && ((msg->data[6] & 0x3U) == 1U) &&
      (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg))) {
    CANPacket_t out = *to_send;
    out.data[6] = (uint8_t)(msg->data[6] & 0xFCU);
    const uint32_t chksum = hyundai_common_canfd_compute_checksum(&out);
    out.data[0] = (uint8_t)(chksum & 0xFFU);
    out.data[1] = (uint8_t)((chksum >> 8U) & 0xFFU);
    for (uint8_t i = 0U; i < 24U; i++) {
      to_send->data[i] = out.data[i];
    }
    replaced = true;
  }
  return replaced;
}

// safety_fwd_replace: the four named frames (hyundai_canfd_hooks fwd_replace_addr, fwd_replace_addr2, fwd_replace_addr3 and,
// KOVA kova_lfagreen3_1208, fwd_replace_addr4)
static bool hyundai_canfd_fwd_replace_hook(const CANPacket_t *msg, CANPacket_t *to_send) {
  bool replaced;
  if (msg->addr == 0x161U) {
    replaced = hyundai_canfd_ccnc_fwd_replace(msg, to_send);
  } else if (msg->addr == 0x1EAU) {
    replaced = hyundai_canfd_adrv_fwd_replace(msg, to_send);
  } else if (msg->addr == 0x1E0U) {
    // KOVA kova_lfagreen3_1208: the fourth named frame (fwd_replace_addr4), LFAHDA_CLUSTER towards the cluster
    replaced = hyundai_canfd_lfahda_fwd_replace(msg, to_send);
  } else if (msg->addr == 0x162U) {
    // KOVA kova_ldwvib_1209: the fifth named frame (fwd_replace_addr5), CCNC_0x162 towards the car. KOVA: 다섯째, 차로 가는 0x162
    // KOVA kova_caricons_1223b·1223d: also the white and gray boxes of its five object cells (CANFD_CCNC_CAR_ICONS). KOVA: 흰·회색 네모 칸도 같은 함수에서
    replaced = hyundai_canfd_ldw_fwd_replace(msg, to_send);
  } else if (msg->addr == 0xEAU) {
    // KOVA kova_ioniq5mdpslka_1226: the sixth named frame (fwd_replace_addr6), the car MDPS towards the camera. KOVA: 여섯째, 카메라로 가는 차 MDPS
    replaced = hyundai_canfd_mdps_fwd_replace(msg, to_send);
  } else {
    replaced = hyundai_canfd_hda_fwd_replace(msg, to_send);
  }
  return replaced;
}

// KOVA kova_aldep_1219 (janpoo c21f74f01·15ae3fe3c): CAN FD EV departure lateral (ALT_EXP_CANFD_LATERAL_DEPARTURE). State bits
// safety.lateral_departure (lateral.h), times in Hyundai CAN mode fields this mode never uses otherwise (declarations.h):
// hyundai_can_press_start_ts = the D start, hyundai_can_driver_main_ts = the accelerator change.
// KOVA kova_aldep_1219: CAN-FD 전기차 출발 조향 — 비트는 lateral.h, 시각 둘은 CAN 모드 칸(D 시작·페달 바뀜).
static bool hyundai_canfd_lateral_departure_enabled(void) {
  const uint32_t flags = (uint32_t)safety_setup.alternative_experience;
  return safety_setup.hyundai_ev_gas_signal && always_on_lateral_enabled() &&
         ((flags & ALT_EXP_CANFD_LATERAL_DEPARTURE) != 0U) &&
         ((flags & (ALT_EXP_PEDAL_RESUME | ALT_EXP_STOCK_AUTO_CRUISE)) == 0U);
}

static void hyundai_canfd_lateral_departure_cancel(void) {
  lateral_departure_set(LATERAL_DEPARTURE_AUTHORIZED | LATERAL_DEPARTURE_PENDING, false);
  lateral_departure_set(LATERAL_DEPARTURE_LOCKED, true);
}

static void hyundai_canfd_lateral_departure_pedal(uint8_t gear) {
  // ACCELERATOR already has CAN CRC and counter checks. Other shifter message layouts are not used here.
  if ((gear == 0U) && !safety.vehicle_moving) {
    lateral_departure_set(LATERAL_DEPARTURE_PARK_SEEN, true);
    lateral_departure_set(LATERAL_DEPARTURE_LOCKED, false);
  }
  if (gear != 5U) {
    lateral_departure_set(LATERAL_DEPARTURE_AUTHORIZED | LATERAL_DEPARTURE_PENDING | LATERAL_DEPARTURE_IN_DRIVE, false);
  } else if (!lateral_departure_get(LATERAL_DEPARTURE_IN_DRIVE)) {
    safety.hyundai_can_press_start_ts = safety_ts;
    lateral_departure_set(LATERAL_DEPARTURE_IN_DRIVE, true);
  } else if (lateral_departure_get(LATERAL_DEPARTURE_PARK_SEEN) && !lateral_departure_get(LATERAL_DEPARTURE_LOCKED) &&
             !lateral_departure_get(LATERAL_DEPARTURE_AUTHORIZED) && !safety.brake_pressed &&
             !safety.safety_rx_checks_invalid &&
             safety_get_ts_elapsed(safety_ts, safety.hyundai_can_press_start_ts) >= 20000000U &&
             safety.gas_pressed != safety.gas_pressed_prev) {
    safety.hyundai_can_driver_main_ts = safety_ts;
    lateral_departure_set(LATERAL_DEPARTURE_PENDING, true);
    lateral_departure_set(LATERAL_DEPARTURE_PRESSED, safety.gas_pressed);
  } else {
  }
}

static void hyundai_canfd_lateral_departure_update(void) {
  if (lateral_departure_get(LATERAL_DEPARTURE_PENDING)) {
    const uint32_t window = lateral_departure_get(LATERAL_DEPARTURE_PRESSED) ? 1500000U : 500000U;
    if (safety.brake_pressed || safety.safety_rx_checks_invalid ||
        safety_get_ts_elapsed(safety_ts, safety.hyundai_can_driver_main_ts) > window) {
      lateral_departure_set(LATERAL_DEPARTURE_PENDING, false);
    } else if (safety.vehicle_moving) {
      lateral_departure_set(LATERAL_DEPARTURE_PENDING, false);
      lateral_departure_set(LATERAL_DEPARTURE_AUTHORIZED | LATERAL_DEPARTURE_LOCKED, true);
    } else {
    }
  }
}

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {
  const unsigned pt_bus = safety_setup.hyundai_canfd_lka_steer_msg ? 1U : 0U;
  const unsigned int scc_bus = safety_setup.hyundai_camera_scc ? 2U : pt_bus;

  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x161U, 2U, 32U)) {
    for (uint8_t i = 0U; i < 32U; i++) {
      safety.hyundai_ccnc_stock[i] = msg->data[i];
    }
    safety.hyundai_ccnc_stock_valid = true;
  }

  // RX checked only with ALT_EXP_STOCK_HANDS_OFF_CLEAR (see hyundai_canfd_init)
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x12AU, 2U, 16U)) {
    for (uint8_t i = 0U; i < 16U; i++) {
      for (uint8_t j = (uint8_t)(HYUNDAI_CANFD_LFA_MAX_HELD - 1U); j > 0U; j--) {
        safety.hyundai_lfa_stock[j][i] = safety.hyundai_lfa_stock[j - 1U][i];
      }
      safety.hyundai_lfa_stock[0][i] = msg->data[i];
    }
    if (safety.hyundai_lfa_stock_count < HYUNDAI_CANFD_LFA_MAX_HELD) {
      safety.hyundai_lfa_stock_count++;
    }
  }

  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0xCBU, 2U)) {
    safety.hyundai_angle_stock_lfa_state = msg->data[3] >> 4U;
    for (uint8_t i = 7U; i < 24U; i++) {
      safety.hyundai_angle_stock_lfa[i - 7U] = msg->data[i];
    }
    safety.hyundai_angle_stock_lfa_valid = true;
  }

  // driver torque
  if (msg_matches(msg, 0xeaU, pt_bus)) {
    if (safety_setup.hyundai_canfd_angle_steering) {
      for (uint8_t i = 0U; i < 24U; i++) {
        safety.hyundai_angle_stock_mdps_prev[i] = safety.hyundai_angle_stock_mdps[i];
        safety.hyundai_angle_stock_mdps[i] = msg->data[i];
      }
      safety.hyundai_angle_stock_mdps_prev_valid = safety.hyundai_angle_stock_mdps_valid;
      safety.hyundai_angle_stock_mdps_valid = true;

      // the external-only fault episode for the camera mirror (HYUNDAI_CANFD_EXT_FAULT_HIDE_US)
      const uint8_t lv2_fault_last = (safety.hyundai_angle_stock_mdps_prev[18] >> 4U) & 0x7U;
      const uint8_t lv2_fault_new = (msg->data[18] >> 4U) & 0x7U;
      if ((lv2_fault_new == 2U) && (lv2_fault_last != 2U)) {
        safety.hyundai_angle_ext_fault_hideable = safety.hyundai_angle_steer_active;
        safety.hyundai_angle_ext_fault_ts = safety_ts;
      }
      if (lv2_fault_new != 2U) {
        safety.hyundai_angle_ext_fault_hideable = false;
      }
    }

    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 10, 2) & 0x1FFFU, 4095);
    update_sample(&safety.torque_driver, torque_driver_new);

    if (safety_setup.hyundai_canfd_angle_steering) {
      const uint16_t raw_angle = GET_BYTES_LE(msg, 16, 2);
      const bool valid_angle = (raw_angle != 0x7FFEU) && (raw_angle != 0x7FFFU);
      // Lv2 value 2 means "Fault Except MDPS". This is an external ADAS
      // source fault and does not invalidate the MDPS angle measurement or
      // actuator. Keep blocking MDPS-internal faults (bit 0) and every
      // temporarily-unavailable state (bit 2).
      const uint8_t lv2_fault = (msg->data[18] >> 4U) & 0x7U;
      const bool lv2_mdps_unavailable = ((lv2_fault & 0x1U) != 0U) || ((lv2_fault & 0x4U) != 0U);
      const bool mdps_fault = ((msg->data[3] & 0x7U) != 0U) || (((msg->data[6] >> 6U) & 0x3U) != 0U) ||
                              (((msg->data[15] >> 6U) & 0x3U) != 0U) || lv2_mdps_unavailable;
      if (valid_angle && !mdps_fault) {
        update_sample(&safety.angle_meas, to_signed(raw_angle, 16));
      } else {
        exit_controls();
      }
      safety.hyundai_angle_mdps_fault = !valid_angle || mdps_fault;
    }
  }

  // cruise buttons
  const unsigned int button_addr = safety_setup.hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
  if (msg_matches(msg, button_addr, pt_bus)) {
    bool main_button = false;
    bool lfa_button = false;
    uint8_t cruise_button = 0U;
    if (msg_matches(msg, 0x1cfU, pt_bus)) {
      cruise_button = msg->data[2] & 0x7U;
      main_button = GET_BIT(msg, 19U);
      lfa_button = GET_BIT(msg, 23U);
      safety.hyundai_hda_driver_seen = true;
      safety.hyundai_hda_driver_pressed = (msg->data[2] != 0U) || !hyundai_canfd_buttons_other_bits_idle(msg);
    } else {
      cruise_button = (msg->data[4] >> 4) & 0x7U;
      main_button = GET_BIT(msg, 34U);
      lfa_button = GET_BIT(msg, 39U);
    }
    const uint8_t cruise_button_prev = safety.cruise_button_prev;
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
    // the SET or RES release allows nothing while the driver turned the openpilot MAIN off (hyundai_canfd_driver_main_off)
    if (hyundai_canfd_driver_main_off()) {
      exit_controls();
    }
    if (hyundai_canfd_main_cruise_enabled()) {
      hyundai_canfd_main_cruise(main_button, cruise_button, lfa_button);
    }
    if (hyundai_canfd_pedal_resume_enabled()) {
      if (cruise_button == HYUNDAI_BTN_CANCEL) {
        safety.hyundai_pedal_resume_blocked = true;
      } else if ((cruise_button != cruise_button_prev) &&
                 ((cruise_button_prev == HYUNDAI_BTN_SET) || (cruise_button_prev == HYUNDAI_BTN_RESUME))) {
        safety.hyundai_pedal_resume_blocked = false;
      } else {
      }
    }

    if (hyundai_canfd_lateral_departure_enabled() && (lfa_button || main_button || (cruise_button == HYUNDAI_BTN_CANCEL))) {
      hyundai_canfd_lateral_departure_cancel();  // KOVA kova_aldep_1219: LFA, MAIN or CANCEL ends the departure steering
    }
    // the LFA button is a driver engagement for always-on lateral
    if (lfa_button && always_on_lateral_enabled()) {
      safety.lateral_engaged = true;
    }
  }

  // gas press, different for EV, hybrid, and ICE models
  bool gas_msg = false;
  if (msg_matches(msg, 0x35U, pt_bus) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = msg->data[5] != 0U;
    if (hyundai_canfd_lateral_departure_enabled()) {  // KOVA kova_aldep_1219: gear (data[24] & 7) and accelerator
      hyundai_canfd_lateral_departure_pedal(msg->data[24] & 0x7U);
      hyundai_canfd_lateral_departure_update();
    }
    gas_msg = true;
  }
  if (msg_matches(msg, 0x105U, pt_bus) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = ((msg->data[12] >> 7) | msg->data[13] | (msg->data[14] & 1U)) != 0U;
    gas_msg = true;
  }
  if (msg_matches(msg, 0x100U, pt_bus) && !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = GET_BIT(msg, 176U);
    gas_msg = true;
  }
  if (gas_msg && safety.gas_pressed) {
    safety.hyundai_gas_seen = true;
    safety.hyundai_gas_ts = safety_ts;
  }
  if (gas_msg && hyundai_canfd_pedal_resume_enabled()) {
    // accelerator: the moment it is pressed or released, and while it is held (KOVA 11/30, janpoo 07:52: the host starts
    // the moment it becomes ready with the pedal still held, also when the press was long before; the heartbeat check
    // still ends controls of a press the host did not engage, and the held pedal allows them again)
    hyundai_canfd_pedal_resume((safety.gas_pressed_prev != safety.gas_pressed) || safety.gas_pressed);
  }

  // brake press
  if (msg_matches(msg, 0x175U, pt_bus)) {
    safety.brake_pressed = GET_BIT(msg, 81U);
    if (safety.brake_pressed) {
      lateral_departure_set(LATERAL_DEPARTURE_PENDING, false);  // KOVA kova_aldep_1219
    }
    if (hyundai_canfd_pedal_resume_enabled()) {
      // TCS ACCEnable: 0 means the car allows cruise (CarState.cruiseState.available)
      safety.acc_main_on = ((msg->data[8] >> 2) & 0x3U) == 0U;
      if (!safety.acc_main_on) {
        exit_controls();
      }
      // brake: the moment it is released
      hyundai_canfd_pedal_resume(safety.brake_pressed_prev && !safety.brake_pressed);
    }
  }

  // vehicle moving
  if (msg_matches(msg, 0xa0U, pt_bus)) {
    uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
    uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
    safety.vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                     (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);
    if (hyundai_canfd_lateral_departure_enabled()) {  // KOVA kova_aldep_1219: the car starts moving
      hyundai_canfd_lateral_departure_update();
    }
    if (safety_setup.hyundai_canfd_angle_steering) {
      const float speed_kph = ((float)(fl + fr + rl + rr) / 4.0f) * 0.03125f;
      UPDATE_VEHICLE_SPEED(speed_kph * KPH_TO_MS);
    }
  }

  // cruise state
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, scc_bus)) {
    // 1=enabled, 2=driver override
    uint8_t cruise_status = (msg->data[8] >> 4) & 0x7U;
    bool cruise_engaged = (cruise_status == 1U) || (cruise_status == 2U);
    hyundai_common_cruise_state_check(cruise_engaged);
    safety.hyundai_scc_main_on = GET_BIT(msg, 66U);  // MainMode_ACC
  }
  // kova_txfix_1202: with openpilot longitudinal the camera's own cruise (camera SCC_CONTROL on bus 2, RX checked) only gates
  // our SET and RES towards the camera (hyundai_canfd_stock_hda_set_press): MainMode_ACC 1 and ACCMode 1 (engaged)
  if (safety_setup.hyundai_canfd_angle_steering && safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, 2U)) {
    const uint8_t cam_acc_mode = (msg->data[8] >> 4) & 0x7U;
    safety.hyundai_cam_cruise_engaged = GET_BIT(msg, 66U) && (cam_acc_mode == 1U);
  }
}

// KOVA kova_hillhold_fix_1201: the standstill hold frame (opendbc/car/hyundai/standstill_hold.py, janpoo 12/01 08:26: no
// rolling back on a slope whatever the cruise state) also without controls: SCC_CONTROL with StopReq and an acceleration
// from the normal minimum up to 0, never above 0, while the car stands or rolls slower than HYUNDAI_CANFD_HOLD_MAX_SPEED
// (forwards or backwards: the wheel speeds have no sign). Angle steering only (the vehicle speed is measured there).
#define HYUNDAI_CANFD_HOLD_MAX_SPEED 1.0f  // m/s
static bool hyundai_canfd_hold_frame_allowed(const CANPacket_t *msg, int desired_accel_raw, int desired_accel_val,
                                             const LongitudinalLimits limits) {
  const bool stop_req = GET_BIT(msg, 184U);
  const bool slow = safety.vehicle_speed.max <= ROUND(HYUNDAI_CANFD_HOLD_MAX_SPEED * VEHICLE_SPEED_FACTOR);
  const bool decel_raw = (desired_accel_raw <= limits.inactive_accel) && (desired_accel_raw >= limits.min_accel);
  const bool decel_val = (desired_accel_val <= limits.inactive_accel) && (desired_accel_val >= limits.min_accel);
  return safety_setup.hyundai_canfd_angle_steering && stop_req && slow && decel_raw && decel_val;
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = 270,
    .max_rt_delta = 112,
    .max_rate_up = 2,
    .max_rate_down = 3,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  bool tx = true;

  // Active angle commands are bounded by lateral accel and jerk (vehicle model) instead of a fixed
  // angle and speed table. The absolute 175 degree limit and the 10 degree measured error stay.
  const AngleSteeringLimits HYUNDAI_CANFD_ANGLE_LIMITS = {
    .max_angle = 1750,
    .angle_deg_to_can = 10.0f,
    .frequency = 100U,
  };

  // Used for every CAN-FD angle steering car. The values come from the first car measured with this mode
  // (IONIQ 9): slip factor from calc_slip_factor() with its CarParams, steer ratio and wheelbase from its
  // CarSpecs. sunnypilot uses the same values.
  const AngleSteeringParams HYUNDAI_CANFD_ANGLE_PARAMS = {
    .slip_factor = -0.0005358728290930592f,
    .steer_ratio = 16.02f,
    .wheelbase = 3.13f,
  };

  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0xCBU, 0U)) {
    const int desired_angle = to_signed(GET_BYTES_LE(msg, 4, 2) & 0x3FFFU, 14);
    const uint8_t state = msg->data[3] >> 4U;
    const bool steer_control_enabled = state == 2U;
    const uint8_t gain = msg->data[6];
    const uint8_t counter = msg->data[2];
    bool stock_payload_matches = safety.hyundai_angle_stock_lfa_valid && ((msg->data[3] & 0xFU) == 0U);
    for (uint8_t i = 7U; i < 24U; i++) {
      stock_payload_matches = stock_payload_matches && (msg->data[i] == safety.hyundai_angle_stock_lfa[i - 7U]);
    }

    // Active commands may only reduce the MDPS torque ceiling from its stock
    // maximum. Zero has no steering authority and is invalid while active;
    // values above the physical 1.0/250 encoding remain blocked.
    const bool state_violation = steer_control_enabled ? ((gain == 0U) || (gain > 250U)) :
                                                         ((state != 1U) || (gain != 0U));
    // without controls_allowed (always-on lateral), an MDPS fault blocks active control until it clears
    const bool lateral_mdps_fault = steer_control_enabled && !safety.controls_allowed && safety.hyundai_angle_mdps_fault;
    const bool vm_rt_checked = lateral_controls_allowed() && steer_control_enabled;
    // Driver torque does not block active frames: the controller keeps steering and lowers the MDPS
    // torque ceiling (gain) while the driver steers.
    const bool angle_violation = steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, HYUNDAI_CANFD_ANGLE_LIMITS,
                                                           HYUNDAI_CANFD_ANGLE_PARAMS) ||
                                 safety_max_limit_check(desired_angle, HYUNDAI_CANFD_ANGLE_LIMITS.max_angle,
                                                       -HYUNDAI_CANFD_ANGLE_LIMITS.max_angle);
    const bool measured_error = steer_control_enabled &&
                                safety_max_limit_check(desired_angle, safety.angle_meas.max + 100, safety.angle_meas.min - 100);
    // While steering, steer_angle_cmd_checks_vm already counts this frame for the real time rate limit.
    bool frequency_violation = false;
    if (!vm_rt_checked) {
      frequency_violation = rt_angle_rate_limit_check(HYUNDAI_CANFD_ANGLE_LIMITS);
    }
    const bool checksum_violation = hyundai_canfd_get_checksum(msg) != hyundai_common_canfd_compute_checksum(msg);
    const bool counter_violation = safety.hyundai_angle_tx_counter_valid &&
                                   (counter != ((safety.hyundai_angle_tx_counter + 1U) & 0xFFU));
    if (state_violation || lateral_mdps_fault || angle_violation || measured_error ||
        frequency_violation || checksum_violation || counter_violation || !stock_payload_matches) {
      tx = false;
      // Protocol, measurement, and frequency failures happen outside the
      // generic angle helper. Do not let a rejected frame advance its rate
      // limiter state and authorize a later jump.
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0],
                                                   -HYUNDAI_CANFD_ANGLE_LIMITS.max_angle,
                                                   HYUNDAI_CANFD_ANGLE_LIMITS.max_angle);
    }
    // Resynchronize after a valid-CRC counter jump so one rejected request
    // cannot permanently lock out a correctly incrementing controller.
    if (!checksum_violation) {
      safety.hyundai_angle_tx_counter = counter;
      safety.hyundai_angle_tx_counter_valid = true;
    }
    // whether openpilot steers, for an MDPS external-only fault that begins now (camera mirror)
    if (tx) {
      safety.hyundai_angle_steer_active = steer_control_enabled;
    }
  }

  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0xEAU, 2U)) {
    const uint8_t counter = msg->data[2];
    const bool checksum_violation = hyundai_canfd_get_checksum(msg) != hyundai_common_canfd_compute_checksum(msg);
    const bool counter_violation = safety.hyundai_angle_mdps_tx_counter_valid &&
                                   (counter != ((safety.hyundai_angle_mdps_tx_counter + 1U) & 0xFFU));

    bool current_payload_matches = safety.hyundai_angle_stock_mdps_valid;
    bool previous_payload_matches = safety.hyundai_angle_stock_mdps_prev_valid;
    // KOVA kova_lfagreen3_1208: with ALT_EXP_STOCK_LFA_GREEN the driver torque bytes 10-11 are checked on their own
    // (hyundai_canfd_camera_mdps_torque_ok), byte 6 whole and the fault as stock. KOVA kova_lfagreen3_1208: 비트 켬이면
    // 바이트 10·11(운전자 토크)은 따로, 바이트 6 전부·고장은 차 값과 같아야 함.
    const bool stock_lfa_green = hyundai_canfd_stock_lfa_green_enabled();
    for (uint8_t i = 3U; i < 24U; i++) {
      const bool torque_byte = stock_lfa_green && ((i == 10U) || (i == 11U));
      if ((i != 6U) && (i != 18U) && !torque_byte) {
        current_payload_matches = current_payload_matches && (msg->data[i] == safety.hyundai_angle_stock_mdps[i]);
        previous_payload_matches = previous_payload_matches && (msg->data[i] == safety.hyundai_angle_stock_mdps_prev[i]);
      }
    }
    const uint8_t current_stock_fault = (safety.hyundai_angle_stock_mdps[18] >> 4U) & 0x7U;
    const uint8_t previous_stock_fault = (safety.hyundai_angle_stock_mdps_prev[18] >> 4U) & 0x7U;
    const uint8_t requested_fault = (msg->data[18] >> 4U) & 0x7U;
    const bool ext_fault_hide = safety.hyundai_angle_ext_fault_hideable &&
                                (safety_get_ts_elapsed(safety_ts, safety.hyundai_angle_ext_fault_ts) < HYUNDAI_CANFD_EXT_FAULT_HIDE_US);
    // Reflect the CAM-side request only for operational Lv2 states. Preserve
    // the measured MDPS state otherwise, including fault or unavailable states.
    const uint8_t camera_state = safety.hyundai_angle_stock_lfa_state;
    const uint8_t expected_current_state = hyundai_canfd_camera_mdps_state(camera_state, safety.hyundai_angle_stock_mdps[18] & 0xFU);
    const uint8_t expected_previous_state = hyundai_canfd_camera_mdps_state(camera_state, safety.hyundai_angle_stock_mdps_prev[18] & 0xFU);
    const uint8_t sent_mdps_state = msg->data[18] & 0xFU;
    const uint8_t byte6_mask = stock_lfa_green ? 0xFFU : 0xF0U;
    const bool current_fault_ok = stock_lfa_green ?
      hyundai_canfd_camera_mdps_fault_green_ok(requested_fault, current_stock_fault, ext_fault_hide) :
      hyundai_canfd_camera_mdps_fault_ok(requested_fault, current_stock_fault, ext_fault_hide);
    const bool previous_fault_ok = stock_lfa_green ?
      hyundai_canfd_camera_mdps_fault_green_ok(requested_fault, previous_stock_fault, ext_fault_hide) :
      hyundai_canfd_camera_mdps_fault_ok(requested_fault, previous_stock_fault, ext_fault_hide);
    current_payload_matches = current_payload_matches &&
                              (sent_mdps_state == expected_current_state) &&
                              ((msg->data[6] & byte6_mask) == (safety.hyundai_angle_stock_mdps[6] & byte6_mask)) &&
                              current_fault_ok &&
                              ((msg->data[18] & 0x80U) == (safety.hyundai_angle_stock_mdps[18] & 0x80U)) &&
                              (!stock_lfa_green || hyundai_canfd_camera_mdps_torque_ok(msg->data, safety.hyundai_angle_stock_mdps));
    previous_payload_matches = previous_payload_matches &&
                               (sent_mdps_state == expected_previous_state) &&
                               ((msg->data[6] & byte6_mask) == (safety.hyundai_angle_stock_mdps_prev[6] & byte6_mask)) &&
                               previous_fault_ok &&
                               ((msg->data[18] & 0x80U) == (safety.hyundai_angle_stock_mdps_prev[18] & 0x80U)) &&
                               (!stock_lfa_green ||
                                hyundai_canfd_camera_mdps_torque_ok(msg->data, safety.hyundai_angle_stock_mdps_prev));
    // without the flag LkaToiActvSta 0 and LkaToiUnblSta 1 (byte 6 bits 0-3 = 4), with it the stock bits (above)
    const bool lka_toi_violation = !stock_lfa_green && ((msg->data[6] & 0xFU) != 0x4U);
    const bool payload_violation = lka_toi_violation ||
                                   !safety.hyundai_angle_stock_lfa_valid ||
                                   (!current_payload_matches && !previous_payload_matches);

    if (checksum_violation || counter_violation || payload_violation) {
      tx = false;
    }
    if (!checksum_violation) {
      safety.hyundai_angle_mdps_tx_counter = counter;
      safety.hyundai_angle_mdps_tx_counter_valid = true;
    }
  }

  // CCNC_0x161 (cluster), kova_txfix_1202: the host copy never goes out itself, panda keeps it (hyundai_canfd_ccnc_tx_kept)
  // and puts its cluster bits into the stock camera frames it forwards (hyundai_canfd_ccnc_fwd_replace). Only a copy with
  // lateral control, or one that changes only the cruise display (hyundai_canfd_ccnc_display_only), with a valid checksum;
  // an invalid copy also ends the kept one (stock until the next valid copy).
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x161U, 0U)) {
    if (!hyundai_canfd_ccnc_host_valid(msg)) {
      safety.hyundai_ccnc_host_seen = false;
      tx = false;
    }
  }

  // 0x4A3 (navigation road info, car to camera): the host copy with only the road class changed to highway goes out
  // only in place of the stock frame that the forwarding hook held back for it, once (ALT_EXP_STOCK_HDA_ROAD).
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x4A3U, 2U)) {
    const bool valid_copy = hyundai_canfd_stock_hda_road_enabled() && hyundai_canfd_nav_road_copy(msg);
    if (valid_copy) {
      safety.hyundai_nav_host_seen = true;
      safety.hyundai_nav_host_ts = safety_ts;
    }
    if (!valid_copy || !safety.hyundai_nav_stock_pending) {
      tx = false;
    } else {
      safety.hyundai_nav_stock_pending = false;
    }
  }

  // 0x4B9 towards the camera: the carrot wake up frames only while the camera HDA is off (kova_hdasync_1201,
  // hyundai_canfd_4b9_allowed)
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x4B9U, 2U)) {
    if (!hyundai_canfd_4b9_allowed(msg)) {
      tx = false;
    }
  }

  // LFA 0x12A (stock camera to car): the host copy with only the hands-off sound and warning cleared goes out only in
  // place of the oldest stock frame that the forwarding hook held back for it, once, while lateral control is allowed
  // (ALT_EXP_STOCK_HANDS_OFF_CLEAR). A valid copy of one of the newest stock frames keeps the host alive (see
  // hyundai_canfd_lfa_host_alive). Angle steering never sends its own 0x12A steering command.
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x12AU, 0U)) {
    const bool copy_allowed = hyundai_canfd_stock_hands_off_clear_enabled() && lateral_controls_allowed() &&
                              (hyundai_canfd_get_checksum(msg) == hyundai_common_canfd_compute_checksum(msg));
    if (copy_allowed && hyundai_canfd_lfa_host_alive(msg)) {
      safety.hyundai_lfa_host_seen = true;
      safety.hyundai_lfa_host_ts = safety_ts;
    }
    if (copy_allowed && hyundai_canfd_lfa_hands_off_copy(msg)) {
      safety.hyundai_lfa_stock_held--;
    } else {
      tx = false;
    }
  }

  // steering
  const unsigned int steer_addr = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_longitudinal) ? hyundai_canfd_get_lka_addr() : 0x12aU;
  if (!safety_setup.hyundai_canfd_angle_steering && (msg->addr == steer_addr)) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 5, 2) >> 1U) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 52U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // cruise buttons check
  if (msg->addr == 0x1cfU) {
    uint8_t button = msg->data[2] & 0x7U;
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);

    bool allowed = (is_cancel && safety.cruise_engaged_prev) || (is_resume && safety.controls_allowed);
    // angle steering sends 0x1CF only for stock HDA sync with openpilot longitudinal or stock automatic cruise with stock
    // longitudinal (bus 2 only, see the TX lists), never cancel, resume only as a camera set speed step while moving
    if (safety_setup.hyundai_canfd_angle_steering) {
      if (hyundai_canfd_hda_replace_enabled()) {
        // kova_hdasync_1201: kept, never sent itself; its button goes into the driver frames to the camera
        // (hyundai_canfd_fwd_replace_hook), where the press limits are counted
        allowed = hyundai_canfd_hda_host_frame_ok(msg);
      } else {
        const bool auto_cruise_press = hyundai_canfd_stock_auto_cruise_enabled() && hyundai_canfd_stock_auto_cruise_press(msg);
        allowed = auto_cruise_press && hyundai_canfd_stock_hda_press_copy(msg);
        // an accepted SET or MAIN copy is the recent cruise button for the camera cruise state rising, like the driver SET or
        // MAIN (hyundai_common_cruise_state_check, hyundai_common_cruise_buttons_check). On the Ioniq 9 the driver MAIN press
        // turns the camera MAIN on and engages at once (all 5 starts in rlog 7a4, 2026-11-29).
        if (allowed && (msg->data[2] != 0x80U)) {
          safety.hyundai_last_button_interaction = 0U;
        }
      }
    }
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if ((safety_setup.hyundai_canfd_lka_steer_msg && (msg->addr == 0x730U)) || (!safety_setup.hyundai_camera_scc && (msg->addr == 0x7D0U))) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);

    bool violation = false;

    if (safety_setup.hyundai_longitudinal) {
      const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      violation = (raw_violation || val_violation) &&
                  !hyundai_canfd_hold_frame_allowed(msg, desired_accel_raw, desired_accel_val, HYUNDAI_LONG_LIMITS);
    } else {
      // only used to cancel on here
      const uint8_t acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (acc_mode != 4U) {
        violation = true;
      }

      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }
  }

  // KOVA steering.auto_blinker: SPAS1 / SPAS2 turn signal frames (hyundai_canfd_spas_host_allowed)
  const uint8_t spas_index = hyundai_canfd_spas_index(msg);
  if ((spas_index != HYUNDAI_CANFD_SPAS_NONE) && !hyundai_canfd_spas_host_allowed(msg, spas_index)) {
    tx = false;
  }

  // KOVA kova_lfagreen3_1208: the hands-on copy towards the camera (hyundai_canfd_touch_copy_ok) and the kept LFAHDA_CLUSTER
  // copy (hyundai_canfd_lfahda_host_valid), only with ALT_EXP_STOCK_LFA_GREEN; an invalid LFAHDA_CLUSTER copy also ends the
  // kept one. KOVA kova_lfagreen3_1208: 손 닿음 사본·계기판 0x1E0 사본은 비트 켬일 때만, 검사를 못 넘으면 거절.
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x2AFU, 2U)) {
    if (hyundai_canfd_touch_copy_ok(msg)) {
      safety.hyundai_touch_host_seen = true;
      safety.hyundai_touch_host_ts = safety_ts;
    } else {
      tx = false;
    }
  }
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x1E0U, 0U)) {
    if (!hyundai_canfd_lfahda_host_valid(msg)) {
      safety.hyundai_lfahda_host_seen = false;
      tx = false;
    }
  }
  // KOVA kova_ldwvib_1209 (ALT_EXP_LANE_DEPARTURE_HAPTIC): the kept CCNC_0x162 copy only with the flag, VIBRATE 0 or 1 and its
  // checksum (hyundai_canfd_ldw_host_valid); an invalid copy also ends the kept one.
  // KOVA kova_ldwvib_1209: 0x162 사본은 비트 켬·진동 칸 0·1·체크섬 맞을 때만, 아니면 거절(들고 있던 것도 끝).
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x162U, 0U)) {
    if (!hyundai_canfd_ldw_host_valid(msg)) {
      safety.hyundai_ldw_host_seen = false;
      tx = false;
    }
  }
  // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A) (CANFD_ADRV_BLINK_HOLD): the kept ADRV_0x1ea copy only with
  // the flag, a camera frame within 100 ms, its checksum and at most one side (hyundai_canfd_adrv_hold_host_valid); an invalid
  // copy also ends the kept one. KOVA kova_adrvhold2_1209: 0x1EA 사본은 비트·카메라 장 100 ms 안·체크섬·한 쪽만일 때만, 아니면
  // 거절(들고 있던 것도 끝).
  if (safety_setup.hyundai_canfd_angle_steering && msg_matches(msg, 0x1EAU, 0U)) {
    if (!hyundai_canfd_adrv_hold_host_valid(msg)) {
      safety.hyundai_adrv_host_seen = false;
      tx = false;
    }
  }

  return tx;
}

// KOVA kova_stockinfo_1209 (janpoo 12/09 09:17, 12:18 'A', 13:29 'master-jh, 실험실 없이 바로'): ALT_EXP_STEER_STOCK_INFO on the
// angle steering modes (card sets it on the cars that send our 0x4B9 wake up and 0x4A3 copy, always, no setting)
// KOVA kova_stockinfo_1209: 조향 중 순정 정보 비트(각도 조향 판에서만).
static bool hyundai_canfd_steer_stock_info_enabled(void) {
  return safety_setup.hyundai_canfd_angle_steering &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STEER_STOCK_INFO) != 0U);
}

static bool hyundai_canfd_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  // CRUISE_BUTTONS (driver to camera) within HYUNDAI_CANFD_HDA_PRESS_HOLD_US after an accepted host press copy
  // (ALT_EXP_STOCK_AUTO_CRUISE with stock longitudinal): held back while the press has fewer than
  // hyundai_canfd_hda_press_copies_max() copies, once after the last copy, never after a driver frame that was not idle. The
  // camera then sees the press copies in a row instead of a driver release (same counter, no button) after each. With
  // ALT_EXP_STOCK_HDA_SYNC and openpilot longitudinal every driver frame goes on and carries our button
  // (hyundai_canfd_fwd_replace_hook, kova_hdasync_1201).
  if (safety_setup.hyundai_canfd_angle_steering && (bus_num == 0) && (addr == 0x1CF)) {
    const bool press_recent = safety_get_ts_elapsed(safety_ts, safety.hyundai_hda_press_ts) < HYUNDAI_CANFD_HDA_PRESS_HOLD_US;
    const bool between_copies = (safety.hyundai_hda_press_copies > 0U) &&
                                (safety.hyundai_hda_press_copies < hyundai_canfd_hda_press_copies_max());
    block_msg = press_recent && (safety.hyundai_hda_press_pending || between_copies) && !safety.hyundai_hda_driver_pressed &&
                hyundai_canfd_stock_auto_cruise_enabled();
    safety.hyundai_hda_press_pending = false;
  }
  if (safety_setup.hyundai_canfd_angle_steering && (bus_num == 0) && (addr == 0x4A3)) {
    if (safety.hyundai_nav_stock_pending) {
      // the previous held-back stock frame was never replaced: forward stock until a new host copy arrives
      safety.hyundai_nav_host_seen = false;
    }
    const bool host_fresh = safety.hyundai_nav_host_seen &&
                            (safety_get_ts_elapsed(safety_ts, safety.hyundai_nav_host_ts) < HYUNDAI_CANFD_NAV_HOST_MAX_AGE_US);
    block_msg = host_fresh && hyundai_canfd_stock_hda_road_enabled();
    safety.hyundai_nav_stock_pending = block_msg;
  }
  if (safety_setup.hyundai_canfd_angle_steering && (bus_num == 2) && (addr == 0x12A)) {
    if (safety.hyundai_lfa_stock_held >= HYUNDAI_CANFD_LFA_MAX_HELD) {
      // the host fell more than HYUNDAI_CANFD_LFA_MAX_HELD frames behind: the held frames are dropped, stock until a
      // new valid host copy arrives
      safety.hyundai_lfa_host_seen = false;
    }
    const bool host_fresh = safety.hyundai_lfa_host_seen &&
                            (safety_get_ts_elapsed(safety_ts, safety.hyundai_lfa_host_ts) < HYUNDAI_CANFD_LFA_HOST_MAX_AGE_US);
    block_msg = host_fresh && lateral_controls_allowed() && hyundai_canfd_stock_hands_off_clear_enabled();
    // a forwarded stock frame drops the held ones: their late copies no longer match and stay blocked
    if (block_msg) {
      safety.hyundai_lfa_stock_held++;
    } else {
      safety.hyundai_lfa_stock_held = 0U;
    }
  }
  // KOVA kova_lfagreen3_1208: the car's hands-on frame 0x2AF does not go to the camera while a host copy is fresh
  // (ALT_EXP_STOCK_LFA_GREEN, hyundai_canfd_touch_host_fresh), like 0x12A above but always, also without steering (janpoo 13:33)
  // KOVA kova_lfagreen3_1208: 호스트 손 닿음 사본이 새 것이면 차 0x2AF 는 카메라로 안 넘김(조향 조건 없음), 끊기면 다시 넘김.
  if (safety_setup.hyundai_canfd_angle_steering && (bus_num == 0) && (addr == 0x2AF)) {
    block_msg = hyundai_canfd_stock_lfa_green_enabled() && hyundai_canfd_touch_host_fresh();
  }
  // KOVA kova_stockinfo_1209 (janpoo 12/09 09:17 '콤마가 조향중일때는 항상 많은 정보를 최대한 받을 수 있어야해', 13:29): with
  // ALT_EXP_STEER_STOCK_INFO the car's own 0x4B9 (bus 0) does not go to the camera while lateral control is allowed (the
  // condition of the CCNC copies, lateral_controls_allowed) - in the rlogs the camera HDA went off right after it
  // (kova_lcaready_1209 106/106). Without lateral control, or with the flag off, it goes as before. Its time is still read in
  // the rx hook, so hyundai_canfd_4b9_allowed (our wake up frames) waits for it as before.
  // KOVA kova_stockinfo_1209: 비트 켬 ∧ 조향 허락 중이면 차 0x4B9 를 카메라로 안 넘김. 아니면 지금처럼. 차 0x4B9 시각 읽기·깨우기 허락은 그대로.
  if (safety_setup.hyundai_canfd_angle_steering && (bus_num == 0) && (addr == 0x4B9)) {
    block_msg = hyundai_canfd_steer_stock_info_enabled() && lateral_controls_allowed();
  }
  return block_msg;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT = 128;
  const uint16_t HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const uint16_t HYUNDAI_PARAM_CANFD_ANGLE_STEERING = 1024;
  const uint16_t HYUNDAI_PARAM_CANFD_SPAS_BLINKER = 2048;
  const uint16_t HYUNDAI_PARAM_CANFD_ADRV_BLINK_HOLD = 4096;  // KOVA kova_adrvhold2_1209: 운전자 깜빡이 0x1EA 유지
  const uint16_t HYUNDAI_PARAM_CANFD_CCNC_CAR_ICONS = 8192;  // KOVA kova_caricons_1223b·1223d: 계기판 흰 네모→흰 승용·회색 네모→회색 승용

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true)
    {0x51,  0, 32, .check_relay = false},  // ADRV_0x51
    {0x730, 1,  8, .check_relay = false},  // tester present for ADAS ECU disable
    {0x160, 1, 16, .check_relay = false},  // ADRV_0x160
    {0x1EA, 1, 32, .check_relay = false},  // ADRV_0x1ea
    {0x200, 1,  8, .check_relay = false},  // ADRV_0x200
    {0x345, 1,  8, .check_relay = false},  // ADRV_0x345
    {0x1DA, 1, 32, .check_relay = false},  // ADRV_0x1da
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  static const CanMsg HYUNDAI_CANFD_ANGLE_STEERING_TX_MSGS[] = {
    {0xCB, 0, 24, .check_relay = true},    // LFA_ALT
    {0xEA, 2, 24, .check_relay = true},    // camera MDPS mirror
    {0x161, 0, 32, .check_relay = false},  // CCNC_0x161 copy, kept (hyundai_canfd_ccnc_tx_kept, hyundai_canfd_ccnc_fwd_replace)
    {0x12A, 0, 16, .check_relay = false},  // LFA copy without the hands-off warning, only with ALT_EXP_STOCK_HANDS_OFF_CLEAR
    {0x1CF, 2,  8, .check_relay = false},  // CRUISE_BUTTONS SET/MAIN/LFA press, only with ALT_EXP_STOCK_AUTO_CRUISE
    {0x165, 0, 24, .check_relay = false},  // SPAS1 turn signal frame, only with CANFD_SPAS_BLINKER (hyundai_canfd_spas_host_allowed)
    {0x16A, 0, 32, .check_relay = false},  // SPAS2 turn signal frame, only with CANFD_SPAS_BLINKER
    // KOVA kova_lfagreen3_1208: only with ALT_EXP_STOCK_LFA_GREEN (hyundai_canfd_touch_copy_ok, hyundai_canfd_lfahda_tx_kept)
    {0x2AF, 2,  8, .check_relay = false},  // hands-on copy towards the camera
    {0x1E0, 0, 16, .check_relay = false},  // LFAHDA_CLUSTER copy, kept (hyundai_canfd_lfahda_fwd_replace)
    // KOVA kova_ldwvib_1209: only with ALT_EXP_LANE_DEPARTURE_HAPTIC (hyundai_canfd_ldw_host_valid, hyundai_canfd_ldw_tx_kept)
    {0x162, 0, 32, .check_relay = false},  // CCNC_0x162 copy, kept (hyundai_canfd_ldw_fwd_replace: the VIBRATE bit only)
    // KOVA kova_adrvhold2_1209: only with CANFD_ADRV_BLINK_HOLD (hyundai_canfd_adrv_hold_host_valid, hyundai_canfd_adrv_hold_tx_kept)
    {0x1EA, 0, 32, .check_relay = false},  // ADRV_0x1ea copy, kept (hyundai_canfd_adrv_fwd_replace: the hold bits only)
  };

  static const CanMsg HYUNDAI_CANFD_ANGLE_STEERING_LONG_TX_MSGS[] = {
    {0xCB,  0, 24, .check_relay = true},   // LFA_ALT
    {0xEA,  2, 24, .check_relay = true},   // camera MDPS mirror
    {0x1A0, 0, 32, .check_relay = true},   // SCC_CONTROL
    {0x161, 0, 32, .check_relay = false},  // CCNC_0x161 copy, kept (hyundai_canfd_ccnc_tx_kept, hyundai_canfd_ccnc_fwd_replace)
    {0x1CF, 2,  8, .check_relay = false},  // CRUISE_BUTTONS MAIN/LFA/SET press, only with ALT_EXP_STOCK_HDA_SYNC (kept, see
                                           // hyundai_canfd_fwd_replace_hook)
    {0x12A, 0, 16, .check_relay = false},  // LFA copy without the hands-off warning, only with ALT_EXP_STOCK_HANDS_OFF_CLEAR
    {0x4A3, 2,  8, .check_relay = false},  // navigation road info copy (highway class), only with ALT_EXP_STOCK_HDA_ROAD
    {0x4B9, 2,  8, .check_relay = false},  // carrot 0x4B9 wake up frames, only with ALT_EXP_STOCK_HDA_SYNC (hyundai_canfd_4b9_allowed)
    {0x165, 0, 24, .check_relay = false},  // SPAS1 turn signal frame, only with CANFD_SPAS_BLINKER (hyundai_canfd_spas_host_allowed)
    {0x16A, 0, 32, .check_relay = false},  // SPAS2 turn signal frame, only with CANFD_SPAS_BLINKER
    // KOVA kova_lfagreen3_1208: only with ALT_EXP_STOCK_LFA_GREEN (hyundai_canfd_touch_copy_ok, hyundai_canfd_lfahda_tx_kept)
    {0x2AF, 2,  8, .check_relay = false},  // hands-on copy towards the camera
    {0x1E0, 0, 16, .check_relay = false},  // LFAHDA_CLUSTER copy, kept (hyundai_canfd_lfahda_fwd_replace)
    // KOVA kova_ldwvib_1209: only with ALT_EXP_LANE_DEPARTURE_HAPTIC (hyundai_canfd_ldw_host_valid, hyundai_canfd_ldw_tx_kept)
    {0x162, 0, 32, .check_relay = false},  // CCNC_0x162 copy, kept (hyundai_canfd_ldw_fwd_replace: the VIBRATE bit only)
    // KOVA kova_adrvhold2_1209: only with CANFD_ADRV_BLINK_HOLD (hyundai_canfd_adrv_hold_host_valid, hyundai_canfd_adrv_hold_tx_kept)
    {0x1EA, 0, 32, .check_relay = false},  // ADRV_0x1ea copy, kept (hyundai_canfd_adrv_fwd_replace: the hold bits only)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true},  // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

  // ADRV_0x160 is checked for relay malfunction
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \
    {0x165, 0, 24, .check_relay = false}, /* SPAS1 turn signal frame, only with CANFD_SPAS_BLINKER */ \
    {0x16A, 0, 32, .check_relay = false}, /* SPAS2 turn signal frame, only with CANFD_SPAS_BLINKER */ \

  hyundai_common_init(param);

  safety_setup.hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  safety_setup.hyundai_canfd_lka_steer_msg_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT);
  safety_setup.hyundai_canfd_angle_steering = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ANGLE_STEERING);
  // the turn signal frames go to the car bus, bus 0 only on the camera SCC harness
  safety_setup.hyundai_canfd_spas_blinker = GET_FLAG(param, HYUNDAI_PARAM_CANFD_SPAS_BLINKER) && safety_setup.hyundai_camera_scc &&
                                             !safety_setup.hyundai_canfd_lka_steer_msg;
  // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the driver's turn signal hold by ADRV_0x1ea, only with
  // the turn signal frames on angle steering. KOVA kova_adrvhold2_1209: 깜빡이 비트·각도 조향일 때만.
  safety_setup.hyundai_canfd_adrv_blink_hold = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ADRV_BLINK_HOLD) &&
                                               safety_setup.hyundai_canfd_spas_blinker && safety_setup.hyundai_canfd_angle_steering;
  // KOVA kova_caricons_1223b (janpoo 12/23 14:55:38 'D', 15:56:39 '사용자 설정없이') + kova_caricons_1223d (21:43:07 '사용자 설정에서
  // 다시 빼자'): the cluster white box as a white car and the gray box as a gray car (hyundai_canfd_ccnc_162_car_icons), only on
  // angle steering; kovapilot sets the bit every start on a supported car (no setting).
  // KOVA kova_caricons_1223b·1223d: 계기판 흰 네모→흰 승용·회색 네모→회색 승용, 각도 조향일 때만(지원 차면 kovapilot 이 시동마다 세움, 설정 없음).
  safety_setup.hyundai_canfd_ccnc_car_icons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_CCNC_CAR_ICONS) &&
                                              safety_setup.hyundai_canfd_angle_steering;

  if (safety_setup.hyundai_canfd_angle_steering &&
      (!safety_setup.hyundai_camera_scc || safety_setup.hyundai_canfd_lka_steer_msg || safety_setup.hyundai_canfd_alt_buttons ||
       !safety_setup.hyundai_ev_gas_signal)) {
    return (safety_config){NULL, 0, NULL, 0, true};  // NOLINT(readability/braces)
  }

  safety_config ret;
  if (safety_setup.hyundai_canfd_angle_steering) {
    static const RxCheck hyundai_canfd_angle_rx_checks[] = {
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      {.msg = {{0xCB, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    // openpilot longitudinal also reads the stock camera cluster frame CCNC_0x161 (20 Hz), the reference for
    // host copies made without control authority (hyundai_canfd_ccnc_display_only)
    static const RxCheck hyundai_canfd_angle_long_rx_checks[] = {
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      {.msg = {{0xCB, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x161, 2, 32, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    // ALT_EXP_STOCK_HANDS_OFF_CLEAR (set before the safety mode) also reads the stock camera LFA 0x12A (100 Hz), the
    // reference for the host copy without the hands-off warning. Without the flag at init no copy can pass.
    static const RxCheck hyundai_canfd_angle_hands_off_rx_checks[] = {
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      {.msg = {{0xCB, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x12A, 2, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    static const RxCheck hyundai_canfd_angle_long_hands_off_rx_checks[] = {
      HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      {.msg = {{0xCB, 2, 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x161, 2, 32, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{0x12A, 2, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    const bool hands_off_clear = hyundai_canfd_stock_hands_off_clear_enabled();
    if (safety_setup.hyundai_longitudinal && hands_off_clear) {
      ret = BUILD_SAFETY_CFG(hyundai_canfd_angle_long_hands_off_rx_checks, HYUNDAI_CANFD_ANGLE_STEERING_LONG_TX_MSGS);
    } else if (safety_setup.hyundai_longitudinal) {
      ret = BUILD_SAFETY_CFG(hyundai_canfd_angle_long_rx_checks, HYUNDAI_CANFD_ANGLE_STEERING_LONG_TX_MSGS);
    } else if (hands_off_clear) {
      ret = BUILD_SAFETY_CFG(hyundai_canfd_angle_hands_off_rx_checks, HYUNDAI_CANFD_ANGLE_STEERING_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(hyundai_canfd_angle_rx_checks, HYUNDAI_CANFD_ANGLE_STEERING_TX_MSGS);
    }
  } else if (safety_setup.hyundai_longitudinal) {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      static const RxCheck hyundai_canfd_lka_steer_msg_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      ret = BUILD_SAFETY_CFG(hyundai_canfd_lka_steer_msg_long_rx_checks, HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS);
    } else {
      // Longitudinal checks for LFA steering
      static const RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(true)
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
      }

      if (safety_setup.hyundai_camera_scc) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
      }
    }
  } else {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      // Does not use the alt buttons message
      static const RxCheck hyundai_canfd_lka_steer_msg_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_rx_checks, ret);
      if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS, ret);
      }
    } else if (!safety_setup.hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static const RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
      }
    } else {
      // *** LFA steering checks ***
      // Camera sends SCC messages on LFA steering cars.
      // Both button messages exist on some platforms, so we ensure we track the correct one using flag
      static const RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
      }
    }
  }

  return ret;
}

static const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .rx_unchecked = hyundai_canfd_rx_unchecked_hook,
  .tx = hyundai_canfd_tx_hook,
  .fwd = hyundai_canfd_fwd_hook,
  .tx_kept = hyundai_canfd_tx_kept_hook,
  .rx_tx = hyundai_canfd_rx_tx_hook,
  .fwd_replace = hyundai_canfd_fwd_replace_hook,
  .fwd_replace_addr = 0x1CFU,
  .fwd_replace_rx_bus = 0U,
  .fwd_replace_host_bus = 2U,
  .fwd_replace_addr2 = 0x161U,  // kova_txfix_1202: the camera cluster frame towards the cluster (hyundai_canfd_ccnc_fwd_replace)
  .fwd_replace_rx_bus2 = 2U,
  .fwd_replace_host_bus2 = 0U,
  .fwd_replace_addr3 = 0x1EAU,  // kova_hdaset_1202: the camera ADRV_0x1ea towards the cluster (hyundai_canfd_adrv_fwd_replace)
  .fwd_replace_rx_bus3 = 2U,
  // KOVA kova_adrvhold2_1209: with the flag the host ADRV_0x1ea copy (bus 0) only gives the hold bits (hyundai_canfd_adrv_hold_tx_kept).
  // KOVA kova_adrvhold2_1209: 비트 켬이면 0x1EA 사본(버스 0)은 유지 비트만 줌 — 나가지 않음.
  .fwd_replace_host3 = hyundai_canfd_adrv_hold_source,
  // KOVA kova_lfagreen3_1208: the camera LFAHDA_CLUSTER towards the cluster with the kept host LFA_ICON (ALT_EXP_STOCK_LFA_GREEN)
  .fwd_replace_addr4 = 0x1E0U,
  .fwd_replace_rx_bus4 = 2U,
  .fwd_replace_host_bus4 = 0U,
  // KOVA kova_ldwvib_1209: the fifth, the camera CCNC_0x162 towards the car (hyundai_canfd_ldw_fwd_replace). KOVA: 다섯째 0x162
  .fwd_replace_addr5 = 0x162U,
  .fwd_replace_rx_bus5 = 2U,
  .fwd_replace_host_bus5 = 0U,
  // KOVA kova_ioniq5mdpslka_1226: the sixth, the car MDPS towards the camera (hyundai_canfd_mdps_fwd_replace), no host frame.
  // KOVA kova_ioniq5mdpslka_1226: 여섯째 0xEA(버스 0 → 카메라), 호스트 사본 없음
  .fwd_replace_addr6 = 0xEAU,
  .fwd_replace_rx_bus6 = 0U,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_CANFD_H
