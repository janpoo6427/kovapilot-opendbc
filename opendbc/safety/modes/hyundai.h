#ifndef SAFETY_MODES_HYUNDAI_H
#define SAFETY_MODES_HYUNDAI_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_LIMITS(steer, rate_up, rate_down) { \
  .max_torque = (steer), \
  .max_rate_up = (rate_up), \
  .max_rate_down = (rate_down), \
  .max_rt_delta = 112, \
  .driver_torque_allowance = 50, \
  .driver_torque_multiplier = 2, \
  .type = TorqueDriverLimited, \
   /* the EPS faults when the steering angle is above a certain threshold for too long. to prevent this, */ \
   /* we allow setting CF_Lkas_ActToi bit to 0 while maintaining the requested torque value for two consecutive frames */ \
  .min_valid_request_frames = 89, \
  .max_invalid_request_frames = 2, \
  .min_valid_request_rt_interval = 810000,  /* 810ms; a ~10% buffer on cutting every 90 frames */ \
  .has_steer_req_tolerance = true, \
}

static const LongitudinalLimits HYUNDAI_LONG_LIMITS = {
  .max_accel = 200,   // 1/100 m/s2
  .min_accel = -350,  // 1/100 m/s2
};

#define HYUNDAI_COMMON_TX_MSGS(scc_bus) \
  {0x340, 0,       8, .check_relay = true},   /* LKAS11 Bus 0                              */ \
  {0x4F1, (scc_bus), 4, .check_relay = false},  /* CLU11 Bus 0 (radar-SCC) or 2 (camera-SCC) */ \
  {0x485, 0,       4, .check_relay = true},   /* LFAHDA_MFC Bus 0                          */ \

#define HYUNDAI_LONG_COMMON_TX_MSGS(scc_bus) \
  HYUNDAI_COMMON_TX_MSGS(scc_bus) \
  {0x420, 0,       8, .check_relay = true},   /* SCC11 Bus 0       */ \
  {0x421, 0,       8, .check_relay = true},   /* SCC12 Bus 0       */ \
  {0x50A, 0,       8, .check_relay = true},   /* SCC13 Bus 0       */ \
  {0x389, 0,       8, .check_relay = true},   /* SCC14 Bus 0       */ \
  {0x4A2, 0,       2, .check_relay = false},  /* FRT_RADAR11 Bus 0 */ \

#define HYUNDAI_COMMON_RX_CHECKS                                                                                                       \
  {.msg = {{0x260, 0, 8, 100U, .max_counter = 3U, .ignore_quality_flag = true},                                                         \
           {0x371, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}},                  \
  {.msg = {{0x251, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},            \
  {.msg = {{0x4F1, 0, 4, 50U, .ignore_checksum = true, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                \

// WHL_SPD11 and TCS13
#define HYUNDAI_WHL_SPD_TCS_RX_CHECKS                                                                                                  \
  {.msg = {{0x386, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                        \
  {.msg = {{0x394, 0, 8, 100U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                         \

// older hyundai models have no counters and checksums on WHL_SPD11 and TCS13
#define HYUNDAI_LEGACY_WHL_SPD_TCS_RX_CHECKS                                                                                           \
  {.msg = {{0x386, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},           \
  {.msg = {{0x394, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},           \

#define HYUNDAI_SCC12_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x421, (scc_bus), 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define HYUNDAI_FCEV_GAS_ADDR_CHECK \
  {.msg = {{0x91,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

static const CanMsg HYUNDAI_TX_MSGS[] = {
  HYUNDAI_COMMON_TX_MSGS(0)
};

static uint8_t hyundai_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == 0x260U) {
    cnt = (msg->data[7] >> 4) & 0x3U;
  }
  if (msg->addr == 0x386U) {
    cnt = ((msg->data[3] >> 6) << 2) | (msg->data[1] >> 6);
  }
  if (msg->addr == 0x394U) {
    cnt = (msg->data[1] >> 5) & 0x7U;
  }
  if (msg->addr == 0x421U) {
    cnt = msg->data[7] & 0xFU;
  }
  if (msg->addr == 0x4F1U) {
    cnt = (msg->data[3] >> 4) & 0xFU;
  }
  return cnt;
}

static uint32_t hyundai_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x260U) {
    chksum = msg->data[7] & 0xFU;
  }
  if (msg->addr == 0x386U) {
    chksum = ((msg->data[7] >> 6) << 2) | (msg->data[5] >> 6);
  }
  if (msg->addr == 0x394U) {
    chksum = msg->data[6] & 0xFU;
  }
  if (msg->addr == 0x421U) {
    chksum = msg->data[7] >> 4;
  }
  return chksum;
}

static uint32_t hyundai_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == 0x386U) {
    // count the bits
    for (int i = 0; i < 8; i++) {
      uint8_t b = msg->data[i];
      // exclude checksum and counter, the top two bits of odd bytes
      const int bit_count = ((i % 2) == 0) ? 8 : 6;
      for (int j = 0; j < bit_count; j++) {
        chksum += (b >> (uint8_t)j) & 1U;
      }
    }
    chksum = (chksum ^ 9U) & 15U;
  } else {
    // sum of nibbles
    for (int i = 0; i < 8; i++) {
      if ((msg->addr == 0x394U) && (i == 7)) {
        continue;  // exclude
      }
      uint8_t b = msg->data[i];
      if (((msg->addr == 0x260U) && (i == 7)) || ((msg->addr == 0x394U) && (i == 6)) || ((msg->addr == 0x421U) && (i == 7))) {
        b &= (msg->addr == 0x421U) ? 0x0FU : 0xF0U;  // remove checksum
      }
      chksum += (b % 16U) + (b / 16U);
    }
    chksum = (16U - (chksum %  16U)) % 16U;
  }

  return chksum;
}

// KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A):
// ALT_EXP_HYUNDAI_CAN_MAIN_STEER (Hyundai/Kia CAN with stock longitudinal, card sets it on the supported cars, no setting): the
// cruise MAIN is the steering switch. The radar or camera SCC MAIN (SCC11 MainMode_ACC, the SCC12 bus) turning on within
// HYUNDAI_CAN_MAIN_PRESS_US after a driver MAIN press (the cluster CLU11 on bus 0; our copies are not received) is a driver
// engagement of always-on lateral like the CAN FD LFA button, and so is the LFA button (BCM_PO_11 LDA_BTN, 0x391 bit 4); after
// an accepted host MAIN copy only with a setting flag (ALT_EXP_ALWAYS_ON_LATERAL or ALT_EXP_STOCK_AUTO_CRUISE, set only with
// those settings on). The MAIN turning off ends it. The host may press MAIN while the MAIN is off and SET
// (ALT_EXP_STOCK_AUTO_CRUISE) while it is on, the form of hyundai_canfd_stock_auto_cruise_press. Without the flag: as before.
// KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치. 운전자 MAIN(계기판 CLU11)·LFA 뒤 레이더 MAIN 켜짐 = 항시 조향 운전자 켬, 콤마 MAIN 사본
// 뒤 켜짐은 설정 비트(1024·512)일 때만, MAIN 꺼짐 = 끔. 콤마 MAIN·SET 사본은 CAN FD 자동 크루즈 사본 꼴. 비트 없으면 그대로.
#define HYUNDAI_CAN_MAIN_PRESS_US 1000000U       // a MAIN press this soon before the MAIN turns on turned it on
#define HYUNDAI_CAN_AUTO_CRUISE_GAS_US 500000U   // the accelerator pressed or released this recently (CAN FD the same)
#define HYUNDAI_CAN_PRESS_GAP_US 1000000U        // a new host press this long after the start of the last (CAN FD the same)
#define HYUNDAI_CAN_PRESS_COPIES 3U              // host copies per press (CAN FD the same)
#define HYUNDAI_CAN_PRESS_MAIN 1U
#define HYUNDAI_CAN_PRESS_SET 2U

static bool hyundai_can_main_steer_enabled(void) {
  return !safety_setup.hyundai_longitudinal &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_HYUNDAI_CAN_MAIN_STEER) != 0U);
}

// our MAIN press and the steering after it: with always-on steering or the automatic cruise on
static bool hyundai_can_auto_main_enabled(void) {
  const uint32_t setting_flags = ALT_EXP_ALWAYS_ON_LATERAL | ALT_EXP_STOCK_AUTO_CRUISE;
  return hyundai_can_main_steer_enabled() && ((((uint32_t)safety_setup.alternative_experience) & setting_flags) != 0U);
}

// our SET press: with the automatic cruise on
static bool hyundai_can_auto_set_enabled(void) {
  return hyundai_can_main_steer_enabled() &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_AUTO_CRUISE) != 0U);
}

static bool hyundai_can_recent(const bool seen, const uint32_t ts, const uint32_t window_us) {
  return seen && (safety_get_ts_elapsed(safety_ts, ts) < window_us);
}

// The host MAIN copy (the MAIN bit, no cruise button) while the MAIN is off, standing still or at the accelerator moment, and the
// SET copy (SET, no MAIN bit) while the MAIN is on at the accelerator moment; both only with the cruise off, the brake released
// and the last cluster frame idle, at most HYUNDAI_CAN_PRESS_COPIES copies per press and a new press HYUNDAI_CAN_PRESS_GAP_US
// after the start of the last one. An accepted SET copy is the recent cruise button for the SCC12 rising edge, like a driver SET.
static bool hyundai_can_auto_cruise_press(const CANPacket_t *msg) {
  bool ok = false;
  if (hyundai_can_main_steer_enabled() && safety.hyundai_can_main_seen) {
    const uint8_t button = msg->data[0] & 0x7U;
    const bool main_bit = GET_BIT(msg, 3U);
    const bool gas_recent = safety.gas_pressed ||
                            hyundai_can_recent(safety.hyundai_gas_seen, safety.hyundai_gas_ts, HYUNDAI_CAN_AUTO_CRUISE_GAS_US);
    const bool standstill = !safety.vehicle_moving;
    const bool main_press = main_bit && (button == 0U) && hyundai_can_auto_main_enabled() && !safety.hyundai_scc_main_on &&
                            (gas_recent || standstill);
    const bool set_press = !main_bit && (button == HYUNDAI_BTN_SET) && hyundai_can_auto_set_enabled() &&
                           safety.hyundai_scc_main_on && gas_recent;
    const uint8_t kind = main_press ? HYUNDAI_CAN_PRESS_MAIN : HYUNDAI_CAN_PRESS_SET;
    ok = (main_press || set_press) && !safety.cruise_engaged_prev && !safety.brake_pressed && safety.hyundai_can_cluster_idle;
    if (ok) {
      const bool new_press = (safety.hyundai_can_press_copies == 0U) ||
                             (safety_get_ts_elapsed(safety_ts, safety.hyundai_can_press_start_ts) >= HYUNDAI_CAN_PRESS_GAP_US);
      if (new_press) {
        safety.hyundai_can_press_copies = 0U;
        safety.hyundai_can_press_start_ts = safety_ts;
        safety.hyundai_can_press_kind = kind;
      }
      ok = (safety.hyundai_can_press_copies < HYUNDAI_CAN_PRESS_COPIES) && (safety.hyundai_can_press_kind == kind);
    }
    if (ok) {
      safety.hyundai_can_press_copies++;
      if (main_press) {
        safety.hyundai_can_host_main_seen = true;
        safety.hyundai_can_host_main_ts = safety_ts;
      } else {
        safety.hyundai_last_button_interaction = 0U;
      }
    }
  }
  return ok;
}

// SCC11 (the radar or camera SCC MAIN) and BCM_PO_11 (the LFA button) are outside the RX checks
static void hyundai_rx_unchecked_hook(const CANPacket_t *msg) {
  if (hyundai_can_main_steer_enabled()) {
    if (msg_matches(msg, 0x420U, safety_setup.hyundai_camera_scc ? 2U : 0U)) {
      const bool main_on = GET_BIT(msg, 0U);
      if (main_on && !safety.hyundai_scc_main_on && safety.hyundai_can_main_seen) {
        const bool driver = hyundai_can_recent(safety.hyundai_can_driver_main_seen, safety.hyundai_can_driver_main_ts,
                                               HYUNDAI_CAN_MAIN_PRESS_US);
        const bool host = hyundai_can_recent(safety.hyundai_can_host_main_seen, safety.hyundai_can_host_main_ts,
                                             HYUNDAI_CAN_MAIN_PRESS_US);
        if (driver || (host && hyundai_can_auto_main_enabled())) {
          safety.lateral_engaged = true;
        }
      }
      if (!main_on && safety.hyundai_scc_main_on) {
        safety.lateral_engaged = false;
      }
      safety.hyundai_scc_main_on = main_on;
      safety.hyundai_can_main_seen = true;
    }
    // the LFA button is a driver engagement for always-on lateral, like the CAN FD LFA button (hyundai_canfd.h)
    if (msg_matches(msg, 0x391U, 0U) && GET_BIT(msg, 4U)) {
      safety.lateral_engaged = true;
    }
  }
}

// KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
// ALT_EXP_HYUNDAI_CAN_MAIN_STEER with openpilot longitudinal (Hyundai/Kia CAN, radar disabled or camera SCC): the openpilot MAIN
// of the host (opendbc car/hyundai/can_oplong_main.py) is kept here too. It starts on only with a setting flag (ALT_EXP_ALWAYS_ON_LATERAL
// or ALT_EXP_PEDAL_RESUME, set only with those settings on); a driver MAIN press (the cluster CLU11 on bus 0) toggles it the CAN FD way
// (hyundai_canfd_main_cruise: a press while openpilot is engaged is always a MAIN off); the host turning it on again (its SCC11
// MainMode_ACC 0 to 1 without a driver press, in Park) is followed only standing still - moving, panda keeps it off and the host
// gets no authority, the frame itself is not refused. The MAIN off ends controls and always-on lateral at once and allows nothing
// (SET, RES and the pedals, decision 1 A). The driver MAIN turning it on is a driver engagement of always-on lateral (moving only,
// torque limits unchanged); after the host MAIN (the start or Park) only with a setting flag at an accelerator press or release (the
// host steers from the first one 20 s into Drive). With ALT_EXP_PEDAL_RESUME the pedals re-allow controls the CAN FD way
// (hyundai_canfd_pedal_resume: brake release, accelerator press, hold or release, TCS13 ACCEnable 0, no CANCEL since SET or RES,
// brake released, the MAIN on). Without the flag: as before.
// KOVA kova_canmain2_1210: openpilot 종방향 CAN MAIN 상태(콤마와 같음). 시작 = 설정 비트(1024·2048) 있을 때만 켜짐, 운전자 MAIN 누름마다
// KOVA kova_canmain2_1210: 토글(CAN FD 꼴), 콤마 다시 켬(SCC11 0→1)은 서 있을 때만, MAIN 꺼짐 = 허락 끔·SET·RES·페달 0(①A), 운전자
// KOVA kova_canmain2_1210: MAIN 켬 = 조향 허락, 콤마 MAIN 뒤 조향 = 설정 비트 ∧ 가속 페달 때, 2048 이면 페달 허락(CAN FD 꼴). 비트 없으면 그대로.
static bool hyundai_can_oplong_main_enabled(void) {
  return safety_setup.hyundai_longitudinal &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_HYUNDAI_CAN_MAIN_STEER) != 0U);
}

// a setting that starts the MAIN on: always-on steering or the automatic cruise
static bool hyundai_can_oplong_setting_on(void) {
  const uint32_t setting_flags = ALT_EXP_ALWAYS_ON_LATERAL | ALT_EXP_PEDAL_RESUME;
  return hyundai_can_oplong_main_enabled() && ((((uint32_t)safety_setup.alternative_experience) & setting_flags) != 0U);
}

static bool hyundai_can_pedal_resume_enabled(void) {
  return hyundai_can_oplong_main_enabled() &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_PEDAL_RESUME) != 0U);
}

// hyundai_canfd_pedal_resume: a driver pedal moment re-allows controls with cruise available (TCS13 ACCEnable 0), no CANCEL since
// the last SET or RES, the brake released and the MAIN on
static void hyundai_can_pedal_resume(const bool pedal_edge) {
  if (pedal_edge && safety.acc_main_on && !safety.hyundai_pedal_resume_blocked && !safety.brake_pressed &&
      !safety.hyundai_driver_main_off) {
    enter_controls();
  }
}

// the cluster CLU11 frame: the driver MAIN toggle, nothing allowed while the MAIN is off, and the pedal resume CANCEL block
static void hyundai_can_oplong_main_buttons(const bool main_button, const uint8_t cruise_button, const uint8_t cruise_button_prev) {
  if (main_button && !safety.hyundai_main_button_prev) {
    safety.hyundai_driver_main_off = safety.heartbeat_engaged || !safety.hyundai_driver_main_off;
    safety.lateral_engaged = !safety.hyundai_driver_main_off;
  }
  safety.hyundai_main_button_prev = main_button;
  if (safety.hyundai_driver_main_off) {
    exit_controls();
    safety.lateral_engaged = false;
  }
  if (hyundai_can_pedal_resume_enabled()) {
    if (cruise_button == HYUNDAI_BTN_CANCEL) {
      safety.hyundai_pedal_resume_blocked = true;
    } else if ((cruise_button != cruise_button_prev) &&
               ((cruise_button_prev == HYUNDAI_BTN_SET) || (cruise_button_prev == HYUNDAI_BTN_RESUME))) {
      safety.hyundai_pedal_resume_blocked = false;
    } else {
    }
  }
}

static void hyundai_rx_hook(const CANPacket_t *msg) {
  // SCC12 is on bus 2 for camera-based SCC cars, bus 0 on all others
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x421U, safety_setup.hyundai_camera_scc ? 2U : 0U)) {
    // 2 bits: 13-14
    bool cruise_engaged = ((GET_BYTES_LE(msg, 0, 4) >> 13) & 0x3U) != 0U;
    hyundai_common_cruise_state_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x251U, 0U)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 0, 2) & 0x7ffU, 1024);
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // ACC steering wheel buttons
  if (msg_matches(msg, 0x4F1U, 0U)) {
    uint8_t cruise_button = msg->data[0] & 0x7U;
    bool main_button = GET_BIT(msg, 3U);
    const uint8_t cruise_button_prev = safety.cruise_button_prev;  // KOVA kova_canmain2_1210: before the check below updates it
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
    // KOVA kova_canmain_1209: the cluster MAIN press (the driver: our copies are not received) and the idle cluster frame
    // KOVA kova_canmain_1209: 계기판 MAIN 누름(운전자)·버튼 없는 계기판 장
    if (main_button) {
      safety.hyundai_can_driver_main_seen = true;
      safety.hyundai_can_driver_main_ts = safety_ts;
    }
    safety.hyundai_can_cluster_idle = (cruise_button == 0U) && !main_button;
    // KOVA kova_canmain2_1210: the openpilot MAIN of openpilot longitudinal CAN (nothing allowed while it is off, decision 1 A)
    // KOVA kova_canmain2_1210: openpilot 종방향 CAN MAIN 토글·꺼짐이면 허락 0(①A)·CANCEL 페달 막힘
    if (hyundai_can_oplong_main_enabled()) {
      hyundai_can_oplong_main_buttons(main_button, cruise_button, cruise_button_prev);
    }
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x371U, 0U) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = (((msg->data[4] & 0x7FU) << 1) | (msg->data[3] >> 7)) != 0U;
  } else if (msg_matches(msg, 0x371U, 0U) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = msg->data[7] != 0U;
  } else if (safety_setup.hyundai_fcev_gas_signal && msg_matches(msg, 0x91U, 0U)) {
    safety.gas_pressed = msg->data[6] != 0U;
  } else if (msg_matches(msg, 0x260U, 0U) && !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = (msg->data[7] >> 6) != 0U;
  } else {
    // not a gas message for this platform
  }

  // sample wheel speed, averaging opposite corners
  if (msg_matches(msg, 0x386U, 0U)) {
    uint32_t front_left_speed = GET_BYTES_LE(msg, 0, 2) & 0x3FFFU;
    uint32_t rear_right_speed = GET_BYTES_LE(msg, 6, 2) & 0x3FFFU;
    safety.vehicle_moving = (front_left_speed > HYUNDAI_STANDSTILL_THRSLD) || (rear_right_speed > HYUNDAI_STANDSTILL_THRSLD);
  }

  if (msg_matches(msg, 0x394U, 0U)) {
    safety.brake_pressed = ((msg->data[5] >> 5U) & 0x3U) == 0x2U;
    // KOVA kova_canmain2_1210: ALT_EXP_PEDAL_RESUME on openpilot longitudinal CAN, the CAN FD form: TCS13 ACCEnable 0 (byte 5
    // bits 3-4) is cruise available, the brake release a pedal moment. KOVA kova_canmain2_1210: ACCEnable 0 = 크루즈 가능, 브레이크 뗌
    if (hyundai_can_pedal_resume_enabled()) {
      safety.acc_main_on = ((msg->data[5] >> 3U) & 0x3U) == 0U;
      if (!safety.acc_main_on) {
        exit_controls();
      }
      hyundai_can_pedal_resume(safety.brake_pressed_prev && !safety.brake_pressed);
    }
  }

  // KOVA kova_canmain_1209: the accelerator moment of our MAIN and SET copies (hyundai_can_auto_cruise_press)
  // KOVA kova_canmain_1209: 콤마 MAIN·SET 사본의 가속 페달 때
  if (safety.gas_pressed) {
    safety.hyundai_gas_seen = true;
    safety.hyundai_gas_ts = safety_ts;
  }

  // KOVA kova_canmain2_1210: openpilot longitudinal CAN, the accelerator moment of this platform's gas frame: always-on lateral
  // after the host MAIN (a setting flag, the MAIN on) and the pedal resume (ALT_EXP_PEDAL_RESUME, the CAN FD form)
  // KOVA kova_canmain2_1210: 가속 페달 때 — 콤마 MAIN 뒤 조향 허락(설정 비트·MAIN 켜짐), 2048 이면 페달 허락(누름·뗌·밟고 있음)
  // (the press or release: gas_pressed changes only in this platform's gas frame, gas_pressed_prev is the value before this frame;
  // the held accelerator re-allows in the gas frames of these cars, bus 0 0x371, 0x91 or 0x260, like CAN FD in its gas frames)
  if (hyundai_can_oplong_main_enabled()) {
    const bool gas_edge = safety.gas_pressed_prev != safety.gas_pressed;
    if (gas_edge && !safety.hyundai_driver_main_off && hyundai_can_oplong_setting_on()) {
      safety.lateral_engaged = true;
    }
    const bool gas_frame = (msg->bus == 0U) && ((msg->addr == 0x371U) || (msg->addr == 0x91U) || (msg->addr == 0x260U));
    if (gas_frame && hyundai_can_pedal_resume_enabled()) {
      hyundai_can_pedal_resume(gas_edge || safety.gas_pressed);
    }
  }
}

static bool hyundai_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS = HYUNDAI_LIMITS(384, 3, 7);
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS_ALT = HYUNDAI_LIMITS(270, 2, 3);
  const TorqueSteeringLimits HYUNDAI_STEERING_LIMITS_ALT_2 = HYUNDAI_LIMITS(170, 2, 3);

  bool tx = true;

  // FCA11: Block any potential actuation
  if (msg->addr == 0x38DU) {
    uint8_t CR_VSM_DecCmd = msg->data[1];
    bool FCA_CmdAct = GET_BIT(msg, 20U);
    bool CF_VSM_DecCmdAct = GET_BIT(msg, 31U);

    if ((CR_VSM_DecCmd != 0U) || FCA_CmdAct || CF_VSM_DecCmdAct) {
      tx = false;
    }
  }

  // KOVA kova_canmain2_1210: the host SCC11 MainMode_ACC (byte 0 bit 0) of openpilot longitudinal CAN: its MAIN turning on without
  // a driver press (in Park) is followed only standing still; the frame itself is not refused
  // KOVA kova_canmain2_1210: 콤마 SCC11 MAIN 0→1(운전자 누름 없이) = 서 있을 때만 따름, 장은 거절 0
  if ((msg->addr == 0x420U) && hyundai_can_oplong_main_enabled()) {
    const bool host_main = GET_BIT(msg, 0U);
    if (host_main && !safety.hyundai_scc_main_on && safety.hyundai_driver_main_off && !safety.vehicle_moving) {
      safety.hyundai_driver_main_off = false;
    }
    safety.hyundai_scc_main_on = host_main;
  }

  // ACCEL: safety check
  if (msg->addr == 0x421U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 3, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 4, 2) >> 5, 1023);

    uint8_t aeb_decel_cmd = msg->data[2];
    bool aeb_req = GET_BIT(msg, 54U);
    bool aeb_stop_req = GET_BIT(msg, 55U);

    const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
    const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
    bool violation = raw_violation || val_violation;
    if ((aeb_decel_cmd != 0U) || aeb_req || aeb_stop_req) {
      violation = true;
    }

    if (violation) {
      tx = false;
    }
  }

  // LKA STEER: safety check
  if (msg->addr == 0x340U) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 0, 4) >> 16) & 0x7ffU, 1024);
    bool steer_req = GET_BIT(msg, 27U);

    const TorqueSteeringLimits limits = safety_setup.hyundai_alt_limits_2 ? HYUNDAI_STEERING_LIMITS_ALT_2 :
                                        safety_setup.hyundai_alt_limits ? HYUNDAI_STEERING_LIMITS_ALT : HYUNDAI_STEERING_LIMITS;

    if (steer_torque_cmd_checks(desired_torque, steer_req, limits)) {
      tx = false;
    }
  }

  // UDS: Only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if (msg->addr == 0x7D0U) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // BUTTONS: used for resume spamming and cruise cancellation
  if ((msg->addr == 0x4F1U) && !safety_setup.hyundai_longitudinal) {
    uint8_t button = msg->data[0] & 0x7U;

    bool allowed_resume = (button == 1U) && safety.controls_allowed;
    bool allowed_cancel = (button == 4U) && safety.cruise_engaged_prev;
    if (!(allowed_resume || allowed_cancel)) {
      tx = false;
    }
    // KOVA kova_canmain_1209: our MAIN and SET press copies (ALT_EXP_HYUNDAI_CAN_MAIN_STEER)
    // KOVA kova_canmain_1209: 콤마 MAIN·SET 누름 사본
    if (!tx) {
      tx = hyundai_can_auto_cruise_press(msg);
    }
  }

  return tx;
}

static safety_config hyundai_init(uint16_t param) {
  static const CanMsg HYUNDAI_LONG_TX_MSGS[] = {
    HYUNDAI_LONG_COMMON_TX_MSGS(0)
    {0x38D, 0, 8, .check_relay = false},  // FCA11 Bus 0
    {0x483, 0, 8, .check_relay = false},  // FCA12 Bus 0
    {0x7D0, 0, 8, .check_relay = false},  // radar UDS TX addr Bus 0 (for radar disable)
  };

  static const CanMsg HYUNDAI_CAMERA_SCC_TX_MSGS[] = {
    HYUNDAI_COMMON_TX_MSGS(2)
  };

  static const CanMsg HYUNDAI_CAMERA_SCC_LONG_TX_MSGS[] = {
    HYUNDAI_LONG_COMMON_TX_MSGS(2)
  };

  hyundai_common_init(param);
  safety_setup.hyundai_legacy = false;

  safety_config ret;
  if (safety_setup.hyundai_longitudinal) {
    // Use CLU11 (buttons) to manage controls allowed instead of SCC cruise state
    static const RxCheck hyundai_long_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
    };

    static const RxCheck hyundai_fcev_long_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      HYUNDAI_FCEV_GAS_ADDR_CHECK
    };

    if (safety_setup.hyundai_fcev_gas_signal) {
      SET_RX_CHECKS(hyundai_fcev_long_rx_checks, ret);
    } else {
      SET_RX_CHECKS(hyundai_long_rx_checks, ret);
    }
    if (safety_setup.hyundai_camera_scc) {
      SET_TX_MSGS(HYUNDAI_CAMERA_SCC_LONG_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(HYUNDAI_LONG_TX_MSGS, ret);
    }
  } else if (safety_setup.hyundai_camera_scc) {
    static const RxCheck hyundai_cam_scc_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      HYUNDAI_SCC12_ADDR_CHECK(2)
    };

    ret = BUILD_SAFETY_CFG(hyundai_cam_scc_rx_checks, HYUNDAI_CAMERA_SCC_TX_MSGS);
  } else {
    static const RxCheck hyundai_rx_checks[] = {
       HYUNDAI_COMMON_RX_CHECKS
       HYUNDAI_WHL_SPD_TCS_RX_CHECKS
       HYUNDAI_SCC12_ADDR_CHECK(0)
    };

    static const RxCheck hyundai_fcev_rx_checks[] = {
      HYUNDAI_COMMON_RX_CHECKS
      HYUNDAI_WHL_SPD_TCS_RX_CHECKS
      HYUNDAI_SCC12_ADDR_CHECK(0)
      HYUNDAI_FCEV_GAS_ADDR_CHECK
    };

    SET_TX_MSGS(HYUNDAI_TX_MSGS, ret);
    if (safety_setup.hyundai_fcev_gas_signal) {
      SET_RX_CHECKS(hyundai_fcev_rx_checks, ret);
    } else {
      SET_RX_CHECKS(hyundai_rx_checks, ret);
    }
  }
  // KOVA kova_canmain2_1210: the openpilot MAIN of openpilot longitudinal CAN starts on only with a setting flag (the host the same)
  // KOVA kova_canmain2_1210: MAIN 시작 = 설정 비트(1024·2048) 있을 때만 켜짐(콤마와 같음)
  if (hyundai_can_oplong_main_enabled()) {
    safety.hyundai_driver_main_off = !hyundai_can_oplong_setting_on();
  }
  return ret;
}

static safety_config hyundai_legacy_init(uint16_t param) {
  // older hyundai models have less checks due to missing counters and checksums
  static const RxCheck hyundai_legacy_rx_checks[] = {
    HYUNDAI_COMMON_RX_CHECKS
    HYUNDAI_LEGACY_WHL_SPD_TCS_RX_CHECKS
    HYUNDAI_SCC12_ADDR_CHECK(0)
  };

  hyundai_common_init(param);
  safety_setup.hyundai_legacy = true;
  safety_setup.hyundai_longitudinal = false;
  safety_setup.hyundai_camera_scc = false;
  return BUILD_SAFETY_CFG(hyundai_legacy_rx_checks, HYUNDAI_TX_MSGS);
}

static const safety_hooks hyundai_hooks = {
  .init = hyundai_init,
  .rx = hyundai_rx_hook,
  .rx_unchecked = hyundai_rx_unchecked_hook,  // KOVA kova_canmain_1209: SCC11·BCM_PO_11
  .tx = hyundai_tx_hook,
  .get_counter = hyundai_get_counter,
  .get_checksum = hyundai_get_checksum,
  .compute_checksum = hyundai_compute_checksum,
};

static const safety_hooks hyundai_legacy_hooks = {
  .init = hyundai_legacy_init,
  .rx = hyundai_rx_hook,
  .rx_unchecked = hyundai_rx_unchecked_hook,  // KOVA kova_canmain_1209: SCC11·BCM_PO_11
  .tx = hyundai_tx_hook,
  .get_counter = hyundai_get_counter,
  .get_checksum = hyundai_get_checksum,
  .compute_checksum = hyundai_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_H
