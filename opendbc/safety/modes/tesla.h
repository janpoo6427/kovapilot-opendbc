#ifndef SAFETY_MODES_TESLA_H
#define SAFETY_MODES_TESLA_H

#include "opendbc/safety/declarations.h"

static uint8_t tesla_get_counter(const CANPacket_t *msg) {
  // default: 0x257, 0x118, 0x145, 0x286, 0x311
  // Signal: DI_speedCounter, DI_systemStatusCounter, ESP_statusCounter, DI_locStatusCounter, UI_warningCounter
  uint8_t cnt = msg->data[1] & 0x0FU;
  if (msg->addr == 0x2b9U) {
    // Signal: DAS_controlCounter
    cnt = msg->data[6] >> 5;
  }
  if (msg->addr == 0x488U) {
    // Signal: DAS_steeringControlCounter
    cnt = msg->data[2] & 0x0FU;
  }
  if (msg->addr == 0x155U) {
    // Signal: ESP_wheelRotationCounter
    cnt = msg->data[6] >> 4;
  }
  if (msg->addr == 0x370U) {
    // Signal: EPAS3S_sysStatusCounter
    cnt = msg->data[6] & 0x0FU;
  }
  return cnt;
}

static uint32_t tesla_get_checksum_byte(const uint32_t addr) {
  // default: 0x257, 0x118, 0x145, 0x286, 0x311
  // Signal: DI_speedChecksum, DI_systemStatusChecksum, ESP_statusChecksum, DI_locStatusChecksum, UI_warningChecksum
  uint32_t checksum_byte = 0U;
  if ((addr == 0x370U) || (addr == 0x2b9U) || (addr == 0x155U)) {
    // Signal: EPAS3S_sysStatusChecksum, DAS_controlChecksum, ESP_wheelRotationChecksum
    checksum_byte = 7U;
  }
  if (addr == 0x488U) {
    // Signal: DAS_steeringControlChecksum
    checksum_byte = 3U;
  }
  return checksum_byte;
}

static uint32_t tesla_get_checksum(const CANPacket_t *msg) {
  return msg->data[tesla_get_checksum_byte(msg->addr)];
}

static uint32_t tesla_compute_checksum(const CANPacket_t *msg) {
  uint32_t checksum_byte = tesla_get_checksum_byte(msg->addr);
  uint8_t chksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
  uint32_t len = GET_LEN(msg);
  for (uint32_t i = 0U; i < len; i++) {
    if (i != checksum_byte) {
      chksum += msg->data[i];
    }
  }
  return chksum;
}

static bool tesla_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x155U) {
    valid = GET_BIT(msg, 40U);  // ESP_wheelSpeedsQF
  }
  if (msg->addr == 0x145U) {
    uint8_t user_brake_status = (msg->data[3] >> 5) & 0x03U;
    valid = (user_brake_status != 0U) && (user_brake_status != 3U);  // ESP_driverBrakeApply=NotInit_orOff, Faulty_SNA
  }
  return valid;
}

// latch a stock feature on its rising edge, unless it starts while engaged
static void tesla_latch_rising_edge(bool now, bool *prev, bool *latched, bool engaged) {
  if (now && !*prev && !engaged) {
    *latched = true;
  }
  if (!now) {
    *latched = false;
  }
  *prev = now;
}

// KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): automatic cruise step 1 on the Gen2 layout with
// ALT_EXP_STOCK_AUTO_CRUISE (the host setting engagement.auto_cruise, stock TACC and openpilot longitudinal). The host may send the
// right scroll wheel press 0x3C2 VCLEFT_switchStatus page 1 on the vehicle bus (bus 1, only in the Gen2 TX lists), only the frame
// 29 65 00 00 00 00 31 00 (the press of the 12/10 and 12/11 logs, no counter or checksum), only while DI_cruiseState is STANDBY, the
// brake is released, the accelerator is pressed or was released within TESLA_AUTO_CRUISE_GAS_US, and TESLA_AUTO_CRUISE_GAP_US after
// the last one let through and after the last real driver press frame on bus 1. Controls are still allowed only when TACC turns on
// (pcm_cruise_check). One safety mode runs at a time: its state is kept in Hyundai fields (declarations.h).
// KOVA kova_teslaautocruiseimpl_1211: Gen2 + 자동 크루즈 비트(512)일 때만 버스 1 오른쪽 휠 누름 장 하나 — 바이트 그대로·TACC 대기(1)·브레이크 뗌·
// KOVA kova_teslaautocruiseimpl_1211: 악셀 밟음 또는 뗀 지 0.5 s 안·앞 흉내·진짜 누름 뒤 1 s 넘음. 허락은 TACC 오름에서만(그대로). 칸은 현대 칸을 같이 씀.
// KOVA kova_teslabrakeresume_1220 (janpoo 12/20 21:57:38 'A', 22:02:37 '진행해', plan 1584194139782651925): or the brake was released
// while moving (ESP_vehicleStandstillSts 0, vehicle_moving) within TESLA_AUTO_CRUISE_GAS_US; every other condition as before.
// KOVA kova_teslabrakeresume_1220: 또는 달리다 브레이크를 뗀 지 0.5 s 안(그 밖 조건 그대로, 칸은 현대 칸 hyundai_cam_hda_seen/_ts 를 같이 씀).
#define TESLA_AUTO_CRUISE_GAS_US 500000U
#define TESLA_AUTO_CRUISE_GAP_US 1000000U

static bool tesla_auto_cruise_enabled(void) {
  return safety_setup.tesla_gen2_layout && ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_AUTO_CRUISE) != 0U);
}

static bool tesla_auto_cruise_press_ok(const CANPacket_t *msg) {
  const uint8_t press_frame[8] = {0x29U, 0x65U, 0x00U, 0x00U, 0x00U, 0x00U, 0x31U, 0x00U};
  // KOVA kova_modelyl_1218_ilufix (janpoo 12/18 12:44:04 '2.B'): or the Model Y L press form, byte 7 0x15 (the 12/18 Model Y L log), one of
  // the two with all 8 bytes the same; the host sends that form only on the Model Y L (one param: panda cannot tell the two cars apart)
  // KOVA kova_modelyl_1218_ilufix: 누름 꼴 둘(HW4.5 · Y L 바이트 7 0x15) 중 하나와 8바이트가 다 같을 때만, 그 밖은 그대로
  const uint8_t yl_press_frame[8] = {0x29U, 0x65U, 0x00U, 0x00U, 0x00U, 0x00U, 0x31U, 0x15U};
  bool hw45_form = msg->bus == 1U;
  bool yl_form = msg->bus == 1U;
  for (uint32_t i = 0U; i < 8U; i++) {
    if (msg->data[i] != press_frame[i]) {
      hw45_form = false;
    }
    if (msg->data[i] != yl_press_frame[i]) {
      yl_form = false;
    }
  }
  const bool frame_ok = hw45_form || yl_form;
  // hyundai_gas_*: the accelerator, hyundai_can_host_main_*: our last press, hyundai_can_driver_main_*: the real driver press
  const bool gas_recent = safety.gas_pressed ||
                          (safety.hyundai_gas_seen && (safety_get_ts_elapsed(safety_ts, safety.hyundai_gas_ts) < TESLA_AUTO_CRUISE_GAS_US));
  // KOVA kova_teslabrakeresume_1220: hyundai_cam_hda_*: the last brake release while moving (tesla_rx_hook) / 달리며 브레이크 뗀 시각
  const bool brake_release_recent = safety.hyundai_cam_hda_seen &&
                                    (safety_get_ts_elapsed(safety_ts, safety.hyundai_cam_hda_ts) < TESLA_AUTO_CRUISE_GAS_US);
  const bool host_gap = !safety.hyundai_can_host_main_seen ||
                        (safety_get_ts_elapsed(safety_ts, safety.hyundai_can_host_main_ts) >= TESLA_AUTO_CRUISE_GAP_US);
  const bool driver_gap = !safety.hyundai_can_driver_main_seen ||
                          (safety_get_ts_elapsed(safety_ts, safety.hyundai_can_driver_main_ts) >= TESLA_AUTO_CRUISE_GAP_US);
  // hyundai_scc_main_on: DI_cruiseState STANDBY (tesla_rx_hook)
  return tesla_auto_cruise_enabled() && frame_ok && safety.hyundai_scc_main_on && !safety.cruise_engaged_prev &&
         !safety.brake_pressed && (gas_recent || brake_release_recent) && host_gap && driver_gap;
}

// KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A', 17:27:18 '추천대로 진행해봐' = plan 1583761776565293089, 'up only'): the cruise
// accelerator sync on the Gen2 layout with openpilot longitudinal and ALT_EXP_STOCK_HDA_SYNC (its Tesla meaning: the host setting
// cruise.accelerator_sync; the Hyundai CAN FD bit otherwise, one safety mode runs at a time). The host may also send one right scroll
// wheel tick up on the vehicle bus (0x3C2 page 1, bus 1): only the frame 29 55 00 01 00 00 31 00 (the idle frame with
// VCLEFT_swcRightScrollTicks +1), only while controls are allowed, DI_cruiseState is ENABLED or OVERRIDE, the brake is released,
// TESLA_SET_SPEED_TICK_GAP_US after our last 0x3C2 let through (press or tick) and TESLA_SET_SPEED_TICK_DRIVER_US after the last real
// page 1 frame on bus 1 that is not the idle frame (the driver's wheel). No tick down and no other frame. State in Hyundai fields.
// KOVA kova_teslatick_1219: Gen2·콤마 종방향·비트 4096 일 때만 버스 1 '휠 한 칸 올림' 장 하나 — 바이트 그대로·허락 중·TACC ENABLED/OVERRIDE·
// KOVA kova_teslatick_1219: 브레이크 뗌·앞 흉내(누름·틱) 뒤 0.5 s·진짜 운전자 장(쉼 꼴 아님) 뒤 1 s. 내림·다른 꼴 0. 칸은 현대 칸을 같이 씀.
#define TESLA_SET_SPEED_TICK_GAP_US 500000U
#define TESLA_SET_SPEED_TICK_DRIVER_US 1000000U

static bool tesla_set_speed_tick_enabled(void) {
  return safety_setup.tesla_gen2_layout && safety_setup.tesla_longitudinal &&
         ((((uint32_t)safety_setup.alternative_experience) & ALT_EXP_STOCK_HDA_SYNC) != 0U);
}

// KOVA kova_teslatick_1219: the frame is exactly the given 8 bytes on bus 1 / 버스 1 에서 8바이트가 다 같음
static bool tesla_swc_frame_is(const CANPacket_t *msg, const uint8_t frame[8]) {
  bool same = msg->bus == 1U;
  for (uint32_t i = 0U; i < 8U; i++) {
    if (msg->data[i] != frame[i]) {
      same = false;
    }
  }
  return same;
}

static bool tesla_set_speed_tick_ok(const CANPacket_t *msg) {
  const uint8_t up_frame[8] = {0x29U, 0x55U, 0x00U, 0x01U, 0x00U, 0x00U, 0x31U, 0x00U};
  // hyundai_can_host_main_*: our last 0x3C2 let through, hyundai_can_main_seen / hyundai_can_press_start_ts: the last real driver page 1
  // frame that is not the idle frame, hyundai_cam_cruise_engaged: DI_cruiseState ENABLED or OVERRIDE (tesla_rx_hook)
  const bool host_gap = !safety.hyundai_can_host_main_seen ||
                        (safety_get_ts_elapsed(safety_ts, safety.hyundai_can_host_main_ts) >= TESLA_SET_SPEED_TICK_GAP_US);
  const bool driver_gap = !safety.hyundai_can_main_seen ||
                          (safety_get_ts_elapsed(safety_ts, safety.hyundai_can_press_start_ts) >= TESLA_SET_SPEED_TICK_DRIVER_US);
  return tesla_set_speed_tick_enabled() && tesla_swc_frame_is(msg, up_frame) && safety.controls_allowed &&
         safety.hyundai_cam_cruise_engaged && !safety.brake_pressed && !safety.tesla_autopark && host_gap && driver_gap;
}

// KOVA kova_teslaautocruiseimpl_1211: the real driver right scroll wheel press on the vehicle bus (0x3C2 page 1, VCLEFT_swcRightPressed 2),
// outside the RX checks (bus 1 is not needed to drive): the automatic cruise press waits TESLA_AUTO_CRUISE_GAP_US after it
// KOVA kova_teslaautocruiseimpl_1211: 버스 1 진짜 오른쪽 휠 누름 장 시각(받기 검사 밖) — 흉내는 그 뒤 1 s 넘어서만
static void tesla_rx_unchecked_hook(const CANPacket_t *msg) {
  if (tesla_auto_cruise_enabled() && msg_matches(msg, 0x3C2U, 1U, 8U)) {
    const bool page1 = (msg->data[0] & 0x03U) == 1U;               // VCLEFT_switchStatusIndex
    const bool right_pressed = ((msg->data[1] >> 4) & 0x03U) == 2U;  // VCLEFT_swcRightPressed
    if (page1 && right_pressed) {
      safety.hyundai_can_driver_main_seen = true;
      safety.hyundai_can_driver_main_ts = safety_ts;
    }
  }
  // KOVA kova_teslatick_1219: the last real page 1 frame on bus 1 that is not the idle frame (the driver's wheel or another button)
  // KOVA kova_teslatick_1219: 버스 1 진짜 page 1 장이 쉼 꼴이 아니면 그 시각(휠 올림은 그 뒤 1 s 넘어서만)
  if (tesla_set_speed_tick_enabled() && msg_matches(msg, 0x3C2U, 1U, 8U)) {
    const uint8_t idle_frame[8] = {0x29U, 0x55U, 0x00U, 0x00U, 0x00U, 0x00U, 0x31U, 0x00U};
    const bool page1 = (msg->data[0] & 0x03U) == 1U;  // VCLEFT_switchStatusIndex
    if (page1 && !tesla_swc_frame_is(msg, idle_frame)) {
      safety.hyundai_can_main_seen = true;
      safety.hyundai_can_press_start_ts = safety_ts;
    }
  }
}

static void tesla_rx_hook(const CANPacket_t *msg) {
  // Steering angle: (0.1 * val) - 819.2 in deg.
  if (msg_matches(msg, 0x370U, 0U)) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);

    const uint8_t hands_on_level = msg->data[4] >> 6;  // EPAS3S_handsOnLevel
    const uint8_t eac_status = msg->data[6] >> 5;  // EPAS3S_eacStatus
    const uint8_t eac_error_code = msg->data[2] >> 4;  // EPAS3S_eacErrorCode

    // Disengage on normal user override, or if high angle rate fault from user overriding extremely quickly
    safety.steering_disengage = (hands_on_level >= 3U) || ((eac_status == 0U) && (eac_error_code == 9U));

    // KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 layout also disengages
    // above 5 Nm torsion bar torque
    // KOVA kova_teslasteer_1210: Gen2 는 핸들 비틀림 5 Nm 넘음도 해제
    if (safety_setup.tesla_gen2_layout) {
      const int TESLA_GEN2_DISENGAGE_TORQUE = 500;  // 0.01 Nm
      const int torsion_bar_torque = from_offset(GET_BYTES_BE(msg, 2, 2) & 0x0FFFU, 2050);  // EPAS3S_torsionBarTorque, 0.01 Nm
      if (safety_max_limit_check(torsion_bar_torque, TESLA_GEN2_DISENGAGE_TORQUE, -TESLA_GEN2_DISENGAGE_TORQUE)) {
        safety.steering_disengage = true;
      }

      // KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): with param 8 the driver
      // override (hands-on level 3, above 5 Nm) pauses steering instead of disengaging: controls_allowed, lateral_engaged and
      // longitudinal stay, ANGLE_CONTROL is blocked (tx hook) until a frame with hands-on < 3, EAC_AVAILABLE and |torque| < 0.5 Nm.
      // The fast override (EAC_INHIBITED with the high angle rate error) still disengages.
      // KOVA kova_teslasoftovimpl_1211: param 8 이면 세게 잡음(손 감지 3·5 Nm) = 해제 대신 조향만 쉼 — 허락·항시 조향·종방향 그대로, 손 감지 < 3 ∧
      // KOVA kova_teslasoftovimpl_1211: EAC_AVAILABLE ∧ 비틀림 < 0.5 Nm 장까지 ANGLE 막음(tx 훅) · 빠른 급조향(EAC 오류 9)은 그대로 해제
      const uint16_t TESLA_FLAG_GEN2_STEER_PAUSE = 8;
      if (GET_FLAG(safety_setup.current_safety_param, TESLA_FLAG_GEN2_STEER_PAUSE)) {
        const int TESLA_GEN2_RESUME_TORQUE = 49;  // 0.01 Nm, |torque| < 0.5 Nm
        const bool driver_override = (hands_on_level >= 3U) ||
                                     safety_max_limit_check(torsion_bar_torque, TESLA_GEN2_DISENGAGE_TORQUE, -TESLA_GEN2_DISENGAGE_TORQUE);
        if (driver_override) {
          safety.tesla_steer_pause = true;
        } else if ((eac_status == 1U) && !safety_max_limit_check(torsion_bar_torque, TESLA_GEN2_RESUME_TORQUE, -TESLA_GEN2_RESUME_TORQUE)) {
          safety.tesla_steer_pause = false;  // EAC_AVAILABLE
        } else {
          // still paused, or not paused
        }
        safety.steering_disengage = (eac_status == 0U) && (eac_error_code == 9U);
      }
    }

    // KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 18:13 '상시조향 켬이 유지, 끔이 끔'): the steering
    // override above also ends always-on lateral on its rising edge (the edge generic_rx_checks exits controls on) until the
    // next cruise engagement. Without the always-on lateral flag lateral_engaged is never set, so nothing changes there.
    // KOVA kova_teslaaolimpl_1210: 핸들 세게(손 감지 3·EAC 오류·Gen2 5 Nm) 오름에 항시 조향 무장도 지움(TACC 다시 켤 때까지), 비트 0 이면 늘 거짓 그대로
    if (safety.steering_disengage && !safety.steering_disengage_prev) {
      safety.lateral_engaged = false;
    }
  }

  // Vehicle speed (DI_speed)
  if (msg_matches(msg, 0x257U, 0U)) {
    // Vehicle speed: ((val * 0.08) - 40) / MS_TO_KPH
    uint32_t raw_speed = GET_BYTES_LE(msg, 1, 2) >> 4;
    float speed = (((float)raw_speed * 0.08f) - 40.f) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
  }

  // 2nd vehicle speed (ESP_B)
  if (msg_matches(msg, 0x155U, 0U)) {
    // Disable controls if speeds from DI (Drive Inverter) and ESP ECUs are too far apart.
    uint32_t raw_esp_speed = (GET_BYTES_LE(msg, 5, 2) >> 2) & 0x3FFU;
    float esp_speed = (float)raw_esp_speed * 0.5f * KPH_TO_MS;
    speed_mismatch_check(esp_speed);
  }

  // Gas pressed
  if (msg_matches(msg, 0x118U, 0U)) {
    safety.gas_pressed = (msg->data[4] != 0U);
    // KOVA kova_teslaautocruiseimpl_1211: the last time the accelerator was seen pressed (automatic cruise) / 악셀 밟음 본 마지막 시각
    if (safety.gas_pressed && tesla_auto_cruise_enabled()) {
      safety.hyundai_gas_seen = true;
      safety.hyundai_gas_ts = safety_ts;
    }
  }

  // Brake pressed
  if (msg_matches(msg, 0x145U, 0U)) {
    const bool tesla_brake_was_pressed = safety.brake_pressed;  // KOVA kova_teslabrakeresume_1220: before this frame / 이 장 앞 값
    safety.brake_pressed = ((msg->data[3] >> 5) & 0x03U) == 2U;
    // KOVA kova_teslabrakeresume_1220 (janpoo 12/20 22:02:37 '진행해'): the time of a brake release while moving (vehicle_moving from
    // ESP_B), for the automatic cruise press. KOVA kova_teslabrakeresume_1220: 움직이는 중 브레이크를 뗀 시각(자동 크루즈 누름용)
    if (tesla_auto_cruise_enabled() && tesla_brake_was_pressed && !safety.brake_pressed && safety.vehicle_moving) {
      safety.hyundai_cam_hda_seen = true;
      safety.hyundai_cam_hda_ts = safety_ts;
    }
  }

  // Cruise and Autopark/Summon state
  if (msg_matches(msg, 0x286U, 0U)) {
    // Autopark state
    uint8_t autopark_state = (msg->data[3] >> 1) & 0x0FU;  // DI_autoparkState
    bool tesla_autopark_now = (autopark_state == 3U) ||  // ACTIVE
                              (autopark_state == 4U) ||  // COMPLETE
                              (autopark_state == 9U);    // SELFPARK_STARTED

    tesla_latch_rising_edge(tesla_autopark_now, &safety.tesla_autopark_prev, &safety.tesla_autopark, safety.cruise_engaged_prev);

    // Cruise state
    uint8_t cruise_state = (msg->data[1] >> 4) & 0x07U;
    bool cruise_engaged = (cruise_state == 2U) ||  // ENABLED
                          (cruise_state == 3U) ||  // STANDSTILL
                          (cruise_state == 4U) ||  // OVERRIDE
                          (cruise_state == 6U) ||  // PRE_FAULT
                          (cruise_state == 7U);    // PRE_CANCEL
    cruise_engaged = cruise_engaged && !safety.tesla_autopark;

    pcm_cruise_check(cruise_engaged);
    // KOVA kova_teslaautocruiseimpl_1211: DI_cruiseState STANDBY for the automatic cruise press (tx hook) / 자동 크루즈 누름용 TACC 대기(1)
    safety.hyundai_scc_main_on = cruise_state == 1U;
    // KOVA kova_teslatick_1219: DI_cruiseState ENABLED or OVERRIDE for the wheel tick (tx hook) / 휠 올림용 TACC 켜짐(ENABLED·OVERRIDE)
    if (tesla_set_speed_tick_enabled()) {
      safety.hyundai_cam_cruise_engaged = (cruise_state == 2U) || (cruise_state == 4U);
    }
  }

  if (msg_matches(msg, 0x155U, 0U)) {
    safety.vehicle_moving = !GET_BIT(msg, 41U);  // ESP_vehicleStandstillSts
  }

  // DAS_control
  if (msg_matches(msg, 0x2b9U, 2U)) {
    // "AEB_ACTIVE"
    safety.tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;
  }

  // DAS_steeringControl
  if (msg_matches(msg, 0x488U, 2U)) {
    uint8_t steering_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    bool tesla_stock_lkas_now = steering_control_type == 2U;  // "LANE_KEEP_ASSIST"

    // KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 18:13 '상시조향 켬이 유지, 끔이 끔'): not latched while
    // our steering is allowed, also by always-on lateral after the brake (was safety.controls_allowed, the same value without the flag)
    // KOVA kova_teslaaolimpl_1210: 콤마 조향 허락(controls_allowed ∨ 항시 조향 허락) 중엔 순정 LKAS 오름 안 잡음(원래 controls_allowed, 비트 0 이면 같은 값)
    tesla_latch_rising_edge(tesla_stock_lkas_now, &safety.tesla_stock_lkas_prev, &safety.tesla_stock_lkas, lateral_controls_allowed());

    // KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 layout latches any stock
    // steering control (not NONE) on its rising edge unless openpilot is steering (controls allowed and its last
    // DAS_steeringControl was ANGLE_CONTROL): on the target car the stock ACC is engaged 0.03-0.05 s before the stock
    // Autosteer angle starts. The LANE_KEEP_ASSIST latch above stays; either one forwards the stock message and blocks ours.
    // KOVA kova_teslasteer_1210: Gen2 는 순정 조향 종류가 NONE 아니면 오름에 래치(콤마가 조향 중 = 허락 ∧ 마지막 콤마 0x488 ANGLE 이면 안 잡음 —
    // KOVA kova_teslasteer_1210: 이 차는 TACC 켜짐이 순정 오토스티어 각도보다 0.03~0.05 s 먼저), 위 LKAS 래치와 ∨ — 잡히면 순정 것 넘김·콤마 것 막음
    if (safety_setup.tesla_gen2_layout) {
      // KOVA kova_teslaaolimpl_1210: our steering is allowed also by always-on lateral (was safety.controls_allowed)
      // KOVA kova_teslaaolimpl_1210: 콤마 조향 허락 = 항시 조향 허락 포함(원래 controls_allowed, 비트 0 이면 같은 값)
      const bool openpilot_steering = lateral_controls_allowed() && safety.tesla_angle_cmd_active;
      tesla_latch_rising_edge(steering_control_type != 0U, &safety.tesla_stock_steering_prev, &safety.tesla_stock_steering,
                              openpilot_steering);
      // KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A):
      // a stock ANGLE_CONTROL frame (the stock Autosteer) always latches, also while openpilot steers and without a rising edge
      // KOVA kova_teslasplit_1210: 순정 종류 1(ANGLE = 순정 오토스티어) 장이면 콤마 조향 중이어도·오름이 아니어도(2→1 등) 늘 래치(NONE 에 풂 그대로)
      if (steering_control_type == 1U) {  // ANGLE_CONTROL
        safety.tesla_stock_steering = true;
        // KOVA kova_teslaaolimpl_1210 (janpoo 12/10 18:13, plan 1-4): the stock Autosteer (the car's Autosteer setting on) also ends
        // always-on lateral until the next cruise engagement, so comma does not take over when the brake ends that stock cruise
        // KOVA kova_teslaaolimpl_1210: 순정 오토스티어(메뉴 켬) 장이면 항시 조향 무장도 지움 — 브레이크로 그 TACC 가 끝나도 콤마가 이어 잡지 않음
        safety.lateral_engaged = false;
      }
      safety.tesla_stock_lkas = safety.tesla_stock_lkas || safety.tesla_stock_steering;
    }
  }
}

static bool tesla_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_Y to match openpilot
  const AngleSteeringParams TESLA_STEERING_PARAMS = {
    .slip_factor = -0.000580374383851451f,  // calc_slip_factor(VM)
    .steer_ratio = 12.f,
    .wheelbase = 2.89f,
  };

  // KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 layout (param 4) uses the
  // steer ratio fit to the HW45 car; lateral accel and jerk limits, slip factor and wheelbase unchanged (get_gen2_safety_CP)
  // KOVA kova_teslasteer_1210: Gen2(param 4) 한계용 차 모델 = 조향비 14(옆 가속·저크 한계·slip·축거 그대로, carcontroller get_gen2_safety_CP)
  const AngleSteeringParams TESLA_GEN2_STEERING_PARAMS = {
    .slip_factor = -0.000580374383851451f,  // calc_slip_factor(VM)
    .steer_ratio = 14.f,
    .wheelbase = 2.89f,
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool tx = true;
  bool violation = false;

  // Don't send any messages when Autopark is active
  if (safety.tesla_autopark) {
    violation = true;
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (msg->addr == 0x488U) {
    // We use 1/10 deg as a unit here
    int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    uint8_t steer_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    bool steer_control_enabled = steer_control_type == 1U;  // ANGLE_CONTROL

    // KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 limits with
    // TESLA_GEN2_STEERING_PARAMS (this call used TESLA_STEERING_PARAMS for every layout)
    // KOVA kova_teslasteer_1210: Gen2 는 조향비 14 묶음으로 한계를 셈(이 줄은 원래 늘 TESLA_STEERING_PARAMS)
    const AngleSteeringParams *steering_params = safety_setup.tesla_gen2_layout ? &TESLA_GEN2_STEERING_PARAMS : &TESLA_STEERING_PARAMS;
    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, *steering_params)) {
      violation = true;
    }

    bool valid_steer_control_type = (steer_control_type == 0U) ||  // NONE
                                    (steer_control_type == 1U);    // ANGLE_CONTROL
    if (!valid_steer_control_type) {
      violation = true;
    }

    if (safety.tesla_stock_lkas) {
      // Don't allow any steering commands when stock LKAS is active
      violation = true;
    }

    // KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): no ANGLE_CONTROL during the
    // Gen2 steering pause (rx hook, param 8). KOVA kova_teslasoftovimpl_1211: Gen2 핸들 쉼 동안 ANGLE 막음(rx 훅, param 8)
    if (safety.tesla_steer_pause && steer_control_enabled) {
      violation = true;
    }
  }

  // DAS_control: longitudinal control message
  if (msg->addr == 0x2b9U) {
    // No AEB events may be sent by openpilot
    uint8_t aeb_event = msg->data[2] & 0x03U;
    if (aeb_event != 0U) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (safety.tesla_stock_aeb) {
      violation = true;
    }

    uint32_t raw_accel_max = (GET_BYTES_LE(msg, 5, 2) >> 4) & 0x1FFU;
    uint32_t raw_accel_min = (GET_BYTES_LE(msg, 4, 2) >> 3) & 0x1FFU;
    uint8_t acc_state = msg->data[1] >> 4;
    const uint32_t inactive_accel = (uint32_t)TESLA_LONG_LIMITS.inactive_accel;

    if (safety_setup.tesla_longitudinal) {
      // Prevent both acceleration from being negative, as this could cause the car to reverse after coming to standstill
      if ((raw_accel_max < inactive_accel) && (raw_accel_min < inactive_accel)) {
        violation = true;
      }

      // Don't allow any acceleration limits above the safety limits
      const bool max_accel_violation = longitudinal_accel_checks((int)raw_accel_max, TESLA_LONG_LIMITS);
      const bool min_accel_violation = longitudinal_accel_checks((int)raw_accel_min, TESLA_LONG_LIMITS);
      violation = violation || max_accel_violation || min_accel_violation;
    } else {
      // Can only send cancel longitudinal messages when not controlling longitudinal
      if (acc_state != 13U) {  // ACC_CANCEL_GENERIC_SILENT
        violation = true;
      }

      // No actuation is allowed when not controlling longitudinal
      if ((raw_accel_max != inactive_accel) || (raw_accel_min != inactive_accel)) {
        violation = true;
      }
    }
  }

  // KOVA kova_teslaautocruiseimpl_1211: the automatic cruise right scroll wheel press, see tesla_auto_cruise_press_ok
  // KOVA kova_teslaautocruiseimpl_1211: 자동 크루즈 휠 누름 — tesla_auto_cruise_press_ok
  // KOVA kova_teslatick_1219: or the accelerator sync wheel tick up, see tesla_set_speed_tick_ok / 또는 휠 한 칸 올림
  if (msg->addr == 0x3c2U) {
    if (!tesla_auto_cruise_press_ok(msg) && !tesla_set_speed_tick_ok(msg)) {
      violation = true;
    }
  }

  if (violation) {
    tx = false;
  }

  // KOVA kova_teslaautocruiseimpl_1211: the time of the press let through / 내보낸 흉내 시각
  if (tx && (msg->addr == 0x3c2U)) {
    safety.hyundai_can_host_main_seen = true;
    safety.hyundai_can_host_main_ts = safety_ts;
  }

  // KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): for the Gen2 stock steering latch,
  // remember whether the last DAS_steeringControl let through was ANGLE_CONTROL
  // KOVA kova_teslasteer_1210: Gen2 순정 조향 래치용 — 마지막으로 내보낸 콤마 0x488 이 ANGLE 인지 기억
  if (tx && (msg->addr == 0x488U)) {
    const uint8_t sent_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    safety.tesla_angle_cmd_active = sent_control_type == 1U;  // ANGLE_CONTROL
  }

  return tx;
}

static bool tesla_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    if (!safety.tesla_autopark) {
      // APS_eacMonitor
      if (addr == 0x27d) {
        block_msg = true;
      }

      // DAS_steeringControl
      if ((addr == 0x488) && !safety.tesla_stock_lkas) {
        block_msg = true;
      }

      // DAS_control
      if (safety_setup.tesla_longitudinal && (addr == 0x2b9) && !safety.tesla_stock_aeb) {
        block_msg = true;
      }
    }
  }

  return block_msg;
}

static safety_config tesla_init(uint16_t param) {
  static const CanMsg TESLA_M3_Y_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},   // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = false},                                   // DAS_control (for cancel)
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},   // APS_eacMonitor
  };

  static const CanMsg TESLA_M3_Y_LONG_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
  };

  // KOVA kova_teslaautocruiseimpl_1211: the Gen2 layout also lists the automatic cruise wheel press on the vehicle bus (blocked
  // by the tx hook without ALT_EXP_STOCK_AUTO_CRUISE; bus 1 has no relay: no relay check). KOVA: Gen2 는 버스 1 휠 누름도 목록에(tx 훅이 막음)
  static const CanMsg TESLA_GEN2_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},   // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = false},                                   // DAS_control (for cancel)
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},   // APS_eacMonitor
    {0x3C2, 1, 8, .check_relay = false},                                   // VCLEFT_switchStatus (automatic cruise press)
  };

  static const CanMsg TESLA_GEN2_LONG_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
    {0x3C2, 1, 8, .check_relay = false},                                  // VCLEFT_switchStatus (automatic cruise press)
  };

  // Gen2 bus layout: UI_warning (0x311) is not sent
  const uint16_t TESLA_FLAG_GEN2_LAYOUT = 4;
  const bool tesla_gen2_layout = GET_FLAG(param, TESLA_FLAG_GEN2_LAYOUT);
  // KOVA kova_teslasteer_1210: kept for the rx and tx hooks (Gen2 limits, stock steering latch, 5 Nm) / rx·tx 훅이 씀
  safety_setup.tesla_gen2_layout = tesla_gen2_layout;

#ifdef ALLOW_DEBUG
  const uint16_t TESLA_FLAG_LONGITUDINAL_CONTROL = 1;
  safety_setup.tesla_longitudinal = GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
#endif

  // we need to assume Autopark/Summon on startup since DI_state is a low freq msg.
  // this is so that we don't fault if starting while these systems are active
  safety.tesla_autopark = true;

  // KOVA kova_teslabrakeresume_1220: no brake release while moving seen yet (set_hooks_copy zeroed the state before this init)
  // KOVA kova_teslabrakeresume_1220: 달리며 브레이크 뗀 시각 없음으로 시작(set_hooks_copy 가 먼저 0 으로 만듦)
  safety.hyundai_cam_hda_seen = false;
  safety.hyundai_cam_hda_ts = 0U;

  static const RxCheck tesla_model3_y_rx_checks[] = {
    {.msg = {{0x2b9, 2, 8, 25U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    // DAS_control
    {.msg = {{0x488, 2, 4, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // DAS_steeringControl
    {.msg = {{0x257, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // DI_speed (speed in kph)
    {.msg = {{0x155, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                // ESP_B (2nd speed in kph)
    {.msg = {{0x370, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS3S_sysStatus (steering angle)
    {.msg = {{0x118, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // DI_systemStatus (gas pedal)
    {.msg = {{0x145, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                // ESP_status (brakes)
    {.msg = {{0x286, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // DI_state (acc state)
    {.msg = {{0x311, 0, 7, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // UI_warning (blinkers, buckle switch & doors)
  };

  // Same checks without UI_warning, which the Gen2 layout does not send
  static const RxCheck tesla_gen2_rx_checks[] = {
    {.msg = {{0x2b9, 2, 8, 25U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    // DAS_control
    {.msg = {{0x488, 2, 4, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // DAS_steeringControl
    {.msg = {{0x257, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // DI_speed (speed in kph)
    {.msg = {{0x155, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                // ESP_B (2nd speed in kph)
    {.msg = {{0x370, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPAS3S_sysStatus (steering angle)
    {.msg = {{0x118, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // DI_systemStatus (gas pedal)
    {.msg = {{0x145, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                // ESP_status (brakes)
    {.msg = {{0x286, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // DI_state (acc state)
  };

  safety_config ret;
  if (tesla_gen2_layout) {
    // KOVA kova_teslaautocruiseimpl_1211: the Gen2 lists with the wheel press (were TESLA_M3_Y_LONG_TX_MSGS / TESLA_M3_Y_TX_MSGS)
    if (safety_setup.tesla_longitudinal) {
      ret = BUILD_SAFETY_CFG(tesla_gen2_rx_checks, TESLA_GEN2_LONG_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(tesla_gen2_rx_checks, TESLA_GEN2_TX_MSGS);
    }
  } else if (safety_setup.tesla_longitudinal) {
    ret = BUILD_SAFETY_CFG(tesla_model3_y_rx_checks, TESLA_M3_Y_LONG_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(tesla_model3_y_rx_checks, TESLA_M3_Y_TX_MSGS);
  }
  return ret;
}

static const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
  .rx_unchecked = tesla_rx_unchecked_hook,  // KOVA kova_teslaautocruiseimpl_1211: 버스 1 진짜 휠 누름
  .get_counter = tesla_get_counter,
  .get_checksum = tesla_get_checksum,
  .compute_checksum = tesla_compute_checksum,
  .get_quality_flag_valid = tesla_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_TESLA_H
