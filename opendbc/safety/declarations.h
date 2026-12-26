#ifndef SAFETY_DECLARATIONS_H
#define SAFETY_DECLARATIONS_H

#include <stdint.h>
#include <stdbool.h>

#include "opendbc/safety/can.h"

// from cereal.car.CarParams.SafetyModel
#define SAFETY_SILENT 0U
#define SAFETY_HONDA_NIDEC 1U
#define SAFETY_TOYOTA 2U
#define SAFETY_ELM327 3U
#define SAFETY_GM 4U
//#define SAFETY_HONDA_BOSCH_GIRAFFE 5U  // deprecated
#define SAFETY_FORD 6U
#define SAFETY_HYUNDAI 8U
#define SAFETY_CHRYSLER 9U
#define SAFETY_TESLA 10U
#define SAFETY_SUBARU 11U
#define SAFETY_MAZDA 13U
#define SAFETY_NISSAN 14U
#define SAFETY_VOLKSWAGEN_MQB 15U
#define SAFETY_ALLOUTPUT 17U
//#define SAFETY_GM_ASCM 18U  // deprecated
#define SAFETY_NOOUTPUT 19U
#define SAFETY_HONDA_BOSCH 20U
#define SAFETY_HYUNDAI_LEGACY 23U
//#define SAFETY_HYUNDAI_COMMUNITY 24U  // deprecated
//#define SAFETY_FAW 26U  // deprecated
#define SAFETY_BODY 27U
#define SAFETY_HYUNDAI_CANFD 28U
#define SAFETY_RIVIAN 33U
#define SAFETY_VOLKSWAGEN_MEB 34U

// Safety modes available only in debug builds
#ifdef ALLOW_DEBUG
#define SAFETY_VOLKSWAGEN_PQ 21U
#define SAFETY_SUBARU_PREGLOBAL 22U
#define SAFETY_VOLKSWAGEN_MLB 25U
#define SAFETY_CHRYSLER_CUSW 30U
#define SAFETY_PSA 31U
#define SAFETY_BYD 35U
#define SAFETY_MG 38U
#endif

#define GET_FLAG(value, mask) (((value) & (mask)) == (mask))

// length of an RX check array; fails to compile if it has more checks than rx_status can track:
// the array size is then negative ("size of unnamed array is negative"), which every compiler must diagnose
#define RX_CHECKS_LEN(rx) (((int)sizeof((rx)) / (int)sizeof((rx)[0])) + \
                           (0 * (int)sizeof(char[(2 * ((int)MAX_RX_CHECKS - ((int)sizeof((rx)) / (int)sizeof((rx)[0])))) + 1])))
#define BUILD_SAFETY_CFG(rx, tx) ((safety_config){(rx), RX_CHECKS_LEN(rx), \
                                                  (tx), SAFETY_ARRAY_LEN(tx), \
                                                  false})
#define SET_RX_CHECKS(rx, config) \
  do { \
    (config).rx_checks = (rx); \
    (config).rx_checks_len = RX_CHECKS_LEN(rx); \
    (config).disable_forwarding = false; \
  } while (false);

#define SET_TX_MSGS(tx, config) \
  do { \
    (config).tx_msgs = (tx); \
    (config).tx_msgs_len = SAFETY_ARRAY_LEN(tx); \
    (config).disable_forwarding = false; \
  } while (false);

#define UPDATE_VEHICLE_SPEED(val_ms) (update_sample(&safety.vehicle_speed, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))
#define UPDATE_VEHICLE_SPEED_2(val_ms) (update_sample(&safety.vehicle_speed_2, ROUND((val_ms) * VEHICLE_SPEED_FACTOR)))

#define MAX_ADDR_CHECK_MSGS 3U
// max number of RX checks in a safety config; their dynamic state is shared by all safety modes
#define MAX_RX_CHECKS 12U
#define MAX_SAMPLE_VALS 6
// used to represent floating point vehicle speed in a sample_t
#define VEHICLE_SPEED_FACTOR 1000.0f
#define MAX_RT_INTERVAL 250000U

// Conversions
#define KPH_TO_MS (1.0f / 3.6f)

// sample struct that keeps 6 samples in memory
struct sample_t {
  int values[MAX_SAMPLE_VALS];
  int min;
  int max;
};

// safety code requires floats
struct lookup_t {
  float x[3];
  float y[3];
};

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool check_relay;              // if true, trigger relay malfunction if existence on destination bus and block forwarding to destination bus
  bool disable_static_blocking;  // if true, static blocking is disabled so safety mode can dynamically handle it (e.g. selective AEB pass-through)
} CanMsg;

typedef enum {
  TorqueMotorLimited,   // torque steering command, limited by EPS output torque
  TorqueDriverLimited,  // torque steering command, limited by driver's input torque
} SteeringControlType;

typedef struct {
  // torque cmd limits
  const int max_torque;  // this upper limit is always enforced
  const bool dynamic_max_torque;  // use max_torque_lookup to apply torque limit based on speed
  const struct lookup_t max_torque_lookup;

  const int max_rate_up;
  const int max_rate_down;
  const int max_rt_delta;  // max change in torque per 250ms interval (MAX_RT_INTERVAL)

  const SteeringControlType type;

  // driver torque limits
  const int driver_torque_allowance;
  const int driver_torque_multiplier;

  // motor torque limits
  const int max_torque_error;

  // safety around steer req bit
  const int min_valid_request_frames;
  const int max_invalid_request_frames;
  const uint32_t min_valid_request_rt_interval;
  const bool has_steer_req_tolerance;
} TorqueSteeringLimits;

typedef struct {
  // angle cmd limits
  const int max_angle;

  const float angle_deg_to_can;
  const struct lookup_t angle_rate_up_lookup;
  const struct lookup_t angle_rate_down_lookup;
  const uint32_t frequency;              // Hz
} AngleSteeringLimits;

typedef struct {
  // curvature cmd limits
  const int max_curvature;               // rad/m * curvature_to_can
  const float curvature_to_can;          // CAN units per rad/m
  const uint32_t frequency;              // Hz
  const int max_curvature_error;         // rad/m * curvature_to_can, max deviation from measured curvature (0 disables)
  const float curvature_error_min_speed; // min speed for the curvature error check [m/s]
  const int max_steer_power;             // max steer power if EPS supports it (0 disables)
} CurvatureSteeringLimits;

// parameters for lateral accel/jerk angle limiting using a simple vehicle model
typedef struct {
  const float slip_factor;
  const float steer_ratio;
  const float wheelbase;
} AngleSteeringParams;

typedef struct {
  // acceleration cmd limits
  const int max_accel;
  const int min_accel;
  const int inactive_accel;

  // gas & brake cmd limits
  // inactive and min gas are 0 on most safety modes
  const int max_gas;
  const int min_gas;
  const int inactive_gas;
  const int max_brake;

  // transmission rpm limits
  const int max_transmission_rpm;
  const int min_transmission_rpm;
  const int inactive_transmission_rpm;

  // speed cmd limits
  const int inactive_speed;
} LongitudinalLimits;

typedef struct {
  const unsigned int addr : 29;
  const unsigned int bus : 3;
  const unsigned int len : 7;
  const unsigned int frequency : 7;   // expected frequency of the message [Hz], at least 10
  const bool ignore_checksum : 1;     // checksum check is not performed when set to true
  const bool ignore_counter : 1;      // counter check is not performed when set to true
  const unsigned int max_counter : 8; // maximum value of the counter, nonzero exactly when the counter is checked
  const bool ignore_quality_flag : 1; // true if quality flag check is skipped
} CanMsgCheck;

// dynamic state of an RX check, reset on safety mode init
typedef struct {
  uint32_t last_timestamp;           // micro-s
  int wrong_counters;                // counter of wrong counters, saturated between 0 and MAX_WRONG_COUNTERS
  uint8_t index;                     // if multiple messages are allowed to be checked, this stores the index of the first one seen. only msg[msg_index] will be used
  uint8_t last_counter;              // last counter value
  bool msg_seen;
  bool valid_checksum;               // true if and only if checksum check is passed
  bool valid_quality_flag;           // true if the message's quality/health/status signals are valid
  bool lagging;                      // true if and only if the time between updates is excessive
} RxStatus;

// params and flags about checksum, counter and frequency checks for each monitored address.
// constant: the state of the current safety config's checks is in rx_status, indexed alike
typedef struct {
  const CanMsgCheck msg[MAX_ADDR_CHECK_MSGS];  // check either messages (e.g. honda steer)
} RxCheck;

typedef struct {
  const RxCheck *rx_checks;
  int rx_checks_len;
  const CanMsg *tx_msgs;
  int tx_msgs_len;
  bool disable_forwarding;
} safety_config;

typedef uint32_t (*get_checksum_t)(const CANPacket_t *msg);
typedef uint32_t (*compute_checksum_t)(const CANPacket_t *msg);
typedef uint8_t (*get_counter_t)(const CANPacket_t *msg);
typedef bool (*get_quality_flag_valid_t)(const CANPacket_t *msg);

typedef safety_config (*safety_hook_init)(uint16_t param);
typedef void (*rx_hook)(const CANPacket_t *msg);
typedef bool (*tx_hook)(const CANPacket_t *msg);  // returns true if the message is allowed
typedef bool (*fwd_hook)(int bus_num, int addr);      // returns true if the message should be blocked from forwarding
// KOVA kept host frames (SAFETY_KEEP_TX_HOOKS, safety.h): true if the mode keeps an accepted host frame instead of it going
// out now; true if a kept frame goes out right behind the received one (written to to_send)
typedef bool (*tx_kept_hook)(const CANPacket_t *msg);
typedef bool (*rx_tx_hook)(const CANPacket_t *msg, CANPacket_t *to_send);
// KOVA forwarded copies with other bytes (SAFETY_FWD_REPLACE_HOOKS, safety.h): may change the bytes of to_send, the copy of
// the received msg that panda forwards now; true if it changed them
typedef bool (*fwd_replace_hook)(const CANPacket_t *msg, CANPacket_t *to_send);
// KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): a kept host frame of the third id only gives bytes now
typedef bool (*fwd_replace_host_hook)(const CANPacket_t *msg);

typedef struct {
  safety_hook_init init;
  rx_hook rx;
  // KOVA: optional, sees the received messages that are not in the RX checks (no liveness, counter or checksum checks, the
  // hook validates what it reads); NULL in most modes. Hyundai CAN-FD reads the parking ECU's SPAS frames here.
  rx_hook rx_unchecked;
  tx_hook tx;
  fwd_hook fwd;
  // KOVA: optional (NULL in most modes), kept host frames: the firmware holds back an accepted host frame tx_kept keeps
  // and sends what rx_tx returns right behind a received frame, on its bus (safety_tx_kept, safety_rx_tx_hook)
  tx_kept_hook tx_kept;
  rx_tx_hook rx_tx;
  // KOVA: optional (NULL in most modes), forwarded copies with other bytes: fwd_replace sees only the received frames with
  // id fwd_replace_addr on bus fwd_replace_rx_bus; a kept host frame with that id on bus fwd_replace_host_bus only gives
  // the bytes and waits for no received frame (safety_fwd_replace, safety_fwd_replace_source)
  fwd_replace_hook fwd_replace;
  uint32_t fwd_replace_addr;
  uint8_t fwd_replace_rx_bus;
  uint8_t fwd_replace_host_bus;
  // KOVA kova_txfix_1202: a second id the same way (0 none)
  uint32_t fwd_replace_addr2;
  uint8_t fwd_replace_rx_bus2;
  uint8_t fwd_replace_host_bus2;
  // KOVA kova_hdaset_1202: a third received id (0 none), without a host frame (the mode takes the bytes from another kept frame)
  uint32_t fwd_replace_addr3;
  uint8_t fwd_replace_rx_bus3;
  // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the third id may also have a kept host frame that only
  // gives bytes like the second while this mode hook says so (NULL = none, as before; safety_fwd_replace_source).
  // KOVA kova_adrvhold2_1209: 셋째 이름의 호스트 사본(모드 훅이 참일 때만, NULL = 지금처럼 없음).
  fwd_replace_host_hook fwd_replace_host3;
  // KOVA kova_lfagreen3_1208: a fourth id the same way as the second, with a kept host frame (0 none)
  // KOVA kova_lfagreen3_1208: 네 번째 이름(둘째와 같은 꼴, 호스트 사본 있음, 0 = 없음)
  uint32_t fwd_replace_addr4;
  uint8_t fwd_replace_rx_bus4;
  uint8_t fwd_replace_host_bus4;
  // KOVA kova_ldwvib_1209: a fifth id the same way as the fourth, with a kept host frame (0 none)
  // KOVA kova_ldwvib_1209: 다섯째 이름(넷째와 같은 꼴, 호스트 사본 있음, 0 = 없음)
  uint32_t fwd_replace_addr5;
  uint8_t fwd_replace_rx_bus5;
  uint8_t fwd_replace_host_bus5;
  // KOVA kova_ioniq5mdpslka_1226 (janpoo 12/26 16:10:36 글 1586280052583305287 '승인'): a sixth received id (0 none), without a
  // host frame: the mode changes the received frame's own bytes (safety_fwd_replace_source does not count it).
  // KOVA kova_ioniq5mdpslka_1226: 여섯째 받은 이름(0 = 없음, 호스트 사본 칸 없음 — 받은 장 바이트만 바꿈).
  uint32_t fwd_replace_addr6;
  uint8_t fwd_replace_rx_bus6;
  get_checksum_t get_checksum;
  compute_checksum_t compute_checksum;
  get_counter_t get_counter;
  get_quality_flag_valid_t get_quality_flag_valid;
} safety_hooks;

bool safety_rx_hook(const CANPacket_t *msg);
bool safety_tx_hook(CANPacket_t *msg);
bool safety_tx_kept(const CANPacket_t *msg);
bool safety_rx_tx_hook(const CANPacket_t *msg, CANPacket_t *to_send);
bool safety_fwd_replace(const CANPacket_t *msg, CANPacket_t *to_send);
bool safety_fwd_replace_wanted(const CANPacket_t *msg);
bool safety_fwd_replace_source(const CANPacket_t *msg);
bool get_longitudinal_allowed(void);

// provided by the platform (firmware timer driver, or the test harness)
uint32_t microsecond_timer_get(void);

void safety_tick(void);
void safety_heartbeat(bool engaged);
void safety_heartbeat_check(void);
void safety_alternative_experience(int alt_exp);

// Always-on lateral: once the driver engages, lateral control may outlive cruise and stays
// allowed while braking. It is still blocked at standstill and on RX faults (see lateral_controls_allowed).
#define ALT_EXP_ALWAYS_ON_LATERAL 1024U
// KOVA kova_aldep_1219 (janpoo c21f74f01·15ae3fe3c): Hyundai CAN FD EV with always-on lateral and no automatic cruise, the
// first accelerator change 20 s after D (P seen before) allows steering only (hyundai_canfd.h). Bits of safety.lateral_departure.
// KOVA kova_aldep_1219: CAN-FD 전기차 D 20초 뒤 첫 가속 페달 = 조향만 허락, 상태는 safety.lateral_departure 비트.
#define ALT_EXP_CANFD_LATERAL_DEPARTURE 4U
#define LATERAL_DEPARTURE_AUTHORIZED 0x01U  // steering allowed (lateral_controls_allowed)
#define LATERAL_DEPARTURE_PARK_SEEN 0x02U   // P seen at standstill since the last RX fault
#define LATERAL_DEPARTURE_IN_DRIVE 0x04U    // in D, the D start time is kept
#define LATERAL_DEPARTURE_LOCKED 0x08U      // used or cancelled: P again before the next start
#define LATERAL_DEPARTURE_PENDING 0x10U     // the pedal changed, waits for the car to move
#define LATERAL_DEPARTURE_PRESSED 0x20U     // that change was a press (1.5 s window, a release 0.5 s)

// Pedal resume (Hyundai CAN FD with openpilot longitudinal): the driver releasing the brake or the
// accelerator re-allows controls while the car reports cruise available, unless the driver pressed
// CANCEL since the last SET/RES. Brake, CANCEL and cruise unavailable still exit controls at once.
// With angle steering (camera SCC) it is also the automatic cruise MAIN start: panda follows the openpilot MAIN toggle
// from the driver's own MAIN presses on the car bus; a press that turns it on while openpilot is not engaged allows
// controls at its release like SET (brake released, cruise available, no other button in the press). A press that turns
// it off, or any press while openpilot is engaged, exits controls at once.
#define ALT_EXP_PEDAL_RESUME 2048U

// Stock HDA sync (Hyundai CAN FD angle steering, camera SCC, openpilot longitudinal): the host may press only the
// adaptive cruise MAIN or the LFA button towards the camera so the camera keeps its own MAIN and LFA in step with
// openpilot. No other button, no release frame, and never on other Hyundai CAN FD configurations.
#define ALT_EXP_STOCK_HDA_SYNC 4096U
// KOVA kova_teslatick_1219: the Tesla mode reads this bit as the accelerator sync wheel tick (tesla.h, Gen2 with openpilot longitudinal)
// KOVA kova_teslatick_1219: 테슬라 모드는 이 비트를 악셀 동기화 휠 올림으로 읽음(Gen2·콤마 종방향, 한 번에 한 모드)

// Stock HDA road class (Hyundai CAN FD angle steering, openpilot longitudinal): the host may send the navigation road
// info frame 0x4A3 of the car towards the camera with the road class (byte 0 bits 0-2) set to 1 (highway), or the all
// bits set no road info frame, one copy in place of each stock frame held back while a fresh host copy replaces it.
// The host copies the other bits; panda does not see the stock 0x4A3 (not RX checked).
#define ALT_EXP_STOCK_HDA_ROAD 8192U

// Stock hands-off warning clear (Hyundai CAN FD angle steering): while lateral control is allowed the host may send the
// stock camera LFA frame 0x12A towards the car with only the hands-off sound (LKA_HndsoffSnd) and the hands-off warning
// (LKA_SysWrn 4-6) cleared, every other bit as the last stock frame. The stock frame is forwarded otherwise. With the
// flag set before the safety mode, the stock camera LFA 0x12A is RX checked (100 Hz) like LFA_ALT.
#define ALT_EXP_STOCK_HANDS_OFF_CLEAR 16384U

// Stock automatic cruise (Hyundai CAN FD angle steering, camera SCC, stock longitudinal): the host may press SET towards the
// camera (or MAIN first while the camera cruise MAIN is off) like a driver press, only while the camera cruise is off, the
// brake is released and the driver presses the accelerator or released it within the last 0.5 s. Standing still it may also
// press MAIN (camera MAIN off) and LFA, the standby after ignition (janpoo 11/29). Controls are still allowed
// only when the camera cruise state turns on: an accepted SET or MAIN copy counts as the recent cruise button for that rising
// edge, like the driver SET or MAIN.
#define ALT_EXP_STOCK_AUTO_CRUISE 512U

// KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21, 13:33, 13:37, 14:27): stock LFA green (Hyundai CAN FD angle steering, the carrot
// form). The camera MDPS mirror (0xEA on bus 2) may carry the stock fault and LKA torque fields (byte 6 bits 0-3) unchanged,
// the no-fault value 0 in place of a short external-only fault, and the driver torque + 220; the host may send a copy of the
// car's hands-on frame 0x2AF towards the camera (bus 2, the car frame is then not forwarded) and keeps the cluster LFA icons
// (CCNC_0x161 LFA_ICON, LFAHDA_CLUSTER 0x1E0 LFA_ICON) green only with lateral control. Off: as before.
// KOVA kova_lfagreen3_1208: 순정 LFA 초록(carrot 꼴). 카메라 쪽 MDPS 사본에 차 고장·LKA 토크 칸 그대로·짧은 밖 고장 0·운전자 토크 +220,
// 손 닿음 0x2AF 사본(차 것은 안 넘김), 계기판 LFA 두 아이콘은 조향 허락 중에만 초록. 꺼짐이면 지금과 같음.
#define ALT_EXP_STOCK_LFA_GREEN 256U

// KOVA kova_ldwvib_1209 (janpoo 12/09 07:29, 08:08 '1. A 2. 30 3. A'): lane departure haptic (Hyundai CAN FD angle steering).
// The host may send a copy of the camera cluster frame CCNC_0x162 towards the car (bus 0; kept, never sent itself) with VIBRATE
// 0 or 1; panda then sets only VIBRATE bit 52 (byte 6 bit 4) in the camera frames it forwards to the car while that copy is fresh
// and at 1 and the camera's VIBRATE is 0. 128 = the highest free bit below the kova bits (256+). Off: as before.
// KOVA kova_ldwvib_1209: 차선 이탈 진동. 0x162 사본(들고만 있음)이 1·카메라 0 이면 차로 넘기는 장의 진동 비트만 켬. 끔 = 지금 그대로.
#define ALT_EXP_LANE_DEPARTURE_HAPTIC 128U

// KOVA kova_stockinfo_1209 (janpoo 12/09 09:17, 12:18 'A', 13:29 'master-jh, 실험실 없이 바로'): keep the stock camera info while
// openpilot steers (Hyundai CAN FD angle steering, always on for the supported cars). While lateral control is allowed the car's
// own 0x4B9 (bus 0) does not go to the camera (bus 2); without lateral control it goes as before. 64 = the highest free bit
// below the kova bits (128+). Off: as before.
// KOVA kova_stockinfo_1209: 조향 중 순정 정보. 조향 허락 중엔 차 0x4B9 를 카메라로 안 넘김, 아닐 땐 지금처럼. 끔 = 지금 그대로.
#define ALT_EXP_STEER_STOCK_INFO 64U

// KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): Hyundai/Kia CAN with stock
// longitudinal (safety/modes/hyundai.h), the cruise MAIN is the steering switch. The radar or camera SCC MAIN (SCC11
// MainMode_ACC) turning on after a driver MAIN press (cluster CLU11) or the LFA button (BCM_PO_11 0x391) is a driver engagement
// of always-on lateral (also with ALT_EXP_ALWAYS_ON_LATERAL off), after an accepted host MAIN copy only with
// ALT_EXP_ALWAYS_ON_LATERAL or ALT_EXP_STOCK_AUTO_CRUISE; the MAIN turning off ends it. The host may press MAIN (MAIN off) and
// SET (ALT_EXP_STOCK_AUTO_CRUISE, MAIN on) like ALT_EXP_STOCK_AUTO_CRUISE on CAN FD. 32 = the highest free bit below the kova
// bits (64+). Off: as before.
// KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치. 운전자 MAIN·LFA 뒤 레이더 MAIN 켜짐 = 항시 조향 운전자 켬, 콤마 MAIN 뒤는 설정 비트일 때만,
// MAIN 꺼짐 = 끔, 콤마 MAIN·SET 사본은 CAN FD 자동 크루즈 꼴. 끔 = 지금 그대로.
// KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인 ①A·②A): with openpilot longitudinal too - panda keeps the host's
// openpilot MAIN (starts on only with ALT_EXP_ALWAYS_ON_LATERAL or ALT_EXP_PEDAL_RESUME, the driver MAIN press toggles it, the host
// turning it on again only standing still), nothing is allowed while it is off, the driver MAIN on and, with a setting flag, the
// accelerator moment engage always-on lateral, ALT_EXP_PEDAL_RESUME the pedals like CAN FD (safety/modes/hyundai.h).
// KOVA kova_canmain2_1210: openpilot 종방향 CAN 도 — 판다가 콤마 MAIN 상태를 같이 듦(새 비트·새 칸 0).
#define ALT_EXP_HYUNDAI_CAN_MAIN_STEER 32U

typedef enum {
  CHRYSLER_RAM_DT,
  CHRYSLER_RAM_HD,
  CHRYSLER_PACIFICA,  // plus Jeep
} ChryslerPlatform;

typedef enum {
  GM_ASCM,
  GM_CAM
} GmHardware;

typedef enum {HONDA_NIDEC, HONDA_BOSCH} HondaHw;

// for safety modes with curvature steering control
typedef struct {
  int desired_last;
  uint32_t rt_msgs;
  uint32_t rt_msgs_prev;
  uint32_t ts_check_last;
  int steer_power_last;
  struct sample_t meas;          // last 6 steer curvatures
} CurvatureSteeringState;

typedef struct {
  // This can be set by the safety hooks
  bool controls_allowed;
  bool relay_malfunction;
  bool gas_pressed;
  bool gas_pressed_prev;
  bool brake_pressed;
  bool brake_pressed_prev;
  bool regen_braking;
  bool regen_braking_prev;
  bool steering_disengage;
  bool steering_disengage_prev;
  bool cruise_engaged_prev;
  // KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청·17:59:29 승인 ①B ②B ③A ④ ⑤A): Tesla Gen2 steering pause (param 8,
  // tesla.h). Here it takes the padding byte before vehicle_speed, so the state copies keep their size (2048 B MPU region).
  // KOVA kova_teslasoftovimpl_1211: 테슬라 Gen2 핸들 쉼(param 8, tesla.h) — vehicle_speed 앞 빈 바이트 자리라 안전 상태 크기 그대로.
  bool tesla_steer_pause;
  struct sample_t vehicle_speed;
  struct sample_t vehicle_speed_2;
  bool vehicle_moving;
  bool acc_main_on; // referred to as "ACC off" in ISO 15622:2018
  uint8_t cruise_button_prev;
  bool safety_rx_checks_invalid;
  bool lateral_engaged;  // driver engaged always-on lateral since the safety mode was set
  // KOVA kova_aldep_1219: LATERAL_DEPARTURE_* bits in a padding byte after lateral_engaged, the two times in Hyundai CAN mode
  // fields (see hyundai_can_main_seen): the two safety copies keep their size (2048 B MPU region).
  // KOVA kova_aldep_1219: 출발 조향 비트(빈 바이트 자리)·시각 둘은 CAN 모드 칸 — 안전 상태 크기 그대로.
  uint8_t lateral_departure;

  // for safety modes with torque steering control
  int desired_torque_last;       // last desired steer torque
  int rt_torque_last;            // last desired torque for real time check
  int valid_steer_req_count;     // counter for steer request bit matching non-zero torque
  int invalid_steer_req_count;   // counter to allow multiple frames of mismatching torque request bit
  struct sample_t torque_meas;       // last 6 motor torques produced by the eps
  struct sample_t torque_driver;     // last 6 driver torques measured
  uint32_t ts_torque_check_last;
  uint32_t ts_steer_req_mismatch_last;  // last timestamp steer req was mismatched with torque

  // state for controls_allowed timeout logic
  bool heartbeat_engaged;             // openpilot enabled, passed in heartbeat USB command
  uint32_t heartbeat_engaged_mismatches;  // count of mismatches between heartbeat_engaged and controls_allowed

  // for safety modes with angle steering control
  uint32_t rt_angle_msgs;
  uint32_t ts_angle_check_last;
  int desired_angle_last;
  struct sample_t angle_meas;         // last 6 steer angles

  CurvatureSteeringState curvature_state;

  // time since safety mode has been changed
  uint32_t safety_mode_cnt;

  RxStatus rx_status[MAX_RX_CHECKS];  // dynamic state of current_safety_config.rx_checks

  uint32_t honda_brake;
  bool honda_brake_switch_prev;
  bool honda_fwd_brake;

  uint8_t hyundai_last_button_interaction;  // button messages since the user pressed an enable button
  uint8_t hyundai_angle_stock_lfa[17];       // bytes 7..23 of stock camera LFA_ALT
  uint8_t hyundai_angle_stock_lfa_state;
  bool hyundai_angle_stock_lfa_valid;
  uint8_t hyundai_angle_tx_counter;
  bool hyundai_angle_tx_counter_valid;
  uint8_t hyundai_angle_stock_mdps[24];
  bool hyundai_angle_stock_mdps_valid;
  uint8_t hyundai_angle_stock_mdps_prev[24];
  bool hyundai_angle_stock_mdps_prev_valid;
  uint8_t hyundai_angle_mdps_tx_counter;
  bool hyundai_angle_mdps_tx_counter_valid;
  bool hyundai_angle_mdps_fault;  // last MDPS frame had an invalid angle or an MDPS fault
  bool hyundai_angle_steer_active;        // the last accepted LFA_ALT (0xCB) command was active (state 2)
  bool hyundai_angle_ext_fault_hideable;  // the current MDPS external-only fault (Lv2 = 2) began while openpilot steered
  uint32_t hyundai_angle_ext_fault_ts;    // first MDPS frame of the current external-only fault
  bool hyundai_ccnc_host_seen;      // host sent a valid CCNC_0x161 copy (kept, kova_txfix_1202) and no invalid one since
  uint32_t hyundai_ccnc_host_ts;    // last valid host CCNC_0x161 copy
  uint8_t hyundai_ccnc_host[32];    // kova_txfix_1202: the last valid host CCNC_0x161 copy, put into the stock frames
  uint8_t hyundai_ccnc_stock[32];   // last stock CCNC_0x161 frame from the camera
  bool hyundai_ccnc_stock_valid;
  bool hyundai_nav_host_seen;       // host sent a valid 0x4A3 road class copy and has not fallen behind since
  uint32_t hyundai_nav_host_ts;     // last valid host 0x4A3 copy
  bool hyundai_nav_stock_pending;   // the last stock 0x4A3 from the car was held back and waits for its host copy
  bool hyundai_lfa_host_seen;       // host sent a valid LFA 0x12A copy and has not fallen behind since
  uint32_t hyundai_lfa_host_ts;     // last valid host LFA 0x12A copy
  uint8_t hyundai_lfa_stock_held;   // newest stock LFA 0x12A frames from the camera held back for their host copies (0-4)
  uint8_t hyundai_lfa_stock[4][16]; // last four stock LFA 0x12A frames from the camera, [0] the newest
  uint8_t hyundai_lfa_stock_count;  // stock LFA 0x12A frames received, up to 4
  bool hyundai_pedal_resume_blocked;  // CANCEL pressed since the last SET/RES; blocks pedal resume
  bool hyundai_hda_driver_seen;        // a driver CRUISE_BUTTONS (0x1CF) frame was received on the car bus
  bool hyundai_hda_driver_pressed;     // the last driver CRUISE_BUTTONS frame was not the idle frame (a button or other bit)
  bool hyundai_hda_press_pending;      // an accepted host MAIN/LFA press copy waits to hold back the next driver frame
  uint32_t hyundai_hda_press_ts;       // last accepted host press copy
  uint32_t hyundai_hda_press_start_ts; // first accepted copy of the current press
  uint8_t hyundai_hda_press_copies;    // copies accepted in the current press
  uint8_t hyundai_hda_press_button;    // button byte (0x08 MAIN or 0x80 LFA) of the current press
  // KOVA kova_canmain2_1210: in the Hyundai CAN mode with openpilot longitudinal and ALT_EXP_HYUNDAI_CAN_MAIN_STEER these also hold
  // the host SCC11 MainMode_ACC (hyundai_scc_main_on), the openpilot MAIN off, the last CLU11 MAIN bit and acc_main_on TCS13
  // ACCEnable 0 (one mode runs at a time). KOVA kova_canmain2_1210: CAN openpilot 종방향에서 같은 칸을 다시 씀(새 칸 0).
  // KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): the Tesla mode
  // (tesla.h, ALT_EXP_STOCK_AUTO_CRUISE on the Gen2 layout) keeps its automatic cruise state in these Hyundai fields, which it never
  // uses otherwise (one safety mode runs at a time, set_hooks_copy zeroes them): hyundai_scc_main_on = DI_cruiseState STANDBY,
  // hyundai_gas_seen/_ts = the accelerator, hyundai_can_host_main_seen/_ts = our last wheel press, hyundai_can_driver_main_seen/_ts =
  // the last real driver wheel press on bus 1. No new field: the two safety copies keep their size (2048 B MPU region).
  // KOVA kova_teslaautocruiseimpl_1211: 테슬라 자동 크루즈가 이 현대 칸을 같이 씀(한 번에 한 모드, 새 칸 0 — 크기 그대로).
  // KOVA kova_aldep_1219: the Hyundai CAN FD mode (ALT_EXP_CANFD_LATERAL_DEPARTURE) keeps its departure times here, the CAN FD
  // mode never uses these CAN fields otherwise: hyundai_can_press_start_ts = the D start, hyundai_can_driver_main_ts = the
  // accelerator change. KOVA kova_aldep_1219: CAN-FD 출발 조향 시각 둘(D 시작·페달 바뀜)이 이 CAN 칸을 같이 씀(새 칸 0).
  // KOVA kova_teslatick_1219: the Tesla wheel tick (tesla.h, ALT_EXP_STOCK_HDA_SYNC on the Gen2 layout) keeps hyundai_cam_cruise_engaged =
  // DI_cruiseState ENABLED or OVERRIDE, hyundai_can_main_seen / hyundai_can_press_start_ts = the last real page 1 frame not the idle frame.
  // KOVA kova_teslatick_1219: 테슬라 휠 올림이 이 현대 칸 셋을 같이 씀(테슬라 모드는 이 칸을 안 썼음, 새 칸 0 — 크기 그대로).
  // KOVA kova_teslabrakeresume_1220: the Tesla automatic cruise also keeps the last brake release while moving in hyundai_cam_hda_seen /
  // hyundai_cam_hda_ts below (tesla.h; the Hyundai CAN FD mode's camera LFAHDA_CLUSTER fields, never used by the Tesla mode otherwise).
  // KOVA kova_teslabrakeresume_1220: 테슬라 자동 크루즈가 달리며 브레이크 뗀 시각을 아래 hyundai_cam_hda_seen/_ts 에 같이 씀(새 칸 0 — 크기 그대로).
  // KOVA kova_ioniq5mdpslka_1226 (janpoo 12/26 16:00:04 글 1586277401766395997 '차량에 특정 짓지 않고 이 신호가 나오면 적용', 16:10:36
  // 글 1586280052583305287 '승인'): the Hyundai CAN FD mode without angle steering keeps the newest camera LFA 0x12A (bus 2) in three
  // CAN fields it never uses otherwise (hyundai_canfd_rx_unchecked_hook, hyundai_canfd_mdps_fwd_replace): hyundai_can_host_main_seen =
  // the newest one was valid (16 bytes, checksum), hyundai_can_host_main_ts = its time, hyundai_can_cluster_idle = its ActToiSta was 0
  // (the camera asks no steering). No new field: the two safety copies keep their size (2048 B MPU region).
  // KOVA kova_ioniq5mdpslka_1226: 각도 아닌 CAN-FD 가 카메라 0x12A 최신 장(맞는 장인지·시각·요청 0 인지)을 이 CAN 칸 셋에 같이 씀(새 칸 0 — 크기 그대로).
  bool hyundai_scc_main_on;            // camera SCC_CONTROL MainMode_ACC, read with stock longitudinal
  bool hyundai_cam_cruise_engaged;     // kova_txfix_1202: camera SCC_CONTROL MainMode_ACC 1 and ACCMode 1, openpilot longitudinal
  bool hyundai_driver_main_off;        // the openpilot MAIN is off by the driver MAIN toggle (MAIN start, angle steering)
  bool hyundai_main_button_prev;       // the last driver CRUISE_BUTTONS frame had the MAIN bit
  bool hyundai_main_on_press;          // the driver MAIN press in progress turns the openpilot MAIN on (MAIN start)
  bool hyundai_gas_seen;               // the accelerator was seen pressed since the safety mode was set
  uint32_t hyundai_gas_ts;             // last time the accelerator was seen pressed
  // KOVA kova_canmain_1209 (ALT_EXP_HYUNDAI_CAN_MAIN_STEER, Hyundai CAN): the radar MAIN is hyundai_scc_main_on (SCC11)
  // KOVA kova_buildfail_1210 (janpoo 12/10 07:37 '4aa6e8f77 이 빌드되지 못했데'): the same fields, the four flags
  // before the times so this block has no padding. safety_a and safety_b must fit one 2048 byte MPU region of the panda
  // (panda board/stm32h7/stm32h7x5_flash.ld); with the 0x1EA hold fields they were 2085 bytes and main.elf did not link.
  // KOVA kova_buildfail_1210: 칸은 그대로, 참·거짓 넷을 시각 칸 앞으로(빈 칸 0). 두 안전 사본이 판다 MPU 칸 2048 B 에
  // KOVA kova_buildfail_1210: 들어가야 함 — 0x1EA 유지 칸까지 2085 B 라 판다 펌웨어(main.elf) 링크가 실패했음.
  bool hyundai_can_main_seen;           // an SCC11 frame arrived since the safety mode was set
  bool hyundai_can_driver_main_seen;    // a cluster CLU11 frame with the MAIN bit arrived since the safety mode was set
  bool hyundai_can_host_main_seen;      // an accepted host MAIN copy since the safety mode was set
  bool hyundai_can_cluster_idle;        // the last cluster CLU11 frame had no cruise button and no MAIN bit
  uint32_t hyundai_can_driver_main_ts;  // last cluster CLU11 frame with the MAIN bit
  uint32_t hyundai_can_host_main_ts;    // last accepted host MAIN copy
  uint32_t hyundai_can_press_start_ts;  // first accepted copy of the current host press
  uint8_t hyundai_can_press_copies;     // copies accepted in the current host press
  uint8_t hyundai_can_press_kind;       // 1 MAIN or 2 SET: the current host press
  // KOVA steering.auto_blinker (CANFD_SPAS_BLINKER), [0] SPAS1 0x165, [1] SPAS2 0x16A on the car bus
  bool hyundai_spas_stock_seen[2];     // a valid stock frame arrived since the safety mode was set
  uint32_t hyundai_spas_stock_ts[2];   // last valid stock frame
  bool hyundai_spas_kept[2];           // an accepted host frame waits for the next stock frame
  uint32_t hyundai_spas_kept_ts[2];    // when the kept host frame was accepted
  uint8_t hyundai_spas_kept_data[2][32];  // the kept host frame (SPAS1 24 bytes, SPAS2 32 bytes)
  // KOVA kova_hdasync_1201 (ALT_EXP_STOCK_HDA_SYNC with openpilot longitudinal): the button of the newest kept host
  // CRUISE_BUTTONS frame goes into the driver frames forwarded to the camera (hyundai_canfd_fwd_replace_hook)
  bool hyundai_hda_host_seen;          // a host CRUISE_BUTTONS frame towards the camera was kept
  uint32_t hyundai_hda_host_ts;        // when the newest one was kept
  uint8_t hyundai_hda_host_button;     // its button byte (0 idle, 0x08 MAIN, 0x80 LFA, 1 RES, 2 SET)
  // KOVA kova_hdasync_1201: camera LFAHDA_CLUSTER (0x1E0, bus 2) HDA_CntrlModSta and the 0x4B9 wake up frames
  // KOVA kova_teslabrakeresume_1220: in the Tesla mode hyundai_cam_hda_seen/_ts = the last brake release while moving (tesla.h)
  bool hyundai_cam_hda_seen;           // a valid camera LFAHDA_CLUSTER frame arrived since the safety mode was set
  uint32_t hyundai_cam_hda_ts;         // the last one
  uint8_t hyundai_cam_hda_mode;        // its HDA_CntrlModSta (0 off, 1 ready, 2 active)
  bool hyundai_4b9_car_seen;           // a 0x4B9 frame arrived on the car bus since the safety mode was set
  uint32_t hyundai_4b9_car_ts;         // the last one
  bool hyundai_4b9_host_seen;          // a host 0x4B9 frame towards the camera was accepted
  uint32_t hyundai_4b9_host_ts;        // the last accepted one
  uint32_t hyundai_4b9_window_ts;      // start of the current host 0x4B9 window
  uint8_t hyundai_4b9_window_cnt;      // host 0x4B9 frames accepted in it
  // KOVA kova_lfagreen3_1208 (ALT_EXP_STOCK_LFA_GREEN): the car's hands-on frame 0x2AF (bus 0) and the host copies of it towards
  // the camera (bus 2), and the host LFAHDA_CLUSTER 0x1E0 copy (bus 0, kept) whose LFA_ICON goes into the camera frames
  // KOVA kova_lfagreen3_1208: 차 손 닿음 0x2AF(최신·바로 앞)·카메라로 가는 사본, 계기판 0x1E0 사본(들고 있다 LFA 칸만)
  uint8_t hyundai_touch_stock[8];      // the newest car 0x2AF frame
  bool hyundai_touch_stock_valid;
  uint8_t hyundai_touch_stock_prev[8]; // the one before
  bool hyundai_touch_stock_prev_valid;
  bool hyundai_touch_host_seen;        // a valid host 0x2AF copy was accepted
  uint32_t hyundai_touch_host_ts;      // the last one
  bool hyundai_lfahda_host_seen;       // a valid host LFAHDA_CLUSTER copy was kept
  uint32_t hyundai_lfahda_host_ts;     // the last one
  uint8_t hyundai_lfahda_host_icon;    // its LFA_ICON (bits 47-48)
  // KOVA kova_ldwvib_1209 (ALT_EXP_LANE_DEPARTURE_HAPTIC): the kept host CCNC_0x162 copy, only its VIBRATE
  // KOVA kova_ldwvib_1209: 들고 있는 0x162 사본의 진동 칸만
  bool hyundai_ldw_host_seen;          // a valid host CCNC_0x162 copy was kept
  uint32_t hyundai_ldw_host_ts;        // the last one
  uint8_t hyundai_ldw_host_vibrate;    // its VIBRATE (bits 52-54)
  // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A) (CANFD_ADRV_BLINK_HOLD): the newest camera ADRV_0x1ea and the
  // kept host copy, only its hold bits. KOVA kova_adrvhold2_1209: 카메라 0x1EA 본 때·들고 있는 0x1EA 사본의 유지 비트만.
  // KOVA kova_buildfail_1210 (janpoo 12/10 07:37 '4aa6e8f77 이 빌드되지 못했데'): the same fields, the two flags
  // and the hold byte before the times (they fill the three bytes after hyundai_ldw_host_vibrate), see hyundai_can_main_seen.
  // KOVA kova_buildfail_1210: 칸은 그대로, 참·거짓 둘·유지 바이트를 시각 칸 앞으로(빈 칸 0, hyundai_can_main_seen 주석 참고).
  bool hyundai_adrv_cam_seen;          // a camera ADRV_0x1ea (bus 2, 32 bytes) arrived with the flag
  bool hyundai_adrv_host_seen;         // a valid host ADRV_0x1ea copy was kept
  uint8_t hyundai_adrv_host_hold;      // its byte 3 & 0x60 (0x20 left, 0x40 right, 0 none)
  uint32_t hyundai_adrv_cam_ts;        // the last camera ADRV_0x1ea
  uint32_t hyundai_adrv_host_ts;       // the last kept host ADRV_0x1ea copy
  bool tesla_stock_aeb;
  // Only rising edges while controls are not allowed are considered for these systems:
  // TODO: Only LKAS (non-emergency) is currently supported since we've only seen it
  bool tesla_stock_lkas;
  bool tesla_stock_lkas_prev;
  // KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 layout stock steering latch
  // (any type but NONE) and whether the last DAS_steeringControl openpilot sent was ANGLE_CONTROL
  // KOVA kova_teslasteer_1210: Gen2 순정 조향 래치(NONE 아닌 종류)·마지막으로 내보낸 콤마 0x488 이 ANGLE 인지
  bool tesla_stock_steering;
  bool tesla_stock_steering_prev;
  bool tesla_angle_cmd_active;
  // Only Summon is currently supported due to Autopark not setting Autopark state properly
  bool tesla_autopark;
  bool tesla_autopark_prev;

  bool volkswagen_set_button_prev;
  bool volkswagen_resume_button_prev;
  bool volkswagen_brake_pedal_switch;
  bool volkswagen_brake_pressure_detected;
} SafetyState;

typedef struct {
  uint16_t current_safety_mode;
  uint16_t current_safety_param;
  const safety_hooks *current_hooks;
  safety_config current_safety_config;
  int alternative_experience;

  ChryslerPlatform chrysler_platform;

  GmHardware gm_hw;
  const LongitudinalLimits *gm_long_limits;
  bool gm_pcm_cruise;

  bool honda_alt_brake_msg;
  bool honda_bosch_long;
  bool honda_bosch_radarless;
  bool honda_bosch_canfd;
  HondaHw honda_hw;

  bool hyundai_ev_gas_signal;
  bool hyundai_hybrid_gas_signal;
  bool hyundai_longitudinal;
  bool hyundai_camera_scc;
  bool hyundai_canfd_lka_steer_msg;
  bool hyundai_alt_limits;
  bool hyundai_fcev_gas_signal;
  bool hyundai_alt_limits_2;
  bool hyundai_legacy;
  bool hyundai_canfd_alt_buttons;
  bool hyundai_canfd_lka_steer_msg_alt;
  bool hyundai_canfd_angle_steering;
  bool hyundai_canfd_spas_blinker;
  // KOVA kova_buildfail_1210: hyundai_canfd_adrv_blink_hold (kova_adrvhold2_1209) is at the end of this struct / 이 구조 맨 끝에 있음

  bool nissan_alt_eps;

  bool subaru_gen2;
  bool subaru_pg_reversed_driver_torque;

  bool tesla_longitudinal;
  // KOVA kova_teslasteer_1210: Gen2 layout (param 4): steer ratio 14 angle limits, any stock steering latch, 5 Nm disengage
  // KOVA kova_teslasteer_1210: Gen2(param 4) — 각도 한계 조향비 14·순정 조향 래치·5 Nm 해제
  bool tesla_gen2_layout;

  bool toyota_secoc;
  bool toyota_alt_brake;
  bool toyota_stock_longitudinal;
  bool toyota_lta;
  int toyota_dbc_eps_torque_factor;   // conversion factor for STEER_TORQUE_EPS in %: see dbc file

  bool volkswagen_longitudinal;
  bool volkswagen_meb_alt_crc;
  // KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): CANFD_ADRV_BLINK_HOLD with the turn signal frames on angle
  // steering. KOVA kova_adrvhold2_1209: 운전자 깜빡이 0x1EA 유지 비트(깜빡이 비트·각도 조향일 때만).
  // KOVA kova_buildfail_1210 (janpoo 12/10 07:37 '4aa6e8f77 이 빌드되지 못했데'): the same field, here in the end
  // padding instead of after hyundai_canfd_spas_blinker (4 more bytes there), see SafetyState hyundai_can_main_seen.
  // KOVA kova_buildfail_1210: 칸은 그대로, 끝 빈 칸에 둠(hyundai_canfd_spas_blinker 뒤면 4 B 늘어 두 사본이 판다 MPU 칸을 넘음).
  bool hyundai_canfd_adrv_blink_hold;
  // KOVA kova_caricons_1223b (janpoo 12/23 14:55:38 글 1585174023539789946 'D', 15:56:39 글 1585189378257461290 '사용자 설정없이'):
  // CANFD_CCNC_CAR_ICONS on angle steering, the cluster white box as a white car and (kova_caricons_1223d, 21:43:07 글 1585276571076268043) the gray box as a gray
  // car (hyundai_canfd_ccnc_162_car_icons; no setting -
  // kovapilot sets the bit every start on a supported car). In the last padding byte of this struct, so the two safety copies keep
  // their size (2048 B MPU region, see SafetyState hyundai_can_main_seen).
  // KOVA kova_caricons_1223b: 계기판 흰 네모→흰 승용·회색 네모→회색 승용(1223d) 비트(각도 조향일 때만, 지원 차면 kovapilot 이 시동마다 세움). 구조 끝 빈 바이트 자리라
  // 안전 사본 크기 그대로.
  bool hyundai_canfd_ccnc_car_icons;
} SafetySetup;

typedef struct {
  SafetyState state;
  SafetySetup setup;
} SafetyCopy;

extern SafetyCopy safety_a;
extern SafetyCopy safety_b;
extern SafetyCopy *current_copy;
#define safety (current_copy->state)
#define safety_setup (current_copy->setup)

extern bool safety_redundancy_fault;

typedef struct {
  uint16_t id;
  const safety_hooks *hooks;
} safety_hook_config;

int safety_fwd_hook(int bus_num, int addr);
int set_safety_hooks(uint16_t mode, uint16_t param);

extern const safety_hooks chrysler_cusw_hooks;
extern const safety_hooks alloutput_hooks;
extern const safety_hooks subaru_preglobal_hooks;
extern const safety_hooks volkswagen_mlb_hooks;
extern const safety_hooks volkswagen_pq_hooks;
extern const safety_hooks psa_hooks;
extern const safety_hooks byd_hooks;
extern const safety_hooks mg_hooks;

#endif  // SAFETY_DECLARATIONS_H
