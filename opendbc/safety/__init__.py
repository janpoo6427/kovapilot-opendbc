# constants from can.h
DLC_TO_LEN = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64]
LEN_TO_DLC = {length: dlc for (dlc, length) in enumerate(DLC_TO_LEN)}


class ALTERNATIVE_EXPERIENCE:
  DEFAULT = 0
  CANFD_LATERAL_DEPARTURE = 4  # KOVA kova_aldep_1219: Hyundai CAN FD EV departure steering (declarations.h)
  RAISE_LONGITUDINAL_LIMITS_TO_ISO_MAX = 8
  ALLOW_AEB = 16
  ALWAYS_ON_LATERAL = 1024
  PEDAL_RESUME = 2048
  STOCK_HDA_SYNC = 4096
  STOCK_HDA_ROAD = 8192
  STOCK_HANDS_OFF_CLEAR = 16384
  STOCK_AUTO_CRUISE = 512
  # KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21·13:33·13:37·14:27): stock LFA green while openpilot steers (Hyundai CAN FD angle
  # steering, carrot form); 256 = the highest bit below the kova bits (512+), CarParams.alternativeExperience is Int16.
  # KOVA kova_lfagreen3_1208: 콤마가 조향하는 동안 순정 LFA 초록(carrot 꼴). 256 = kova 비트(512 위) 바로 아래 빈 자리(칸은 Int16).
  STOCK_LFA_GREEN = 256
  # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): lane departure haptic (Hyundai CAN FD angle steering, the
  # camera CCNC_0x162 VIBRATE bit only); 128 = the highest free bit below the kova bits (256+), 1 and 2 stay free for upstream.
  # KOVA kova_ldwvib_1209: 차선 이탈 진동(카메라 0x162 진동 비트만). 128 = kova 비트(256 위) 바로 아래 빈 자리(1·2 는 순정 몫으로 둠).
  LANE_DEPARTURE_HAPTIC = 128
  # KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): keep the stock camera info while
  # openpilot steers (Hyundai CAN FD angle steering, always on for the supported cars, no setting): panda does not forward the
  # car's own 0x4B9 to the camera then, and the car code restarts the camera cruise with one MAIN press when its lane change
  # assist stays off; 64 = the highest free bit below the kova bits (128+), 32 stays free, 1 and 2 for upstream.
  # KOVA kova_stockinfo_1209: 조향 중 순정 정보(지원 차면 늘 켬, 설정 없음). 64 = kova 비트(128 위) 바로 아래 빈 자리(32 는 남김, 1·2 는 순정 몫).
  STEER_STOCK_INFO = 64
  # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): Hyundai/Kia CAN with stock
  # longitudinal, the cruise MAIN is the steering switch (card sets it on the supported cars, no setting): panda engages
  # always-on lateral when the radar or camera SCC MAIN turns on after a driver MAIN press or the LFA button, after our MAIN press
  # only with ALWAYS_ON_LATERAL or STOCK_AUTO_CRUISE, ends it when the MAIN turns off, and takes our MAIN and SET press copies (CLU11)
  # like the CAN FD stock automatic cruise; 32 = the highest free bit below the kova bits (64+), 1, 2 and 4 stay free.
  # KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치(지원 차면 늘 켬, 설정 없음). 32 = kova 비트(64 위) 바로 아래 빈 자리(1·2·4 는 남김).
  # KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인 ①A·②A): openpilot longitudinal CAN too (car/hyundai/can_oplong_main.py)
  # KOVA kova_canmain2_1210: openpilot 종방향 CAN 도(같은 비트).
  HYUNDAI_CAN_MAIN_STEER = 32
