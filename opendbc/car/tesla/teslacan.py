from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams
from opendbc.car.tesla.values import TeslaKovaFlags  # KOVA kova_teslasettingsimpl_1212
from opendbc.car.kova_flags import kova_flags  # KOVA kova_teslasettingsimpl_1212


class TeslaCAN:
  def __init__(self, CP, packer):
    self.CP = CP
    self.packer = packer

  # KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190): haptic = the lane departure vibration bit
  # of our DAS_steeringControl (carcontroller, only with ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC); False (the default and
  # every other caller) sends the bytes as before
  # KOVA kova_teslasettingsimpl_1212: haptic = 콤마 0x488 의 차선 이탈 진동 칸(carcontroller, 비트 있을 때만) — 거짓(기본·다른 부르는 곳)이면 바이트 그대로
  def create_steering_control(self, angle, enabled, haptic=False):  # KOVA kova_teslasettingsimpl_1212: + haptic
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": 1 if haptic else 0,  # KOVA kova_teslasettingsimpl_1212: was 0 / 원래 늘 0
      "DAS_steeringControlType": 1 if enabled else 0,  # ANGLE_CONTROL
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active):
    set_speed = min(max(v_ego + accel, 0) * CV.MS_TO_KPH, 400)

    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": CarControllerParams.JERK_LIMIT_MIN,
      "DAS_jerkMax": CarControllerParams.JERK_LIMIT_MAX,
      "DAS_accelMin": accel,
      "DAS_accelMax": max(accel, 0),
      "DAS_controlCounter": counter,
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_steering_allowed(self):
    values = {
      "APS_eacAllow": 1,
    }

    return self.packer.make_can_msg("APS_eacMonitor", CANBUS.party, values)


def tesla_checksum(address: int, sig, d: bytearray) -> int:
  checksum = (address & 0xFF) + ((address >> 8) & 0xFF)
  checksum_byte = sig.start_bit // 8
  for i in range(len(d)):
    if i != checksum_byte:
      checksum += d[i]
  return checksum & 0xFF


# KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190): the lane departure vibration
# (ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC) on the Gen2 layout only (the Model Y HW4.5: CarParams.kovaFlags GEN2_LAYOUT, as carstate
# and carcontroller read it), not on a passive, dashcam only or notCar start; kovapilot lateral/lane_departure_haptic.py and the
# carcontroller use this one judgement
# KOVA kova_teslasettingsimpl_1212: 차선 이탈 진동 지원 = Gen2(모델 Y HW4.5, carstate·carcontroller 와 같은 kovaFlags GEN2_LAYOUT)만, passive·대시캠·notCar
# KOVA kova_teslasettingsimpl_1212: 시동은 아님 — kovapilot 판단과 carcontroller 가 이 한 곳을 씀
def lane_departure_haptic_supported(CP) -> bool:
  return bool(CP.brand == "tesla" and kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT and not (CP.passive or CP.dashcamOnly or CP.notCar))
