import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.tesla.values import GEN2_STEER_DISENGAGE_TORQUE, HW45_GEN2_STEER_RATIO  # KOVA kova_teslasteer_1210
from opendbc.car.tesla.values import TeslaKovaFlags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.car.kova_flags import kova_flags  # KOVA kova_adrvonly2_1210: 우리 표시는 kovaFlags 칸에
from opendbc.car.vehicle_model import VehicleModel


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


# KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): the Gen2 layout limits use the steer
# ratio of the HW45 car, the same as panda tesla.h TESLA_GEN2_STEERING_PARAMS (lateral accel and jerk limits unchanged)
# KOVA kova_teslasteer_1210: Gen2 한계용 차 모델 = 조향비 14(판다 tesla.h TESLA_GEN2_STEERING_PARAMS 와 같음, 옆 가속·저크 한계 그대로)
def get_gen2_safety_CP():
  CP = get_safety_CP()
  CP.steerRatio = HW45_GEN2_STEER_RATIO
  return CP


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_angle_last = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 layout limits, and the
    # panda stock steering latch followed here (latched, prev type not NONE, our last DAS_steeringControl was ANGLE_CONTROL)
    # KOVA kova_teslasteer_1210: Gen2 한계용 차 모델·판다 순정 조향 래치를 여기서도 셈(래치·앞 장 종류·마지막으로 보낸 0x488 이 ANGLE 인지)
    self.gen2_layout = bool(kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT)
    if self.gen2_layout:
      self.VM = VehicleModel(get_gen2_safety_CP())
    self.stock_steering_latched = False
    self.stock_steering_prev = False
    self.angle_cmd_sent = False

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    # Tesla EPS enforces disabling steering on heavy lateral override force.
    # When enabling in a tight curve, we wait until user reduces steering force to start steering.
    # Canceling is done on rising edge and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and CS.hands_on_level < 3
    # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): on the Gen2 layout, like panda
    # tesla.h: release above 5 Nm torsion bar torque, and follow the stock steering latch. It latches on a rising edge of any
    # stock DAS_steeringControlType but NONE unless our last DAS_steeringControl was ANGLE_CONTROL, and clears on NONE; while
    # it is set panda forwards the stock message and blocks ours, so we neither steer nor send it.
    # KOVA kova_teslasteer_1210: Gen2 는 판다 tesla.h 처럼 비틀림 5 Nm 넘으면 놓고, 순정 조향 래치(NONE 아닌 종류의 오름 —
    # KOVA kova_teslasteer_1210: 마지막으로 보낸 것이 ANGLE 이면 안 잡음, NONE 에 풀림)를 따라 셈 — 래치 중엔 판다가 순정 것을 넘기고
    # KOVA kova_teslasteer_1210: 우리 것은 막으니 조향도 보냄도 안 함
    if self.gen2_layout:
      for stock_type in CS.stock_steering_types:
        stock_now = stock_type != 0
        if stock_now and not self.stock_steering_prev and not self.angle_cmd_sent:
          self.stock_steering_latched = True
        # KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A):
        # a stock ANGLE_CONTROL frame always latches, also while we steer and without a rising edge, like panda tesla.h
        # KOVA kova_teslasplit_1210: 순정 종류 1(ANGLE) 장이면 콤마 조향 중이어도·오름이 아니어도 늘 래치(판다 tesla.h 와 같음)
        if stock_type == 1:  # ANGLE_CONTROL
          self.stock_steering_latched = True
        if not stock_now:
          self.stock_steering_latched = False
        self.stock_steering_prev = stock_now
      torsion_ok = abs(CS.out.steeringTorque) <= GEN2_STEER_DISENGAGE_TORQUE + 0.005
      lat_active = lat_active and torsion_ok and not self.stock_steering_latched

    if self.frame % 2 == 0:
      # Angular rate limit based on speed
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)

      can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, lat_active))
      # KOVA kova_teslasteer_1210 (janpoo 12/10 00:29 ①B·②A·③A·④A, 00:36 진행): Gen2 stock steering
      # latch: not sent (panda forwards the stock one), else remember what we sent
      # KOVA kova_teslasteer_1210: Gen2 순정 조향 래치 중엔 안 보냄(판다가 순정 것을 넘김), 아니면 보낸 종류를 기억
      if self.gen2_layout:
        if self.stock_steering_latched:
          can_sends.pop()
        else:
          self.angle_cmd_sent = lat_active

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
        # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09 ④): on the Gen2 layout a TACC driven with the car's Autosteer setting on
        # (invalidLkasSetting, its real cruise state with openpilot longitudinal: carstate) is cancelled, also while engaged
        # KOVA kova_teslalongimpl_1210: Gen2 콤마 종방향 켬 + 순정 오토스티어로 달리는 TACC = 끔(13), 콤마가 켜져 있어도
        if self.gen2_layout and CS.out.invalidLkasSetting and CS.out.cruiseState.enabled:
          state = 13
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
