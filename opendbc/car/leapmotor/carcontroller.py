import math
from collections import deque
import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


def get_safety_CP():
  # the safety model's vehicle-model limits are computed for this platform
  from opendbc.car.leapmotor.interface import CarInterface
  return CarInterface.get_non_essential_params("LEAPMOTOR_B10")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.apply_angle_last = 0.
    self.lcc_ramp = leapmotorcan.LCC_RAMP_IDLE
    self.blended_lcc_ramp = leapmotorcan.LCC_RAMP_IDLE
    self.steer_angle_history: deque[float | None] = deque(maxlen=CarControllerParams.BLEND_ANGLE_DELAY_FRAMES)
    self.blend_samples = 0
    self.lat_active_last = False
    self.VM = VehicleModel(get_safety_CP())
    self.camera_timestamp = 0
    self.ramp_boost = 0

  def update_ramp_boost(self, lat_active: bool, CS) -> int:
    if not lat_active or CS.out.vEgoRaw * 3.6 > CarControllerParams.RAMP_BOOST_MAX_SPEED:
      return 0
    behind = abs(self.apply_angle_last - CS.out.steeringAngleDeg)
    eps_torque = abs(CS.lateral_torque)
    boost = self.ramp_boost
    if eps_torque >= CarControllerParams.RAMP_BOOST_EPS_TORQUE_BACK or behind < CarControllerParams.RAMP_BOOST_CAUGHT_UP:
      boost -= 1
    elif behind > CarControllerParams.RAMP_BOOST_LAG and eps_torque < CarControllerParams.RAMP_BOOST_EPS_TORQUE_HOLD:
      boost += 1
    return min(max(boost, 0), leapmotorcan.LCC_RAMP_STEPS_MAX - leapmotorcan.LCC_RAMP_STEPS_MIN)

  def update_steer_blend(self, lat_active: bool, CS, now_nanos: int) -> bool:
    if not lat_active:
      self.steer_angle_history.clear()
      self.blend_samples = 0
      self.blended_lcc_ramp = self.lcc_ramp
      return False

    params = CarControllerParams
    eps_fresh = CS.steering_timestamp > 0 and 0 <= now_nanos - CS.steering_timestamp < params.BLEND_MAX_EPS_AGE_NS
    delayed_angle = self.steer_angle_history[0] if len(self.steer_angle_history) == params.BLEND_ANGLE_DELAY_FRAMES else None
    departing = (eps_fresh and delayed_angle is not None and CS.out.vEgoRaw >= params.BLEND_MIN_SPEED * CV.KPH_TO_MS and
                 abs(CS.out.steeringTorque) >= params.BLEND_MIN_DRIVER_TORQUE and
                 abs(CS.out.steeringAngleDeg - delayed_angle) >= params.BLEND_MIN_ANGLE_ERROR)
    self.blend_samples = min(self.blend_samples + 1, params.BLEND_MIN_SAMPLES) if departing else 0
    return eps_fresh

  def long_accel(self, CC, camera_lka: dict, standstill: bool) -> float | None:
    # Stock ACC owns engagement and accelerator override.
    if not (self.CP.openpilotLongitudinalControl and CC.longActive and
            int(camera_lka["addc_acc_mode"]) == leapmotorcan.ACC_STATE_ENGAGED and not camera_lka["addc_acc_target_acc_vd"] and
            not leapmotorcan.stock_aeb(camera_lka)):
      return None
    accel = float(np.clip(CC.actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    camera_accel = float(camera_lka["addc_acc_target_acc"])
    # The camera uses dec_to_stop during a hold, even when acc_hold_sts stays clear.
    if standstill and not leapmotorcan.driveoff_allowed(camera_lka):
      accel = min(accel, camera_accel, 0.)
    if camera_accel <= CarControllerParams.STOCK_BRAKE_PASSTHROUGH:
      accel = min(accel, camera_accel)
    return accel

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    # Panda passes the complete stock command through during emergency braking.
    stock_aeb = CS.adas_lka is not None and leapmotorcan.stock_aeb(CS.adas_lka)
    lat_active = CC.latActive and not CS.driver_override and not stock_aeb
    # Start re-engagement near the requested angle and within the limit panda will accept.
    if lat_active and not self.lat_active_last:
      lat_active = abs(actuators.steeringAngleDeg - CS.out.steeringAngleDeg) < CarControllerParams.TAKE_BACK_MAX_ANGLE_ERROR
      if CS.out.vEgoRaw > 1.:
        max_angle = get_max_angle_vm(CS.out.vEgoRaw, self.VM, CarControllerParams)
        lat_active = lat_active and abs(CS.out.steeringAngleDeg) < max_angle - 1.0

    # Replace each new 50 Hz camera frame once, including its rolling counter.
    steer_frame = CS.adas_lka is not None and CS.camera_timestamp != self.camera_timestamp
    eps_fresh = self.update_steer_blend(lat_active, CS, now_nanos)
    if steer_frame:
      self.camera_timestamp = CS.camera_timestamp
      camera_lka = CS.adas_lka
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
      lat_accel = self.VM.calc_curvature(math.radians(self.apply_angle_last), CS.out.vEgoRaw, 0.) * CS.out.vEgoRaw ** 2
      self.ramp_boost = self.update_ramp_boost(lat_active, CS)
      ramp_target = leapmotorcan.lcc_ramp_target(lat_accel, CS.out.vEgoRaw * 3.6, self.ramp_boost)
      self.lcc_ramp = leapmotorcan.lcc_ramp_next(self.lcc_ramp, lat_active, ramp_target)
      if lat_active and self.lat_active_last:
        blend_target = self.lcc_ramp
        if self.blend_samples >= CarControllerParams.BLEND_MIN_SAMPLES:
          blend_target = max(blend_target - CarControllerParams.BLEND_REDUCTION_STEPS, leapmotorcan.LCC_RAMP_STEPS_MIN)
        self.blended_lcc_ramp = min(self.lcc_ramp, leapmotorcan.lcc_ramp_next(self.blended_lcc_ramp, True, blend_target))
      else:
        self.blended_lcc_ramp = self.lcc_ramp
      if not stock_aeb:
        can_sends.append(leapmotorcan.create_steering_control(self.packer, camera_lka, self.apply_angle_last, lat_active,
                                                               self.blended_lcc_ramp, self.long_accel(CC, camera_lka, CS.out.standstill)))

    if lat_active:
      self.steer_angle_history.append(self.apply_angle_last if eps_fresh else None)

    if self.frame % CarControllerParams.STEER_STEP == 0 and CC.cruiseControl.cancel and CS.powertrain_state is not None:
      can_sends.append(leapmotorcan.create_cancel(self.packer, CS.powertrain_state))

    if steer_frame:
      self.lat_active_last = lat_active
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
