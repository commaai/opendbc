import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus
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
    self.lat_active = False
    self.VM = VehicleModel(get_safety_CP())
    self.camera_timestamp = 0
    self.torque_limit = 0.
    self.eps_active_last = False
    self.override_until = 0

  def long_accel(self, CC, camera_lka: dict, standstill: bool) -> float | None:
    if not (self.CP.openpilotLongitudinalControl and CC.longActive and
            int(camera_lka["addc_acc_mode"]) == leapmotorcan.ACC_STATE_ENGAGED and not camera_lka["addc_acc_target_acc_vd"]):
      return None
    accel = float(np.clip(CC.actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    # The camera uses dec_to_stop during a hold, even when acc_hold_sts stays clear.
    if standstill and not leapmotorcan.driveoff_allowed(camera_lka):
      accel = min(accel, camera_lka["addc_acc_target_acc"], 0.)
    return accel

  def update_steering(self, CC, CS, lat_active: bool):
    angle = CS.out.steeringAngleDeg
    target = CC.actuators.steeringAngleDeg
    speed = CS.out.vEgoRaw

    if self.override_until:
      aligned = abs(target - angle) < CarControllerParams.DRIVER_RELEASE_ANGLE
      lat_active = lat_active and aligned and CS.steering_timestamp >= self.override_until

    # Track the wheel until the EPS takes control. Send an inactive frame when it releases.
    if not self.lat_active or not CS.eps_active:
      max_angle = get_max_angle_vm(max(speed, 1.), self.VM, CarControllerParams)
      within_limits = abs(target - angle) < CarControllerParams.TAKE_BACK_MAX_ANGLE_ERROR and abs(angle) < max_angle - 1.
      released = self.eps_active_last and not CS.eps_active
      lat_active = lat_active and within_limits and not released
      target = angle
      self.torque_limit = 0.

    if lat_active:
      self.override_until = 0
    self.apply_angle_last = apply_steer_angle_limits_vm(target, self.apply_angle_last, speed, angle, lat_active, CarControllerParams, self.VM)
    self.lat_active = lat_active
    self.eps_active_last = CS.eps_active

    # Yield as the driver adds torque, then ramp assistance back in.
    limit = np.interp(abs(CS.out.steeringTorque), [CarControllerParams.STEER_DRIVER_ALLOWANCE, CarControllerParams.DRIVER_OVERRIDE_TORQUE],
                      [CarControllerParams.TORQUE_MAX, CarControllerParams.TORQUE_MIN])
    self.torque_limit = min(self.torque_limit + CarControllerParams.TORQUE_DELTA_UP, limit) if lat_active else 0.

  def update(self, CC, CS, now_nanos):
    can_sends = []

    timeout = CarControllerParams.STEER_TIMEOUT_NS
    eps_fresh = CS.steering_timestamp > 0 and now_nanos - CS.steering_timestamp < timeout

    # Check every EPS sample, including those between camera frames.
    released = eps_fresh and abs(CS.out.steeringTorque) <= CarControllerParams.STEER_DRIVER_ALLOWANCE
    if not CC.latActive:
      self.override_until = 0
    elif CS.driver_override or (self.override_until and not released):
      self.override_until = now_nanos + CarControllerParams.DRIVER_RELEASE_TIME_NS

    # Send once per 50 Hz camera update so ACC and steering use the same counter.
    startup = not CS.camera_timestamp and self.frame % CarControllerParams.STEER_STEP == 0
    if startup or CS.camera_timestamp != self.camera_timestamp:
      continuous = self.camera_timestamp > 0 and CS.camera_timestamp - self.camera_timestamp < timeout
      self.camera_timestamp = CS.camera_timestamp
      send_adas = not CS.camera_aeb and now_nanos - CS.camera_timestamp < timeout
      active = send_adas and not startup and CS.out.cruiseState.enabled and not CS.out.brakePressed
      self.update_steering(CC, CS, active and continuous and eps_fresh and CC.latActive)

      if startup or send_adas:
        accel = self.long_accel(CC, CS.adas_lka, CS.out.standstill) if active and not CS.out.gasPressed else None
        can_sends.append(leapmotorcan.create_steering_control(self.packer, CS.adas_lka, self.apply_angle_last, self.lat_active, self.torque_limit, accel))

    if self.frame % CarControllerParams.STEER_STEP == 0 and CC.cruiseControl.cancel and CS.out.cruiseState.enabled and CS.powertrain_state is not None:
      can_sends.append(leapmotorcan.create_cancel(self.packer, CS.powertrain_state))

    new_actuators = CC.actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
