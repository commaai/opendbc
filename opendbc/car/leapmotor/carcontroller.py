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
    self.lat_active_last = False
    self.VM = VehicleModel(get_safety_CP())
    self.last_steer_frame = -CarControllerParams.STEER_STEP
    self.steer_counter: int | None = None

  def long_accel(self, CC, camera_lka: dict, standstill: bool) -> float | None:
    if not (self.CP.openpilotLongitudinalControl and CC.longActive and
            int(camera_lka["addc_acc_mode"]) == leapmotorcan.ACC_STATE_ENGAGED and not camera_lka["addc_acc_target_acc_vd"]):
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
    can_sends = []
    last = CS.steer_loopback
    if last is not None and now_nanos - CS.steer_loopback_timestamp > CarControllerParams.STEER_TIMEOUT_NS:
      last = None
    unconfirmed = last is not None and self.steer_counter is not None and (last["COUNTER"] + 1) % 16 != self.steer_counter
    # Shift the 50 Hz send by one tick after a missed echo. A new ACC request can reach panda before our packet.
    if self.frame - self.last_steer_frame >= CarControllerParams.STEER_STEP + int(unconfirmed):
      self.last_steer_frame = self.frame
      camera = CS.adas_lka
      stale = CS.camera_timestamp > 0 and now_nanos - CS.camera_timestamp >= CarControllerParams.STEER_TIMEOUT_NS
      send_adas = not stale and not CS.camera_aeb
      active = send_adas and CS.camera_timestamp > 0 and not CS.out.brakePressed
      angle = CS.out.steeringAngleDeg
      target = CC.actuators.steeringAngleDeg
      speed = CS.out.vEgoRaw

      # Rate-limit from the last command panda actually transmitted.
      lat_active = active and CC.latActive and not CS.driver_override and last is not None
      last_angle, last_torque = angle, 0.
      if lat_active:
        last_angle = last["addc_lka_steering_wheel_angle"]
        if last["addc_lka_steer_wheel_ang_req"]:
          lat_active = self.lat_active_last
          last_torque = last["addc_ang_ctrl_trq_uppr_lim"]
        else:
          max_angle = get_max_angle_vm(max(speed, 1.), self.VM, CarControllerParams)
          lat_active = abs(target - angle) < CarControllerParams.TAKE_BACK_MAX_ANGLE_ERROR and abs(angle) < max_angle - 1.

        # Retry an unconfirmed step before reversing direction.
        if self.lat_active_last and unconfirmed:
          target = self.apply_angle_last

      self.apply_angle_last = apply_steer_angle_limits_vm(target, last_angle, speed, angle, lat_active, CarControllerParams, self.VM)
      self.lat_active_last = lat_active
      if send_adas:
        # Seed from the camera at startup and when taking over again after stock AEB.
        if self.steer_counter is None:
          self.steer_counter = CS.camera_counter
        torque = min(last_torque + CarControllerParams.TORQUE_DELTA_UP, CarControllerParams.TORQUE_MAX) if lat_active else 0.
        accel = self.long_accel(CC, camera, CS.out.standstill) if active and not CS.out.gasPressed else None
        can_sends.append(leapmotorcan.create_steering_control(self.packer, camera, self.apply_angle_last, lat_active, torque, accel, self.steer_counter))
        self.steer_counter = (self.steer_counter + 1) % 16
      else:
        self.steer_counter = None

    if self.frame % CarControllerParams.STEER_STEP == 0 and CC.cruiseControl.cancel and CS.out.cruiseState.enabled and CS.powertrain_state is not None:
      can_sends.append(leapmotorcan.create_cancel(self.packer, CS.powertrain_state))

    new_actuators = CC.actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
