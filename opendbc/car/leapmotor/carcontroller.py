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
    self.torque_limit = 0.
    self.lat_active_last = False
    self.VM = VehicleModel(get_safety_CP())
    self.camera_timestamp = 0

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
    if steer_frame:
      self.camera_timestamp = CS.camera_timestamp
      camera_lka = CS.adas_lka
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
      # Limit EPS authority independently of the angle request. Start from zero after every handoff.
      self.torque_limit = min(self.torque_limit + CarControllerParams.TORQUE_DELTA_UP, CarControllerParams.TORQUE_MAX) if lat_active else 0.
      self.lat_active_last = lat_active
      if not stock_aeb:
        can_sends.append(leapmotorcan.create_steering_control(self.packer, camera_lka, self.apply_angle_last, lat_active,
                                                               self.torque_limit, self.long_accel(CC, camera_lka, CS.out.standstill)))

    if self.frame % CarControllerParams.STEER_STEP == 0 and CC.cruiseControl.cancel and CS.powertrain_state is not None:
      can_sends.append(leapmotorcan.create_cancel(self.packer, CS.powertrain_state))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
