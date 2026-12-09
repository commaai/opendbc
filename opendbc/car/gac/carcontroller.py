import numpy as np
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, DT_CTRL
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.gac.gaccan import create_lkas_cmd
from opendbc.car.gac.values import CarControllerParams


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.main])
    self.apply_angle_last = 0.
    self.angle_filtered = 0.

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators

    # LKAS_CMD replaces the camera's 100 Hz frame (the panda blocks the camera's), so it is sent every frame.
    # this replaces stock ICA steering while openpilot runs; stock ACC is untouched
    if CS.lkas_cmd:
      # hand over like the stock camera as soon as the driver steers: holding 0x80 against the driver makes the EPS
      # refuse LKA (0xC0) until the next ignition cycle
      lat_active = CC.latActive and not CS.out.steeringPressed
      # openpilot barely smooths the curvature below ~20 km/h, so the wheel twitched ~3x/s in traffic; low-pass it there
      if lat_active:
        tau = np.interp(CS.out.vEgoRaw, *CarControllerParams.LOW_SPEED_FILTER_TAU)
        self.angle_filtered += (actuators.steeringAngleDeg - self.angle_filtered) * DT_CTRL / (tau + DT_CTRL)
      else:
        self.angle_filtered = CS.out.steeringAngleDeg
      apply_angle = apply_std_steer_angle_limits(self.angle_filtered, self.apply_angle_last, CS.out.vEgoRaw,
                                                 CS.out.steeringAngleDeg, lat_active, CarControllerParams.ANGLE_LIMITS)
      can_sends.append(create_lkas_cmd(self.packer, CS.lkas_cmd, lat_active, apply_angle, self.frame % 256))
      # not steering, the camera's angle goes out: ramp from that like the panda does, else the first steering frame
      # can jump more than the rate limit and gets blocked
      self.apply_angle_last = apply_angle if lat_active else CS.lkas_cmd["STEER_ANGLE_CMD"]

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    self.frame += 1
    return new_actuators, can_sends
