from opendbc.can.packer import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.gac.gaccan import create_lkas_cmd
from opendbc.car.gac.values import CarControllerParams


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.main])
    self.apply_angle_last = 0.

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators

    # LKAS_CMD replaces the camera's 100 Hz frame (the panda blocks the camera's), so it is sent every frame.
    # this replaces stock ICA steering while openpilot runs; stock ACC is untouched
    if CS.lkas_cmd:
      apply_angle = apply_std_steer_angle_limits(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                 CS.out.steeringAngleDeg, CC.latActive, CarControllerParams.ANGLE_LIMITS)
      can_sends.append(create_lkas_cmd(self.packer, CS.lkas_cmd, CC.latActive, apply_angle, self.frame % 256))
      self.apply_angle_last = apply_angle

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    self.frame += 1
    return new_actuators, can_sends
