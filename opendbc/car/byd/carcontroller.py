from opendbc.can.packer import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm, common_fault_avoidance
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.byd import bydcan
from opendbc.car.byd.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


def get_safety_CP():
  from opendbc.car.byd.interface import CarInterface
  return CarInterface.get_non_essential_params("BYD_ATTO_3")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.apply_angle_last = 0.0
    self.lka_fault_frames = 0

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators
    hud_control = CC.hudControl

    if self.frame % 2:
      # The EPS latches out of LKA when the driver overpowers it and then ignores the angle command
      # - in one drive it stayed out for the remaining 115 s, through a full disengage and
      # re-engage, while openpilot went on reporting that it was steering. Cut STEER_REQ for a beat
      # whenever it is not executing, which resyncs the command to the wheel instead of letting it
      # diverge and is the only chance the EPS has to re-arm.
      self.lka_fault_frames, lat_active = common_fault_avoidance(not CS.eps_steering, CC.latActive, self.lka_fault_frames,
                                                                 CarControllerParams.LKA_FAULT_FRAMES,
                                                                 CarControllerParams.LKA_FAULT_CUT_FRAMES)

      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)

      cntr = (self.frame // 2) % 16
      can_sends.append(bydcan.create_steering_control(self.packer, self.apply_angle_last, lat_active, cntr))
      can_sends.append(bydcan.create_lkas_hud(self.packer, lat_active, cntr, CS.lkas_hud, hud_control))

    # Pulse the cancel rather than holding it: the car ignores ACC_ON_BTN held down.
    if CC.cruiseControl.cancel and self.frame % 2 == 0 and \
       self.frame % CarControllerParams.BUTTON_PULSE_PERIOD < CarControllerParams.BUTTON_PULSE_FRAMES:
      can_sends.append(bydcan.create_buttons(self.packer, CS.pcm_buttons_counter, cancel=True))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = float(self.apply_angle_last)

    self.frame += 1
    return new_actuators, can_sends
