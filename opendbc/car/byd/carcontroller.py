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
    self.driver_pause_frames = 0
    self.driver_over_frames = 0

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators
    hud_control = CC.hudControl

    if self.frame % 2:
      # Stop requesting while the driver fights the wheel, rather than disengaging on them. The EPS
      # latches out of LKA when it is overpowered - in one drive it stayed out for the remaining
      # 115 s, through a full disengage and re-engage - and an angle command that keeps pulling
      # against a held wheel is what drives it there. Tesla does the same with hands_on_level and
      # PSA with steeringPressed; Nissan instead scales its EPS torque limit down, because
      # otherwise "EPS will temp fault from high driver and LKAS torque". openpilot stays engaged,
      # and since the limiter resyncs apply_angle_last to the measured angle while inactive, it
      # picks the lane back up from wherever the driver leaves the wheel.
      # DRIVER_TORQUE carries 20 ms spikes of 20-35 when a hand rests on the wheel - the evening
      # drive of 2026-12-11 swung from +1 to -23 and back to -2 inside 40 ms - so the threshold has
      # to be debounced or the noise pauses us. A real override is nothing like that: the two on
      # 2026-12-09 held past 25 for 51 and 64 frames, against single-frame noise, so a few frames
      # separates them by an order of magnitude. Every brand debounces this signal the same way,
      # with update_steering_pressed(..., 5); it was the undebounced steeringDisengage that made a
      # single noisy frame disengage openpilot 12 times in one drive.
      if abs(CS.out.steeringTorque) > CarControllerParams.STEER_DRIVER_PAUSE:
        self.driver_over_frames += 1
      else:
        self.driver_over_frames = 0
      if self.driver_over_frames >= CarControllerParams.STEER_DRIVER_PAUSE_FRAMES:
        self.driver_pause_frames = CarControllerParams.STEER_DRIVER_PAUSE_HOLD
      self.driver_pause_frames = max(self.driver_pause_frames - 1, 0)
      lat_active = CC.latActive and self.driver_pause_frames == 0

      # If the EPS has stopped executing anyway, cut STEER_REQ for a beat: that resyncs the command
      # to the wheel instead of letting it diverge, and is the only chance the EPS has to re-arm.
      self.lka_fault_frames, lat_active = common_fault_avoidance(not CS.eps_steering, lat_active, self.lka_fault_frames,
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
