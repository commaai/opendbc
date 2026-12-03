import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, rate_limit, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.carstate import CAMERA_SETTLE_FRAMES
from opendbc.car.mazda.radar_session import RADAR_STOCK_FRESH
from opendbc.car.mazda.values import CarControllerParams, Buttons

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState
RADAR_BUSES = (0, 2)  # Locally transmitted frames are not forwarded across the harness.
HOLD_ACCEL = -1 / 1024
RESUME_PULSE_FRAMES = 9  # 180 ms at 50 Hz, matching the stock body-hold release
RELEASE_DEBOUNCE_FRAMES = 10  # 200 ms at 50 Hz


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.brake_counter = 0
    self.accel = 0.0
    self.standstill_frames = 0
    self.release_frames = 0
    self.resume_frames = 0

  def update(self, CC, CS, now_nanos):
    can_sends = []

    apply_torque = 0

    if CC.latActive:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * CarControllerParams.STEER_MAX))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                      CS.out.steeringTorque, CarControllerParams)

    if self.CP.openpilotLongitudinalControl:
      cancel = CC.cruiseControl.cancel and CS.out.cruiseState.enabled
      self.brake_counter = self.brake_counter + 1 if cancel else 0
      # Wait out the stock response to a driver brake or cancel so a second cancel cannot turn MAIN off.
      if self.frame % 10 == 0 and self.brake_counter >= 20:
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    elif CC.cruiseControl.cancel:
      # If brake is pressed, let us wait >70ms before trying to disable crz to avoid
      # a race condition with the stock system, where the second cancel from openpilot
      # will disable the crz 'main on'. crz ctrl msg runs at 50hz. 70ms allows us to
      # read 3 messages and most likely sync state before we attempt cancel.
      self.brake_counter = self.brake_counter + 1
      if self.frame % 10 == 0 and not (CS.out.brakePressed and self.brake_counter < 7):
        # Cancel Stock ACC if it's enabled while OP is disengaged
        # Send at a rate of 10hz until we sync with stock ACC state
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
    else:
      self.brake_counter = 0
      if CC.cruiseControl.resume and self.frame % 5 == 0:
        # Mazda Stop and Go requires a RES button (or gas) press if the car stops more than 3 seconds
        # Send Resume button when planner wants car to move
        can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

    self.apply_torque_last = apply_torque

    steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired and CS.lkas_allowed_speed
    if self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.update_longitudinal(CC, CS, steer_required))

    # send HUD alerts
    if self.frame % 50 == 0:
      ldw = CC.hudControl.visualAlert == VisualAlert.ldw
      # TODO: find a way to silence audible warnings so we can add more hud alerts
      can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required,
                                                    radar_replacing=self.CP.openpilotLongitudinalControl and CS.radar.replacing))

    # send steering command
    can_sends.append(mazdacan.create_steering_control(self.packer, self.CP,
                                                      self.frame, apply_torque, CS.cam_lkas))

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = apply_torque / CarControllerParams.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.CP.openpilotLongitudinalControl:
      new_actuators.accel = self.accel

    self.frame += 1
    return new_actuators, can_sends

  def update_longitudinal(self, CC, CS, steer_required):
    can_sends = []
    bus_healthy = CS.main_bus_age < RADAR_STOCK_FRESH and CS.out.canValid
    diagnostic = CS.radar.update(self.frame, parked=CS.out.standstill, stock_engaged=CS.cruise_engaged,
                                 camera_ready=CS.camera_settled_frames >= CAMERA_SETTLE_FRAMES,
                                 bus_healthy=bus_healthy, radar_age=CS.radar_age, response=CS.radar_response)
    if diagnostic is not None:
      can_sends.append(diagnostic)

    if not (CS.radar.replacing or CS.radar.restoring):
      self.accel = 0.0
      self.standstill_frames = self.release_frames = self.resume_frames = 0
      return can_sends

    if self.frame % 10 == 0:
      for bus in RADAR_BUSES:
        can_sends.extend(mazdacan.create_radar_frames(bus, self.frame // 10))

    if self.frame % 2 == 0:
      engaged = bus_healthy and CC.enabled and CS.out.cruiseState.enabled and not CS.out.brakePressed
      active = engaged and CC.longActive and not CS.out.gasPressed
      available = bus_healthy and CS.cruise_armed and (CS.radar_ready or CS.radar.restoring)
      stopping, resume = self.update_accel(CC, CS, active)
      releasing = resume or self.release_frames >= RELEASE_DEBOUNCE_FRAMES or CS.out.gasPressed
      body_hold = CS.out.standstill and CS.body_hold and not releasing
      # Stock's gap encoding counts down from four bars. The default is two bars.
      gap = 5 - (int(CC.hudControl.leadDistanceBars) or 2)
      for bus in RADAR_BUSES:
        can_sends.append(mazdacan.create_acc_command(self.packer, bus, self.frame // 2, self.accel,
                                                     engaged=engaged, available=available, brake_pressed=CS.out.brakePressed,
                                                     stopping=stopping, resume=resume))
        can_sends.append(mazdacan.create_crz_ctrl(self.packer, bus, engaged=engaged, available=available, gap=gap,
                                                  body_hold=body_hold, hbc_request=CS.hbc_request, steer_required=steer_required))
    return can_sends

  def update_accel(self, CC, CS, active):
    if not active:
      self.accel = 0.0
      self.standstill_frames = self.release_frames = self.resume_frames = 0
      return False, False

    accel = float(np.clip(CC.actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    self.standstill_frames = self.standstill_frames + 1 if CS.out.standstill else 0
    body_hold = CS.out.standstill and CS.body_hold
    # Growing positive requests just after stopping can be small plan transients.
    threshold = 0.25 if 0 < self.standstill_frames <= 50 and self.release_frames < RELEASE_DEBOUNCE_FRAMES else 0.0
    if CS.out.standstill and accel > threshold:
      self.release_frames += 1
      if self.release_frames == RELEASE_DEBOUNCE_FRAMES and body_hold:
        self.resume_frames = RESUME_PULSE_FRAMES
    else:
      self.release_frames = 0

    resume = self.resume_frames > 0
    if resume:
      self.resume_frames -= 1
      # The body must release its hold before acceleration ramps up. Keep the command within the
      # stock release envelope while the pulse is on the wire.
      pulse_accel = float(np.clip(accel, HOLD_ACCEL, 250 / 1024))
      self.accel = HOLD_ACCEL if body_hold else rate_limit(pulse_accel, self.accel, -3.5, 25 / 1024)
      return False, True

    holding = CS.out.standstill and self.release_frames < RELEASE_DEBOUNCE_FRAMES
    if body_hold:
      accel = HOLD_ACCEL
    elif holding:
      accel = min(accel, self.CP.stopAccel)
    self.accel = accel
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    return (holding or (stopping and CS.out.vEgoRaw < 0.55)) and not body_hold, False
