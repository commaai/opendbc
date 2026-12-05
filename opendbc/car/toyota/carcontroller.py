import math
import numpy as np
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits, apply_std_steer_angle_limits, common_fault_avoidance
from opendbc.car.carlog import carlog
from opendbc.car.secoc import add_mac, build_sync_mac
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.toyota import toyotacan
from opendbc.car.toyota.values import CAR, CarControllerParams, ToyotaFlags
from opendbc.can import CANPacker

Ecu = structs.CarParams.Ecu
LongCtrlState = structs.CarControl.Actuators.LongControlState
SteerControlType = structs.CarParams.SteerControlType
VisualAlert = structs.CarControl.HUDControl.VisualAlert

# Longitudinal, built on a measured model of the PCM (ACC_CONTROL -> PCM_CRUISE->ACCEL_NET, Toyota's ACCREQ):
# - moving: ACCEL_NET ~= ACCEL_CMD + offset within ~60 ms. The offset comes from the PCM's own integrator on
#   (aEgo - ACCEL_CMD) at ~0.4 /s (PCM_CRUISE_2 INTG), so the PCM already learns road load and grade over ~3 s.
# - standstill: the offset freezes at its value from the moment the car stopped (typically -0.45, more negative after a
#   harder final request) and the integrator resets. When the hold brake releases the offset jumps to ~0 (ICE) / ~+0.5 (hybrid).
# - friction brakes are applied iff PERMIT_BRAKING and ACCEL_NET < 0; PERMIT_BRAKING does nothing on the drive side.
# So from the hold the brake only releases once ACCEL_CMD > -(frozen offset), ~+0.45: small launch requests sit on the
# brakes, and ramping up from the hold costs ~0.5 s. We launch straight to what puts ACCEL_NET just above zero instead.
STANDSTILL_ACCEL = -2.0   # m/s^2, command while holding at a standstill
# Below STOP_FLOOR_SPEED the planner's stopping request is floored at STANDSTILL_ACCEL: a harder final request freezes a
# much more negative offset (-1.4 at -3.5) that ACCEL_MAX can't overcome on a steep uphill launch.
STOP_FLOOR_SPEED = 1.0    # m/s
LAUNCH_MARGIN = 0.15      # m/s^2, how far above zero ACCEL_NET is pushed to release the hold brake
LAUNCH_TIMEOUT = 2.0      # s, give up on the launch boost if the PCM never reports the brake released
LAUNCH_EXIT_SPEED = 0.5   # m/s, also leave the launch boost above this speed (no ACC_BRAKING readback, e.g. SecOC)
DEFAULT_HOLD_OFFSET = -0.5  # m/s^2, assumed frozen offset when ACCEL_NET can't be read
PCM_GRADE_TAU = 3.0       # s, time constant of the PCM's own integrator (1 / (0.8 * 0.4 /s))
MAX_GRADE_FF = 1.5        # m/s^2
PB_ON, PB_OFF = -0.05, 0.10  # m/s^2, predicted ACCEL_NET thresholds for PERMIT_BRAKING
OFFSET_TAU = 0.15         # s, filter on the ACCEL_NET - ACCEL_CMD readback

# LKA limits
# EPS faults if you apply torque while the steering rate is above 100 deg/s for too long
MAX_STEER_RATE = 100  # deg/s
MAX_STEER_RATE_FRAMES = 17  # tx control frames needed before torque can be cut

# EPS allows user torque above threshold for 50 frames before permanently faulting
MAX_USER_TORQUE = 500


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.params = CarControllerParams(self.CP)
    self.last_torque = 0
    self.last_angle = 0
    self.alert_active = False
    self.standstill_req = False
    self.permit_braking = True
    self.steer_rate_counter = 0
    self.distance_button = 0

    # *** start long control state ***
    self.pitch = 0.0
    self.accel = 0
    self.accel_hist = [0.0, 0.0, 0.0]  # last sent ACCEL_CMDs, newest last; ACCEL_NET lags ~2 frames
    self.pcm_offset = None             # filtered ACCEL_NET - ACCEL_CMD
    self.hold_offset = None            # offset frozen by the PCM at the stop, read while the hold brake is on
    self.grade_learned = 0.0           # mirror of the grade the PCM's integrator has absorbed
    self.launching = False
    self.launch_used = False           # one launch boost per standstill
    self.launch_t = 0.0
    # *** end long control state ***

    self.packer = CANPacker(dbc_names[Bus.pt])

    self.secoc_lka_message_counter = 0
    self.secoc_lta_message_counter = 0
    self.secoc_acc_message_counter = 0
    self.secoc_prev_reset_counter = 0

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    stopping = actuators.longControlState == LongCtrlState.stopping
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel
    lat_active = CC.latActive and abs(CS.out.steeringTorque) < MAX_USER_TORQUE

    if len(CC.orientationNED) == 3:
      self.pitch = CC.orientationNED[1]

    # *** control msgs ***
    can_sends = []

    # *** handle secoc reset counter increase ***
    if self.CP.flags & ToyotaFlags.SECOC.value:
      if CS.secoc_synchronization['RESET_CNT'] != self.secoc_prev_reset_counter:
        self.secoc_lka_message_counter = 0
        self.secoc_lta_message_counter = 0
        self.secoc_acc_message_counter = 0
        self.secoc_prev_reset_counter = CS.secoc_synchronization['RESET_CNT']

        expected_mac = build_sync_mac(self.secoc_key, int(CS.secoc_synchronization['TRIP_CNT']), int(CS.secoc_synchronization['RESET_CNT']))
        if int(CS.secoc_synchronization['AUTHENTICATOR']) != expected_mac:
          carlog.error("SecOC synchronization MAC mismatch, wrong key?")

    # *** steer torque ***
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_meas_steer_torque_limits(new_torque, self.last_torque, CS.out.steeringTorqueEps, self.params)

    # >100 degree/sec steering fault prevention
    self.steer_rate_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringRateDeg) >= MAX_STEER_RATE, lat_active,
                                                                      self.steer_rate_counter, MAX_STEER_RATE_FRAMES)

    if not lat_active:
      apply_torque = 0

    # *** steer angle ***
    if self.CP.steerControlType == SteerControlType.angle:
      # If using LTA control, disable LKA and set steering angle command
      apply_torque = 0
      apply_steer_req = False
      if self.frame % 2 == 0:
        # EPS uses the torque sensor angle to control with, offset to compensate
        apply_angle = actuators.steeringAngleDeg + CS.out.steeringAngleOffsetDeg

        # Angular rate limit based on speed
        self.last_angle = apply_std_steer_angle_limits(apply_angle, self.last_angle, CS.out.vEgoRaw,
                                                       CS.out.steeringAngleDeg + CS.out.steeringAngleOffsetDeg,
                                                       CC.latActive, self.params.ANGLE_LIMITS)

    self.last_torque = apply_torque

    # toyota can trace shows STEERING_LKA at 42Hz, with counter adding alternatively 1 and 2;
    # sending it at 100Hz seem to allow a higher rate limit, as the rate limit seems imposed
    # on consecutive messages
    steer_command = toyotacan.create_steer_command(self.packer, apply_torque, apply_steer_req)
    if self.CP.flags & ToyotaFlags.SECOC.value:
      # TODO: check if this slow and needs to be done by the CANPacker
      steer_command = add_mac(self.secoc_key,
                              int(CS.secoc_synchronization['TRIP_CNT']),
                              int(CS.secoc_synchronization['RESET_CNT']),
                              self.secoc_lka_message_counter,
                              steer_command)
      self.secoc_lka_message_counter += 1
    can_sends.append(steer_command)

    # STEERING_LTA does not seem to allow more rate by sending faster, and may wind up easier
    if self.frame % 2 == 0 and self.CP.flags & ToyotaFlags.TSS2:
      lta_active = lat_active and self.CP.steerControlType == SteerControlType.angle
      # cut steering torque with TORQUE_WIND_DOWN when either EPS torque or driver torque is above
      # the threshold, to limit max lateral acceleration and for driver torque blending respectively.
      full_torque_condition = (abs(CS.out.steeringTorqueEps) < self.params.STEER_MAX and
                               abs(CS.out.steeringTorque) < self.params.MAX_LTA_DRIVER_TORQUE_ALLOWANCE)

      # TORQUE_WIND_DOWN at 0 ramps down torque at roughly the max down rate of 1500 units/sec
      torque_wind_down = 100 if lta_active and full_torque_condition else 0
      can_sends.append(toyotacan.create_lta_steer_command(self.packer, self.CP.steerControlType, self.last_angle,
                                                          lta_active, self.frame // 2, torque_wind_down))

      if self.CP.flags & ToyotaFlags.SECOC.value:
        lta_steer_2 = toyotacan.create_lta_steer_command_2(self.packer, self.frame // 2)
        lta_steer_2 = add_mac(self.secoc_key,
                              int(CS.secoc_synchronization['TRIP_CNT']),
                              int(CS.secoc_synchronization['RESET_CNT']),
                              self.secoc_lta_message_counter,
                              lta_steer_2)
        self.secoc_lta_message_counter += 1
        can_sends.append(lta_steer_2)

    # handle UI messages
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    lead = hud_control.leadVisible or CS.out.vEgo < 12.  # at low speed we always assume the lead is present so ACC can be engaged

    # *** gas and brake ***
    if self.CP.openpilotLongitudinalControl:
      # if user engages at a stop with foot on brake, PCM starts in a special cruise standstill mode. on resume press,
      # brakes can take a while to ramp up causing a lurch forward. prevent resume press until planner wants to move.
      # don't use CC.cruiseControl.resume since it is gated on CS.cruiseState.standstill which goes false for 3s after resume press
      # whitelist hybrids as they do not have this issue and can stay stopped after resume press
      if not self.CP.flags & ToyotaFlags.HYBRID.value:
        should_resume = actuators.accel > 0
        if should_resume:
          self.standstill_req = False

        if not should_resume and CS.out.cruiseState.standstill:
          self.standstill_req = True

      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0 and self.CP.openpilotLongitudinalControl:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        # see the PCM model at the top of this file
        accel = actuators.accel
        standstill = CS.out.standstill
        v_ego = CS.out.vEgo

        # what the PCM adds on top of our command; from the moment the car stops this is frozen
        if CS.pcm_accel_net is not None:
          offset = CS.pcm_accel_net - self.accel_hist[1]
          if self.pcm_offset is None:
            self.pcm_offset = offset
          else:
            self.pcm_offset += (offset - self.pcm_offset) * min(1.0, DT_CTRL * 3 / OFFSET_TAU)
          if standstill and CS.pcm_acc_braking and not self.launching:
            self.hold_offset = self.pcm_offset

        # feed forward the part of the grade the PCM's integrator hasn't learned yet (it resets at a standstill)
        grade = math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY
        if standstill:
          self.grade_learned = 0.0
        else:
          self.grade_learned += (grade - self.grade_learned) * DT_CTRL * 3 / PCM_GRADE_TAU
        grade_ff = float(np.clip(grade - self.grade_learned, -MAX_GRADE_FF, MAX_GRADE_FF))

        if not CC.longActive:
          pcm_accel_cmd = accel
          self.launching = self.launch_used = False
        elif stopping:
          # longcontrol's stopping state is the gate: hold at the standstill accel, unchanged from before
          pcm_accel_cmd = STANDSTILL_ACCEL if standstill else accel
          if v_ego < STOP_FLOOR_SPEED:
            pcm_accel_cmd = max(pcm_accel_cmd, STANDSTILL_ACCEL)
          self.launching = self.launch_used = False
        else:
          pcm_accel_cmd = accel + grade_ff
          if not standstill and v_ego > LAUNCH_EXIT_SPEED:
            self.launch_used = False

          # out of the gate at a standstill and asked to go: launch once, without a ramp
          if standstill and accel > 0.0 and not self.launching and not self.launch_used:
            self.launching, self.launch_used, self.launch_t = True, True, 0.0
          if self.launching:
            self.launch_t += DT_CTRL * 3
            if CS.pcm_acc_braking is False or v_ego > LAUNCH_EXIT_SPEED or self.launch_t > LAUNCH_TIMEOUT or accel <= 0.0:
              self.launching = False

          if standstill and accel <= 0.0:
            # not asking to go: keep holding, and no grade feedforward that could release it on an uphill
            pcm_accel_cmd = min(accel, 0.0)
          elif self.launching:
            # put ACCEL_NET just above zero given the frozen offset (plus the uphill grade) so the hold brake lets go
            hold_offset = self.hold_offset if self.hold_offset is not None else DEFAULT_HOLD_OFFSET
            pcm_accel_cmd = max(pcm_accel_cmd, LAUNCH_MARGIN - hold_offset + max(grade, 0.0))
          elif standstill and self.launch_used:
            # hold brake released, not rolling yet: the offset is now ~0 / +0.5, keep ACCEL_NET above zero
            pcm_accel_cmd = max(pcm_accel_cmd, LAUNCH_MARGIN + max(grade, 0.0))

        pcm_accel_cmd = float(np.clip(pcm_accel_cmd, self.params.ACCEL_MIN, self.params.ACCEL_MAX))

        # friction brakes are used iff PERMIT_BRAKING and ACCEL_NET < 0: decide on the predicted ACCEL_NET
        if self.pcm_offset is not None:
          predicted_accel_net = pcm_accel_cmd + self.pcm_offset
          if stopping or standstill or not CC.longActive or predicted_accel_net < PB_ON:
            self.permit_braking = True
          elif predicted_accel_net > PB_OFF:
            self.permit_braking = False
        else:
          # no ACCEL_NET readback (SecOC): requested accel including downhill pitch
          net_accel = min(accel, pcm_accel_cmd) + math.sin(min(self.pitch, 0.0)) * ACCELERATION_DUE_TO_GRAVITY
          if net_accel < 0.2 or stopping or not CC.longActive:
            self.permit_braking = True
          elif net_accel > 0.3:
            self.permit_braking = False
        self.accel_hist = self.accel_hist[1:] + [pcm_accel_cmd]

        main_accel_cmd = 0. if self.CP.flags & ToyotaFlags.SECOC.value else pcm_accel_cmd
        can_sends.append(toyotacan.create_accel_command(self.packer, main_accel_cmd, pcm_cancel_cmd, self.permit_braking, self.standstill_req, lead,
                                                        CS.acc_type, fcw_alert, self.distance_button))
        if self.CP.flags & ToyotaFlags.SECOC.value:
          acc_cmd_2 = toyotacan.create_accel_command_2(self.packer, pcm_accel_cmd)
          acc_cmd_2 = add_mac(self.secoc_key,
                              int(CS.secoc_synchronization['TRIP_CNT']),
                              int(CS.secoc_synchronization['RESET_CNT']),
                              self.secoc_acc_message_counter,
                              acc_cmd_2)
          self.secoc_acc_message_counter += 1
          can_sends.append(acc_cmd_2)

        self.accel = pcm_accel_cmd

    else:
      # we can spam can to cancel the system even if we are using lat only control
      if pcm_cancel_cmd:
        if self.CP.flags & ToyotaFlags.UNSUPPORTED_DSU:
          can_sends.append(toyotacan.create_acc_cancel_command(self.packer))
        else:
          can_sends.append(toyotacan.create_accel_command(self.packer, 0, pcm_cancel_cmd, True, False, lead, CS.acc_type, False, self.distance_button))

    # *** hud ui ***
    if self.CP.carFingerprint != CAR.TOYOTA_PRIUS_V:
      # ui mesg is at 1Hz but we send asap if:
      # - there is something to display
      # - there is something to stop displaying
      send_ui = False
      if ((fcw_alert or steer_alert) and not self.alert_active) or \
         (not (fcw_alert or steer_alert) and self.alert_active):
        send_ui = True
        self.alert_active = not self.alert_active
      elif pcm_cancel_cmd:
        # forcing the pcm to disengage causes a bad fault sound so play a good sound instead
        send_ui = True

      if self.frame % 20 == 0 or send_ui:
        can_sends.append(toyotacan.create_ui_command(self.packer, steer_alert, pcm_cancel_cmd, hud_control.leftLaneVisible,
                                                     hud_control.rightLaneVisible, hud_control.leftLaneDepart,
                                                     hud_control.rightLaneDepart, CC.enabled, CS.lkas_hud))

      if (self.frame % 100 == 0 or send_ui) and self.CP.flags & ToyotaFlags.DISABLE_RADAR.value:
        can_sends.append(toyotacan.create_fcw_command(self.packer, fcw_alert))

    # keep radar disabled
    if self.frame % 20 == 0 and self.CP.flags & ToyotaFlags.DISABLE_RADAR.value:
      can_sends.append(make_tester_present_msg(0x750, 0, 0xF))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    new_actuators.steeringAngleDeg = self.last_angle
    new_actuators.accel = self.accel

    self.frame += 1
    return new_actuators, can_sends
