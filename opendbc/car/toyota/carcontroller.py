import math
from collections import deque
import numpy as np
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.common.filter_simple import FirstOrderFilter, HighPassFilter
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

# The PCM turns ACCEL_CMD into its own request, ACCEL_NET = ACCEL_CMD + offset (read back two control cycles later).
# The offset is the PCM's integrator and slope terms; it freezes when the car stops (typically -0.45, -1 to -2 after hard stops).
# Friction brakes are used iff PERMIT_BRAKING and ACCEL_NET < 0. With PERMIT_BRAKING a stopped car also stays in brake
# mode until ACCEL_NET is well above 0, so small requests sit still for seconds: launches drop it.
# Taking it through its own standstill at each stop (CRUISE_STATE 11, requested with RELEASE_STANDSTILL = 0) makes it
# recompute the frozen offset when it leaves, without the integrator's contribution.
LAUNCH_ROLL_BOOST = 0.5      # m/s^2, gas cars: the engine idles at small ACCEL_NET after the brake lets go, added until the car rolls
MAX_PITCH_COMPENSATION = 1.5  # m/s^2

# Corolla TSS2 2.0 (engine ECU 896630ZG5000): its PCM, decoded from the firmware, every 31.7 ms computes
#   force / 1534 kg = command (falling at most PCM_CMD_FALL_RATE) + its integrator + a slope term (beyond +-4 deg)
#                     + road load + a creep term (both by speed)
#   ACCEL_NET = force / 1534 kg - rebase, the rebase being NEUTRAL_FORCE - 100 N latched when brake mode starts.
# Its integrator (on command - measured acceleration, ~0.55/s) is slow, freezes at stops and winds up at launches, so on
# these cars we read it back from ACCEL_NET, cancel it, and correct with our own faster one aligned to the actuator delay.
PCM_MODEL_FW = (b'\x01896630ZG5000\x00\x00\x00\x00',)
PCM_MASS = 1534.  # kg
PCM_ROAD_LOAD_BP = [0., 8.33, 16.67, 25., 33.33, 41.67, 50., 58.33, 70.83]  # m/s
PCM_ROAD_LOAD_V = [0.087, 0.099, 0.154, 0.253, 0.394, 0.578, 0.806, 1.076, 1.562]  # m/s^2
PCM_CREEP_BP = [0., 1.11, 2.22, 3.33, 4.44]  # m/s
PCM_CREEP_V = [-0.521, -0.456, -0.196, -0.065, 0.]  # m/s^2
PCM_CMD_FALL_RATE_BP = [5., 20.]  # m/s
PCM_CMD_FALL_RATE_V = [5.2, 2.6]  # m/s^3
PCM_INTEGRATOR_RATE = 1.5  # m/s^2 per s, the fastest its integrator moves; faster readback changes are other PCM paths
# braking at walking pace, the car decelerates this much less than ACCEL_NET asks (idle creep the PCM's term doesn't cover)
BRAKE_CREEP_BP = [1., 1.5, 2., 2.5]  # m/s
BRAKE_CREEP_V = [0.55, 0.33, 0.19, 0.]  # m/s^2
ACCEL_KI = 1.0  # 1/s, our integrator on (request ACCEL_KI_DELAY ago - aEgo); 1-1.5 is best against the ~0.4 s delay
ACCEL_KI_DELAY = 0.45  # s, command to aEgo
ACCEL_KI_MIN_SPEED = 2.  # m/s, below this launch and creep dynamics aren't an offset to integrate
ACCEL_KI_LIMIT = 1.5  # m/s^2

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
    self.pitch_hp = HighPassFilter(0.0, 0.25, 1.5, DT_CTRL)
    self.accel = 0
    self.accel_hist = [0.0, 0.0]       # ACCEL_CMDs sent two and one control cycles ago
    self.pcm_offset = 0.0              # ACCEL_NET - ACCEL_CMD
    self.pcm_standstill_seen = False   # the PCM has reported its standstill since the car stopped

    self.pcm_model = (any(fw.ecu == Ecu.engine and fw.fwVersion in PCM_MODEL_FW for fw in CP.carFw) and
                      not CP.flags & ToyotaFlags.SECOC.value)
    self.pitch_lp = FirstOrderFilter(0.0, 0.5, DT_CTRL)
    self.pcm_acc_braking = False
    self.rebase = 0.0          # m/s^2, NEUTRAL_FORCE - 100 N at the last brake mode start, over the PCM's mass
    self.pcm_correction = 0.0  # m/s^2, the PCM's integrator and slope terms, read back from ACCEL_NET
    self.pcm_acc_status = 0
    self.pcm_correction_jump = False  # the PCM left its standstill (11 -> 8): its integrator jumps to a floor
    self.accel_i = 0.0         # m/s^2, our integrator
    self.accel_req_hist: deque[float | None] = deque(maxlen=round(ACCEL_KI_DELAY / (DT_CTRL * 3)))  # requests while active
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
      self.pitch_hp.update(CC.orientationNED[1])
      self.pitch_lp.update(CC.orientationNED[1])

    if CS.pcm_acc_braking and not self.pcm_acc_braking:
      self.rebase = (CS.pcm_neutral_force - 100.) / PCM_MASS  # the PCM latches this when brake mode starts
    self.pcm_acc_braking = CS.pcm_acc_braking
    self.pcm_correction_jump |= self.pcm_acc_status == 11 and CS.pcm_acc_status == 8
    self.pcm_acc_status = CS.pcm_acc_status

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

      # at each stop, pass through the PCM's standstill (11): leaving it clears the offset the PCM froze at the stop
      self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status == 11)
      reset_offset = (CC.longActive and CS.out.standstill and not self.pcm_standstill_seen and actuators.accel <= 0.0 and
                      not self.pcm_model)  # with the PCM model its frozen offset is cancelled instead

      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0 and self.CP.openpilotLongitudinalControl:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        accel = actuators.accel
        standstill = CS.out.standstill
        launching = CC.longActive and not stopping and standstill and accel > 0.0  # until the wheels turn
        self.pcm_offset = CS.pcm_accel_net - self.accel_hist[0]  # what the PCM adds to our command

        if self.pcm_model:
          v = CS.out.vEgo
          pcm_ff = np.interp(v, PCM_ROAD_LOAD_BP, PCM_ROAD_LOAD_V) + np.interp(v, PCM_CREEP_BP, PCM_CREEP_V)
          correction = CS.pcm_accel_net + self.rebase - self.accel_hist[0] - pcm_ff
          if CC.longActive and not self.pcm_correction_jump:  # it moves only as fast as its integrator: faster readback changes are held off
            step = PCM_INTEGRATOR_RATE * DT_CTRL * 3
            self.pcm_correction += float(np.clip(correction - self.pcm_correction, -step, step))
          else:
            self.pcm_correction = correction
          self.pcm_correction_jump = False

          delayed_req = self.accel_req_hist[0] if len(self.accel_req_hist) == self.accel_req_hist.maxlen else None
          self.accel_req_hist.append(accel if CC.longActive else None)
          if not CC.enabled:
            self.accel_i = 0.0
          elif delayed_req is not None and CC.longActive and not stopping and v > ACCEL_KI_MIN_SPEED:
            error = delayed_req - CS.out.aEgo  # the request that has had time to act
            self.accel_i = float(np.clip(self.accel_i + ACCEL_KI * error * DT_CTRL * 3, -ACCEL_KI_LIMIT, ACCEL_KI_LIMIT))

          grade = float(np.clip(math.sin(self.pitch_lp.x) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
          brake_creep = float(np.interp(v, BRAKE_CREEP_BP, BRAKE_CREEP_V)) * float(np.clip(-accel / 0.3, 0., 1.))
          pcm_accel_cmd = accel + grade + self.accel_i - self.pcm_correction - brake_creep if CC.longActive else accel
          if launching and CS.turbine_speed == 0.0:
            pcm_accel_cmd += LAUNCH_ROLL_BOOST
          if CC.longActive:  # no faster than the PCM lets its command fall, so it uses what we send
            pcm_accel_cmd = max(pcm_accel_cmd, self.accel - float(np.interp(v, PCM_CMD_FALL_RATE_BP, PCM_CMD_FALL_RATE_V)) * DT_CTRL * 3)
        else:
          pitch_compensation = float(np.clip(math.sin(self.pitch_hp.x) * ACCELERATION_DUE_TO_GRAVITY,
                                             -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
          pcm_accel_cmd = accel + pitch_compensation if CC.longActive else accel
          if launching:
            pcm_accel_cmd = accel
            if CS.turbine_speed == 0.0:
              pcm_accel_cmd += LAUNCH_ROLL_BOOST  # not rolling yet (gas cars; hybrids send no turbine speed)
        pcm_accel_cmd = float(np.clip(pcm_accel_cmd, self.params.ACCEL_MIN, self.params.ACCEL_MAX))

        if launching:
          self.permit_braking = False  # with it, a stopped car stays in brake mode
        else:  # friction brakes are used iff PERMIT_BRAKING and ACCEL_NET < 0
          self.permit_braking = stopping or not CC.longActive or standstill or pcm_accel_cmd + self.pcm_offset < 0.0
        self.accel_hist = [self.accel_hist[1], pcm_accel_cmd]

        main_accel_cmd = 0. if self.CP.flags & ToyotaFlags.SECOC.value else pcm_accel_cmd
        can_sends.append(toyotacan.create_accel_command(self.packer, main_accel_cmd, pcm_cancel_cmd, self.permit_braking, self.standstill_req or reset_offset,
                                                        lead, CS.acc_type, fcw_alert, self.distance_button))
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
