import math
from collections import deque
import numpy as np
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance, \
                                  get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.carlog import carlog
from opendbc.car.secoc import add_mac, build_sync_mac
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.toyota import toyotacan
from opendbc.car.toyota.values import CAR, CarControllerParams, ToyotaFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.can import CANPacker

Ecu = structs.CarParams.Ecu
LongCtrlState = structs.CarControl.Actuators.LongControlState
SteerControlType = structs.CarParams.SteerControlType
VisualAlert = structs.CarControl.HUDControl.VisualAlert


# Longitudinal controller constants (2-channel IMC with 2nd-order Q-filter)
DT_LONG = DT_CTRL * 3  # s, 33.3 Hz ACC_CONTROL period matching Toyota PCM loop
NOMINAL_PCM_MASS = 1900.0  # kg, fleet-median PCM mass (avoids per-car mass table)
MAX_PITCH_COMPENSATION = 1.5  # m/s^2, ~8.8 deg cap on pitch-outlier grade spikes
ACCEL_KP = 0.2  # proportional gain on Q-filter innovation for transient damping
ACCEL_KI = 2.07  # 1/s, powertrain Q-filter outer bandwidth across 33 fleet plants
TAU_REF = 0.12  # s, 2-DOF reference filter time constant for lag compensation
TAU_BRAKE = 0.10  # s, friction-brake buildup and brake lag-compensation time constant
TAU_POWERTRAIN_BP = (4.0, 8.0)  # m/s, gas torque-converter lockup speed breakpoints
PCM_OFFSET_SLEW = 1.5 * DT_LONG  # m/s^2, max PCM internal drift per 30 ms tick
MAX_IMC_DIST = 2.0  # m/s^2, outer disturbance clamp before Q-filtering
SECOC_NEUTRAL_ACCEL_BP = (0.0, 3.0, 8.0)  # m/s, SecOC fallback breakpoints (no NEUTRAL_FORCE on Bus 0)
SECOC_NEUTRAL_ACCEL_V = (0.78, -0.21, -0.50)  # m/s^2, SecOC creep->regen curve (161-dongle fit)

# LKA limits
# EPS faults if you apply torque while the steering rate is above 100 deg/s for too long
MAX_STEER_RATE = 100  # deg/s
MAX_STEER_RATE_FRAMES = 17  # tx control frames needed before torque can be cut

# EPS allows user torque above threshold for 50 frames before permanently faulting
MAX_USER_TORQUE = 500


def get_safety_CP():
  # We use the TOYOTA_RAV4_TSS2_2023 platform for lateral limiting to match safety
  from opendbc.car.toyota.interface import CarInterface
  return CarInterface.get_non_essential_params(CAR.TOYOTA_RAV4_TSS2_2023)


def _lowpass(x: float, target: float, tau: float, dt: float) -> float:
  return x + (target - x) * (dt / (tau + dt))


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

    if self.CP.steerControlType == SteerControlType.angle:
      # Vehicle model used for lateral limiting
      self.lta_active = False
      self.VM = VehicleModel(get_safety_CP())

    # *** longitudinal: hybrid eCVT/ECB vs gas ICE/AT/VSC parameters ***
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)  # split fleet into 2 powertrain classes
    self.powertrain_gain = 0.94 if self.is_hybrid else 0.915  # (m/s^2)/(m/s^2), wheel accel per PCM force (loaded > nominal mass)
    self.brake_gain = 1.0 if self.is_hybrid else 1.05  # (m/s^2)/(m/s^2), wheel decel per ACCEL_NET below brake_offset (ECB vs VSC)
    self.brake_deadband = 0.0 if self.is_hybrid else 0.04  # m/s^2, hydraulic pad-contact deadband
    self.coast_offset = 0.02 if self.is_hybrid else 0.075  # m/s^2, driveline drag below neutral accel
    self.tau_powertrain_v = (0.08, 0.08) if self.is_hybrid else (0.34, 0.18)  # s, eCVT 80 ms vs gas TC lockup 340->180 ms
    self.tau_q_brake = 0.21 if self.is_hybrid else 0.285  # s, 2nd-order brake Q-filter time constant (faster ECB)
    self.sensor_delay = 0.21 if self.is_hybrid else 0.27  # s, transport delay from ACCEL_CMD to wheel aEgo
    self.launch_q = 0.0 if self.is_hybrid else 8.0  # low-speed gas torque-converter spool damping

    self.pitch = 0.0  # rad, low-pass squat-compensated road pitch
    self.brake_offset = 0.0  # m/s^2, PCM zero-point subtracted from ACCEL_NET on brake entry (not a vehicle force)
    self.pcm_offset = 0.0  # m/s^2, PCM internal force offset (drag/grade/integrator)
    self.powertrain_accel = 0.0  # m/s^2, internal model powertrain propulsion/coast channel
    self.brake_accel = 0.0  # m/s^2, internal model friction-brake channel
    self.imc_dist_smoothed = 0.0  # m/s^2, stage-1 fast low-pass filtered plant disturbance
    self.imc_i = 0.0  # m/s^2, stage-2 slow low-pass integral disturbance
    self.pcm_acc_braking = False  # previous 100 Hz ACC_BRAKING for rising-edge latch
    self.pcm_standstill_seen = False  # latched once PCM enters standstill state 7/11
    self.target_accel_smoothed: float | None = None  # m/s^2, 100 Hz low-pass smoothed planner accel target
    self.ref_accel_smoothed: float | None = None  # m/s^2, 33 Hz low-pass reference state for lag-comp derivative
    self.pcm_hist = deque([(0.0, True, 0.0, True)] * 2, maxlen=2)  # 2-tick (60 ms) PCM readback FIFO
    self.model_accel_hist: deque[float] = deque(maxlen=15)  # m/s^2, delayed model accel (covers max 360 ms)

    self.packer = CANPacker(dbc_names[Bus.pt])

    self.secoc_lka_message_counter = 0
    self.secoc_lta_message_counter = 0
    self.secoc_acc_message_counter = 0
    self.secoc_prev_reset_counter = 0

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel
    lat_active = CC.latActive and abs(CS.out.steeringTorque) < MAX_USER_TORQUE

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
        measured_angle = CS.out.steeringAngleDeg + CS.out.steeringAngleOffsetDeg

        # don't take over a curve beyond the lateral accel limit, safety would block the unwind
        v_ego = max(CS.out.vEgoRaw, 1)
        within_limits = max(abs(self.last_angle), abs(measured_angle)) < get_max_angle_vm(v_ego, self.VM, self.params)
        lat_active = lat_active and (self.lta_active or within_limits)
        self.lta_active = lat_active

        angle_last = self.last_angle
        self.last_angle = apply_steer_angle_limits_vm(apply_angle, angle_last, CS.out.vEgoRaw, measured_angle,
                                                      lat_active, self.params, self.VM)
        if lat_active:
          # the lateral accel limit can drop faster than safety's rate limit allows when speed rises
          max_delta = min(get_max_angle_delta_vm(v_ego, self.VM, self.params), self.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
          self.last_angle = float(np.clip(self.last_angle, angle_last - max_delta, angle_last + max_delta))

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
      neutral_accel, target_accel = self._observe_pcm(CC, CS)

      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        pcm_accel_cmd, standstill_req = self._update_longitudinal(CC, CS, neutral_accel, target_accel)

        main_accel_cmd = 0. if self.CP.flags & ToyotaFlags.SECOC.value else pcm_accel_cmd
        can_sends.append(toyotacan.create_accel_command(self.packer, main_accel_cmd, pcm_cancel_cmd, self.permit_braking, standstill_req,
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
    new_actuators.accel = self.pcm_hist[-1][0]

    self.frame += 1
    return new_actuators, can_sends

  # *** longitudinal: 100 Hz ***

  def _observe_pcm(self, CC, CS) -> tuple[float, float]:
    if self.CP.flags & ToyotaFlags.SECOC.value:  # SecOC hybrids omit NEUTRAL_FORCE on Bus 0
      neutral_accel = float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_ACCEL_BP, SECOC_NEUTRAL_ACCEL_V))  # m/s^2, speed-based fallback
    else:
      neutral_accel = CS.pcm_neutral_force / NOMINAL_PCM_MASS  # m/s^2, live engine-braking/regen/creep accel

    if CS.pcm_acc_braking and not self.pcm_acc_braking:  # ACC_BRAKING 0->1 rising edge
      self.brake_offset = neutral_accel - 100.0 / NOMINAL_PCM_MASS  # m/s^2, PCM latches (NF - 100 N)/M as ACCEL_NET zero on brake entry
      if neutral_accel < 0.0:  # only floor negative-NF powertrain state; positive creep would cancel brake_offset
        self.powertrain_accel = max(self.powertrain_accel, self.powertrain_gain * self.brake_offset)  # m/s^2, keep powertrain model continuous at handoff
    elif not (CS.out.cruiseState.enabled or CS.pcm_cruise_active):  # both flags avoid SecOC 0x177/0x176 engage skew
      self.brake_offset = neutral_accel - 50.0 / NOMINAL_PCM_MASS - CS.pcm_accel_net  # m/s^2, recover stale offset while disengaged (PCM targets NF - 50 N)
    self.pcm_acc_braking = CS.pcm_acc_braking  # save for next 100 Hz edge check

    self.standstill_req = not self.is_hybrid and CC.actuators.accel <= 0.0 and (self.standstill_req or CS.out.cruiseState.standstill)  # gas VSC hold-bleed fix
    self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status in (7, 11))  # 100 Hz latch catches 10-20 ms 7/11 pulses

    raw_target = CC.actuators.accel  # m/s^2, raw 20 Hz planner accel request
    if CS.out.standstill and (raw_target <= 0.0 or CC.actuators.longControlState == LongCtrlState.stopping):  # stopped & not launching
      raw_target = 0.0  # m/s^2, anchor at 0 so launch derivative starts from rest, not hold decel
    if not CC.longActive:
      self.target_accel_smoothed = None  # reset smoother while inactive for bumpless engage
      return neutral_accel, raw_target
    if self.target_accel_smoothed is None:
      self.target_accel_smoothed = raw_target  # m/s^2, bumpless init on first active tick
    else:
      self.target_accel_smoothed = _lowpass(self.target_accel_smoothed, raw_target, DT_LONG, DT_CTRL)  # m/s^2, 30 ms LP removes 20 Hz staircase spikes
    return neutral_accel, self.target_accel_smoothed

  # *** longitudinal: 33.3 Hz ***

  def _update_longitudinal(self, CC, CS, neutral_accel: float, target_accel: float) -> tuple[float, bool]:
    req = CC.actuators.accel  # m/s^2, desired vehicle accel
    stopping = CC.actuators.longControlState == LongCtrlState.stopping  # planner stopping state
    v = CS.out.vEgo  # m/s, vehicle speed
    wheels_stopped = CS.out.standstill  # wheel-speed standstill flag

    if len(CC.orientationNED) == 3:
      self.pitch = _lowpass(self.pitch, CC.orientationNED[1] - 0.005 * CS.out.aEgo, 0.35, DT_LONG)  # rad, subtract 0.005 rad/(m/s^2) squat/dive, 0.35 s LP
    grade = float(np.clip(math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))  # m/s^2, road grade
    drag = 0.00030 * v * v  # m/s^2, quadratic aero + rolling load
    low_speed = float(np.interp(v, [1.0, 2.0], [1.0, 0.0]))  # 1 at v<=1 m/s, 0 at v>=2 m/s (GVC blend & low-speed lag)
    a_ego = low_speed * CS.gvc + (1.0 - low_speed) * CS.out.aEgo  # m/s^2, blend GVC -> wheel aEgo to avoid low-speed quantization spikes
    coast_accel = self.powertrain_gain * neutral_accel - self.coast_offset  # m/s^2, expected wheel accel while coasting
    tau_powertrain = float(np.interp(v, TAU_POWERTRAIN_BP, self.tau_powertrain_v))  # s, powertrain lag time constant
    excess_lag = max(tau_powertrain - TAU_BRAKE, 0.0)  # s, powertrain lag beyond brake lag (0 on hybrids)
    powertrain_lag_comp = max(excess_lag, 0.08)  # s, 2-DOF lag-comp time constant (80 ms floor matches hybrid eCVT)

    sent_cmd, sent_pb, _, sent_en = self.pcm_hist[0]  # command sent 2 cycles (60 ms) ago matching ACCEL_NET readback
    last_cmd, _, prev_net, _ = self.pcm_hist[-1]  # command & ACCEL_NET from previous 30 ms tick
    pcm_hold = CS.pcm_acc_status in (7, 11)  # PCM standstill hold (7) / 2.92 s timer (11) clamps ACCEL_NET
    net_force = CS.pcm_accel_net + self.brake_offset  # m/s^2, reconstruct continuous PCM wheel force across brake entry/exit
    powertrain_min_accel = neutral_accel - 600.0 / NOMINAL_PCM_MASS  # m/s^2, min powertrain decel with PB=0; friction brakes engage below this
    at_powertrain_min = not sent_pb and sent_cmd + self.pcm_offset < powertrain_min_accel and net_force <= powertrain_min_accel + 0.06  # +0.06 for Alphard-H
    if not (CS.out.cruiseState.enabled and sent_en) or pcm_hold:  # reset pcm_offset while disengaged or in standstill hold
      self.pcm_offset = drag  # m/s^2, seed at drag when disengaged (no highway surge) & freeze in clamped hold 7/11
    else:  # track PCM internal offset from 2-tick-delayed ACCEL_NET readback
      max_step = 0.0 if (at_powertrain_min or CS.pcm_accel_net - prev_net <= -0.175) else PCM_OFFSET_SLEW  # m/s^2, pause upward slew at min clamp or down-slew
      offset_gain = 1.0 if CS.pcm_acc_braking else 0.38  # 1:1 tracks fast brake-entry steps; 0.38 filters powertrain beat noise
      self.pcm_offset += float(np.clip((net_force - sent_cmd - self.pcm_offset) * offset_gain, -PCM_OFFSET_SLEW, max_step))  # m/s^2, slew-limited tracker

    cmd_fall_limit = last_cmd - float(np.interp(v, [5.0, 20.0], [5.2, 2.45])) * DT_LONG  # m/s^2, match PCM down-slew (m/s^3) so pcm_offset stays synced
    reset_offset = False  # one-shot RELEASE_STANDSTILL=0 pulse flag
    if not CC.longActive:  # inactive / gas override: keep PB across 1-tick gas-lift lag & bumplessly reset model
      if CS.out.brakePressed or not CS.out.cruiseState.enabled:
        self.permit_braking = True  # restore PB=1 on brake press or disengage (otherwise held PB=0 across 1-tick gas-lift lag)
      elif CS.out.gasPressed or wheels_stopped:
        self.permit_braking = not CS.out.gasPressed  # keep PB=0 across 1-tick gas-lift lag; PB=1 if stopped without gas
      self.powertrain_accel = max(a_ego + grade + drag, coast_accel)  # m/s^2, bumpless init floored at coast (friction braking isn't negative powertrain)
      self.brake_accel = 0.0  # m/s^2, clear modeled friction brake while inactive
      self.ref_accel_smoothed = None  # reset lag-comp state so engage doesn't inject a derivative spike
      self.model_accel_hist.clear()  # drop stale pre-override model history
      pcm_accel_cmd = float(np.clip(req, self.params.ACCEL_MIN, self.params.ACCEL_MAX))  # m/s^2, passthrough clipped req while inactive
    elif wheels_stopped and (stopping or req <= 0.0 or pcm_hold):  # standstill hold & wait gate until PCM exits state 7/11
      reset_offset = not self.pcm_standstill_seen  # pulse RS=0 once to enter state 11 and reseed frozen stop integrator
      self.permit_braking = True  # keep friction brakes armed at standstill (prevents uphill rollback)
      self.powertrain_accel = coast_accel  # m/s^2, powertrain sits at idle creep while held
      self.brake_accel = 0.0  # m/s^2, model inactive while stopped
      self.ref_accel_smoothed = 0.0  # m/s^2, anchor reference at 0 for clean launch derivative
      self.model_accel_hist.clear()  # refill delay line fresh after breakaway
      pcm_accel_cmd = max(self.params.ACCEL_MIN, cmd_fall_limit)  # m/s^2, slew straight to -3.5 at PCM fall rate for firm hill hold
    else:  # active driving, braking, or launching
      delay_ticks = round((self.sensor_delay + 0.09 * low_speed) / DT_LONG)  # ticks, add up to 90 ms at low speed for 20 Hz CAN GVC lag
      if wheels_stopped or len(self.model_accel_hist) <= delay_ticks:  # freeze IMC during breakaway deadtime & delay-line fill
        self.imc_dist_smoothed = 0.0  # m/s^2, clear inner disturbance state before wheels move
        self.imc_i = 0.0  # m/s^2, prevents launch windup before wheels move
      else:  # 2nd-order IMC disturbance observer (delayed model vs measured accel)
        err = req - a_ego  # m/s^2, instantaneous tracking error for headroom bounds
        err_pos = max(err, 0.0)  # m/s^2, positive error component
        if not self.is_hybrid and not CS.pcm_acc_braking and v > 3.0 and req > 0.4 and a_ego > 0.0:
          err_pos = min(err_pos, 0.18)  # m/s^2, cap upward windup during gas stepped-AT upshift torque cuts
        d_hi = min(MAX_IMC_DIST, max(0.0, self.imc_i + min(err_pos, self.params.ACCEL_MAX - last_cmd)))  # m/s^2, upper headroom anti-windup
        d_lo = max(-MAX_IMC_DIST, min(0.0, self.imc_i + min(err, 0.0)))  # m/s^2, lower headroom anti-windup
        d_raw = float(np.clip(self.model_accel_hist[-1 - delay_ticks] - grade - a_ego, d_lo, d_hi))  # m/s^2, subtract grade outside delay (zero lag)
        tau_d = self.tau_q_brake if CS.pcm_acc_braking else 0.085  # s, stage-1 LP (85 ms powertrain noise filter vs brake Q tau)
        self.imc_dist_smoothed = _lowpass(self.imc_dist_smoothed, d_raw, tau_d, DT_LONG)  # m/s^2, inner Q-filter state
        if not at_powertrain_min:  # freeze integrator while PCM-clamped (saturation isn't plant error)
          spool = self.launch_q * low_speed if self.imc_dist_smoothed > self.imc_i >= 0.0 else 0.0  # damp positive gas TC-spool windup only
          tau_q = self.tau_q_brake if CS.pcm_acc_braking else (1.0 + spool) / ACCEL_KI  # s, brake vs powertrain outer Q time constant
          self.imc_i = float(np.clip(_lowpass(self.imc_i, self.imc_dist_smoothed, tau_q, DT_LONG), -1.4, 1.0))  # m/s^2, +1.0 overdrive / -1.4 downhill caps

      ref_smoothed = target_accel if self.ref_accel_smoothed is None else self.ref_accel_smoothed  # m/s^2, previous reference filter state
      ref_jerk = max((target_accel - ref_smoothed) / (TAU_REF + DT_LONG), -5.5)  # m/s^3, causal ref derivative (-5.5 floor caps e-stop spike)
      demand = req + grade + drag + self.imc_i  # m/s^2, total steady-state wheel force demand
      if stopping:  # PERMIT_BRAKING hysteresis: always armed while stopping
        self.permit_braking = True  # always allow friction brakes while stopping
      elif wheels_stopped:  # standstill launch: drop PB on flat/uphill, keep on downhill creep
        self.permit_braking = demand <= 0.0  # drop PB immediately on flat/uphill launch, hold on downhill creep
      else:  # moving: PB hysteresis around coasting + powertrain-min clamp
        brake_lag_comp = excess_lag * min(ref_jerk, 0.0) if ref_smoothed <= 0.0 else 0.0  # m/s^2, pre-arm PB on gas decels once ref_smoothed <= 0
        pb_thresh = self.powertrain_gain * neutral_accel + 0.02 if self.permit_braking else coast_accel - 2.0 * self.brake_deadband  # m/s^2, hysteresis
        need_brakes = demand + brake_lag_comp < pb_thresh  # True when desired decel exceeds powertrain coasting
        if self.permit_braking:  # stay armed while brakes needed or command below powertrain min
          min_ref = min(powertrain_min_accel, self.brake_offset) if CS.pcm_acc_braking else powertrain_min_accel  # m/s^2, cap at offset for uphill exit
          below_min = req <= 0.0 and last_cmd + self.pcm_offset < min_ref  # bridges 2-tick at_powertrain_min dropout (stops 16.7 Hz PB chatter)
          self.permit_braking = (need_brakes or at_powertrain_min or below_min) and demand <= 0.55  # demand > 0.55 m/s^2 forces clean uphill accel exit
        else:  # arm brakes on coast exceedance or PCM powertrain-min clamp
          self.permit_braking = (at_powertrain_min and (req <= 0.0 or need_brakes) and demand <= 0.55) or (need_brakes and req <= 0.0)
      in_brake = CS.pcm_acc_braking and self.permit_braking  # PCM exits brake mode immediately on PB=0
      if CS.pcm_acc_braking and not self.permit_braking:  # clear negative brake-gain deficit on brake exit without dropping positive IMC into PB re-arm
        self.imc_i = max(self.imc_i, 0.0)
        self.imc_dist_smoothed = max(self.imc_dist_smoothed, 0.0)
      desired = req + grade + drag + self.imc_i + ACCEL_KP * (self.imc_dist_smoothed - self.imc_i)  # m/s^2, add filtered proportional damping kick
      if in_brake:  # brake-channel inverse (friction brakes below brake_offset)
        brake_demand = max(self.powertrain_accel - (desired + TAU_BRAKE * min(ref_jerk, 0.0)), 0.0)  # m/s^2, friction-brake demand (>=0)
        pad_slack = float(np.clip(brake_demand - self.brake_deadband, 0.0, self.brake_deadband))  # m/s^2, ramp pad-contact pre-fill above 1x deadband
        raw_cmd = self.brake_offset - brake_demand / self.brake_gain - pad_slack - self.pcm_offset  # m/s^2, brake inverse cancels offset & pcm_offset
      else:  # powertrain-channel inverse with 2-DOF lag compensation
        raw_cmd = (desired + powertrain_lag_comp * ref_jerk) / self.powertrain_gain - self.pcm_offset  # m/s^2, 2-DOF powertrain inverse with lag comp
      if stopping:  # monotonic brake cap while stopping (prevents downhill creep-release)
        raw_cmd = min(raw_cmd, last_cmd)  # m/s^2, never release brake upward while stopping
      pcm_accel_cmd = float(np.clip(max(raw_cmd, cmd_fall_limit), self.params.ACCEL_MIN, self.params.ACCEL_MAX))  # m/s^2, apply fall-slew and hard bounds
      if max(raw_cmd, self.params.ACCEL_MIN) >= cmd_fall_limit or req > 0.0 or ref_smoothed <= 0.0:  # freeze ref while fall-clamped into brake (unless -3.5)
        self.ref_accel_smoothed = _lowpass(ref_smoothed, target_accel, TAU_REF, DT_LONG)  # m/s^2, advance reference trajectory state

      cmd_force = pcm_accel_cmd + self.pcm_offset  # m/s^2, predicted PCM total wheel-force command
      powertrain_target = coast_accel if in_brake else self.powertrain_gain * max(cmd_force, powertrain_min_accel)  # m/s^2, coast in brake or clamped drive
      brake_target = self.brake_gain * max(self.brake_offset - cmd_force - self.brake_deadband, 0.0) if in_brake else 0.0  # m/s^2, brake beyond deadband
      self.powertrain_accel = _lowpass(self.powertrain_accel, powertrain_target, tau_powertrain, DT_LONG)  # m/s^2, 1st-order powertrain lag
      self.brake_accel = min(brake_target, _lowpass(self.brake_accel, brake_target, TAU_BRAKE, DT_LONG))  # m/s^2, 100 ms brake buildup, instant release
      self.model_accel_hist.append(self.powertrain_accel - self.brake_accel - drag)  # m/s^2, store net predicted flat-road accel for delay buffer

    self.pcm_hist.append((pcm_accel_cmd, self.permit_braking, CS.pcm_accel_net, CS.out.cruiseState.enabled))  # record sent cmd for 2-tick readback
    return pcm_accel_cmd, self.standstill_req or reset_offset
