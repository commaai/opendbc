import math
from collections import deque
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

# Toyota TSS2 longitudinal 2-channel 2nd-order Q-filter IMC controller.
# Every 30 ms the PCM adds pcm_offset to ACCEL_CMD and reports ACCEL_NET = force/M - brake_rebase 2 cycles later.
# Downstream of the PCM, drive/coast (drive_accel) and friction-brake (brake_accel, negative when pads are retracted)
# evolve in parallel and feed a sensor-delay-matched 2nd-order Q-filtered IMC disturbance observer.
DT_LONG = DT_CTRL * 3  # 33.3 Hz ACC_CONTROL update period (s)
NOMINAL_PCM_MASS = 1900.0  # kg, universal nominal PCM mass
MAX_PITCH_COMPENSATION = 1.5  # m/s^2, road-grade feedforward clamp
ACCEL_KP = 0.21  # filtered disturbance-innovation proportional gain
ACCEL_KI = 2.0  # 1/s, drive disturbance-observer bandwidth (tau_q = 0.50 s)
SECOC_NEUTRAL_ACCEL_BP = (0.0, 3.0, 8.0)  # m/s
SECOC_NEUTRAL_ACCEL_V = (0.78, -0.21, -0.50)  # m/s^2

# LKA limits
# EPS faults if you apply torque while the steering rate is above 100 deg/s for too long
MAX_STEER_RATE = 100  # deg/s
MAX_STEER_RATE_FRAMES = 17  # tx control frames needed before torque can be cut

# EPS allows user torque above threshold for 50 frames before permanently faulting
MAX_USER_TORQUE = 500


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

    # *** longitudinal: 2 powertrain classes (Hybrid ECB vs Gas ICE/VSC) & Q2-IMC ***
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)
    self.drive_gain = 0.94 if self.is_hybrid else 0.91
    self.brake_gain = 1.00 if self.is_hybrid else 1.04  # m/s^2 per unit brake ACCEL_NET
    self.brake_deadband = 0.0 if self.is_hybrid else 0.04  # m/s^2, gas hydraulic pad-contact deadband
    self.tau_brake = 0.09 if self.is_hybrid else 0.16  # s, brake buildup time constant
    self.tau_q_brake = 0.21 if self.is_hybrid else 0.31  # s, critically damped brake disturbance-observer time constant
    self.coast_offset = 0.02 if self.is_hybrid else 0.075  # m/s^2, natural coasting drag below neutral

    self.pitch = 0.0
    self.brake_rebase = 0.0
    self.pcm_offset = 0.0
    self.drive_accel = 0.0
    self.brake_accel = 0.0
    self.brake_ff = 0.0
    self.imc_dist_lp = 0.0
    self.imc_i = 0.0
    self.pcm_acc_braking = False
    self.pcm_standstill_seen = False
    self.pcm_hist = deque([(0.0, True, 0.0, True)] * 2, maxlen=2)
    self.target_accel_hist: deque[float] = deque(maxlen=5)
    self.ref_accel_lp: float | None = None
    self.model_accel_hist: deque[float] = deque(maxlen=15)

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
      neutral_accel = self._observe_pcm(CC, CS)

      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        pcm_accel_cmd, standstill_req = self._update_longitudinal(CC, CS, neutral_accel)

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

  def _observe_pcm(self, CC, CS) -> float:
    """100 Hz brake-rebase latch, standstill latches, and 20 Hz boxcar buffer."""
    neutral_accel = (float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_ACCEL_BP, SECOC_NEUTRAL_ACCEL_V))
                     if self.CP.flags & ToyotaFlags.SECOC.value else CS.pcm_neutral_force / NOMINAL_PCM_MASS)

    if CS.pcm_acc_braking and not self.pcm_acc_braking:
      # Latch PCM brake rebase on 0->1 ACC_BRAKING edge and preserve drive-to-brake command continuity.
      self.brake_rebase = neutral_accel - 100.0 / NOMINAL_PCM_MASS
      if neutral_accel < 0.0:
        self.drive_accel = max(self.drive_accel, self.drive_gain * self.brake_rebase)
    elif not (CS.out.cruiseState.enabled or CS.pcm_cruise_active):
      self.brake_rebase = neutral_accel - 50.0 / NOMINAL_PCM_MASS - CS.pcm_accel_net
    self.pcm_acc_braking = CS.pcm_acc_braking

    self.standstill_req = not self.is_hybrid and CC.actuators.accel <= 0.0 and (self.standstill_req or CS.out.cruiseState.standstill)
    self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status in (7, 11))
    if CC.longActive:
      hold_zero = CS.out.standstill and (CC.actuators.accel <= 0.0 or CC.actuators.longControlState == LongCtrlState.stopping)
      self.target_accel_hist.append(0.0 if hold_zero else CC.actuators.accel)
    else:
      self.target_accel_hist.clear()
    return neutral_accel

  # *** longitudinal: 33 Hz ***

  def _update_longitudinal(self, CC, CS, neutral_accel: float) -> tuple[float, bool]:
    """Computes (ACCEL_CMD, standstill_req), tracks PCM offset, and runs 2-channel Q2-IMC."""
    target_accel = CC.actuators.accel
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    v = CS.out.vEgo
    wheels_stopped = CS.out.standstill

    # Effective road grade (~5% absorbed internally by PCM/drivetrain) and aero drag.
    if len(CC.orientationNED) == 3:
      self.pitch = _lowpass(self.pitch, CC.orientationNED[1] - 0.005 * CS.out.aEgo, 0.35, DT_LONG)
    grade = float(np.clip(0.95 * math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
    drag = 0.00030 * v * v
    coast_accel = self.drive_gain * neutral_accel - self.coast_offset
    gvc_weight = float(np.interp(v, [0.6, 1.4], [1.0, 0.0]))
    a_ego = gvc_weight * CS.gvc + (1.0 - gvc_weight) * CS.out.aEgo

    # Track internal PCM ACCEL_CMD offset from 2-cycle-delayed ACCEL_NET readback, pausing upward slew at floor/transients.
    sent_cmd, sent_pb, _, sent_enabled = self.pcm_hist[0]
    last_cmd, _, prev_accel_net, _ = self.pcm_hist[-1]
    net_force = CS.pcm_accel_net + self.brake_rebase
    no_brake_floor = neutral_accel - 600.0 / NOMINAL_PCM_MASS
    at_floor = not sent_pb and sent_cmd + self.pcm_offset < no_brake_floor and net_force <= no_brake_floor + 0.05
    if not CS.out.cruiseState.enabled or not sent_enabled or CS.pcm_acc_status in (7, 11):
      # drag == 0 at standstill (CS.pcm_acc_status in (7, 11))
      self.pcm_offset = drag
    else:
      offset_err = (net_force - sent_cmd - self.pcm_offset) * (0.8 if CS.pcm_acc_braking else DT_LONG / (0.05 + DT_LONG))
      max_step = 0.0 if (at_floor or CS.pcm_accel_net - prev_accel_net <= -0.175) else 1.5 * DT_LONG
      self.pcm_offset += float(np.clip(offset_err, -1.5 * DT_LONG, max_step))

    cmd_fall_limit = last_cmd - float(np.interp(v, [5.0, 20.0], [5.2, 2.45])) * DT_LONG
    holding = CC.longActive and wheels_stopped and (stopping or target_accel <= 0.0 or CS.pcm_acc_status in (7, 11))

    if not CC.longActive or holding:
      self.permit_braking = (holding or not CS.out.cruiseState.enabled or CS.out.brakePressed or
                             ((wheels_stopped or self.permit_braking) and not CS.out.gasPressed))
      self.drive_accel = coast_accel if holding else a_ego + grade + drag
      self.brake_accel = 0.0
      self.brake_ff = 0.0
      self.ref_accel_lp = 0.0 if holding else None
      self.model_accel_hist.clear()
      hold_limit = cmd_fall_limit if last_cmd > -2.0 else last_cmd - 1.8 * DT_LONG
      pcm_accel_cmd = (max(self.params.ACCEL_MIN, hold_limit) if holding else
                       float(np.clip(target_accel, self.params.ACCEL_MIN, self.params.ACCEL_MAX)))
    else:
      # Delay-matched 2nd-order Q-filter IMC disturbance observer (7/9 ticks + 3 ticks GVC delay).
      delay_idx = (7 if self.is_hybrid else 9) + round(3.0 * gvc_weight)
      if len(self.model_accel_hist) <= delay_idx or wheels_stopped:
        self.imc_dist_lp = 0.0
        self.imc_i = 0.0
      else:
        err = target_accel - a_ego
        d_raw = (self.model_accel_hist[-1 - delay_idx] - grade) - a_ego
        # Directional anti-windup + monotonic innovation cap rejecting brief gas upshift torque dips (v > 3 m/s).
        gas_drive = not (self.is_hybrid or CS.pcm_acc_braking)
        err_pos = min(max(err, 0.0), 0.18) if (gas_drive and v > 3.0 and target_accel > 0.4 and a_ego > 0.0) else max(err, 0.0)
        d_hi = max(0.0, self.imc_i if last_cmd >= self.params.ACCEL_MAX - 0.01 else self.imc_i + err_pos)
        d_lo = min(0.0, self.imc_i if last_cmd <= self.params.ACCEL_MIN + 0.01 else self.imc_i + min(err, 0.0))
        # Gain-scheduled brake Q-filter restores bandwidth on low-g_b cars (imc_i < 0) without speeding up high-g_b cars.
        tau_brk_q = self.tau_q_brake if self.is_hybrid else float(np.interp(self.imc_i, [-0.25, 0.0], [0.15, self.tau_q_brake]))
        tau_d = tau_brk_q if CS.pcm_acc_braking else 0.085
        self.imc_dist_lp = _lowpass(self.imc_dist_lp, float(np.clip(d_raw, max(-2.0, d_lo), min(2.0, d_hi))), tau_d, DT_LONG)
        if not at_floor:
          tau_q = tau_brk_q if CS.pcm_acc_braking else 1.0 / ACCEL_KI
          if not (gas_drive and v < 1.6 and a_ego > 0.3 * target_accel > 0.0 and self.imc_dist_lp > self.imc_i):
            self.imc_i = float(np.clip(_lowpass(self.imc_i, self.imc_dist_lp, tau_q, DT_LONG), -1.4, 1.0))
      imc_fb = self.imc_i + ACCEL_KP * (self.imc_dist_lp - self.imc_i)

      # 2-DOF smooth reference trajectory lead (sensor-noise-free).
      smooth_target = sum(self.target_accel_hist) / len(self.target_accel_hist)
      ref_accel_lp = smooth_target if self.ref_accel_lp is None else self.ref_accel_lp
      tau_drive = 0.08 if self.is_hybrid else float(np.interp(v, [4.0, 8.0], [0.34, 0.18]))
      drive_lead = max(tau_drive - 0.10, 0.08)

      # Permit-braking Schmitt trigger around NEUTRAL_FORCE (smooth force + braking-side excess-lag lead).
      pb_ff = float(np.clip(max(tau_drive - 0.10, 0.0) * (min(smooth_target, 0.0) - min(ref_accel_lp, 0.0)) / (0.10 + DT_LONG), -0.85, 0.0))
      smooth_force = (target_accel + pb_ff + grade + drag + self.imc_i) / self.drive_gain
      pb_threshold = 0.02 if self.permit_braking else -(self.coast_offset + 2.0 * self.brake_deadband)
      pb_ok = smooth_force <= 0.60 if (self.permit_braking or at_floor) else target_accel <= 0.0
      want_braking = (at_floor or smooth_force - neutral_accel < pb_threshold) and pb_ok
      self.permit_braking = stopping or (smooth_force <= 0.0 if wheels_stopped else want_braking)
      in_brake = CS.pcm_acc_braking and self.permit_braking

      # 2-DOF lag-comp feedforward: full cold caliper pre-fill, light warm brake boost, smooth release.
      warm_brake = in_brake and self.brake_accel > 0.15 and CS.pcm_accel_net < -0.15
      jerk_lo = -2.0 if (self.is_hybrid or target_accel > 0.0 or warm_brake) else -6.0
      ref_jerk = float(np.clip((smooth_target - ref_accel_lp) / (0.10 + DT_LONG), jerk_lo, 2.0))
      tau_brk_ff = 0.08 if (warm_brake and not self.is_hybrid) else self.tau_brake
      self.brake_ff = min(max(tau_brk_ff * min(ref_jerk, 0.0), -0.85), self.brake_ff + 1.6 * DT_LONG) if in_brake else 0.0
      lag_comp_ff = self.brake_ff if in_brake else float(np.clip(drive_lead * ref_jerk, -0.85, 0.85))

      desired = target_accel + lag_comp_ff + grade + drag + imc_fb
      brake_des = self.drive_accel - desired
      brake_cmd = self.brake_rebase - brake_des / self.brake_gain - min(max(brake_des - 0.05, 0.0), self.brake_deadband)
      raw_cmd = (brake_cmd if in_brake else desired / self.drive_gain) - self.pcm_offset
      pcm_accel_cmd = float(np.clip(max(raw_cmd, cmd_fall_limit), self.params.ACCEL_MIN, self.params.ACCEL_MAX))
      if raw_cmd >= cmd_fall_limit or target_accel > 0.0 or ref_accel_lp <= 0.0 or warm_brake:
        self.ref_accel_lp = _lowpass(ref_accel_lp, smooth_target, 0.10, DT_LONG)

      # Parallel 2-channel internal plant model: drive/coast channel + friction-brake channel with caliper clearance.
      cmd_force_pred = pcm_accel_cmd + self.pcm_offset
      if not self.permit_braking:
        cmd_force_pred = max(cmd_force_pred, no_brake_floor)
      drive_target = coast_accel if in_brake else self.drive_gain * cmd_force_pred
      self.drive_accel = _lowpass(self.drive_accel, drive_target, 0.12 if in_brake else tau_drive, DT_LONG)
      caliper_clear = 0.0 if self.is_hybrid else float(np.interp(v, [4.0, 15.0], [0.70, 0.0]))
      brake_target = self.brake_gain * max(self.brake_rebase - cmd_force_pred - self.brake_deadband, 0.0) if in_brake else -caliper_clear
      self.brake_accel = _lowpass(self.brake_accel, brake_target, tau_brk_ff if brake_target > self.brake_accel else 0.04, DT_LONG)
      self.model_accel_hist.append(self.drive_accel - max(self.brake_accel, 0.0) - drag)

    self.pcm_hist.append((pcm_accel_cmd, self.permit_braking, CS.pcm_accel_net, CS.out.cruiseState.enabled))
    return pcm_accel_cmd, self.standstill_req or (holding and not self.pcm_standstill_seen)
