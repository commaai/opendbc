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

# Toyota TSS2 longitudinal 2-channel Smith-predictor IMC controller.
# Every 31.7 ms the PCM adds pcm_offset to ACCEL_CMD and reports ACCEL_NET = force/M - brake_rebase 2 cycles later.
# Downstream of the PCM, drive/coast (drive_accel) and friction-brake (brake_accel) channels evolve in parallel and
# feed a sensor-delay-matched Smith-IMC PI loop.
DT_LONG = DT_CTRL * 3  # 33.3 Hz ACC_CONTROL update period (s)
NOMINAL_PCM_MASS = 1900.0  # kg, universal nominal PCM mass
ACCEL_KP = 0.31
ACCEL_KI = 1.50
PB_ON = -0.09  # m/s^2 below NEUTRAL_FORCE to arm friction braking
PB_OFF = 0.20  # m/s^2 above NEUTRAL_FORCE to release friction braking
SECOC_NEUTRAL_ACCEL_BP = (0.0, 2.0, 4.0, 8.0, 16.0, 32.0)  # m/s
SECOC_NEUTRAL_ACCEL_V = (0.79, 0.11, -0.37, -0.50, -0.55, -0.47)  # m/s^2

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

    # *** longitudinal: 2 powertrain classes (Hybrid ECB vs Gas ICE/VSC) & 2-channel Smith-IMC ***
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)
    self.drive_gain = 0.94 if self.is_hybrid else 0.91  # m/s^2 per unit normalized PCM force
    self.brake_gain = 1.00 if self.is_hybrid else 1.02  # m/s^2 per unit normalized brake force
    self.coast_offset = -0.08 if self.is_hybrid else -0.07  # m/s^2, coast offset during braking
    self.tau_brake = 0.25 if self.is_hybrid else 0.42  # s, friction-brake buildup time constant
    self.brake_arm_delay = 0.16 if self.is_hybrid else 0.32  # s, low-speed pad precharge delay (<= 4 m/s)
    self.act_delay = 0.15 if self.is_hybrid else 0.19  # s, actuator transport delay
    self.lag_comp_tau_ref = 0.16 if self.is_hybrid else 0.078  # s, 2nd-DOF reference low-pass time constant
    self.brake_lag_tau = (0.24, 0.24) if self.is_hybrid else (0.35, 0.42)  # s, brake-entry lag-comp (gentle, steep)
    self.brake_release_lag_tau = 0.07 if self.is_hybrid else 0.01  # s, brake-release lag-comp time
    self.lag_comp_max = 0.22 if self.is_hybrid else 1.00  # m/s^2, symmetric lag-comp feedforward clamp
    self.brake_ki_under = 0.70 if self.is_hybrid else 2.30  # 1/s, extra Ki when under-braking
    self.brake_ki_over = 0.00 if self.is_hybrid else 0.45  # 1/s, extra Ki when over-braking

    self.pitch = 0.0
    self.brake_rebase = 0.0
    self.pcm_offset = 0.0
    self.drive_accel = 0.0
    self.brake_accel = 0.0
    self.brake_arm_time = 0.0
    self.imc_i = 0.0
    self.imc_err_lp = 0.0
    self.pcm_acc_braking = False
    self.pcm_standstill_seen = False
    self.pcm_hist = deque([(0.0, True, 0.0, True)] * 2, maxlen=2)  # (cmd, pb, accel_net, enabled)
    self.target_accel_hist: deque[float] = deque(maxlen=5)  # 100 Hz 5-frame boxcar (exact 20 Hz planner null)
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
    """100 Hz pitch filter, brake-rebase latch, standstill latches, and 20 Hz boxcar buffer."""
    if len(CC.orientationNED) == 3:
      self.pitch = _lowpass(self.pitch, CC.orientationNED[1] - 0.005 * CS.out.aEgo, 0.35, DT_CTRL)

    is_secoc = bool(self.CP.flags & ToyotaFlags.SECOC.value)
    if is_secoc:
      neutral_accel = float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_ACCEL_BP, SECOC_NEUTRAL_ACCEL_V))
    else:
      neutral_accel = CS.pcm_neutral_force / NOMINAL_PCM_MASS

    if CS.pcm_acc_braking and not self.pcm_acc_braking:
      self.brake_rebase = neutral_accel - 100.0 / NOMINAL_PCM_MASS
      if neutral_accel < 0.0 and CS.out.vEgo < 15.0:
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
    """Computes (ACCEL_CMD, standstill_req), tracks PCM offset, and runs 2-channel Smith-IMC."""
    target_accel = CC.actuators.accel
    v = CS.out.vEgo
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    wheels_stopped = CS.out.standstill
    a_min = self.params.ACCEL_MIN
    a_max = self.params.ACCEL_MAX

    grade = float(np.clip(0.95 * math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY, -1.5, 1.5))
    drag = 0.00030 * v * v
    coast_accel = (1.0 if self.is_hybrid else self.drive_gain) * neutral_accel + self.coast_offset
    gvc_weight = float(np.interp(v, [1.0, 2.0] if CS.pcm_acc_braking else [0.8, 1.2], [1.0, 0.0]))
    a_ego = gvc_weight * CS.gvc + (1.0 - gvc_weight) * CS.out.aEgo

    # Track pcm_offset from 2-cycle ACCEL_NET readback
    sent_cmd, sent_pb, prev2_net, sent_engaged = self.pcm_hist[0]
    last_cmd, _, prev1_net, _ = self.pcm_hist[-1]
    d_accel_net = CS.pcm_accel_net - prev1_net
    accel_net_slewing = d_accel_net <= -0.175 or (d_accel_net == 0.0 and prev1_net - prev2_net <= -0.175)

    net_force = CS.pcm_accel_net + self.brake_rebase
    no_brake_floor = neutral_accel - 600.0 / NOMINAL_PCM_MASS
    at_floor = not sent_pb and sent_cmd + self.pcm_offset < no_brake_floor and net_force <= no_brake_floor + 0.05
    if not CS.out.cruiseState.enabled or not sent_engaged:
      self.pcm_offset = drag
    elif CS.pcm_acc_status in (7, 11):
      self.pcm_offset = 0.0
    else:
      offset_err = (net_force - sent_cmd - self.pcm_offset) * (1.0 if CS.pcm_acc_braking else DT_LONG / (0.05 + DT_LONG))
      max_step = 0.0 if (at_floor or accel_net_slewing) else 1.5 * DT_LONG
      self.pcm_offset += float(np.clip(offset_err, -1.5 * DT_LONG, max_step))

    cmd_fall_limit = last_cmd - float(np.interp(v, [5.0, 20.0], [5.2, 2.6])) * DT_LONG
    holding = CC.longActive and wheels_stopped and (stopping or target_accel <= 0.0 or CS.pcm_acc_status in (7, 11))

    if not CC.longActive or holding:
      self.permit_braking = (holding or not CS.out.cruiseState.enabled or CS.out.brakePressed or
                             ((wheels_stopped or self.permit_braking) and not CS.out.gasPressed))
      if holding:
        self.drive_accel = coast_accel
        self.brake_accel = max(coast_accel - grade, 0.0)
        self.brake_arm_time = self.brake_arm_delay
        self.ref_accel_lp = 0.0
        raw_hold = max(min(target_accel, -2.0), cmd_fall_limit)
      else:
        self.drive_accel = a_ego + grade + drag
        self.brake_accel = 0.0
        self.brake_arm_time = 0.0
        self.ref_accel_lp = None
        raw_hold = target_accel
      self.model_accel_hist.clear()
      pcm_accel_cmd = float(np.clip(raw_hold, a_min, a_max))
    else:
      # Sensor-delay-matched Smith-predictor IMC PI
      delay_idx = round((self.act_delay + 0.145 + 0.075 * gvc_weight) / DT_LONG) - 1
      if len(self.model_accel_hist) <= delay_idx or wheels_stopped:
        self.imc_i = 0.0
        self.imc_err_lp = 0.0
        imc_fb = 0.0
      else:
        raw_err = target_accel - a_ego
        model_err = float(np.clip((self.model_accel_hist[-1 - delay_idx] - grade - self.imc_i) - a_ego, -1.0, 1.0))
        deep_under = self.imc_i < -0.15
        imc_hi = abs(raw_err) if (CS.pcm_acc_braking and not deep_under) else max(0.0, raw_err)
        imc_err = float(np.clip(model_err, min(0.0, raw_err), imc_hi))
        unwinding = model_err * self.imc_i < 0.0 and (not deep_under or raw_err > -0.24)
        err_i = imc_err + 0.75 * (model_err - imc_err) if unwinding else imc_err
        filter_brk = CS.pcm_acc_braking and not self.is_hybrid and gvc_weight == 0.0
        self.imc_err_lp = _lowpass(self.imc_err_lp, err_i, 0.16 if filter_brk else 0.25, DT_LONG)
        err_int = self.imc_err_lp if filter_brk else err_i
        if not at_floor:
          ki = ACCEL_KI
          if CS.pcm_acc_braking:
            under_braking = (err_int < 0.0 and (self.is_hybrid or a_ego < 0.0)) or deep_under
            ki += self.brake_ki_under if under_braking else self.brake_ki_over
          elif not self.is_hybrid and v < 3.0 and err_int > 0.0 and a_ego > 0.3 * target_accel > 0.0:
            ki *= float(np.interp(v, [0.5, 3.0], [0.0, 1.0]))
          i_hi = max(self.imc_i, 0.0) if last_cmd >= a_max - 0.01 else 1.0
          i_lo = min(self.imc_i, 0.0) if last_cmd <= a_min + 0.01 else -1.0
          self.imc_i = float(np.clip(self.imc_i + ki * err_int * DT_LONG, i_lo, i_hi))
        imc_fb = ACCEL_KP * self.imc_err_lp + self.imc_i

      # PERMIT_BRAKING hysteresis on smooth feedforward + integral force (excludes noisy P-term and lag-comp)
      smooth_cmd_force = (target_accel + grade + drag + self.imc_i) / self.drive_gain
      below_neutral = smooth_cmd_force - neutral_accel
      pb_hold = self.permit_braking and below_neutral <= (0.0 if CS.pcm_acc_braking else PB_OFF)
      pb_arm = below_neutral < (PB_OFF if at_floor else PB_ON)
      pb_drive = (pb_hold or pb_arm) and smooth_cmd_force <= 0.60
      self.permit_braking = stopping or (smooth_cmd_force <= 0.0 if wheels_stopped else pb_drive)
      in_brake = CS.pcm_acc_braking and self.permit_braking

      # 2nd-DOF lag-compensation feedforward cancelling excess actuator lag
      smooth_target_accel = sum(self.target_accel_hist) / len(self.target_accel_hist)
      ref_accel_lp = smooth_target_accel if self.ref_accel_lp is None else self.ref_accel_lp
      ref_jerk_raw = (smooth_target_accel - ref_accel_lp) / (self.lag_comp_tau_ref + DT_LONG)
      positive_drive = not self.permit_braking and target_accel > 0.0
      ref_jerk = float(np.clip(ref_jerk_raw, -2.0 if (positive_drive or self.is_hybrid) else -10.0, 2.0))
      tau_drive = 0.09 if self.is_hybrid else float(np.interp(v, [4.0, 8.0], [0.36, 0.17]))
      lag_comp_tau = 0.11 if self.is_hybrid else 0.90 * max(tau_drive - 0.10, 0.07)
      if in_brake:
        lag_comp_tau = float(np.interp(-ref_jerk, [0.5, 1.1], self.brake_lag_tau)) if ref_jerk < 0.0 else self.brake_release_lag_tau
      lag_comp_ff = float(np.clip(lag_comp_tau * ref_jerk, -self.lag_comp_max, self.lag_comp_max))

      # Unified affine actuator inverse: a + grade + drag = a0 + gain * (force / M - f0)
      desired_accel = target_accel + lag_comp_ff + grade + drag + imc_fb
      raw_cmd = (self.brake_rebase + (desired_accel - self.drive_accel) / self.brake_gain if in_brake
                 else desired_accel / self.drive_gain) - self.pcm_offset
      pcm_accel_cmd = float(np.clip(max(raw_cmd, cmd_fall_limit), a_min, a_max))
      precharge_hold = not in_brake or (not self.is_hybrid and self.brake_accel <= 0.30)
      hold_ref_filter = raw_cmd < cmd_fall_limit and ref_jerk_raw < 0.0 and not positive_drive and precharge_hold
      if not hold_ref_filter:
        ref_tau = self.lag_comp_tau_ref * 0.60 if (in_brake and ref_jerk_raw < -1.8) else self.lag_comp_tau_ref
        self.ref_accel_lp = _lowpass(ref_accel_lp, smooth_target_accel, ref_tau, DT_LONG)

      # Advance 2-channel physical actuator model (drive/coast + precharge friction brake with fast release)
      cmd_force_pred = pcm_accel_cmd + self.pcm_offset
      if not self.permit_braking:
        cmd_force_pred = max(cmd_force_pred, no_brake_floor)
      drive_target = coast_accel if in_brake else self.drive_gain * cmd_force_pred
      tau_drive_eff = 0.12 if in_brake else tau_drive
      self.drive_accel = _lowpass(self.drive_accel, drive_target, tau_drive_eff, DT_LONG)
      self.brake_arm_time = min(self.brake_arm_time + DT_LONG, 1.0) if in_brake else 0.0
      brake_armed = in_brake and self.brake_arm_time >= float(np.interp(v, [4.0, 15.0], [self.brake_arm_delay, 0.0]))
      brake_target = self.brake_gain * max(self.brake_rebase - cmd_force_pred, 0.0) if brake_armed else 0.0
      tau_brake_eff = self.tau_brake if brake_target > self.brake_accel else 0.04
      self.brake_accel = _lowpass(self.brake_accel, brake_target, tau_brake_eff, DT_LONG)
      model_accel = self.drive_accel - self.brake_accel - drag
      self.model_accel_hist.append(max(model_accel, grade) if (wheels_stopped or v <= 0.05) else model_accel)

    self.pcm_hist.append((pcm_accel_cmd, self.permit_braking, CS.pcm_accel_net, CS.out.cruiseState.enabled))
    reset_offset = CC.longActive and wheels_stopped and not self.pcm_standstill_seen and (stopping or target_accel <= -0.5)
    return pcm_accel_cmd, self.standstill_req or reset_offset
