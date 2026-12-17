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


# Toyota TSS2 longitudinal: 2-channel internal-model controller (IMC) with a 2nd-order Q-filtered disturbance observer.
# Every ~31.7 ms the RH850 PCM adds an internal offset (pcm_offset: road-load, slope, creep, integrator) to ACCEL_CMD
# and reports ACCEL_NET = force/M - brake_rebase 2 cycles later. Downstream of the PCM, parallel drive/coast and
# friction-brake channels predict vehicle acceleration; their delayed sum is compared against measured aEgo/GVC.
DT_LONG = DT_CTRL * 3  # 33.3 Hz ACC_CONTROL TX period (s), matching Toyota's 31.5 Hz RH850 loop
NOMINAL_PCM_MASS = 1900.0  # kg, fleet-median nominal PCM mass (eliminates per-car mass lookup table)
MAX_PITCH_COMPENSATION = 1.5  # m/s^2 (~8.8 deg), bounds pitch-sensor outlier impact on grade feedforward
ACCEL_KP = 0.2  # proportional gain on Q-filter innovation (imc_dist_lp - imc_i) for transient damping
ACCEL_KI = 2.07  # 1/s, drive-channel 2nd-order Q-filter outer bandwidth (balanced across 33 gas+hybrid plants)
TAU_REF = 0.12  # s, 2-DOF reference-trajectory filter time constant for causal lead derivative
TAU_BRAKE = 0.10  # s, VSC/ECB friction-brake hydraulic buildup and brake-apply lead time constant
PCM_OFFSET_SLEW = 1.5 * DT_LONG  # m/s^2 per 30 ms, RH850 max internal drift rate (prevents override-snap poisoning)
MAX_IMC_DIST = 2.0  # m/s^2, outer clamp on disturbance-observer innovation before Q-filtering
# 3-knot neutral-accel fallback for SecOC hybrids (RAV4 Prime, Sienna, Yaris), which omit NEUTRAL_FORCE on Bus 0
SECOC_NEUTRAL_ACCEL_BP = (0.0, 3.0, 8.0)  # m/s
SECOC_NEUTRAL_ACCEL_V = (0.78, -0.21, -0.50)  # m/s^2, fitted to 161 SecOC dongles (idle creep -> regen)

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

    # *** longitudinal: 2 powertrain classes (Hybrid eCVT/ECB vs Gas ICE/AT/VSC), fitted across 33 fleet plants ***
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)
    self.drive_gain = 0.94 if self.is_hybrid else 0.915  # m/s^2 per unit PCM force (loaded mass > nominal PCM mass)
    self.brake_gain = 1.0 if self.is_hybrid else 1.05  # m/s^2 per unit ACCEL_NET below rebase (ECB vs hydraulic VSC)
    self.brake_deadband = 0.0 if self.is_hybrid else 0.04  # m/s^2, hydraulic VSC pad-contact deadband (0 on hybrid ECB)
    self.coast_offset = 0.02 if self.is_hybrid else 0.075  # m/s^2, driveline drag below neutral force while coasting
    self.tau_q_brake = 0.21 if self.is_hybrid else 0.285  # s, critically damped 2nd-order brake Q-filter tau (faster ECB)
    self.sensor_delay = 7 if self.is_hybrid else 9  # 30 ms ticks (210/270 ms) from ACCEL_CMD to wheel-speed aEgo
    self.launch_q = 0.0 if self.is_hybrid else 8.0  # low-speed gas torque-converter spool damping on upward IMC windup

    self.pitch = 0.0
    self.brake_rebase = 0.0
    self.pcm_offset = 0.0
    self.drive_accel = 0.0
    self.brake_accel = 0.0
    self.imc_dist_lp = 0.0
    self.imc_i = 0.0
    self.pcm_acc_braking = False
    self.pcm_standstill_seen = False
    self.target_accel_lp: float | None = None
    self.ref_accel_lp: float | None = None
    # 2-cycle (60 ms) FIFO matching RH850's 2-tick readback latency (verified optimal on 30/30 fleet groups)
    self.pcm_hist = deque([(0.0, True, 0.0, True)] * 2, maxlen=2)
    self.model_accel_hist: deque[float] = deque(maxlen=15)  # covers max delay_idx (9 + 3 = 12 ticks)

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
    """100 Hz RH850 brake-rebase latch, standstill pulse latches, and 20 Hz planner smoother."""
    if self.CP.flags & ToyotaFlags.SECOC.value:
      neutral_accel = float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_ACCEL_BP, SECOC_NEUTRAL_ACCEL_V))
    else:
      neutral_accel = CS.pcm_neutral_force / NOMINAL_PCM_MASS

    if CS.pcm_acc_braking and not self.pcm_acc_braking:
      # RH850 ROM latches brake_rebase = (NEUTRAL_FORCE - 100 N) / M on the ACC_BRAKING 0->1 rising edge.
      self.brake_rebase = neutral_accel - 100.0 / NOMINAL_PCM_MASS
      if neutral_accel < 0.0:
        # Keep drive-channel state continuous at the brake handoff (in vehicle-accel units) so brake_des starts clean.
        self.drive_accel = max(self.drive_accel, self.drive_gain * self.brake_rebase)
    elif not (CS.out.cruiseState.enabled or CS.pcm_cruise_active):
      # Disengaged PCM targets (NEUTRAL_FORCE - 50 N) / M; checking both flags avoids SecOC 0x177/0x176 1-3 frame skew.
      self.brake_rebase = neutral_accel - 50.0 / NOMINAL_PCM_MASS - CS.pcm_accel_net
    self.pcm_acc_braking = CS.pcm_acc_braking

    # Latch standstill flags at 100 Hz so brief 10-20 ms CRUISE_STATE 7/11 pulses are never missed between 33 Hz ticks.
    # Gas cars hold RELEASE_STANDSTILL=0 in state 7 to prevent torque-converter lurch on RES; hybrids auto-resume cleanly.
    self.standstill_req = not self.is_hybrid and CC.actuators.accel <= 0.0 and (self.standstill_req or CS.out.cruiseState.standstill)
    self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status in (7, 11))

    # Smooth 20 Hz planner steps at 100 Hz (tau = 30 ms) so staircase edges do not spike the 33 Hz reference lead;
    # hold 0.0 while stopped so launch derivative starts from rest rather than standstill braking target.
    target = CC.actuators.accel
    if CS.out.standstill and (target <= 0.0 or CC.actuators.longControlState == LongCtrlState.stopping):
      target = 0.0
    if not CC.longActive:
      self.target_accel_lp = None
    elif self.target_accel_lp is None:
      self.target_accel_lp = target
    else:
      self.target_accel_lp = _lowpass(self.target_accel_lp, target, DT_LONG, DT_CTRL)
    return neutral_accel

  # *** longitudinal: 33.3 Hz ***

  def _update_longitudinal(self, CC, CS, neutral_accel: float) -> tuple[float, bool]:
    """Computes (ACCEL_CMD, standstill_req): PCM offset tracker, standstill hold, and 2-channel IMC."""
    req = CC.actuators.accel
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    v = CS.out.vEgo
    wheels_stopped = CS.out.standstill

    # 1. Road grade (squat-compensated pitch), aero drag, low-speed GVC blend, and drive-path lag.
    if len(CC.orientationNED) == 3:
      # Subtract 0.005 rad/(m/s^2) suspension squat/dive (measured on real Corolla R^2=0.65); 0.35 s LP rejects road noise.
      self.pitch = _lowpass(self.pitch, CC.orientationNED[1] - 0.005 * CS.out.aEgo, 0.35, DT_LONG)
    grade = float(np.clip(math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
    drag = 0.00030 * v * v  # fleet-weighted quadratic aero + highway rolling load (m/s^2)
    # Blend gravity-free CAN GVC (100% below 1 m/s) to wheel-speed aEgo (100% above 2 m/s) to avoid launch KF spikes.
    gvc_w = float(np.clip(2.0 - v, 0.0, 1.0))
    a_ego = gvc_w * CS.gvc + (1.0 - gvc_w) * CS.out.aEgo
    coast_accel = self.drive_gain * neutral_accel - self.coast_offset
    # Hybrid eCVT responds in ~80 ms; gas ICE/AT lag shortens with speed as torque converter locks up (4 -> 8 m/s).
    tau_drive = 0.08 if self.is_hybrid else float(np.interp(v, [4.0, 8.0], [0.34, 0.18]))
    excess_lag = max(tau_drive - TAU_BRAKE, 0.0)  # s, drive-path lag beyond friction-brake lag (0 on hybrids)
    drive_lead = max(excess_lag, 0.08)  # s, 2-DOF drive reference lead (80 ms floor matches hybrid eCVT lag)

    # 2. RH850 PCM offset tracker (2-cycle readback) and D30 no-brake floor detector.
    sent_cmd, sent_pb, _, sent_en = self.pcm_hist[0]
    last_cmd, _, prev_net, _ = self.pcm_hist[-1]
    pcm_hold = CS.pcm_acc_status in (7, 11)  # 7: standstill hold, 11: 2.92 s standstill timer (clamped ACCEL_NET)
    net_force = CS.pcm_accel_net + self.brake_rebase
    # RH850 D30 firmware clamps wheel force >= (NEUTRAL_FORCE - 600 N) / M whenever PERMIT_BRAKING == 0.
    no_brake_floor = neutral_accel - 600.0 / NOMINAL_PCM_MASS
    # Readback-gated floor check: +0.06 margin absorbs heavier platforms (up to Alphard Hybrid 2375 kg at +0.053 m/s^2
    # above the 1900 kg floor), while requiring net_force <= floor + 0.06 prevents recovery deadlock after gas override.
    at_floor = not sent_pb and sent_cmd + self.pcm_offset < no_brake_floor and net_force <= no_brake_floor + 0.06
    if not (CS.out.cruiseState.enabled and sent_en) or pcm_hold:
      # Seed at road-load drag while disengaged (avoids highway engage surge) and freeze across clamped standstill 7/11.
      self.pcm_offset = drag
    else:
      # Pause upward offset slew at D30 floor or during RH850's -194/1024 (-0.1895 m/s^2/cycle) ACCEL_NET down-slew clamp.
      max_step = 0.0 if (at_floor or CS.pcm_accel_net - prev_net <= -0.175) else PCM_OFFSET_SLEW
      # Track full readback step in brake mode (rapid rebase/pressure changes); 0.38 smoothing rejects drive-mode beat noise.
      offset_gain = 1.0 if CS.pcm_acc_braking else 0.38
      self.pcm_offset += float(np.clip((net_force - sent_cmd - self.pcm_offset) * offset_gain, -PCM_OFFSET_SLEW, max_step))

    # 3. Inactive reset, standstill hold (-3.5 m/s^2 ramp), and UPLIM launch wait gate.
    # Match RH850 input down-slew table (ROM RATE_X/Y: [5, 20] m/s -> [5.14, 2.55] m/s^3) to stay synced with pcm_offset.
    cmd_fall_limit = last_cmd - float(np.interp(v, [5.0, 20.0], [5.2, 2.45])) * DT_LONG
    reset_offset = False
    if not CC.longActive:
      # Keep PB=0 sticky across the 1-tick gasPressed=False/longActive=False pipeline gap (89% of real gas lifts);
      # always restore PB=1 on brake press, disengage, or stopped without gas (preEnabled hill safety).
      if CS.out.brakePressed or not CS.out.cruiseState.enabled:
        self.permit_braking = True
      elif CS.out.gasPressed or wheels_stopped:
        self.permit_braking = not CS.out.gasPressed
      self.drive_accel = a_ego + grade + drag
      self.brake_accel = 0.0
      self.ref_accel_lp = None
      self.model_accel_hist.clear()  # drop stale pre-override predictions immediately
      pcm_accel_cmd = float(np.clip(req, self.params.ACCEL_MIN, self.params.ACCEL_MAX))
    elif wheels_stopped and (stopping or req <= 0.0 or pcm_hold):
      # One-shot RELEASE_STANDSTILL=0 pulse enters state 11 so 11->8 reseeds PCM's frozen negative stop integrator;
      # gating on pcm_hold keeps ACCEL_CMD < 0 until state 8 arrives, bypassing RH850's slow +1.05 m/s^3 UPLIM ramp.
      reset_offset = not self.pcm_standstill_seen
      self.permit_braking = True  # always arm friction brakes while holding/stopping (prevents uphill rollback)
      self.drive_accel = coast_accel
      self.brake_accel = 0.0
      self.ref_accel_lp = 0.0
      self.model_accel_hist.clear()
      # Hold at least -2.0 m/s^2 (prevents deadzone creep after integrator reseed), ramping to -3.5 at 1.8 m/s^3.
      pcm_accel_cmd = max(self.params.ACCEL_MIN, cmd_fall_limit, min(-2.0, last_cmd - 1.8 * DT_LONG))
    else:
      # 4. Delay-matched 2nd-order Q-filter disturbance observer with headroom anti-windup.
      # Add up to 3 ticks (90 ms) at low speed for 20 Hz CAN GVC transport lag vs wheel-speed aEgo.
      delay_idx = self.sensor_delay + round(3.0 * gvc_w)
      if wheels_stopped or len(self.model_accel_hist) <= delay_idx:
        # Freeze IMC at standstill launch (real breakaway takes 0.5-0.9 s) and while the delay line refills.
        self.imc_dist_lp = 0.0
        self.imc_i = 0.0
      else:
        err = req - a_ego
        err_pos = max(err, 0.0)
        if not self.is_hybrid and not CS.pcm_acc_braking and v > 3.0 and req > 0.4 and a_ego > 0.0:
          # Cap upward innovation during brief stepped-AT upshift torque cuts (cuts ES350 8AT shift p90 windup ~35%).
          err_pos = min(err_pos, 0.18)
        # Directional headroom clamp: allows unwinding toward 0 while blocking windup into actuator limits or past raw error.
        d_hi = min(MAX_IMC_DIST, max(0.0, self.imc_i + min(err_pos, self.params.ACCEL_MAX - last_cmd)))
        d_lo = max(-MAX_IMC_DIST, min(0.0, self.imc_i + max(min(err, 0.0), self.params.ACCEL_MIN - last_cmd)))
        # Road grade acts instantaneously (zero actuator dead-time), so subtract grade outside the delayed plant history.
        d_raw = float(np.clip(self.model_accel_hist[-1 - delay_idx] - grade - a_ego, d_lo, d_hi))
        tau_d = self.tau_q_brake if CS.pcm_acc_braking else 0.085  # 85 ms inner LP smooths drive noise before KP/KI
        self.imc_dist_lp = _lowpass(self.imc_dist_lp, d_raw, tau_d, DT_LONG)
        if not at_floor:
          # Freeze imc_i while pinned at D30 floor so nominal-vs-actual PCM mass error cannot wind up the integrator.
          if CS.pcm_acc_braking:
            tau_q = self.tau_q_brake
          else:
            # Damp upward windup during low-speed gas torque-converter spool while keeping downward pull-back fast.
            spool = self.launch_q * gvc_w if self.imc_dist_lp > self.imc_i else 0.0
            tau_q = (1.0 + spool) / ACCEL_KI
          # Asymmetric [-1.4, +1.0] bounds: +1.0 caps uphill/launch overdrive; -1.4 limits fault/downhill release lag.
          self.imc_i = float(np.clip(_lowpass(self.imc_i, self.imc_dist_lp, tau_q, DT_LONG), -1.4, 1.0))

      # 5. 2-DOF reference lead, PERMIT_BRAKING trigger, and drive/brake plant inverse.
      target = req if self.target_accel_lp is None else self.target_accel_lp
      ref_lp = target if self.ref_accel_lp is None else self.ref_accel_lp
      ref_jerk = max((target - ref_lp) / (TAU_REF + DT_LONG), -5.5)  # -5.5 m/s^3 caps emergency-stop lead spikes
      demand = req + grade + drag + self.imc_i
      if stopping:
        self.permit_braking = True
      elif wheels_stopped:
        # Stateless launch gate: drops PB=0 on flat/uphill launch (0 ms delay) while holding PB=1 on downhill creep.
        self.permit_braking = demand <= 0.0
      else:
        # Symmetric Schmitt trigger around neutral force; excess drive lag leads decelerations once ref_lp <= 0.
        brake_lead = excess_lag * min(ref_jerk, 0.0) if ref_lp <= 0.0 else 0.0
        if self.permit_braking:
          # Exit once demand exceeds neutral force (+0.02 margin), avoiding brake-mode exit deadband stalls.
          below_neutral = demand + brake_lead < self.drive_gain * neutral_accel + 0.02
          # Hold PB while command remains below the floor (prevents 16.7 Hz chatter when at_floor drops after 2 ticks),
          # capping at brake_rebase in brake mode so a stale highway rebase cannot trap PB=1 on low-speed uphill coasting.
          floor_ref = min(no_brake_floor, self.brake_rebase) if CS.pcm_acc_braking else no_brake_floor
          below_floor = req <= 0.0 and last_cmd + self.pcm_offset < floor_ref
          self.permit_braking = (at_floor or below_floor or below_neutral) and demand <= 0.55
        else:
          # Arm below coasting accel minus 2x hydraulic pad deadband; only let at_floor arm on decel or gravity excess
          # (prevents stale 2-tick gas-override floor readback from falsely arming PB=1 during positive resume).
          below_neutral = demand + brake_lead < coast_accel - 2.0 * self.brake_deadband
          self.permit_braking = (at_floor and (req <= 0.0 or below_neutral) and demand <= 0.55) or (below_neutral and req <= 0.0)
      in_brake = CS.pcm_acc_braking and self.permit_braking  # RH850 exits brake mode immediately on PERMIT_BRAKING == 0
      desired = demand + ACCEL_KP * (self.imc_dist_lp - self.imc_i)
      if in_brake:
        # Brake inverse cancels stale brake_rebase; pad_slack smoothly pre-fills hydraulic deadband above 1x deadband.
        brake_des = self.drive_accel - (desired + TAU_BRAKE * min(ref_jerk, 0.0))
        pad_slack = min(max(brake_des - self.brake_deadband, 0.0), self.brake_deadband)
        raw_cmd = self.brake_rebase - brake_des / self.brake_gain - pad_slack - self.pcm_offset
      else:
        raw_cmd = (desired + drive_lead * ref_jerk) / self.drive_gain - self.pcm_offset
      pcm_accel_cmd = float(np.clip(max(raw_cmd, cmd_fall_limit), self.params.ACCEL_MIN, self.params.ACCEL_MAX))
      # Directional fall-rate anti-windup (F3): freeze ref_accel_lp only when fall-clamped on a decel entry (ref_lp > 0)
      # so negative brake pre-charge is preserved until ACCEL_CMD catches up; unlock if saturated at ACCEL_MIN.
      if max(raw_cmd, self.params.ACCEL_MIN) >= cmd_fall_limit or req > 0.0 or ref_lp <= 0.0:
        self.ref_accel_lp = _lowpass(ref_lp, target, TAU_REF, DT_LONG)

      # 6. Parallel 2-channel internal plant model (drive/coast + friction brake), D30-floor clamped.
      cmd_force = pcm_accel_cmd + self.pcm_offset
      if in_brake:
        drive_tgt = coast_accel  # powertrain locked at idle/regen while PCM ACC_BRAKING == 1
        brake_tgt = self.brake_gain * max(self.brake_rebase - cmd_force - self.brake_deadband, 0.0)
      else:
        drive_tgt = self.drive_gain * max(cmd_force, no_brake_floor)  # mirrors RH850 D30 -600 N no-brake clamp
        brake_tgt = 0.0
      self.drive_accel = _lowpass(self.drive_accel, drive_tgt, tau_drive, DT_LONG)
      # Asymmetric brake dynamics: 1st-order buildup (TAU_BRAKE) with instantaneous hydraulic/ECB release.
      self.brake_accel = min(brake_tgt, _lowpass(self.brake_accel, brake_tgt, TAU_BRAKE, DT_LONG))
      self.model_accel_hist.append(self.drive_accel - self.brake_accel - drag)

    self.pcm_hist.append((pcm_accel_cmd, self.permit_braking, CS.pcm_accel_net, CS.out.cruiseState.enabled))
    return pcm_accel_cmd, self.standstill_req or reset_offset
