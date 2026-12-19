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


# Longitudinal controller constants (2-channel IMC with 2nd-order Q-filter)
DT_LONG = DT_CTRL * 3  # 33.3 Hz ACC_CONTROL period matching Toyota RH850 loop
NOMINAL_PCM_MASS = 1900.0  # kg, fleet-median PCM mass (avoids per-car mass table)
MAX_PITCH_COMPENSATION = 1.5  # m/s^2 (~8.8 deg), bounds pitch-outlier grade spikes
ACCEL_KP = 0.2  # proportional gain on Q-filter innovation for transient damping
ACCEL_KI = 2.07  # 1/s, drive Q-filter outer bandwidth across 33 fleet plants
TAU_REF = 0.12  # s, 2-DOF reference filter tau for causal lead derivative
TAU_BRAKE = 0.10  # s, friction-brake buildup and brake-apply lead time constant
PCM_OFFSET_SLEW = 1.5 * DT_LONG  # m/s^2 per 30 ms, RH850 max internal drift rate
MAX_IMC_DIST = 2.0  # m/s^2, outer innovation clamp before Q-filtering
SECOC_NEUTRAL_ACCEL_BP = (0.0, 3.0, 8.0)  # m/s, SecOC fallback breakpoints (no NEUTRAL_FORCE on Bus 0)
SECOC_NEUTRAL_ACCEL_V = (0.78, -0.21, -0.50)  # m/s^2, SecOC creep->regen curve (161-dongle fit)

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

    # *** longitudinal: hybrid eCVT/ECB vs gas ICE/AT/VSC parameters ***
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)  # split fleet into 2 powertrain classes
    self.drive_gain = 0.94 if self.is_hybrid else 0.915  # m/s^2 per PCM force (loaded > nominal mass)
    self.brake_gain = 1.0 if self.is_hybrid else 1.05  # m/s^2 per ACCEL_NET below rebase (ECB vs VSC)
    self.brake_deadband = 0.0 if self.is_hybrid else 0.04  # m/s^2, hydraulic pad-contact deadband
    self.coast_offset = 0.02 if self.is_hybrid else 0.075  # m/s^2, driveline drag below neutral force
    self.tau_q_brake = 0.21 if self.is_hybrid else 0.285  # s, 2nd-order brake Q-filter tau (faster ECB)
    self.sensor_delay = 7 if self.is_hybrid else 9  # 30 ms ticks from ACCEL_CMD to wheel aEgo
    self.launch_q = 0.0 if self.is_hybrid else 8.0  # low-speed torque-converter spool damping

    self.pitch = 0.0  # rad, low-pass squat-compensated road pitch
    self.brake_rebase = 0.0  # m/s^2, RH850 ACCEL_NET zero-point latched on brake entry
    self.pcm_offset = 0.0  # m/s^2, RH850 internal force offset (drag/grade/integrator)
    self.drive_accel = 0.0  # m/s^2, internal model powertrain drive/coast channel
    self.brake_accel = 0.0  # m/s^2, internal model friction-brake channel
    self.imc_dist_lp = 0.0  # m/s^2, stage-1 fast-filtered plant disturbance
    self.imc_i = 0.0  # m/s^2, stage-2 slow-filtered integral disturbance
    self.pcm_acc_braking = False  # previous 100 Hz ACC_BRAKING for rising-edge latch
    self.pcm_standstill_seen = False  # latched once PCM enters standstill state 7/11
    self.target_accel_lp: float | None = None  # 100 Hz smoothed planner accel target
    self.ref_accel_lp: float | None = None  # 33 Hz reference state for causal lead derivative
    self.pcm_hist = deque([(0.0, True, 0.0, True)] * 2, maxlen=2)  # 2-tick (60 ms) PCM readback FIFO
    self.model_accel_hist: deque[float] = deque(maxlen=15)  # delayed model accel (covers max 12 ticks)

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
    if self.CP.flags & ToyotaFlags.SECOC.value:  # SecOC hybrids omit NEUTRAL_FORCE on Bus 0
      neutral_accel = float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_ACCEL_BP, SECOC_NEUTRAL_ACCEL_V))  # speed-based fallback
    else:
      neutral_accel = CS.pcm_neutral_force / NOMINAL_PCM_MASS  # convert PCM neutral force (N) to m/s^2

    if CS.pcm_acc_braking and not self.pcm_acc_braking:  # ACC_BRAKING 0->1 rising edge
      self.brake_rebase = neutral_accel - 100.0 / NOMINAL_PCM_MASS  # RH850 latches (NF - 100 N)/M on brake entry
      if neutral_accel < 0.0:  # only floor negative-NF drive state; positive creep would cancel brake_rebase
        self.drive_accel = max(self.drive_accel, self.drive_gain * self.brake_rebase)  # keep drive model continuous at handoff
    elif not (CS.out.cruiseState.enabled or CS.pcm_cruise_active):  # both flags avoid SecOC 0x177/0x176 engage skew
      self.brake_rebase = neutral_accel - 50.0 / NOMINAL_PCM_MASS - CS.pcm_accel_net  # disengaged PCM targets (NF - 50 N)/M
    self.pcm_acc_braking = CS.pcm_acc_braking  # save for next 100 Hz edge check

    self.standstill_req = not self.is_hybrid and CC.actuators.accel <= 0.0 and (self.standstill_req or CS.out.cruiseState.standstill)  # gas RES lurch latch
    self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status in (7, 11))  # 100 Hz latch catches 10-20 ms 7/11 pulses

    target = CC.actuators.accel  # raw 20 Hz planner accel request
    if CS.out.standstill and (target <= 0.0 or CC.actuators.longControlState == LongCtrlState.stopping):  # stopped & not launching
      target = 0.0  # anchor at 0 so launch derivative starts from rest, not hold decel
    if not CC.longActive:
      self.target_accel_lp = None  # reset smoother while inactive for bumpless engage
    elif self.target_accel_lp is None:
      self.target_accel_lp = target  # bumpless init on first active tick
    else:
      self.target_accel_lp = _lowpass(self.target_accel_lp, target, DT_LONG, DT_CTRL)  # 30 ms LP removes 20 Hz staircase spikes in lead
    return neutral_accel

  # *** longitudinal: 33.3 Hz ***

  def _update_longitudinal(self, CC, CS, neutral_accel: float) -> tuple[float, bool]:
    req = CC.actuators.accel  # desired vehicle accel (m/s^2)
    stopping = CC.actuators.longControlState == LongCtrlState.stopping  # planner stopping state
    v = CS.out.vEgo  # vehicle speed (m/s)
    wheels_stopped = CS.out.standstill  # wheel-speed standstill flag

    if len(CC.orientationNED) == 3:
      self.pitch = _lowpass(self.pitch, CC.orientationNED[1] - 0.005 * CS.out.aEgo, 0.35, DT_LONG)  # subtract 0.005 rad/(m/s^2) squat/dive, 0.35 s LP
    grade = float(np.clip(math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))  # road grade (m/s^2)
    drag = 0.00030 * v * v  # quadratic aero + rolling load (m/s^2)
    gvc_w = float(np.clip(2.0 - v, 0.0, 1.0))  # blend GVC (v<=1) to aEgo (v>=2) to avoid low-speed wheel-quantization spikes
    a_ego = gvc_w * CS.gvc + (1.0 - gvc_w) * CS.out.aEgo  # fused measured acceleration
    coast_accel = self.drive_gain * neutral_accel - self.coast_offset  # expected wheel accel while coasting
    tau_drive = 0.08 if self.is_hybrid else float(np.interp(v, [4.0, 8.0], [0.34, 0.18]))  # eCVT 80 ms vs gas TC lockup 340->180 ms
    excess_lag = max(tau_drive - TAU_BRAKE, 0.0)  # drive lag beyond brake lag (0 on hybrids)
    drive_lead = max(excess_lag, 0.08)  # 2-DOF drive lead (80 ms floor matches hybrid eCVT)

    sent_cmd, sent_pb, _, sent_en = self.pcm_hist[0]  # command sent 2 cycles (60 ms) ago matching ACCEL_NET readback
    last_cmd, _, prev_net, _ = self.pcm_hist[-1]  # command & ACCEL_NET from previous 30 ms tick
    pcm_hold = CS.pcm_acc_status in (7, 11)  # RH850 standstill hold (7) / 2.92 s timer (11) clamps ACCEL_NET
    net_force = CS.pcm_accel_net + self.brake_rebase  # reconstruct true PCM wheel force (m/s^2)
    no_brake_floor = neutral_accel - 600.0 / NOMINAL_PCM_MASS  # RH850 D30 PB=0 clamp at (NF - 600 N)/M
    at_floor = not sent_pb and sent_cmd + self.pcm_offset < no_brake_floor and net_force <= no_brake_floor + 0.06  # +0.06 covers 2375 kg Alphard-H
    if not (CS.out.cruiseState.enabled and sent_en) or pcm_hold:
      self.pcm_offset = drag  # seed at drag when disengaged (no highway surge) & freeze in clamped hold 7/11
    else:
      max_step = 0.0 if (at_floor or CS.pcm_accel_net - prev_net <= -0.175) else PCM_OFFSET_SLEW  # pause upward slew at D30 floor or -194/1024 ramp
      offset_gain = 1.0 if CS.pcm_acc_braking else 0.38  # 1:1 tracks fast brake-rebase steps; 0.38 filters drive-mode beat noise
      self.pcm_offset += float(np.clip((net_force - sent_cmd - self.pcm_offset) * offset_gain, -PCM_OFFSET_SLEW, max_step))  # slew-limited offset tracker

    cmd_fall_limit = last_cmd - float(np.interp(v, [5.0, 20.0], [5.2, 2.45])) * DT_LONG  # match RH850 down-slew (RATE_X/Y) so pcm_offset stays synced
    reset_offset = False  # one-shot RELEASE_STANDSTILL=0 pulse flag
    if not CC.longActive:
      if CS.out.brakePressed or not CS.out.cruiseState.enabled:
        self.permit_braking = True  # restore PB=1 on brake press or disengage for safety
      elif CS.out.gasPressed or wheels_stopped:
        self.permit_braking = not CS.out.gasPressed  # keep PB=0 across 1-tick gas-lift lag; PB=1 if stopped without gas
      self.drive_accel = max(a_ego + grade + drag, coast_accel)  # bumpless init floored at coast (friction braking isn't negative drive force)
      self.brake_accel = 0.0  # clear modeled friction brake while inactive
      self.ref_accel_lp = None  # reset lead state so engage doesn't inject a derivative spike
      self.model_accel_hist.clear()  # drop stale pre-override model history
      pcm_accel_cmd = float(np.clip(req, self.params.ACCEL_MIN, self.params.ACCEL_MAX))  # passthrough clipped req while inactive
    elif wheels_stopped and (stopping or req <= 0.0 or pcm_hold):  # standstill hold & UPLIM wait gate until PCM exits 7/11
      reset_offset = not self.pcm_standstill_seen  # pulse RS=0 once to enter state 11 and reseed frozen stop integrator
      self.permit_braking = True  # keep friction brakes armed at standstill (prevents uphill rollback)
      self.drive_accel = coast_accel  # powertrain sits at idle creep while held
      self.brake_accel = 0.0  # model inactive while stopped
      self.ref_accel_lp = 0.0  # anchor reference at 0 for clean launch derivative
      self.model_accel_hist.clear()  # refill delay line fresh after breakaway
      pcm_accel_cmd = max(self.params.ACCEL_MIN, cmd_fall_limit, min(-2.0, last_cmd - 1.8 * DT_LONG))  # >=-2.0 anti-creep, ramp to -3.5 at 1.8 m/s^3
    else:
      delay_idx = self.sensor_delay + round(3.0 * gvc_w)  # add up to 90 ms at low speed for 20 Hz CAN GVC lag
      if wheels_stopped or len(self.model_accel_hist) <= delay_idx:
        self.imc_dist_lp = 0.0  # freeze IMC during breakaway (0.5-0.9 s deadtime) & delay-line fill
        self.imc_i = 0.0  # prevents launch windup before wheels move
      else:
        err = req - a_ego  # instantaneous tracking error for headroom bounds
        err_pos = max(err, 0.0)  # positive error component
        if not self.is_hybrid and not CS.pcm_acc_braking and v > 3.0 and req > 0.4 and a_ego > 0.0:
          err_pos = min(err_pos, 0.18)  # cap upward windup during gas stepped-AT upshift torque cuts
        d_hi = min(MAX_IMC_DIST, max(0.0, self.imc_i + min(err_pos, self.params.ACCEL_MAX - last_cmd)))  # upper headroom anti-windup (allows unwind to 0)
        d_lo = max(-MAX_IMC_DIST, min(0.0, self.imc_i + max(min(err, 0.0), self.params.ACCEL_MIN - last_cmd)))  # lower headroom anti-windup
        d_raw = float(np.clip(self.model_accel_hist[-1 - delay_idx] - grade - a_ego, d_lo, d_hi))  # subtract grade outside delay (grade has zero lag)
        tau_d = self.tau_q_brake if CS.pcm_acc_braking else 0.085  # stage-1 LP (85 ms drive noise filter vs brake Q tau)
        self.imc_dist_lp = _lowpass(self.imc_dist_lp, d_raw, tau_d, DT_LONG)  # inner Q-filter state
        if not at_floor:  # freeze integrator while D30-clamped (saturation isn't plant error)
          if CS.pcm_acc_braking:
            tau_q = self.tau_q_brake  # match stage-1 for critically damped 2nd-order brake Q
          else:
            spool = self.launch_q * gvc_w if self.imc_dist_lp > self.imc_i else 0.0  # damp upward gas TC-spool windup, keep pullback fast
            tau_q = (1.0 + spool) / ACCEL_KI  # outer drive Q time constant
          self.imc_i = float(np.clip(_lowpass(self.imc_i, self.imc_dist_lp, tau_q, DT_LONG), -1.4, 1.0))  # +1.0 caps overdrive, -1.4 caps downhill lag

      target = req if self.target_accel_lp is None else self.target_accel_lp  # smoothed planner target for causal lead
      ref_lp = target if self.ref_accel_lp is None else self.ref_accel_lp  # previous reference filter state
      ref_jerk = max((target - ref_lp) / (TAU_REF + DT_LONG), -5.5)  # causal ref derivative (-5.5 floor caps e-stop lead spike)
      demand = req + grade + drag + self.imc_i  # total steady-state wheel force demand
      if stopping:
        self.permit_braking = True  # always allow friction brakes while stopping
      elif wheels_stopped:
        self.permit_braking = demand <= 0.0  # drop PB immediately on flat/uphill launch, hold on downhill creep
      else:
        brake_lead = excess_lag * min(ref_jerk, 0.0) if ref_lp <= 0.0 else 0.0  # pre-arm PB on gas decels once ref_lp <= 0
        if self.permit_braking:
          below_neutral = demand + brake_lead < self.drive_gain * neutral_accel + 0.02  # +0.02 hysteresis clears brake-exit deadband
          floor_ref = min(no_brake_floor, self.brake_rebase) if CS.pcm_acc_braking else no_brake_floor  # cap at rebase to avoid uphill PB deadlock
          below_floor = req <= 0.0 and last_cmd + self.pcm_offset < floor_ref  # bridges 2-tick at_floor dropout (stops 16.7 Hz PB chatter)
          self.permit_braking = (at_floor or below_floor or below_neutral) and demand <= 0.55  # demand > 0.55 forces clean uphill accel exit
        else:
          below_neutral = demand + brake_lead < coast_accel - 2.0 * self.brake_deadband  # 2x deadband hysteresis prevents noise false-arms
          self.permit_braking = (at_floor and (req <= 0.0 or below_neutral) and demand <= 0.55) or (below_neutral and req <= 0.0)  # ignore stale resume floor
      in_brake = CS.pcm_acc_braking and self.permit_braking  # RH850 exits brake mode immediately on PB=0
      desired = demand + ACCEL_KP * (self.imc_dist_lp - self.imc_i)  # add filtered proportional damping kick
      if in_brake:
        brake_des = max(self.drive_accel - (desired + TAU_BRAKE * min(ref_jerk, 0.0)), 0.0)  # friction-brake demand (>=0: brakes cannot push forward)
        pad_slack = min(max(brake_des - self.brake_deadband, 0.0), self.brake_deadband)  # ramp pad-contact pre-fill above 1x deadband
        raw_cmd = self.brake_rebase - brake_des / self.brake_gain - pad_slack - self.pcm_offset  # brake inverse cancels stale rebase & offset
      else:
        raw_cmd = (desired + drive_lead * ref_jerk) / self.drive_gain - self.pcm_offset  # 2-DOF drive inverse with lead feedforward
      if stopping:
        raw_cmd = min(raw_cmd, last_cmd)  # never release brake upward while stopping (prevents downhill creep-release)
      pcm_accel_cmd = float(np.clip(max(raw_cmd, cmd_fall_limit), self.params.ACCEL_MIN, self.params.ACCEL_MAX))  # apply fall-slew and hard bounds
      if max(raw_cmd, self.params.ACCEL_MIN) >= cmd_fall_limit or req > 0.0 or ref_lp <= 0.0:  # freeze ref_lp while fall-clamped into brake (unless -3.5 sat)
        self.ref_accel_lp = _lowpass(ref_lp, target, TAU_REF, DT_LONG)  # advance reference trajectory state

      cmd_force = pcm_accel_cmd + self.pcm_offset  # predicted RH850 total wheel-force command
      if in_brake:
        drive_tgt = coast_accel  # powertrain held at idle/regen during ACC_BRAKING
        brake_tgt = self.brake_gain * max(self.brake_rebase - cmd_force - self.brake_deadband, 0.0)  # friction brake beyond rebase + deadband
      else:
        drive_tgt = self.drive_gain * max(cmd_force, no_brake_floor)  # mirror RH850 D30 -600 N no-brake floor clamp
        brake_tgt = 0.0  # no friction braking when PB=0 or out of brake mode
      self.drive_accel = _lowpass(self.drive_accel, drive_tgt, tau_drive, DT_LONG)  # 1st-order powertrain lag
      self.brake_accel = min(brake_tgt, _lowpass(self.brake_accel, brake_tgt, TAU_BRAKE, DT_LONG))  # 100 ms brake buildup, instant release
      self.model_accel_hist.append(self.drive_accel - self.brake_accel - drag)  # store net predicted flat-road accel for delay buffer

    self.pcm_hist.append((pcm_accel_cmd, self.permit_braking, CS.pcm_accel_net, CS.out.cruiseState.enabled))  # record sent cmd for 2-tick readback
    return pcm_accel_cmd, self.standstill_req or reset_offset
