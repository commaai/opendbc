import math
from collections import deque
import numpy as np
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, rate_limit, structs
from opendbc.car.common.filter_simple import FirstOrderFilter, HighPassFilter
from opendbc.car.common.pid import PIDController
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
# Legacy PID limits (TSS-P & SecOC)
ACCEL_WINDUP_LIMIT = 4.0 * DT_CTRL * 3  # m/s^2 / frame
ACCEL_WINDDOWN_LIMIT = -4.0 * DT_CTRL * 3  # m/s^2 / frame
ACCEL_PID_UNWIND = 0.03 * DT_CTRL * 3  # m/s^2 / frame

MAX_PITCH_COMPENSATION = 1.5  # m/s^2
STANDSTILL_ACCEL = -2.0  # m/s^2, held while stopped: we keep the PCM out of its own standstill, so our command holds the car

# Non-SecOC TSS2 PCM model (gas + hybrid + Mirai): every 31.7 ms the PCM turns our command into
#   force / PCM_MASS = command (falling at most PCM_CMD_FALL_RATE) + its own additions (integrator, slope, road load, creep)
#   ACCEL_NET = force / PCM_MASS - rebase, the rebase being NEUTRAL_FORCE - 100 N latched when brake mode starts.
# Downstream of the PCM are two actuators:
# - Drive mode (ACC_BRAKING == 0): engine/CVT (gas) or MG2/eCVT (hybrid) tracks force / PCM_MASS.
# - Brake mode (ACC_BRAKING == 1): VSC/ECB brakes track ACCEL_NET (= force / PCM_MASS - rebase) against live neutral
#   powertrain acceleration a_neut = g_d * (NEUTRAL_FORCE / PCM_MASS - 100 / PCM_MASS), matching drive mode continuously
#   at brake-mode entry and automatically compensating for low-speed creep drift (and hybrid regen).
# Two powertrain classes (Gas vs Hybrid) differ by 5 __init__ scalars with zero runtime branches and zero speed-scheduled
# tau tables: on hybrids, tau_drive == lead_tau_brake == LEAD_TAU_REF automatically disables unnecessary lead feedforward.
PCM_MASS_BY_CAR: dict[CAR, tuple[float, float]] = {  # (gas_kg, hybrid_kg) measured from fleet d(ACCEL_NET)/d(NEUTRAL_FORCE)
  CAR.TOYOTA_COROLLA_TSS2: (1534., 1554.),
  CAR.TOYOTA_CHR_TSS2: (1582., 1666.),
  CAR.TOYOTA_PRIUS_TSS2: (1699., 1699.),
  CAR.TOYOTA_RAV4_TSS2: (1731., 1871.),
  CAR.TOYOTA_RAV4_TSS2_2022: (1621., 1871.),
  CAR.TOYOTA_RAV4_TSS2_2023: (1690., 1871.),
  CAR.TOYOTA_CAMRY_TSS2: (1717., 1784.),
  CAR.LEXUS_NX_TSS2: (1816., 2000.),
  CAR.TOYOTA_MIRAI: (1829., 1829.),
  CAR.TOYOTA_AVALON_TSS2: (1808., 1834.),
  CAR.LEXUS_ES_TSS2: (1861., 1861.),
  CAR.LEXUS_RC_TSS2: (1861., 1861.),
  CAR.LEXUS_IS_TSS2: (1923., 1900.),
  CAR.TOYOTA_HIGHLANDER_TSS2: (2117., 2222.),
  CAR.LEXUS_LC_TSS2: (2123., 2123.),
  CAR.LEXUS_RX_TSS2: (2207., 2295.),
  CAR.TOYOTA_ALPHARD_TSS2: (2231., 2375.),
}
PCM_CMD_FALL_RATE_BP = [5., 20.]  # m/s
PCM_CMD_FALL_RATE_V = [5.2, 2.6]  # m/s^3
PCM_ADDITION_RATE = 1.5  # m/s^2 per s, the fastest the PCM's additions move; faster readback changes are its other paths
PCM_NO_BRAKE_FLOOR = 600.  # N below NEUTRAL_FORCE: the lowest force the PCM asks for while braking is not permitted
# Physical road load (aero drag) & body pitch squat/dive compensation (IMC absorbs small rolling/grade residuals)
DRAG_C2 = 0.00025  # 1/m
DRIVE_GAIN_BP = [0.3, 2.5]  # m/s
TAU_DRIVE_BP = [4., 8.]  # m/s: gas ICE/CVT lags more before torque-converter lockup
IMC_TAU_BRAKE_BP = [4., 12.]  # m/s: gas VSC brakes lag more at low speed (precharge/creep slack) than on highway
BODY_PITCH = 0.005  # rad per m/s^2: the body squats/dives with acceleration, so pitch reads that much off the road grade
# Causal reference lead compensation (active on gas where tau > LEAD_TAU_REF; zeroed on hybrids where tau == LEAD_TAU_REF)
LEAD_GAIN = 0.85
LEAD_TAU_REF = 0.10  # s, reference low-pass time constant for causal derivative
LEAD_JERK_UP = 2.0  # m/s^3, cap upward derivative on instant steps without clipping normal road ramps
LEAD_MAX = 1.0  # m/s^2, clamp on feedforward lead boost
# Smith-predictor Internal Model Control (IMC) PI on (expected acceleration - measured acceleration)
ACCEL_KP = 0.16
ACCEL_KP_LP_TAU = 0.10  # s, low-pass on P-term error to reject aEgo sensor noise
ACCEL_KI = 1.30  # 1/s (Smith-predictor IMC removes actuator dead-time from the integrator loop)
ACCEL_KI_LIMIT = 1.0  # m/s^2
# PERMIT_BRAKING hysteresis on smooth feedforward + integral force vs live NEUTRAL_FORCE
PB_ON = -0.08  # m/s^2, just below the PCM's -100 N brake-entry line to avoid spurious arming in coast
PB_OFF = 0.20  # m/s^2, above which friction braking permission is withdrawn

# LKA limits
# EPS faults if you apply torque while the steering rate is above 100 deg/s for too long
MAX_STEER_RATE = 100  # deg/s
MAX_STEER_RATE_FRAMES = 17  # tx control frames needed before torque can be cut

# EPS allows user torque above threshold for 50 frames before permanently faulting
MAX_USER_TORQUE = 500


def get_long_tune(CP, params):
  if CP.flags & ToyotaFlags.TSS2:
    kiBP = [2., 5.]
    kiV = [0.5, 0.25]
  else:
    kiBP = [0., 5., 35.]
    kiV = [3.6, 2.4, 1.5]

  return PIDController(0.0, (kiBP, kiV), k_f=1.0,
                       pos_limit=params.ACCEL_MAX, neg_limit=params.ACCEL_MIN,
                       rate=1 / (DT_CTRL * 3))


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
    self.long_pid = get_long_tune(self.CP, self.params)
    self.aego = FirstOrderFilter(0.0, 0.25, DT_CTRL * 3)
    self.pitch = FirstOrderFilter(0.0, 0.5, DT_CTRL)
    self.pitch_hp = HighPassFilter(0.0, 0.25, 1.5, DT_CTRL)
    self.accel = 0
    self.prev_accel = 0
    self.accel_hist = [0.0, 0.0]       # ACCEL_CMDs sent two and one control cycles ago
    self.pb_hist = [True, True]        # PERMIT_BRAKING sent two and one control cycles ago
    self.pcm_standstill_seen = False   # the PCM has reported its standstill since the car stopped

    is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value) or CP.carFingerprint == CAR.TOYOTA_MIRAI
    self.pcm_model = bool(CP.flags & ToyotaFlags.TSS2) and not (CP.flags & ToyotaFlags.SECOC.value)
    if self.pcm_model:
      self.pcm_mass = PCM_MASS_BY_CAR[CP.carFingerprint][1 if is_hybrid else 0]
      self.pcm_brake_entry = 100. / self.pcm_mass
    else:
      self.pcm_mass = 0.0
      self.pcm_brake_entry = 0.0
    # 5 powertrain-class parameters (Gas vs Hybrid); zero runtime branches
    self.tau_drive_v = [0.10, 0.10] if is_hybrid else [0.36, 0.18]
    self.lead_tau_brake = 0.10 if is_hybrid else 0.38
    self.imc_tau_brake_v = [0.35, 0.35] if is_hybrid else [0.95, 0.45]
    self.drive_gain_v = [1.00, 1.00] if is_hybrid else [0.85, 1.00]
    imc_delay = 0.24 if is_hybrid else 0.30
    self.pcm_acc_braking = False
    self.rebase = 0.0          # m/s^2, NEUTRAL_FORCE - 100 N at the last brake mode start, over the PCM's mass
    self.pcm_addition = 0.0    # m/s^2, what the PCM adds to our command, read back from ACCEL_NET
    self.pcm_acc_status = 0
    self.pcm_addition_jump = False  # the PCM left its standstill (11 -> 8): its integrator jumps to a floor
    self.pcm_engage_settle = 0      # 33 Hz cycles after cruise engage before first engaged ACCEL_NET readback arrives
    self.accel_i = 0.0         # m/s^2, IMC integrator
    self.imc_err_lp = 0.0      # m/s^2, low-passed IMC error for proportional feedback
    self.a_exp = 0.0           # m/s^2, expected acceleration from the reference plant model
    self.accel_ref_lp = 0.0    # m/s^2, low-passed requested acceleration for causal lead feedforward
    self.accel_ref_init = False
    self.ach_accel_hist: deque[float | None] = deque(maxlen=max(round(imc_delay / (DT_CTRL * 3)), 1))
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
      if self.pcm_model:
        self.pitch.update(CC.orientationNED[1] - BODY_PITCH * CS.out.aEgo)
      else:
        self.pitch.update(CC.orientationNED[1])
        self.pitch_hp.update(CC.orientationNED[1])

    if self.pcm_model:
      if CS.pcm_acc_braking and not self.pcm_acc_braking:
        self.rebase = (CS.pcm_neutral_force - 100.) / self.pcm_mass  # the PCM latches this when brake mode starts
      elif not CS.out.cruiseState.enabled:  # disengaged, the PCM asks for NEUTRAL_FORCE - 50 N: read its rebase back
        self.rebase = (CS.pcm_neutral_force - 50.) / self.pcm_mass - CS.pcm_accel_net
      self.pcm_acc_braking = CS.pcm_acc_braking
      self.pcm_addition_jump |= self.pcm_acc_status == 11 and CS.pcm_acc_status == 8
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
      if self.pcm_model:
        self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status == 11)
        reset_offset = CC.longActive and CS.out.standstill and not self.pcm_standstill_seen and actuators.accel <= 0.0
      else:
        reset_offset = False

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

        if self.pcm_model:
          dt_c = DT_CTRL * 3
          v = CS.out.vEgo
          neutral_accel = CS.pcm_neutral_force / self.pcm_mass
          grade = float(np.clip(math.sin(self.pitch.x) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
          drag = DRAG_C2 * v * v
          addition = CS.pcm_accel_net + self.rebase - self.accel_hist[0]
          # with braking not permitted and less force asked for than the PCM's floor, the readback is that floor, not an addition
          floor = (CS.pcm_neutral_force - PCM_NO_BRAKE_FLOOR) / self.pcm_mass
          at_floor = not self.pb_hist[0] and self.accel_hist[0] + self.pcm_addition < floor
          # on 11 -> 8 exit, snap upward immediately when the PCM clears its frozen negative hold integrator;
          # never snap downward so post-11->8 UPLIM clamping during a direct launch cannot poison pcm_addition.
          # while disengaged, ACCEL_NET ignores ACCEL_CMD (tracks NEUTRAL_FORCE - 50 N), so seed pcm_addition from drag
          # and snap once the 2-cycle readback pipeline reflects our first engaged command.
          if not CS.out.cruiseState.enabled:
            self.pcm_addition = drag
            self.pcm_engage_settle = 3
          elif self.pcm_engage_settle > 0:
            self.pcm_engage_settle -= 1
            if self.pcm_engage_settle == 0:
              self.pcm_addition = addition
          elif CC.longActive and not (self.pcm_addition_jump and addition > self.pcm_addition):
            if not at_floor or addition < self.pcm_addition:
              step = PCM_ADDITION_RATE * dt_c
              self.pcm_addition += float(np.clip(addition - self.pcm_addition, -step, step))
          else:
            self.pcm_addition = addition
          self.pcm_addition_jump = False

          # Smith-predictor Internal Model Control (IMC) PI:
          # Gravity (grade) acts instantaneously outside actuator delay+lag, and subtracting current accel_i after
          # delay+lag removes actuator dead-time from the integrator closed-loop characteristic equation.
          # GVC does not overshoot ego acceleration when starting from stop, but still has a similar delay
          a_ego_blended = float(np.interp(v, [1.0, 2.0], [CS.gvc, CS.out.aEgo]))
          delayed_ach = self.ach_accel_hist[0] if len(self.ach_accel_hist) == self.ach_accel_hist.maxlen else None
          if not CC.longActive or delayed_ach is None:
            self.a_exp = a_ego_blended + grade
            self.accel_i = 0.0
            self.imc_err_lp = 0.0
            fb = 0.0
          elif standstill and not launching:
            self.a_exp = grade
            self.accel_i = 0.0
            self.imc_err_lp = 0.0
            fb = 0.0
          else:
            if CS.pcm_acc_braking:
              tau_m = float(np.interp(v, IMC_TAU_BRAKE_BP, self.imc_tau_brake_v)) if delayed_ach < self.a_exp else 0.0
            else:
              tau_m = float(np.interp(v, TAU_DRIVE_BP, self.tau_drive_v))
            self.a_exp += (delayed_ach - self.a_exp) * (dt_c / (tau_m + dt_c))
            raw_err = accel - a_ego_blended
            imc_err = (self.a_exp - grade - self.accel_i) - a_ego_blended
            # Never fight a faster-than-modeled response or exceed the actual target error
            if imc_err * raw_err <= 0.0:
              imc_err = 0.0
            elif abs(imc_err) > abs(raw_err):
              imc_err = raw_err
            sat_hi = self.accel >= self.params.ACCEL_MAX - 0.01 and imc_err > 0.0 and self.accel_i >= 0.0
            sat_lo = self.accel <= self.params.ACCEL_MIN + 0.01 and imc_err < 0.0 and self.accel_i <= 0.0
            if standstill:
              self.accel_i = 0.0
              self.imc_err_lp = 0.0
              fb = 0.0
            else:
              if not at_floor and not sat_hi and not sat_lo:
                self.accel_i = float(np.clip(self.accel_i + ACCEL_KI * imc_err * dt_c, -ACCEL_KI_LIMIT, ACCEL_KI_LIMIT))
              self.imc_err_lp += (imc_err - self.imc_err_lp) * (dt_c / (ACCEL_KP_LP_TAU + dt_c))
              fb = ACCEL_KP * self.imc_err_lp + self.accel_i

          # Causal reference lead derivative on smooth requested acceleration
          if not CC.longActive:
            ref_lp_cur = accel
            ref_lp_next = accel
            self.accel_ref_init = False
            da_ref = 0.0
          elif standstill and not launching:
            ref_lp_cur = 0.0
            ref_lp_next = 0.0
            self.accel_ref_init = True
            da_ref = 0.0
          else:
            ref_lp_cur = self.accel_ref_lp if self.accel_ref_init else accel
            self.accel_ref_init = True
            ref_lp_next = ref_lp_cur + (accel - ref_lp_cur) * (dt_c / (LEAD_TAU_REF + dt_c))
            da_ref = min((accel - ref_lp_next) / LEAD_TAU_REF, LEAD_JERK_UP)

          gd = float(np.interp(v, DRIVE_GAIN_BP, self.drive_gain_v))
          # Live neutral acceleration at the PCM's brake-entry line (F = N - 100/PCM_MASS): continuous across mode entry
          a_neut = gd * (neutral_accel - self.pcm_brake_entry)

          # Decide PERMIT_BRAKING from smooth feedforward + integral force (never noisy P-term or lead impulses)
          if launching:
            self.permit_braking = False  # with it, a stopped car stays in brake mode
          elif stopping or not CC.longActive or standstill:
            self.permit_braking = True
          else:
            f_smooth = (accel + grade + drag + self.accel_i) / gd
            below_neutral = f_smooth - neutral_accel
            if below_neutral < PB_ON or (at_floor and below_neutral < PB_OFF):
              self.permit_braking = True
            elif below_neutral > PB_OFF:
              self.permit_braking = False

          in_brake = CC.longActive and CS.pcm_acc_braking and self.permit_braking
          if CC.longActive:
            if standstill and not launching:
              pcm_accel_cmd = min(accel, STANDSTILL_ACCEL)
            else:
              if in_brake:
                tau_lead = self.lead_tau_brake if da_ref < 0.0 else 0.0
              else:
                tau_lead = float(np.interp(v, TAU_DRIVE_BP, self.tau_drive_v))
              a_lead = float(np.clip(LEAD_GAIN * max(tau_lead - LEAD_TAU_REF, 0.0) * da_ref, -LEAD_MAX, LEAD_MAX))
              a_req = accel + a_lead + grade + drag + fb
              if in_brake:
                # In brake mode VSC/ECB tracks ACCEL_NET (= F - rebase) against live neutral creep/regen
                f_des = self.rebase + (a_req - a_neut)
              else:
                f_des = a_req / gd
              pcm_accel_cmd = f_des - self.pcm_addition
            # no faster than the PCM lets its command fall, so it uses what we send
            fall_floor = self.accel - float(np.interp(v, PCM_CMD_FALL_RATE_BP, PCM_CMD_FALL_RATE_V)) * dt_c
            hit_fall = pcm_accel_cmd < fall_floor
            pcm_accel_cmd = max(pcm_accel_cmd, fall_floor)
            # Hold lead filter while the PCM down-rate limit blocks a falling request so braking pre-charge isn't lost
            self.accel_ref_lp = ref_lp_cur if (hit_fall and accel < ref_lp_cur and not (standstill and not launching)) else ref_lp_next
          else:
            pcm_accel_cmd = accel
            self.accel_ref_lp = ref_lp_next
        else:
          # Legacy longitudinal controller (TSS-P & SecOC)
          pcm_accel_cmd = actuators.accel
          if CC.longActive:
            pcm_accel_cmd = rate_limit(pcm_accel_cmd, self.prev_accel, ACCEL_WINDDOWN_LIMIT, ACCEL_WINDUP_LIMIT)
          self.prev_accel = pcm_accel_cmd

          # calculate amount of acceleration PCM should apply to reach target, given pitch.
          # clipped to only include downhill angles, avoids erroneously unsetting PERMIT_BRAKING when stopping on uphills
          accel_due_to_pitch = math.sin(min(self.pitch.x, 0.0)) * ACCELERATION_DUE_TO_GRAVITY
          # TODO: on uphills this sometimes sets PERMIT_BRAKING low not considering the creep force
          net_acceleration_request = pcm_accel_cmd + accel_due_to_pitch

          # GVC does not overshoot ego acceleration when starting from stop, but still has a similar delay
          if not self.CP.flags & ToyotaFlags.SECOC.value:
            a_ego_blended = float(np.interp(CS.out.vEgo, [1.0, 2.0], [CS.gvc, CS.out.aEgo]))
          else:
            a_ego_blended = CS.out.aEgo

          # wind down integral when approaching target for step changes and smooth ramps to reduce overshoot
          prev_aego = self.aego.x
          self.aego.update(a_ego_blended)
          j_ego = (self.aego.x - prev_aego) / (DT_CTRL * 3)

          future_t = float(np.interp(CS.out.vEgo, [2., 5.], [0.25, 0.5]))
          a_ego_future = a_ego_blended + j_ego * future_t

          if CC.longActive:
            # constantly slowly unwind integral to recover from large temporary errors
            self.long_pid.i -= ACCEL_PID_UNWIND * float(np.sign(self.long_pid.i))

            error_future = pcm_accel_cmd - a_ego_future

            if not stopping:
              # Toyota's PCM slowly responds to changes in pitch. On change, we amplify our
              # acceleration request to compensate for the undershoot and following overshoot
              pitch_compensation = float(np.clip(math.sin(self.pitch_hp.x) * ACCELERATION_DUE_TO_GRAVITY,
                                                 -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
              pcm_accel_cmd += pitch_compensation

            pcm_accel_cmd = self.long_pid.update(error_future,
                                                 speed=CS.out.vEgo,
                                                 feedforward=pcm_accel_cmd,
                                                 freeze_integrator=actuators.longControlState != LongCtrlState.pid)
          else:
            self.long_pid.reset()

          # Along with rate limiting positive jerk above, this greatly improves gas response time
          # Consider the net acceleration request that the PCM should be applying (pitch included)
          net_acceleration_request_min = min(actuators.accel + accel_due_to_pitch, net_acceleration_request)
          if net_acceleration_request_min < 0.2 or stopping or not CC.longActive:
            self.permit_braking = True
          elif net_acceleration_request_min > 0.3:
            self.permit_braking = False
        pcm_accel_cmd = float(np.clip(pcm_accel_cmd, self.params.ACCEL_MIN, self.params.ACCEL_MAX))

        if self.pcm_model:
          if not CC.longActive:
            self.ach_accel_hist.append(None)
          elif standstill and not launching:
            self.ach_accel_hist.append(grade)
          else:
            f_ach = pcm_accel_cmd + self.pcm_addition
            if in_brake:
              a_ach = min(f_ach - self.rebase, 0.0) + a_neut - drag
            else:
              a_ach = gd * f_ach - drag
            self.ach_accel_hist.append(a_ach)
          self.accel_hist = [self.accel_hist[1], pcm_accel_cmd]
          self.pb_hist = [self.pb_hist[1], self.permit_braking]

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
