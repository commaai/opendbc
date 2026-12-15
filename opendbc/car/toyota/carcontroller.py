import math
from collections import deque
import numpy as np
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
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

# Toyota TSS2 longitudinal PCM model (gas, hybrid, Mirai, and SecOC):
# Every 31.7 ms the PCM converts our ACCEL_CMD into a wheel-force request and reports back ACCEL_NET two 33 Hz cycles later:
#   force / PCM_MASS = ACCEL_CMD (down-slew limited to PCM_CMD_FALL_RATE) + pcm_offset (integrator, slope, road load, creep)
#   ACCEL_NET = force / PCM_MASS - brake_rebase, where brake_rebase = (NEUTRAL_FORCE - 100 N) / PCM_MASS latched on brake entry
# Downstream of the PCM are two actuators sharing one affine law: a + grade + drag = a0 + gain * (force / PCM_MASS - f0)
# - Drive mode (ACC_BRAKING == 0): (a0, gain, f0) = (0, drive_gain, 0) — engine/CVT (gas) or MG2/eCVT (hybrid).
# - Brake mode (ACC_BRAKING == 1): (a0, gain, f0) = (brake_entry_accel, 1, brake_rebase) — VSC/ECB friction brakes are armed
#   only when PERMIT_BRAKING == 1 and ACCEL_NET < 0, adding negative ACCEL_NET to live brake_entry_accel = drive_gain * (NF - 100 N) / M.
# With PERMIT_BRAKING == 1, a stopped car stays in brake mode until ACCEL_NET >> 0, so launches drop PERMIT_BRAKING. At each stop
# we briefly pulse RELEASE_STANDSTILL = 0 until CRUISE_STATE enters 7/11 so the PCM reseeds its frozen stop integrator on exit.
DT_LONG = DT_CTRL * 3  # 33.3 Hz ACC_CONTROL update period
PCM_STANDSTILL_STATES = (7, 11)  # CRUISE_STATE 11: standstill timer, 7: standstill hold
MAX_PITCH_COMPENSATION = 1.5  # m/s^2
STANDSTILL_ACCEL = -2.0  # m/s^2, brake-hold command while stopped once the PCM is out of its own standstill

# PCM internal vehicle mass (kg) used to convert Newton force signals (NEUTRAL_FORCE, -100 N, -50 N, -600 N) to m/s^2.
# (gas_kg, hybrid_kg), measured from fleet d(ACCEL_NET)/d(NEUTRAL_FORCE).
PCM_MASS_BY_CAR: dict[CAR, tuple[float, float]] = {
  CAR.TOYOTA_YARIS: (1195., 1195.),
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
  CAR.TOYOTA_RAV4_PRIME: (2133., 2133.),
  CAR.LEXUS_RX_TSS2: (2207., 2295.),
  CAR.TOYOTA_ALPHARD_TSS2: (2231., 2375.),
  CAR.TOYOTA_SIENNA_4TH_GEN: (2327., 2327.),
}
# SecOC platforms do not broadcast NEUTRAL_FORCE; piecewise-linear lookup from fleet engaged drive force (N) vs speed (m/s)
SECOC_NEUTRAL_FORCE_BP = [0., 2., 4., 8., 16., 32.]  # m/s
SECOC_NEUTRAL_FORCE_V: dict[CAR, list[float]] = {
  CAR.TOYOTA_RAV4_PRIME: [1729., 189., -1005., -1151., -1226., -990.],
  CAR.TOYOTA_SIENNA_4TH_GEN: [1749., 348., -456., -959., -1186., -1066.],
  CAR.TOYOTA_YARIS: [889., 31., -715., -1018., -851., -613.],
}
# Max downward slew rate the PCM accepts on ACCEL_CMD; commanding faster desyncs cmd_hist from ACCEL_NET
PCM_CMD_FALL_RATE_BP = [5., 20.]  # m/s
PCM_CMD_FALL_RATE_V = [5.2, 2.6]  # m/s^3
PCM_NET_FALL_THRESH = -0.175  # m/s^2 per PCM cycle, detects firmware's -194/1024 (-0.1895) ACCEL_NET output down-slew clamp
PCM_OFFSET_RATE = 1.5  # m/s^3, max slew rate of PCM internal offset; faster readback jumps come from unmodeled paths
PCM_OFFSET_LP_TAU = 0.04  # s, drive-mode low-pass on offset error: damps 31.7 ms PCM vs 30 ms TX phase-beat chatter
PCM_NO_BRAKE_FLOOR = 600.  # N below NEUTRAL_FORCE: lowest force the PCM allows while PERMIT_BRAKING == 0
# Physical road load (a_drag = DRAG_C2 * v^2, incl. highway rolling resistance) & body pitch squat/dive compensation
DRAG_C2 = 0.00030  # 1/m
DRIVE_GAIN_BP = [0.3, 2.5]  # m/s: gas TC/CVT gain drops at walking pace; high-speed 0.93 reflects loaded mass > PCM_MASS
TAU_DRIVE_BP = [4., 8.]  # m/s: gas ICE/CVT lags more before torque-converter lockup
IMC_TAU_BRAKE_BP = [4., 12.]  # m/s: gas VSC brakes lag more at low speed (cold precharge slack) than on highway
IMC_BRAKE_WARM_BP = [0.8, 1.4]  # s in brake mode: once VSC precharge completes, low-speed lag decays to warm hydraulic lag
BODY_PITCH = 0.005  # rad/(m/s^2), body squat/dive per unit accel; subtracted from pitch to isolate road grade
# Causal lag-compensation feedforward (active wherever tau > LAG_COMP_TAU_REF; hybrids disable drive lag-comp)
LAG_COMP_GAIN = 0.85
LAG_COMP_TAU_REF = 0.10  # s, low-pass reference time constant for causal derivative
LAG_COMP_JERK_MAX = 2.0  # m/s^3, cap derivative on instant steps without clipping normal road ramps
LAG_COMP_MAX = 1.0  # m/s^2, clamp on feedforward lag-compensation boost
# Smith-predictor Internal Model Control (IMC) PI on (expected acceleration - measured acceleration)
ACCEL_KP = 0.24
ACCEL_KP_LP_TAU = 0.20  # s, noise-matched low-pass on P-term error to reject >1 Hz aEgo sensor noise
ACCEL_KI = 1.45  # 1/s (Smith-predictor IMC removes actuator dead-time from the integrator loop)
ACCEL_KI_LIMIT = 1.0  # m/s^2
# PERMIT_BRAKING hysteresis on (smooth_cmd_force - neutral_accel), relative to live NEUTRAL_FORCE
PB_ON = -0.08  # m/s^2, slightly below the PCM's -100 N brake-entry line to avoid spurious arming in coast
PB_OFF = 0.20  # m/s^2, above neutral force where friction braking permission is withdrawn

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

    # *** longitudinal: platform calibration & powertrain-class tuning ***
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)
    self.pcm_mass = PCM_MASS_BY_CAR[CP.carFingerprint][1 if self.is_hybrid else 0] if CP.openpilotLongitudinalControl else 0.0
    self.secoc_nf_v = SECOC_NEUTRAL_FORCE_V[CP.carFingerprint] if (CP.openpilotLongitudinalControl and CP.flags & ToyotaFlags.SECOC.value) else None
    # Gas vs Hybrid/Mirai; hybrids disable drive lag-comp (tau_drive == LAG_COMP_TAU_REF) and use mild brake lag-comp
    self.tau_drive_v = [0.10, 0.10] if self.is_hybrid else [0.32, 0.18]
    self.brake_lag_tau = 0.15 if self.is_hybrid else 0.38
    self.imc_tau_brake_v = [0.12, 0.12] if self.is_hybrid else [0.95, 0.42]
    self.drive_gain_v = [1.00, 0.93] if self.is_hybrid else [0.85, 0.93]
    imc_delay = 0.18 if self.is_hybrid else 0.30

    # *** longitudinal: 100 Hz state (edges between 33 Hz ticks must not be missed) ***
    self.pitch = FirstOrderFilter(0.0, 0.35, DT_CTRL)
    self.pcm_acc_braking = False        # previous ACC_BRAKING, for detecting brake-mode entry
    self.brake_rebase = 0.0             # m/s^2, (NEUTRAL_FORCE - 100 N) / PCM_MASS latched on brake entry, read back disengaged
    self.pcm_standstill_seen = False    # PCM has reported standstill (7/11) since the car stopped

    # *** longitudinal: 33 Hz controller state ***
    self.last_accel_cmd = 0.0           # ACCEL_CMD sent last 33 Hz cycle
    self.cmd_hist = deque([(0.0, True)] * 2, maxlen=2)  # (ACCEL_CMD, PERMIT_BRAKING) sent two and one cycles ago
    # PCM internal offset observer
    self.pcm_offset = 0.0               # m/s^2, PCM internal offset added to ACCEL_CMD, estimated from ACCEL_NET readback
    # 33 Hz cycles remaining before snapping pcm_offset directly to readback instead of slewing at PCM_OFFSET_RATE:
    # 3 when disengaged (wait 2 cycles for our engaged ACCEL_CMD to round-trip into ACCEL_NET), 1 on PCM standstill (7/11)
    # so we resync on the first active unclamped cycle after the PCM reseeds its frozen stop integrator, 0 in normal tracking.
    self.offset_sync_countdown = 0
    self.prev_pcm_accel_net = 0.0
    self.prev_accel_net_slewing = False  # previous 33 Hz cycle stepped at firmware's -0.1895 m/s^2 ACCEL_NET down-slew clamp
    # Smith-predictor IMC feedback
    self.model_accel = 0.0              # m/s^2, expected gravity-free acceleration from the reference plant model
    self.imc_i = 0.0                    # m/s^2, IMC integrator
    self.imc_err_lp = 0.0               # m/s^2, low-passed IMC error for proportional feedback
    self.brake_time = 0.0               # s, continuous time in brake mode for decaying cold VSC precharge lag
    self.model_accel_hist: deque[float] = deque(maxlen=max(round(imc_delay / DT_LONG), 1))  # predicted-accel dead-time buffer
    # Causal lag-compensation feedforward
    self.ref_accel_lp: float | None = None  # m/s^2, low-passed target accel for lag-comp derivative (None = reseed on next active tick)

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
      self._observe_pcm(CC, CS)

      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        pcm_accel_cmd, standstill_req = self._update_longitudinal(CC, CS)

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
    new_actuators.accel = self.last_accel_cmd

    self.frame += 1
    return new_actuators, can_sends

  # *** longitudinal: 100 Hz ***

  def _neutral_accel(self, CS) -> float:
    neutral_force = float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_FORCE_BP, self.secoc_nf_v)) if self.secoc_nf_v is not None else CS.pcm_neutral_force
    return neutral_force / self.pcm_mass

  def _observe_pcm(self, CC, CS) -> None:
    """100 Hz pitch filter, brake-rebase latch, and PCM standstill latches (edges between 33 Hz ticks must not be missed)."""
    if len(CC.orientationNED) == 3:
      self.pitch.update(CC.orientationNED[1] - BODY_PITCH * CS.out.aEgo)

    if CS.pcm_acc_braking and not self.pcm_acc_braking:
      # Firmware latches brake_rebase = (NEUTRAL_FORCE - 100 N) / M on brake-mode entry and keeps it until the next entry
      self.brake_rebase = self._neutral_accel(CS) - 100. / self.pcm_mass
    elif not (CS.out.cruiseState.enabled or CS.pcm_cruise_active):
      # Disengaged, the PCM targets NEUTRAL_FORCE - 50 N, so ACCEL_NET = (NF - 50 N) / M - brake_rebase lets us read it back.
      # Check pcm_cruise_active from ACCEL_NET's own frame so SecOC 0x177 leading 0x176 by 10-30 ms cannot corrupt brake_rebase.
      self.brake_rebase = self._neutral_accel(CS) - 50. / self.pcm_mass - CS.pcm_accel_net
    self.pcm_acc_braking = CS.pcm_acc_braking

    if CS.pcm_acc_status in PCM_STANDSTILL_STATES:
      # PCM entered standstill (7/11): its stop integrator will reseed on exit, so resync pcm_offset on the next active cycle
      self.offset_sync_countdown = max(self.offset_sync_countdown, 1)

    # if user engages at a stop with foot on brake, PCM starts in a special cruise standstill mode. on resume press,
    # brakes can take a while to ramp up causing a lurch forward. prevent resume press until planner wants to move.
    # don't use CC.cruiseControl.resume since it is gated on CS.cruiseState.standstill which goes false for 3s after resume press
    # whitelist hybrids as they do not have this issue and can stay stopped after resume press
    if not self.CP.flags & ToyotaFlags.HYBRID.value:
      self.standstill_req = CC.actuators.accel <= 0 and (self.standstill_req or CS.out.cruiseState.standstill)

    # Track whether the PCM has entered standstill (7/11) during the current stop so reset_offset pulses only once per stop
    self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status in PCM_STANDSTILL_STATES)

  # *** longitudinal: 33 Hz ***

  def _update_longitudinal(self, CC, CS) -> tuple[float, bool]:
    """Computes (ACCEL_CMD, standstill_req) and updates PERMIT_BRAKING across three modes: inactive, holding, or driving/launching."""
    target_accel = CC.actuators.accel
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    wheels_stopped = CS.out.standstill
    v = CS.out.vEgo

    neutral_accel = self._neutral_accel(CS)
    grade = float(np.clip(math.sin(self.pitch.x) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
    drag = DRAG_C2 * v * v
    drive_gain = float(np.interp(v, DRIVE_GAIN_BP, self.drive_gain_v))
    # Post-drivetrain vehicle accel at the -100 N brake-entry line (ACCEL_NET == 0): continuous across drive/brake entry
    brake_entry_accel = drive_gain * (neutral_accel - 100. / self.pcm_mass)
    # At low speed, blend in VSC GVC to avoid wheel-speed breakaway spikes; switch earlier in drive to cut wheel-derived GVC lag
    a_ego = float(np.interp(v, [1.0, 2.0] if CS.pcm_acc_braking else [0.8, 1.2], [CS.gvc, CS.out.aEgo]))

    at_floor = self._update_pcm_offset(CS, neutral_accel, drag)

    # Wait for PCM to leave standstill (7/11 -> 8) before sending positive accel: exiting with ACCEL_CMD >= 0 triggers
    # the firmware's slow launch ramp (~1 m/s^3) and desyncs cmd_hist from the ACCEL_NET readback.
    launch_allowed = not stopping and target_accel > 0.0 and CS.pcm_acc_status not in PCM_STANDSTILL_STATES

    if not CC.longActive:
      # Disengaged or gas override: clear PB during moving gas override (holding across the 1-tick gasPressed -> longActive lag)
      if not CS.out.cruiseState.enabled or CS.out.brakePressed or (wheels_stopped and not CS.out.gasPressed):
        self.permit_braking = True
      elif CS.out.gasPressed:
        self.permit_braking = False
      self._reset_imc(a_ego + grade)
      self.model_accel_hist.clear()
      self.ref_accel_lp = None
      pcm_accel_cmd = float(np.clip(target_accel, self.params.ACCEL_MIN, self.params.ACCEL_MAX))

    elif wheels_stopped and not launch_allowed:
      # Stopped: hold on friction brakes with IMC at gravity-free rest and lag-comp seeded at 0 for a clean launch kick
      self.permit_braking = True
      self._reset_imc(grade)
      self.ref_accel_lp = 0.0
      pcm_accel_cmd, _ = self._limit_accel_cmd(min(target_accel, STANDSTILL_ACCEL), v)
      self.model_accel_hist.append(grade)

    else:
      # Driving, or launching from standstill once the PCM has exited 7/11
      launching = wheels_stopped
      tau_drive = float(np.interp(v, TAU_DRIVE_BP, self.tau_drive_v))
      fb = self._update_imc(CS, target_accel, a_ego, grade, tau_drive, launching, at_floor)

      self._update_permit_braking(CS, stopping, launching, at_floor, (target_accel + grade + drag + self.imc_i) / drive_gain, neutral_accel)
      in_brake = CS.pcm_acc_braking and self.permit_braking

      # Causal lag-compensation feedforward from the backward-Euler derivative of smooth target acceleration
      ref_lp = target_accel if self.ref_accel_lp is None else self.ref_accel_lp
      ref_jerk_raw = (target_accel - ref_lp) / (LAG_COMP_TAU_REF + DT_LONG)
      ref_jerk = min(ref_jerk_raw, LAG_COMP_JERK_MAX)
      pos_drive = not self.permit_braking and target_accel > 0.0
      if pos_drive:
        # Cap downward jerk symmetrically during positive-accel drive so brief request dips don't chop throttle
        ref_jerk = max(ref_jerk, -LAG_COMP_JERK_MAX)
      lag_comp_tau = (self.brake_lag_tau if ref_jerk < 0.0 else 0.0) if in_brake else tau_drive
      lag_comp_ff = float(np.clip(LAG_COMP_GAIN * max(lag_comp_tau - LAG_COMP_TAU_REF, 0.0) * ref_jerk, -LAG_COMP_MAX, LAG_COMP_MAX))

      # Unified affine actuator inverse & forward model: a + grade + drag = a0 + gain * (force / M - f0)
      a0, gain, f0 = (brake_entry_accel, 1.0, self.brake_rebase) if in_brake else (0.0, drive_gain, 0.0)
      cmd_force = f0 + (target_accel + lag_comp_ff + grade + drag + fb - a0) / gain
      pcm_accel_cmd, hit_fall = self._limit_accel_cmd(cmd_force - self.pcm_offset, v)

      # Hold lag-comp filter while the PCM down-rate limit blocks a coast/braking ramp so pre-charge isn't lost
      if not (hit_fall and ref_jerk_raw < 0.0 and not pos_drive):
        self.ref_accel_lp = ref_lp + ref_jerk_raw * DT_LONG

      # Predict gravity-free plant acceleration for the IMC dead-time buffer (friction brakes only decelerate: ACCEL_NET <= 0)
      delta_force = pcm_accel_cmd + self.pcm_offset - f0
      if in_brake:
        delta_force = min(delta_force, 0.0)
      self.model_accel_hist.append(a0 + gain * delta_force - drag)

    self.cmd_hist.append((pcm_accel_cmd, self.permit_braking))
    self.last_accel_cmd = pcm_accel_cmd
    # At each stop, briefly request PCM standstill (RELEASE_STANDSTILL = 0) until CRUISE_STATE enters 7/11, then release
    # so the PCM reseeds its frozen stop integrator instead of carrying a deep negative offset into launch.
    reset_offset = CC.longActive and wheels_stopped and not self.pcm_standstill_seen and target_accel <= 0.0
    return pcm_accel_cmd, self.standstill_req or reset_offset

  def _update_pcm_offset(self, CS, neutral_accel: float, drag: float) -> bool:
    """Tracks pcm_offset = force / PCM_MASS - ACCEL_CMD from the ACCEL_NET readback.
    Returns at_floor: True when the PCM is pinned at its no-brake floor so readback reflects the floor, not pcm_offset."""
    sent_cmd, sent_pb = self.cmd_hist[0]  # ACCEL_NET reflects the command sent two 33 Hz cycles ago
    net_force = CS.pcm_accel_net + self.brake_rebase
    measured_offset = net_force - sent_cmd
    # With PERMIT_BRAKING == 0, the PCM floors its force at NEUTRAL_FORCE - 600 N
    no_brake_floor = neutral_accel - PCM_NO_BRAKE_FLOOR / self.pcm_mass
    at_floor = not sent_pb and sent_cmd + self.pcm_offset < no_brake_floor and net_force <= no_brake_floor + 0.05

    # Detect firmware's -194/1024 (-0.1895 m/s^2/cycle) ACCEL_NET output down-slew clamp, bridging one 30 vs 31.7 ms repeat
    d_accel_net = CS.pcm_accel_net - self.prev_pcm_accel_net
    accel_net_slew_step = d_accel_net <= PCM_NET_FALL_THRESH
    accel_net_slewing = accel_net_slew_step or (d_accel_net == 0.0 and self.prev_accel_net_slewing)
    self.prev_accel_net_slewing, self.prev_pcm_accel_net = accel_net_slew_step, CS.pcm_accel_net

    if not CS.out.cruiseState.enabled:
      # Disengaged, ACCEL_NET ignores ACCEL_CMD (tracks NEUTRAL_FORCE - 50 N): seed from drag and wait for engaged readback
      self.pcm_offset = drag
      self.offset_sync_countdown = 3
    elif self.offset_sync_countdown > 0:
      if self.offset_sync_countdown > 1:
        self.offset_sync_countdown -= 1
      elif CS.pcm_acc_status not in PCM_STANDSTILL_STATES and not accel_net_slewing:
        self.pcm_offset = measured_offset
        self.offset_sync_countdown = 0
    else:
      # Slew-limited tracking; while floored or down-slewing, ACCEL_NET is clamped high, so only correct downward
      offset_err = measured_offset - self.pcm_offset
      if at_floor or accel_net_slewing:
        offset_err = min(offset_err, 0.0)
      if not CS.pcm_acc_braking:
        # Drive only: brake mode keeps full tracking bandwidth on high-gain VSC plants
        offset_err *= DT_LONG / (PCM_OFFSET_LP_TAU + DT_LONG)
      step = PCM_OFFSET_RATE * DT_LONG
      self.pcm_offset += float(np.clip(offset_err, -step, step))
    return at_floor

  def _reset_imc(self, model_accel: float) -> None:
    self.model_accel = model_accel
    self.imc_i = 0.0
    self.imc_err_lp = 0.0
    self.brake_time = 0.0

  def _update_imc(self, CS, target_accel: float, a_ego: float, grade: float, tau_drive: float, launching: bool, at_floor: bool) -> float:
    """Smith-predictor Internal Model Control (IMC) PI:
    model_accel tracks delayed gravity-free plant acceleration; subtracting grade outside the delay models gravity acting
    immediately, and subtracting imc_i removes actuator dead-time from the integrator loop."""
    if len(self.model_accel_hist) != self.model_accel_hist.maxlen:
      self._reset_imc(a_ego + grade)
      return 0.0

    # Track brake-mode dwell with ~0.35 s bleed-off on exit so a single dropped ACC_BRAKING frame does not reset warm precharge
    self.brake_time = min(self.brake_time + DT_LONG, IMC_BRAKE_WARM_BP[1]) if CS.pcm_acc_braking else max(self.brake_time - 4.0 * DT_LONG, 0.0)
    delayed_model_accel = self.model_accel_hist[0]
    if CS.pcm_acc_braking:
      # Brake release is nearly instantaneous; on apply, decay cold low-speed VSC precharge lag to warm hydraulic lag
      if delayed_model_accel < self.model_accel:
        tau_cold = float(np.interp(CS.out.vEgo, IMC_TAU_BRAKE_BP, self.imc_tau_brake_v))
        tau_m = float(np.interp(self.brake_time, IMC_BRAKE_WARM_BP, [tau_cold, self.imc_tau_brake_v[1]]))
      else:
        tau_m = 0.0
    else:
      tau_m = tau_drive
    self.model_accel = _lowpass(self.model_accel, delayed_model_accel, tau_m, DT_LONG)

    if launching:
      # Breakaway from standstill lags longer than the modeled dead-time: keep model_accel warm but freeze feedback
      self.imc_i = 0.0
      self.imc_err_lp = 0.0
      return 0.0

    raw_err = target_accel - a_ego
    # Never fight a faster-than-modeled response or exceed the actual target error
    imc_err = float(np.clip((self.model_accel - grade - self.imc_i) - a_ego, min(0.0, raw_err), max(0.0, raw_err)))

    # Anti-windup: freeze while pinned at the no-brake floor; when saturated, allow unwinding back toward 0 only
    if not at_floor:
      ki = ACCEL_KI
      if (not self.is_hybrid and not CS.pcm_acc_braking and CS.out.vEgo < 2.0 and
          target_accel > 0.0 and imc_err > 0.0 and self.imc_i >= 0.0 and a_ego > 0.3 * target_accel):
        # Gas TC/CVT spool-up lags beyond tau_drive below 2 m/s: throttle positive windup while already responding
        ki *= float(np.interp(CS.out.vEgo, [0.5, 2.0], [0.0, 1.0]))
      i_hi = max(self.imc_i, 0.0) if self.last_accel_cmd >= self.params.ACCEL_MAX - 0.01 else ACCEL_KI_LIMIT
      i_lo = min(self.imc_i, 0.0) if self.last_accel_cmd <= self.params.ACCEL_MIN + 0.01 else -ACCEL_KI_LIMIT
      self.imc_i = float(np.clip(self.imc_i + ki * imc_err * DT_LONG, i_lo, i_hi))
    self.imc_err_lp = _lowpass(self.imc_err_lp, imc_err, ACCEL_KP_LP_TAU, DT_LONG)
    return ACCEL_KP * self.imc_err_lp + self.imc_i

  def _update_permit_braking(self, CS, stopping: bool, launching: bool, at_floor: bool,
                             smooth_cmd_force: float, neutral_accel: float) -> None:
    """Decides PERMIT_BRAKING from smooth feedforward + integral force (never noisy P-term or lag-comp impulses)."""
    if stopping:
      self.permit_braking = True
    elif launching:
      # Drop PB when launching forward; keep PB on gentle downhill launches (smooth_cmd_force <= 0) to ease off brakes
      self.permit_braking = smooth_cmd_force <= 0.0
    else:
      below_neutral = smooth_cmd_force - neutral_accel
      # Arm friction brakes below PB_ON, or when pinned at the no-brake floor below PB_OFF;
      # while already in brake mode, release as soon as smooth force rises above neutral_accel to avoid deadband stall.
      if below_neutral < (PB_OFF if at_floor else PB_ON):
        self.permit_braking = True
      elif below_neutral > (0.0 if CS.pcm_acc_braking else PB_OFF):
        self.permit_braking = False

  def _limit_accel_cmd(self, accel_cmd: float, v: float) -> tuple[float, bool]:
    """Limits ACCEL_CMD to no faster than the PCM lets its command fall, then clips to actuator bounds."""
    cmd_fall_limit = self.last_accel_cmd - float(np.interp(v, PCM_CMD_FALL_RATE_BP, PCM_CMD_FALL_RATE_V)) * DT_LONG
    hit_fall = accel_cmd < cmd_fall_limit
    return float(np.clip(max(accel_cmd, cmd_fall_limit), self.params.ACCEL_MIN, self.params.ACCEL_MAX)), hit_fall
