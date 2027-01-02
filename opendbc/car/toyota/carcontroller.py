import math
from collections import deque
import numpy as np
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, rate_limit, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits, apply_steer_angle_limits_vm, common_fault_avoidance, \
                                  get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.carlog import carlog
from opendbc.car.common.filter_simple import FirstOrderFilter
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

# LKA/LTA limits
# EPS faults if steering is requested while the steering rate is above 100 deg/s for too long (~0.2 s)
MAX_STEER_RATE = 100  # deg/s
MAX_STEER_RATE_FRAMES = 17  # 100 Hz LKA tx frames before torque request is cut for 1 frame
MAX_LTA_STEER_RATE_FRAMES = 7  # 50 Hz LTA tx frames before steer request is cut for 1 frame

# EPS allows user torque above threshold for 50 frames before permanently faulting
MAX_USER_TORQUE = 500


def get_safety_CP():
  # We use the TOYOTA_RAV4_TSS2_2023 platform for lateral limiting to match safety
  from opendbc.car.toyota.interface import CarInterface
  return CarInterface.get_non_essential_params(CAR.TOYOTA_RAV4_TSS2_2023)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.params = CarControllerParams(self.CP)
    self.last_torque = 0
    self.last_angle = 0
    self.lta_active = False
    self.last_accel = 0.0
    self.alert_active = False
    self.steer_rate_counter = 0
    self.distance_button = 0
    self.long_ctrl = LongitudinalController(self.CP, self.params)

    if self.CP.steerControlType == SteerControlType.angle:
      # Vehicle model used for lateral limiting
      self.VM = VehicleModel(get_safety_CP())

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
    apply_torque = 0
    apply_steer_req = False
    if self.CP.steerControlType == SteerControlType.torque:
      new_torque = int(round(actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.last_torque, CS.out.steeringTorqueEps, self.params)

      # >100 degree/sec steering fault prevention
      self.steer_rate_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringRateDeg) >= MAX_STEER_RATE, lat_active,
                                                                        self.steer_rate_counter, MAX_STEER_RATE_FRAMES)

      if not lat_active:
        apply_torque = 0

    # *** steer angle ***
    elif self.CP.steerControlType == SteerControlType.angle:
      if self.frame % 2 == 0:
        # EPS uses the torque sensor angle to control with, offset to compensate
        apply_angle = actuators.steeringAngleDeg + CS.out.steeringAngleOffsetDeg
        measured_angle = CS.out.steeringAngleDeg + CS.out.steeringAngleOffsetDeg

        # don't take over a curve beyond the lateral accel limit, safety would block the unwind
        v_ego = max(CS.out.vEgoRaw, 1)
        within_limits = max(abs(self.last_angle), abs(measured_angle)) < get_max_angle_vm(v_ego, self.VM, self.params)
        lta_active = lat_active and (self.lta_active or within_limits)

        # >100 deg/s steering fault prevention
        self.steer_rate_counter, self.lta_active = common_fault_avoidance(abs(CS.out.steeringRateDeg) >= MAX_STEER_RATE, lta_active,
                                                                          self.steer_rate_counter, MAX_LTA_STEER_RATE_FRAMES)

        angle_last = self.last_angle
        self.last_angle = apply_steer_angle_limits_vm(apply_angle, angle_last, v_ego, measured_angle,
                                                      self.lta_active, self.params, self.VM)
        if self.lta_active:
          # the lateral accel limit can drop faster than safety's rate limit allows when speed rises
          max_delta = min(get_max_angle_delta_vm(v_ego, self.VM, self.params), self.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
          self.last_angle = rate_limit(self.last_angle, angle_last, -max_delta, max_delta)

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
      # cut steering torque with TORQUE_WIND_DOWN when either EPS torque or driver torque is above
      # the threshold, to limit max lateral acceleration and for driver torque blending respectively.
      full_torque_condition = (abs(CS.out.steeringTorqueEps) < self.params.STEER_MAX and
                               abs(CS.out.steeringTorque) < self.params.MAX_LTA_DRIVER_TORQUE_ALLOWANCE)

      # TORQUE_WIND_DOWN at 0 ramps down torque at roughly the max down rate of 1500 units/sec
      torque_wind_down = 100 if self.lta_active and full_torque_condition else 0
      can_sends.append(toyotacan.create_lta_steer_command(self.packer, self.CP.steerControlType, self.last_angle,
                                                          self.lta_active, self.frame // 2, torque_wind_down))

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
      self.long_ctrl.update_100hz(CC, CS)

      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        self.last_accel, permit_braking, standstill_req = self.long_ctrl.update(CC, CS)

        main_accel_cmd = 0. if self.CP.flags & ToyotaFlags.SECOC.value else self.last_accel
        can_sends.append(toyotacan.create_accel_command(self.packer, main_accel_cmd, pcm_cancel_cmd, permit_braking, standstill_req,
                                                        lead, CS.acc_type, fcw_alert, self.distance_button))
        if self.CP.flags & ToyotaFlags.SECOC.value:
          acc_cmd_2 = toyotacan.create_accel_command_2(self.packer, self.last_accel)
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
    new_actuators.accel = self.last_accel

    self.frame += 1
    return new_actuators, can_sends


# *** longitudinal control (TSS2), units are m/s^2 and s unless noted ***
# Why we don't just pass actuators.accel straight through to Toyota's ACC_CONTROL.ACCEL_CMD:
#   1. The PCM adds its own hidden offset (road load, creep, slow integrators) to ACCEL_CMD and reports the
#      combined request 60 ms later in ACCEL_NET:
#        pcm_request = ACCEL_CMD + pcm_offset = ACCEL_NET + brake_offset
#      Its integrator lags ~1-2 s behind grade/braking changes and winds up at stops, fighting openpilot.
#      Tracking and subtracting pcm_offset cancels that lag so we command wheel force directly with immediate FF.
#   2. Toyota splits control into two actuators gated by PERMIT_BRAKING:
#      - PERMIT_BRAKING=0: powertrain only (slower lag, floored at NEUTRAL_FORCE - 600 N engine braking).
#      - PERMIT_BRAKING=1: friction brakes engage below brake_offset (NEUTRAL_FORCE - 100 N) minus pad deadband.
#      Always leaving PERMIT_BRAKING=1 causes unnecessary brake grabs on light coasting; keeping it 0 caps decel.
#   3. Real cars vary in mass, aero, grade error, and actuator gain, and have ~210-360 ms of lag.
#      A plain PI on (target - a_ego) winds up during that lag. Instead, we predict what accel our past commands
#      should be producing right now (expected_accel_hist) and filter the residual (expected_accel - a_ego) as
#      our closed-loop accel_correction (IMC / Smith-predictor style).
#
# Pipeline: 100 Hz latches fast PCM edges and smooths the 20 Hz planner target; 33.3 Hz runs
#   environment (grade/drag) -> pcm_offset -> accel_correction -> PERMIT_BRAKING -> ACCEL_CMD -> expected_accel.
DT_LONG = DT_CTRL * 3  # s, 33.3 Hz ACC_CONTROL period matching Toyota PCM loop
NOMINAL_PCM_MASS = 1900.0  # kg, converts PCM forces (N) to m/s^2; per-car mass error is absorbed by accel_correction
MAX_PITCH_COMPENSATION = 1.5  # m/s^2, ~8.8 deg cap so pitch outliers don't inject huge fake grade
SECOC_NEUTRAL_ACCEL_BP = (0.0, 3.0, 8.0)  # m/s, SecOC omits NEUTRAL_FORCE on Bus 0; fleet creep->regen speed fit
SECOC_NEUTRAL_ACCEL_V = (0.78, -0.21, -0.50)  # m/s^2
PCM_STANDSTILL_STATES = (7, 11)  # CRUISE_STATE: standstill hold (7) and 3 s hold timer (11)
PCM_OFFSET_RATE = 1.5 * DT_LONG  # m/s^2, max pcm_offset slew per tick so CAN noise/steps don't corrupt offset
ACCEL_KP = 0.2  # gain on (fast - slow) accel_correction for quick disturbance response without steady-state jitter
ACCEL_KI = 2.0  # 1/s, slow powertrain accel_correction bandwidth (tau = 0.5 s)
TAU_REF = 0.12  # s, reference lag used to turn target_accel changes into bounded ref_jerk for lag lead
TAU_BRAKE = 0.10  # s, friction-brake pressure buildup lag (used for brake lead and predicted brake response)
MAX_ACCEL_CORRECTION = 2.0  # m/s^2, outer clamp on raw (expected - actual) shortfall to bound fast stage spikes
MAX_BRAKE_DEMAND = 0.55  # m/s^2, force PERMIT_BRAKING release above this demand for clean uphill accel exits


def _lowpass(x: float, target: float, tau: float) -> float:
  return x + (target - x) * (DT_LONG / (tau + DT_LONG))  # variable-tau equivalent of FirstOrderFilter at DT_LONG


class LongitudinalController:
  def __init__(self, CP, params):
    self.CP = CP
    self.params = params
    self.is_hybrid = bool(CP.flags & ToyotaFlags.HYBRID.value)

    # Hybrid eCVT/electronic brakes vs gas torque-converter/VSC brakes
    self.powertrain_gain = 0.94 if self.is_hybrid else 0.92  # direct MG2 eCVT vs gas TC slip & AT pumping losses
    self.powertrain_tau_v = (0.08, 0.08) if self.is_hybrid else (0.34, 0.18)  # s, fast MG2 vs unlocked gas TC below 4..8 m/s
    self.coast_drag = 0.02 if self.is_hybrid else 0.08  # m/s^2, clean eCVT coast vs gas fuel-cut engine braking + TC drag
    self.brake_gain = 1.0 if self.is_hybrid else 1.05  # linear ECB regen vs hydraulic VSC (1.05 tames grabby gas boosters)
    self.brake_deadband = 0.0 if self.is_hybrid else 0.04  # m/s^2, zero-gap ECB regen vs gas caliper fill / pad air gap
    self.brake_correction_tau = 0.21 if self.is_hybrid else 0.29  # s, fast ECB bite vs slower gas hydraulic bite/wheel-bounce lag
    self.sensor_delay = 0.21 if self.is_hybrid else 0.27  # s, ACCEL_CMD to aEgo (~60-80 ms extra gas intake/combustion/TC lag)
    self.launch_damping = 0.0 if self.is_hybrid else 8.0  # instant MG2 launch vs gas TC/turbo/CVT spool lag below 2 m/s

    # PCM interface & 60 ms readback state
    self.permit_braking = True
    self.standstill_req = False
    self.neutral_accel = 0.0  # m/s^2, zero-pedal PCM request (creep at low speed, engine braking/regen above)
    self.coast_accel = 0.0  # m/s^2, expected wheel accel while coasting at neutral_accel
    self.powertrain_min = 0.0  # m/s^2, lowest PCM request allowed without PERMIT_BRAKING
    self.at_powertrain_min = False  # True when PCM clamps decel at powertrain_min with PERMIT_BRAKING=0
    self.brake_offset = 0.0  # m/s^2, PCM ACCEL_NET zero-point latched on brake entry (not a physical vehicle force)
    self.pcm_offset = 0.0  # m/s^2, hidden internal offset the PCM adds to ACCEL_CMD
    self.pcm_acc_braking = False  # previous 100 Hz ACC_BRAKING for rising-edge latch
    self.pcm_standstill_seen = False  # latched once CRUISE_STATE enters 7/11 during this stop
    self.cmd_hist: deque[float] = deque([0.0, 0.0], maxlen=2)  # m/s^2, [0] = 60 ms ago, [-1] = previous tick
    self.permit_braking_hist: deque[bool] = deque([True, True], maxlen=2)  # 60 ms PERMIT_BRAKING history
    self.enabled_hist: deque[bool] = deque([True, True], maxlen=2)  # 60 ms cruiseState.enabled history
    self.prev_accel_net = 0.0  # m/s^2, previous 33 Hz ACCEL_NET readback (for down-slew detection)

    # Reference, environment, and expected-accel predictor state
    self.target_accel = FirstOrderFilter(0.0, DT_LONG, DT_CTRL, initialized=False)  # smooths 20 Hz steps so ref_jerk won't spike
    self.ref_accel: float | None = None  # m/s^2, 33 Hz reference lagging target_accel by TAU_REF (None while inactive)
    self.pitch = FirstOrderFilter(0.0, 0.35, DT_LONG)  # rad, smooths locationd pose pitch jitter so grade FF won't chatter
    self.powertrain_accel = 0.0  # m/s^2, expected powertrain propulsion/coast accel
    self.brake_accel = 0.0  # m/s^2, expected friction-brake decel (positive = braking)
    self.expected_accel_hist: deque[float] = deque(maxlen=15)  # m/s^2, flat-road accel history (450 ms, covers max 360 ms lag)
    self.accel_correction_fast = 0.0  # m/s^2, stage-1 fast LP of (expected - actual); cascades into slow & feeds transient kick
    self.accel_correction = 0.0  # m/s^2, stage-2 slow LP (2nd-order noise rolloff) added to steady-state feedforward

  def update_100hz(self, CC, CS) -> None:  # 100 Hz: latch fast PCM edges and smooth 20 Hz planner target
    # NEUTRAL_FORCE is the PCM's zero-pedal drive force (creep at low speed, engine braking/regen at speed)
    if self.CP.flags & ToyotaFlags.SECOC.value:  # SecOC omits NEUTRAL_FORCE on Bus 0; fall back to fleet speed fit
      self.neutral_accel = float(np.interp(CS.out.vEgo, SECOC_NEUTRAL_ACCEL_BP, SECOC_NEUTRAL_ACCEL_V))
    else:
      self.neutral_accel = CS.pcm_neutral_force / NOMINAL_PCM_MASS
    self.coast_accel = self.powertrain_gain * self.neutral_accel - self.coast_drag  # expected coast decel (NF minus drag)
    self.powertrain_min = self.neutral_accel - 600.0 / NOMINAL_PCM_MASS  # PCM clamps non-brake decel at NEUTRAL_FORCE - 600 N

    # On brake entry the PCM shifts ACCEL_NET's zero point to (NEUTRAL_FORCE - 100 N); adding brake_offset back keeps
    # pcm_request continuous so pcm_offset doesn't see a fake step on brake entry/exit.
    if CS.pcm_acc_braking and not self.pcm_acc_braking:  # ACC_BRAKING 0->1 rising edge
      self.brake_offset = self.neutral_accel - 100.0 / NOMINAL_PCM_MASS
      if self.neutral_accel < 0.0:  # engine braking stops dropping once brakes take over (positive creep shouldn't lift it)
        self.powertrain_accel = max(self.powertrain_accel, self.powertrain_gain * self.brake_offset)
    elif not (CS.out.cruiseState.enabled or CS.pcm_cruise_active):  # both flags avoid SecOC 0x176/0x177 engage skew
      # Disengaged PCM targets NF - 50 N, so subtracting ACCEL_NET recovers brake_offset before the next engage
      self.brake_offset = self.neutral_accel - 50.0 / NOMINAL_PCM_MASS - CS.pcm_accel_net
    self.pcm_acc_braking = CS.pcm_acc_braking

    # Gas VSC bleeds hold pressure if PCM leaves standstill early (hybrids use ECB and deadlock auto-resume if latched);
    # 100 Hz catches 10-20 ms state 7/11 pulses so we only reset the PCM stop integrator once per stop.
    self.standstill_req = not self.is_hybrid and CC.actuators.accel <= 0.0 and (self.standstill_req or CS.out.cruiseState.standstill)
    self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status in PCM_STANDSTILL_STATES)

    holding = CS.out.standstill and (CC.actuators.accel <= 0.0 or CC.actuators.longControlState == LongCtrlState.stopping)
    self.target_accel.update(0.0 if holding else CC.actuators.accel)  # anchor at 0 while holding so launch starts from rest
    self.target_accel.initialized = CC.longActive  # snap on engage so pre-engage filter lag won't inject a ref_jerk spike

  def update(self, CC, CS) -> tuple[float, bool, bool]:  # 33.3 Hz: returns (pcm_accel_cmd, permit_braking, standstill_req)
    accel = CC.actuators.accel
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    last_cmd = self.cmd_hist[-1]
    # Match PCM's speed-dependent down-slew (m/s^3) so ACCEL_CMD doesn't outrun ACCEL_NET and desync pcm_offset
    min_cmd = last_cmd - float(np.interp(CS.out.vEgo, [5.0, 20.0], [5.2, 2.45])) * DT_LONG

    if len(CC.orientationNED) == 3:  # orientationNED is empty before locationd pose is valid
      # Subtract ~0.005 rad/(m/s^2) suspension squat/dive so our own acceleration doesn't look like a road hill
      self.pitch.update(CC.orientationNED[1] - 0.005 * CS.out.aEgo)
    grade = float(np.clip(math.sin(self.pitch.x) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
    drag = 0.00030 * CS.out.vEgo * CS.out.vEgo  # m/s^2, aero/rolling FF so accel_correction stays near 0 at highway speed
    low_speed = float(np.interp(CS.out.vEgo, [1.0, 2.0], [1.0, 0.0]))  # fade 1->0 across 1..2 m/s for GVC blend & launch damping
    a_ego = low_speed * CS.gvc + (1.0 - low_speed) * CS.out.aEgo  # VSC GVC is cleaner near stop where wheel speeds are coarse

    self._update_pcm_offset(CS, drag)

    reset_pcm_standstill = False
    if not CC.longActive:  # disengaged / gas override: keep PB=0 across 1-frame gas-lift lag, reset model for bumpless engage
      if CS.out.brakePressed or not CS.out.cruiseState.enabled or (CS.out.standstill and not CS.out.gasPressed):
        self.permit_braking = True  # re-arm brakes when disengaged, braking, or stopped without gas
      elif CS.out.gasPressed:
        self.permit_braking = False  # stays False across 1-frame gas-lift lag (before longActive returns) to avoid brake jab
      self._reset_model(max(a_ego + grade + drag, self.coast_accel), None)  # bumpless seed; driver braking isn't engine braking
      pcm_accel_cmd = float(np.clip(accel, self.params.ACCEL_MIN, self.params.ACCEL_MAX))
    elif CS.out.standstill and (stopping or accel <= 0.0 or CS.pcm_acc_status in PCM_STANDSTILL_STATES):
      # Hold firmly at stop and wait until PCM exits state 7/11, otherwise PCM ramps launch sluggishly
      self.permit_braking = True
      self._reset_model(self.coast_accel, 0.0)  # anchor at idle/rest so launch derivative and expected accel start cleanly
      pcm_accel_cmd = max(self.params.ACCEL_MIN, min_cmd)  # slew down to ACCEL_MIN at PCM fall rate for firm hill hold
      reset_pcm_standstill = not self.pcm_standstill_seen  # pulse RELEASE_STANDSTILL=0 once per stop to clear PCM stop integrator
    else:  # active driving, braking, or launching
      self._update_accel_correction(CS, accel, a_ego, grade, low_speed)

      # Track a smoothed accel reference to compute ref_jerk; feeding ref_jerk forward compensates for actuator lag
      ref_accel = self.target_accel.x if self.ref_accel is None else self.ref_accel  # bumpless init (ref_jerk = 0 on engage)
      ref_jerk = max((self.target_accel.x - ref_accel) / (TAU_REF + DT_LONG), -5.5)  # m/s^3, -5.5 caps e-stop lead spikes
      powertrain_tau = float(np.interp(CS.out.vEgo, [4.0, 8.0], self.powertrain_tau_v))  # s, gas TC locks up across 4..8 m/s
      powertrain_lag = max(powertrain_tau - TAU_BRAKE, 0.0)  # s, extra powertrain lag beyond brake buildup (0 on hybrids)
      brake_lead = powertrain_lag * min(ref_jerk, 0.0) if ref_accel <= 0.0 else 0.0  # pre-arm gas brakes on decel (not gas lift)
      feedforward = accel + grade + drag  # m/s^2, wheel accel needed to hit target while overcoming hill grade and drag

      # Omit transient_kick from PERMIT_BRAKING so high-frequency error spikes don't chatter friction-brake arming
      self._update_permit_braking(CS, accel, stopping, feedforward + self.accel_correction, brake_lead)
      using_brakes = CS.pcm_acc_braking and self.permit_braking  # PCM exits brake mode immediately when PERMIT_BRAKING drops
      if CS.pcm_acc_braking and not using_brakes:
        # Brake gain error doesn't imply engine error: clear negative deficit, keep positive so PB won't immediately re-arm
        self.accel_correction = max(self.accel_correction, 0.0)
        self.accel_correction_fast = max(self.accel_correction_fast, 0.0)

      transient_kick = ACCEL_KP * (self.accel_correction_fast - self.accel_correction)  # band-pass lead (0 at steady state)
      demand = feedforward + self.accel_correction + transient_kick  # m/s^2, total wheel accel requested from active actuator
      # Solve for the internal request the PCM needs (pcm_request = ACCEL_CMD + pcm_offset), then subtract pcm_offset
      if using_brakes:  # friction brakes only cover the shortfall below current coast/engine-braking accel
        # Positive brake force needed below coasting; TAU_BRAKE * min(ref_jerk, 0) leads 100 ms brake buildup
        brake_demand = max(self.powertrain_accel - (demand + TAU_BRAKE * min(ref_jerk, 0.0)), 0.0)
        # Ramp pad pre-fill smoothly above 1x deadband so ACCEL_CMD stays continuous at brake onset
        pad_slack = float(np.clip(brake_demand - self.brake_deadband, 0.0, self.brake_deadband))
        target_pcm_request = self.brake_offset - brake_demand / self.brake_gain - pad_slack  # lower request = more braking
      else:  # powertrain channel: 80 ms floor still leads hybrid eCVT lag even though powertrain_lag is 0
        target_pcm_request = (demand + max(powertrain_lag, 0.08) * ref_jerk) / self.powertrain_gain
      raw_cmd = target_pcm_request - self.pcm_offset  # cancel the offset the PCM will add back to ACCEL_CMD
      if stopping:
        raw_cmd = min(raw_cmd, last_cmd)  # monotonic braking while stopping prevents downhill creep-release
      pcm_accel_cmd = float(np.clip(max(raw_cmd, min_cmd), self.params.ACCEL_MIN, self.params.ACCEL_MAX))

      fall_limited = max(raw_cmd, self.params.ACCEL_MIN) < min_cmd  # True when down-slew (not ACCEL_MIN) holds cmd back
      if not (fall_limited and accel <= 0.0 < ref_accel):  # pause ref_accel during down-slew so ref_jerk lead isn't spent early
        self.ref_accel = _lowpass(ref_accel, self.target_accel.x, TAU_REF)

      self._update_expected_accel(pcm_accel_cmd, using_brakes, powertrain_tau, drag)

    self.cmd_hist.append(pcm_accel_cmd)
    self.permit_braking_hist.append(self.permit_braking)
    self.enabled_hist.append(CS.out.cruiseState.enabled)
    self.prev_accel_net = CS.pcm_accel_net
    return pcm_accel_cmd, self.permit_braking, self.standstill_req or reset_pcm_standstill

  def _reset_model(self, powertrain_accel: float, ref_accel: float | None) -> None:
    self.powertrain_accel = powertrain_accel
    self.brake_accel = 0.0
    self.ref_accel = ref_accel
    self.expected_accel_hist.clear()

  def _update_pcm_offset(self, CS, drag: float) -> None:
    # Track the hidden offset the PCM adds to ACCEL_CMD by comparing ACCEL_NET against the command sent 60 ms (2 ticks) ago
    sent_cmd = self.cmd_hist[0]  # command sent 60 ms ago, matching PCM ACCEL_NET readback latency
    pcm_request = CS.pcm_accel_net + self.brake_offset  # continuous PCM internal request across brake-mode zero shift
    # Detect PCM engine-braking clamp (+0.06 covers heaviest 2375 kg platforms above the 1900 kg floor) to freeze drift & arm PB
    self.at_powertrain_min = (not self.permit_braking_hist[0] and sent_cmd + self.pcm_offset < self.powertrain_min and
                              pcm_request <= self.powertrain_min + 0.06)
    if not (CS.out.cruiseState.enabled and self.enabled_hist[0]) or CS.pcm_acc_status in PCM_STANDSTILL_STATES:
      self.pcm_offset = drag  # ACCEL_NET ignores ACCEL_CMD here; PCM seeds at road load on engage (avoids highway surge)
    else:
      # PCM can't follow ACCEL_CMD while clamped or down-slewing (-0.18/tick ~= -6 m/s^3); freeze upward step to avoid windup
      pcm_limited = self.at_powertrain_min or CS.pcm_accel_net - self.prev_accel_net <= -0.18
      gain = 1.0 if CS.pcm_acc_braking else 0.38  # track abrupt brake-entry steps 1:1; filter powertrain beat noise
      error = pcm_request - sent_cmd - self.pcm_offset  # gap between what PCM applied and sent_cmd + tracked offset
      self.pcm_offset += float(np.clip(error * gain, -PCM_OFFSET_RATE, 0.0 if pcm_limited else PCM_OFFSET_RATE))

  def _update_accel_correction(self, CS, accel: float, a_ego: float, grade: float, low_speed: float) -> None:
    # Estimate the unmodeled accel shortfall (extra mass, wind, grade error, engine/brake gain error) by comparing
    # what we expected the car to do delay ticks ago against measured a_ego. Comparing against lagged expected_accel
    # instead of raw target accel avoids winding up the correction during normal engine/brake lag.
    delay = round((self.sensor_delay + 0.09 * low_speed) / DT_LONG)  # ticks; 20 Hz VSC GVC adds up to 90 ms at low speed
    if CS.out.standstill or len(self.expected_accel_hist) <= delay:  # brakes take up to 0.9 s to release; wait for buffer fill
      self.accel_correction_fast = 0.0
      self.accel_correction = 0.0
      return

    # Anti-windup bounds: allow decay toward 0 anytime, but only grow outward in the direction of (accel - a_ego)
    # (within ACCEL_MAX headroom upward; omit ACCEL_MIN downward so hard -3.5 braking doesn't release brakes).
    error = accel - a_ego  # m/s^2, positive means car is accelerating slower than requested
    max_increase = min(max(error, 0.0), self.params.ACCEL_MAX - self.cmd_hist[-1])
    if not self.is_hybrid and not CS.pcm_acc_braking and CS.out.vEgo > 3.0 and accel > 0.4 and a_ego > 0.0:
      max_increase = min(max_increase, 0.18)  # gas stepped-AT upshifts cut torque ~0.3-0.4 s (hybrid eCVTs don't shift)
    upper = min(MAX_ACCEL_CORRECTION, max(0.0, self.accel_correction + max_increase))
    lower = max(-MAX_ACCEL_CORRECTION, min(0.0, self.accel_correction + min(error, 0.0)))

    # Two cascaded LP stages give 2nd-order (-40 dB/dec) rejection of 1-2 Hz wheel-bounce/road noise;
    # (fast - slow) then acts as a band-pass transient kick for quick disturbance response without steady-state noise.
    expected_accel = self.expected_accel_hist[-1 - delay] - grade  # accel we expected right now (grade acts with zero lag)
    raw_correction = float(np.clip(expected_accel - a_ego, lower, upper))  # positive = car under-delivered, add more accel
    # Braking uses equal fast/slow tau (critically damped 2nd-order to kill wheel-bounce); drive uses 90 ms to keep kick responsive
    fast_tau = self.brake_correction_tau if CS.pcm_acc_braking else 0.09
    self.accel_correction_fast = _lowpass(self.accel_correction_fast, raw_correction, fast_tau)
    if not self.at_powertrain_min:  # PCM floor clamp isn't unmodeled load; freezing prevents windup on heavy cars
      # Slow only positive TC-spool windup; downward pullback and negative brake-to-gas recovery stay full speed
      damping = self.launch_damping * low_speed if self.accel_correction_fast > self.accel_correction >= 0.0 else 0.0
      tau = self.brake_correction_tau if CS.pcm_acc_braking else (1.0 + damping) / ACCEL_KI  # s, stage-2 slow time constant
      # Asymmetric authority cap: more downward margin for weak brakes/downhills than upward overdrive
      self.accel_correction = float(np.clip(_lowpass(self.accel_correction, self.accel_correction_fast, tau), -1.4, 1.0))

  def _update_permit_braking(self, CS, accel: float, stopping: bool, steady_demand: float, brake_lead: float) -> None:
    # Gate PERMIT_BRAKING with hysteresis around engine braking
    if stopping or CS.out.standstill:
      self.permit_braking = stopping or steady_demand <= 0.0  # keep brakes while stopping/downhill; drop immediately on flat/uphill launch
    elif self.permit_braking:  # hysteresis exit: release once coasting suffices and PCM isn't at powertrain min
      need_brakes = steady_demand + brake_lead < self.powertrain_gain * self.neutral_accel + 0.02  # +0.02 gives hybrids 0.04 band
      min_request = min(self.powertrain_min, self.brake_offset) if CS.pcm_acc_braking else self.powertrain_min  # uphill exit cap
      # Setting PB=1 clears at_powertrain_min 2 ticks later; below_min bridges that lag to stop 16.7 Hz PB chatter
      below_min = accel <= 0.0 and self.cmd_hist[-1] + self.pcm_offset < min_request
      self.permit_braking = (need_brakes or self.at_powertrain_min or below_min) and steady_demand <= MAX_BRAKE_DEMAND
    else:  # hysteresis entry: arm if decel falls past pad deadband or PCM hits engine-braking floor
      need_brakes = steady_demand + brake_lead < self.coast_accel - 2.0 * self.brake_deadband  # clear pad deadband before arming
      out_of_engine_braking = self.at_powertrain_min and steady_demand <= MAX_BRAKE_DEMAND  # floor hit (unless accelerating hard)
      # When requesting accel > 0, require both conditions so brief floor hits don't spuriously arm friction brakes
      self.permit_braking = (need_brakes or out_of_engine_braking) if accel <= 0.0 else (need_brakes and out_of_engine_braking)

  def _update_expected_accel(self, pcm_accel_cmd: float, using_brakes: bool, powertrain_tau: float, drag: float) -> None:
    # Predict the flat-road accel our sent ACCEL_CMD will produce (with powertrain + brake lag) for _update_accel_correction
    pcm_request = pcm_accel_cmd + self.pcm_offset  # total request the PCM applies after adding its internal offset
    # Mirror PCM's engine-braking clamp so expected_accel matches reality when PB=0 clamps
    powertrain_target = self.coast_accel if using_brakes else self.powertrain_gain * max(pcm_request, self.powertrain_min)
    # Friction brakes only produce decel once pcm_request drops past brake_offset minus pad deadband
    brake_target = self.brake_gain * max(self.brake_offset - pcm_request - self.brake_deadband, 0.0) if using_brakes else 0.0
    self.powertrain_accel = _lowpass(self.powertrain_accel, powertrain_target, powertrain_tau)  # 1st-order powertrain lag
    self.brake_accel = min(brake_target, _lowpass(self.brake_accel, brake_target, TAU_BRAKE))  # 100 ms buildup, instant release
    self.expected_accel_hist.append(self.powertrain_accel - self.brake_accel - drag)  # flat-road (grade acts with zero lag)
