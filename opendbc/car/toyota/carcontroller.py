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
STANDSTILL_ACCEL = -2.0  # m/s^2, held while stopped: we keep the PCM out of its own standstill, so our command holds the car

# Corolla TSS2 2.0 (engine ECU 896630ZG5000): its PCM, decoded from the firmware, every 31.7 ms turns our command into
#   force / 1534 kg = command (falling at most PCM_CMD_FALL_RATE) + its own additions (integrator, slope, road load, creep)
#   ACCEL_NET = force / 1534 kg - rebase, the rebase being NEUTRAL_FORCE - 100 N latched when brake mode starts.
# On these cars we decide the whole force request ourselves: the request, grade, what the car needs at this speed (two
# tables measured on the car) and our integrator; whatever the PCM adds is read back from ACCEL_NET and taken out.
# The standstill pass-through at each stop still helps: it keeps what the PCM adds at a stop near 0, so cancelling it
# leaves room for the launch under ACCEL_MAX.
PCM_MODEL_FW = (b'\x01896630ZG5000\x00\x00\x00\x00',)
PCM_MASS = 1534.  # kg
PCM_CMD_FALL_RATE_BP = [5., 20.]  # m/s
PCM_CMD_FALL_RATE_V = [5.2, 2.6]  # m/s^3
PCM_ADDITION_RATE = 1.5  # m/s^2 per s, the fastest the PCM's additions move; faster readback changes are its other paths
# force needed beyond the requested acceleration (road load, idle creep, low-speed shortfall), driving and slowing
NEED_BP = [0.1, 0.35, 0.75, 1.25, 1.75, 2.5, 4., 6.5, 10., 15., 21.5, 28.5, 38.5]  # m/s
NEED_DRIVING_V = [0., -0.20, 0.07, 0.12, 0.15, 0.18, 0.23, 0.14, 0.07, 0.09, 0.15, 0.25, 0.31]  # m/s^2
# slowing at 0.35/0.75 m/s: 0.19/0.16 more braking than the replay fit, the shortfall measured near stops
NEED_SLOWING_V = [0., -0.88, -0.77, -0.43, -0.56, -0.34, -0.16, 0.01, 0.12, 0.12, 0.14, 0.22, 0.27]  # m/s^2
BODY_PITCH = 0.005  # rad per m/s^2: the body squats/dives with acceleration, so pitch reads that much off the road grade
GRADE_SCALE = 0.95
ACCEL_KI = 1.0  # 1/s, our integrator on (request ACCEL_KI_DELAY ago - measured acceleration)
ACCEL_KI_DELAY = 0.5  # s, from the request until the measured acceleration has followed it (incl. aEgo's filtering)
ACCEL_KI_LIMIT = 1.0  # m/s^2
# launch boost, by request: none for small requests (releasing the brakes already lets the idle creep through), up to
# LAUNCH_BOOST_MAX for large ones. Held until the wheels turn, then faded out over LAUNCH_BOOST_FADE: for about a second
# after they turn the car delivers only about 55-65% of the force the PCM asks for
LAUNCH_BOOST_FROM = 0.4  # m/s^2
LAUNCH_BOOST_GAIN = 1.2
LAUNCH_BOOST_MAX = 0.75  # m/s^2
LAUNCH_BOOST_FADE = 1.0  # s
# PERMIT_BRAKING (from the firmware, checked on logs): with it, the PCM enters brake mode as soon as the force it asks for is
# 100 N below NEUTRAL_FORCE (the powertrain's own force: creep, or engine braking), and leaves 2 cycles after it's above;
# without it, it leaves at once and asks for no less than NEUTRAL_FORCE - 600 N. We compare our predicted force (command +
# the PCM's modelled additions) with the current NEUTRAL_FORCE, so the floored readback can never hold braking off
PB_ON = 0.0  # m/s^2, predicted force - NEUTRAL_FORCE below which friction braking is permitted
PB_OFF = 0.10  # m/s^2, above which it is withdrawn
PCM_NO_BRAKE_FLOOR = 600.  # N below NEUTRAL_FORCE: the lowest force the PCM asks for while braking is not permitted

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
    self.pcm_standstill_seen = False   # the PCM has reported its standstill since the car stopped

    self.pcm_model = (any(fw.ecu == Ecu.engine and fw.fwVersion in PCM_MODEL_FW for fw in CP.carFw) and
                      not CP.flags & ToyotaFlags.SECOC.value)
    self.pitch_lp = FirstOrderFilter(0.0, 0.5, DT_CTRL)
    self.pcm_acc_braking = False
    self.rebase = 0.0          # m/s^2, NEUTRAL_FORCE - 100 N at the last brake mode start, over the PCM's mass
    self.pcm_addition = 0.0    # m/s^2, what the PCM adds to our command, read back from ACCEL_NET
    self.pcm_acc_status = 0
    self.pcm_addition_jump = False  # the PCM left its standstill (11 -> 8): its integrator jumps to a floor
    self.accel_i = 0.0         # m/s^2, our integrator
    self.launch_moving_t: float | None = None  # s since the wheels turned in a launch from a stop, None outside one
    self.accel_req_hist: deque[float | None] = deque(maxlen=round(ACCEL_KI_DELAY / (DT_CTRL * 3)))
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
      self.pitch_lp.update(CC.orientationNED[1] - BODY_PITCH * CS.out.aEgo)

    if CS.pcm_acc_braking and not self.pcm_acc_braking:
      self.rebase = (CS.pcm_neutral_force - 100.) / PCM_MASS  # the PCM latches this when brake mode starts
    elif not CS.out.cruiseState.enabled:  # disengaged, the PCM asks for NEUTRAL_FORCE - 50 N: read its rebase back
      self.rebase = (CS.pcm_neutral_force - 50.) / PCM_MASS - CS.pcm_accel_net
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
      self.pcm_standstill_seen = CS.out.standstill and (self.pcm_standstill_seen or CS.pcm_acc_status == 11)
      reset_offset = CC.longActive and CS.out.standstill and not self.pcm_standstill_seen and actuators.accel <= 0.0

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
          v = CS.out.vEgo
          addition = CS.pcm_accel_net + self.rebase - self.accel_hist[0]
          # with braking not permitted and less force asked for than the PCM's floor, the readback is that floor, not an addition
          floor = (CS.pcm_neutral_force - PCM_NO_BRAKE_FLOOR) / PCM_MASS
          at_floor = not self.permit_braking and (self.accel_hist[0] + self.pcm_addition < floor or
                                                  abs(CS.pcm_accel_net + self.rebase - floor) < 0.005)
          if CC.longActive and not self.pcm_addition_jump:  # it moves slowly: faster readback changes are held off
            if not at_floor:
              step = PCM_ADDITION_RATE * DT_CTRL * 3
              self.pcm_addition += float(np.clip(addition - self.pcm_addition, -step, step))
          else:
            self.pcm_addition = addition
          self.pcm_addition_jump = False

          # our integrator: the request the car has had time to act on vs what it does; cleared at stops
          # GVC does not overshoot ego acceleration when starting from stop, but still has a similar delay
          a_ego_blended = float(np.interp(v, [1.0, 2.0], [CS.gvc, CS.out.aEgo]))
          delayed_req = self.accel_req_hist[0] if len(self.accel_req_hist) == self.accel_req_hist.maxlen else None
          self.accel_req_hist.append(accel if CC.longActive else None)
          if not CC.longActive or standstill:
            self.accel_i = 0.0
          elif delayed_req is not None and not at_floor:
            self.accel_i = float(np.clip(self.accel_i + ACCEL_KI * (delayed_req - a_ego_blended) * DT_CTRL * 3, -ACCEL_KI_LIMIT, ACCEL_KI_LIMIT))

          grade = float(np.clip(GRADE_SCALE * math.sin(self.pitch_lp.x) * ACCELERATION_DUE_TO_GRAVITY, -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
          slowing = float(np.clip(-accel / 0.3, 0., 1.))
          need = (1. - slowing) * float(np.interp(v, NEED_BP, NEED_DRIVING_V)) + slowing * float(np.interp(v, NEED_BP, NEED_SLOWING_V))
          if standstill:
            need = 0.0  # holding: just the request
          pcm_accel_cmd = accel + grade + need + self.accel_i - self.pcm_addition if CC.longActive else accel
          if launching:
            self.launch_moving_t = 0.0
          elif self.launch_moving_t is not None:
            self.launch_moving_t += DT_CTRL * 3
            if not CC.longActive or stopping or accel <= 0.0 or self.launch_moving_t > LAUNCH_BOOST_FADE:
              self.launch_moving_t = None
          if self.launch_moving_t is not None:
            boost = float(np.clip(LAUNCH_BOOST_GAIN * (accel - LAUNCH_BOOST_FROM), 0., LAUNCH_BOOST_MAX))
            pcm_accel_cmd += boost * (1. - self.launch_moving_t / LAUNCH_BOOST_FADE)
          if CC.longActive and standstill and not launching:
            pcm_accel_cmd = min(pcm_accel_cmd, STANDSTILL_ACCEL)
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
          elif CC.longActive and standstill:
            pcm_accel_cmd = min(pcm_accel_cmd, STANDSTILL_ACCEL)
        pcm_accel_cmd = float(np.clip(pcm_accel_cmd, self.params.ACCEL_MIN, self.params.ACCEL_MAX))

        if launching or (self.pcm_model and self.launch_moving_t is not None):
          self.permit_braking = False  # with it, a stopped car stays in brake mode
        elif stopping or not CC.longActive or standstill:
          self.permit_braking = True
        elif self.pcm_model:
          below_neutral = pcm_accel_cmd + self.pcm_addition - CS.pcm_neutral_force / PCM_MASS
          if below_neutral < PB_ON or at_floor:
            self.permit_braking = True
          elif below_neutral > PB_OFF:
            self.permit_braking = False
        else:  # master's rule: on the request, with hysteresis
          request = min(accel, pcm_accel_cmd)
          if request < 0.2:
            self.permit_braking = True
          elif request > 0.3:
            self.permit_braking = False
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
