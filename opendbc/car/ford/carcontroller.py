import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, apply_hysteresis, make_tester_present_msg, structs, uds
from opendbc.car.can_definitions import CanData
from opendbc.car.ford import fordcan
from opendbc.car.ford.lead import FOLLOW_TABLE, LOW_SPEED, LeadBias, LostLead, arc_range, lead_azimuth, lead_holds, lead_request, \
  ramp_set_speed
from opendbc.car.ford.values import CarControllerParams, FordFlags, CAR, RADAR_ORIENT, TRON_RADAR_ADDR, TRON_RADAR_DBC
from opendbc.car.interfaces import CarControllerBase, V_CRUISE_MAX

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert

# the extended session, then the programming session, which silences the radar (as CarInterface.init)
RADAR_SILENCE_REQUESTS = [bytes([0x02, uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL, session, 0, 0, 0, 0, 0])
                          for session in (uds.SESSION_TYPE.EXTENDED_DIAGNOSTIC, uds.SESSION_TYPE.PROGRAMMING)]
# TRON ACC cancel via 0x3E0 (feature 0x81F): restore frames once cruise has disengaged
ACC_RESTORE_MIN_FRAMES = round(0.20 / DT_CTRL)
ACC_RESTORE_MAX_FRAMES = round(1.00 / DT_CTRL)

def anti_overshoot(apply_curvature, apply_curvature_last, v_ego):
  diff = 0.1
  tau = 5  # 5s smooths over the overshoot
  dt = DT_CTRL * CarControllerParams.STEER_STEP
  alpha = 1 - np.exp(-dt / tau)

  lataccel = apply_curvature * (v_ego ** 2)
  last_lataccel = apply_curvature_last * (v_ego ** 2)
  last_lataccel = apply_hysteresis(lataccel, last_lataccel, diff)
  last_lataccel = alpha * lataccel + (1 - alpha) * last_lataccel

  output_curvature = last_lataccel / (max(v_ego, 1) ** 2)

  return float(np.interp(v_ego, [5, 10], [apply_curvature, output_curvature]))


def apply_creep_compensation(accel: float, v_ego: float) -> float:
  creep_accel = np.interp(v_ego, [1., 3.], [0.6, 0.])
  creep_accel = np.interp(accel, [0., 0.2], [creep_accel, 0.])
  accel -= creep_accel
  return float(accel)


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.CAN = fordcan.CanBus(CP)

    self.apply_curvature_last = 0
    self.anti_overshoot_curvature_last = 0
    self.accel = 0.0
    self.gas = 0.0
    self.brake_request = False
    self.main_on_last = False
    self.lkas_enabled_last = False
    self.steer_alert_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0

    # TRON radar silence
    if CP.flags & FordFlags.RADAR_SILENCE:
      self.radar_packer = CANPacker(TRON_RADAR_DBC)
    self.radar_cycle = 0
    self.clock_index_last = None
    self.lead = None
    self.lead_bias = LeadBias()
    self.lead_azimuth: float | None = None
    self.lost_lead = LostLead()
    self.lost_lead_cancel = False
    self.aeb_off_sent = False
    self.engaged_last = False
    self.v_cruise_ramp: float | None = None
    self.acc_restore_mode: int | None = None
    self.acc_cancel_frames = 0
    self.acc_restore_frames = 0
    self.acc_stale_frames = 0
    self.radar_orient = RADAR_ORIENT.get(CP.carFingerprint, 0)

  def update(self, CC, CS, now_nanos):
    can_sends = []

    actuators = CC.actuators
    hud_control = CC.hudControl

    main_on = CS.out.cruiseState.available
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw

    if self.CP.flags & FordFlags.RADAR_SILENCE:
      can_sends.extend(self.radar_silence(CC, CS))

    ### acc buttons ###
    if CC.cruiseControl.cancel or self.lost_lead_cancel:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, cancel=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, cancel=True))
    elif (CC.cruiseControl.resume or (CS.acc_hold_resume and CC.longActive and actuators.accel > 0.0)) and \
         (self.frame % CarControllerParams.BUTTONS_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, resume=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, resume=True))
    # if stock lane centering isn't off, send a button press to toggle it off
    # the stock system checks for steering pressed, and eventually disengages cruise control
    elif CS.acc_tja_status_stock_values["Tja_D_Stat"] != 0 and (self.frame % CarControllerParams.ACC_UI_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, tja_toggle=True))

    acc_cancel_sends = self.tron_acc_cancel(CC, CS) if self.CP.flags & FordFlags.TRON else []
    can_sends.extend(acc_cancel_sends)
    # automatic emergency braking off for this ignition, as the truck's menu asks it (yields to ACC cancel on 0x3E0)
    if self.CP.flags & FordFlags.RADAR_SILENCE and CS.aeb_off_request and not (self.aeb_off_sent and CS.aeb_ipmb_off) and not acc_cancel_sends:
      can_sends.append(fordcan.create_aeb_off_msg(self.packer, self.CAN, CS.pers_index))
      self.aeb_off_sent = True

    ### lateral control ###
    # send steer msg at 20Hz
    if (self.frame % CarControllerParams.STEER_STEP) == 0:
      # Bronco and some other cars consistently overshoot curv requests
      # Apply some deadzone + smoothing convergence to avoid oscillations
      if self.CP.carFingerprint in (CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_F_150_MK14, CAR.FORD_F_150_MK14_5):
        self.anti_overshoot_curvature_last = anti_overshoot(actuators.curvature, self.anti_overshoot_curvature_last, CS.out.vEgoRaw)
        apply_curvature = self.anti_overshoot_curvature_last
      else:
        apply_curvature = actuators.curvature

      # apply rate limits, curvature error limit, and clip to signal range
      current_curvature = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
      # No blending at low speed due to lack of torque wind-up and inaccurate current curvature
      if CS.out.vEgoRaw > 9:
        apply_curvature = float(np.clip(apply_curvature, current_curvature - CarControllerParams.CURVATURE_ERROR,
                                        current_curvature + CarControllerParams.CURVATURE_ERROR))
      apply_curvature = CarControllerParams.CURVATURE_LIMITS.apply_limits(apply_curvature, self.apply_curvature_last, CS.out.vEgoRaw,
                                                                          0., CC.latActive, CarControllerParams.STEER_STEP)
      self.apply_curvature_last = apply_curvature

      if self.CP.flags & FordFlags.CANFD:
        # TODO: extended mode
        # Ford uses four individual signals to dictate how to drive to the car. Curvature alone (limited to 0.02 m^-1)
        # can actuate the steering for a large portion of any lateral movements. However, in order to get further control on
        # steer actuation, the other three signals are necessary. Ford controls vehicles differently than most other makes.
        # A detailed explanation on ford control can be found here:
        # https://www.f150gen14.com/forum/threads/introducing-bluepilot-a-ford-specific-fork-for-comma3x-openpilot.24241/#post-457706
        mode = 1 if CC.latActive else 0
        counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
        can_sends.append(fordcan.create_lat_ctl2_msg(self.packer, self.CAN, mode, 0., 0., -self.apply_curvature_last, 0., counter))
      else:
        can_sends.append(fordcan.create_lat_ctl_msg(self.packer, self.CAN, CC.latActive, 0., 0., -self.apply_curvature_last, 0.))

    # send lka msg at 33Hz
    if (self.frame % CarControllerParams.LKA_STEP) == 0:
      can_sends.append(fordcan.create_lka_msg(self.packer, self.CAN))

    ### longitudinal control ###
    # send acc msg at 50Hz, not on TRON, where ACCDATA is signed
    if self.CP.openpilotLongitudinalControl and not self.CP.flags & FordFlags.TRON and (self.frame % CarControllerParams.ACC_CONTROL_STEP) == 0:
      accel = actuators.accel
      gas = accel

      if CC.longActive:
        # Compensate for engine creep at low speed.
        # Either the ABS does not account for engine creep, or the correction is very slow
        # TODO: verify this applies to EV/hybrid
        accel = apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))

      accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      gas = float(np.clip(gas, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

      # Both gas and accel are in m/s^2, accel is used solely for braking
      if not CC.longActive or gas < CarControllerParams.MIN_GAS:
        gas = CarControllerParams.INACTIVE_GAS

      # PCM applies pitch compensation to gas/accel, but we need to compensate for the brake/pre-charge bits
      accel_due_to_pitch = 0.0
      if len(CC.orientationNED) == 3:
        accel_due_to_pitch = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY

      accel_pitch_compensated = accel + accel_due_to_pitch
      if accel_pitch_compensated > 0.3 or not CC.longActive:
        self.brake_request = False
      elif accel_pitch_compensated < 0.0:
        self.brake_request = True

      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      # TODO: look into using the actuators packet to send the desired speed
      can_sends.append(fordcan.create_acc_msg(self.packer, self.CAN, CC.longActive, gas, accel, stopping, self.brake_request, v_ego_kph=V_CRUISE_MAX))

      self.accel = accel
      self.gas = gas

    ### ui ###
    # the camera's IPMA_Data and ACCDATA_3 are not replaced on TRON platforms
    stock_ui = bool(self.CP.flags & FordFlags.TRON)
    send_ui = (self.main_on_last != main_on) or (self.lkas_enabled_last != CC.latActive) or (self.steer_alert_last != steer_alert)
    # send lkas ui msg at 1Hz or if ui state changes
    if not stock_ui and ((self.frame % CarControllerParams.LKAS_UI_STEP) == 0 or send_ui):
      can_sends.append(fordcan.create_lkas_ui_msg(self.packer, self.CAN, main_on, CC.latActive, steer_alert, hud_control, CS.lkas_status_stock_values))

    # send acc ui msg at 5Hz or if ui state changes
    if hud_control.leadDistanceBars != self.lead_distance_bars_last:
      send_ui = True
      self.distance_bar_frame = self.frame

    if not stock_ui and ((self.frame % CarControllerParams.ACC_UI_STEP) == 0 or send_ui):
      show_distance_bars = self.frame - self.distance_bar_frame < 400
      can_sends.append(fordcan.create_acc_ui_msg(self.packer, self.CAN, self.CP, main_on, CC.latActive,
                                                 fcw_alert, CS.out.cruiseState.standstill, show_distance_bars,
                                                 hud_control, CS.acc_tja_status_stock_values))

    self.main_on_last = main_on
    self.lkas_enabled_last = CC.latActive
    self.steer_alert_last = steer_alert
    self.lead_distance_bars_last = hud_control.leadDistanceBars

    new_actuators = actuators.as_builder()
    new_actuators.curvature = self.apply_curvature_last
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas

    self.frame += 1
    return new_actuators, can_sends

  def radar_silence(self, CC, CS):
    can_sends = []
    actuators = CC.actuators

    # tester present keeps the radar silent
    if (self.frame % CarControllerParams.TESTER_PRESENT_STEP) == 0:
      can_sends.append(make_tester_present_msg(TRON_RADAR_ADDR, self.CAN.radar, suppress_response=True))

    # the radar still sending: no stand-in, and stock cruise as usual. At a standstill with cruise
    # off it is silenced, as at start, once a second until it goes quiet
    if CS.radar_live:
      self.lead = None
      self.lead_bias = LeadBias()
      self.lead_azimuth = None
      self.v_cruise_ramp = None
      step = self.frame % CarControllerParams.RADAR_SILENCE_STEP
      if CS.out.standstill and not CS.out.cruiseState.enabled and step in (0, 10):
        can_sends.append(CanData(TRON_RADAR_ADDR, RADAR_SILENCE_REQUESTS[step // 10], self.CAN.radar))
      self.lost_lead.update(False, actuators.accel, CS.ford_accel, CS.out.vEgo, CS.out.cruiseState.speed)
      self.lost_lead_cancel = False
      return can_sends

    # the lead, under the Ford safety mode's gates, kept for the drive: parked and never closing while openpilot or
    # cruise is disengaged, so a later engagement at any speed starts with the same lead
    lead = None
    engaged = CC.enabled and CS.out.cruiseState.enabled and not CS.out.brakePressed
    # engaging slow behind a kept lead farther than the following gap for it: a new one is born in its place
    if engaged and not self.engaged_last and CS.out.vEgo < LOW_SPEED and not lead_holds(self.lead, CS.out.vEgo, CS.acc_gap):
      self.lead = None
    self.engaged_last = engaged
    v_set = CS.acc_set_speed if CS.acc_set_speed > 0.0 else CS.out.cruiseState.speed
    self.v_cruise_ramp = ramp_set_speed(self.v_cruise_ramp, CS.out.vEgo, v_set, engaged, not CC.longActive)
    v_cruise = max(v_set, self.v_cruise_ramp)
    bias = self.lead_bias.update(self.lead, actuators.accel, CS.ford_accel, CS.out.vEgo, v_cruise,
                                 CS.acc_gap, engaged, not CC.longActive)
    aeb_off = self.aeb_off_sent and CS.aeb_off
    if (CS.pca_off or aeb_off) and CS.acc_adaptive and CS.acc_gap in FOLLOW_TABLE and not self.lost_lead_cancel:
      lead = lead_request(actuators.accel, CS.out.vEgo, v_cruise, self.lead, CS.acc_gap,
                          not CC.longActive, engaged, bias)
    if lead is not None:
      lead = lead._replace(range=arc_range(lead.range, CS.out.vEgo, CS.out.yawRate, self.radar_orient))
    self.lead = lead
    # every frame, so its rate limit runs at the frame rate; sent once a radar cycle
    self.lead_azimuth = None if lead is None else lead_azimuth(lead.range, CS.out.vEgo, CS.out.yawRate, self.radar_orient,
                                                               self.lead_azimuth)

    # cancel cruise on a lost lead or no lead (emergency braking switched on, no gap setting, too slow for a new
    # one), until it is off: openpilot disengages
    lost = self.lost_lead.update(lead is not None, actuators.accel, CS.ford_accel, CS.out.vEgo, v_cruise,
                                 not CC.longActive)
    lost = lost or (CC.longActive and lead is None)
    self.lost_lead_cancel = (self.lost_lead_cancel or lost) and CS.out.cruiseState.enabled

    # one radar cycle after each new 0x004 from the camera
    clock_index = CS.radar_clock.get('Clock_Index')
    if CS.radar_pair_seen and clock_index != self.clock_index_last:
      self.clock_index_last = clock_index
      azimuth = 0.0 if self.lead_azimuth is None else self.lead_azimuth
      can_sends.extend(fordcan.create_radar_msgs(self.radar_packer, self.CAN, self.radar_cycle, CS.radar_clock, CS.radar_motion,
                                                 CS.radar_host_motion, lead, azimuth))
      self.radar_cycle += 1
    return can_sends

  def tron_acc_cancel(self, CC, CS):
    # On TRON platforms where SCCM sits on HS2, 0x083 on FD3 never reaches PCM; toggling feature 0x81F off on bus 2
    # asks the camera to emit AccCancl_B_Rq=1 cleanly, then restores the driver's adaptive/IACC mode once cruise drops
    can_sends = []
    canceling = CC.cruiseControl.cancel or self.lost_lead_cancel
    if canceling and CS.out.cruiseState.enabled and (CS.acc_adaptive or self.acc_restore_mode is not None):
      if self.acc_restore_mode is None:
        self.acc_restore_mode = 2 if CS.iacc_on else 1
        self.acc_cancel_frames = 0
      elif self.acc_restore_frames > 0:
        self.acc_cancel_frames = 0
      if (self.acc_cancel_frames % CarControllerParams.BUTTONS_STEP) == 0:
        can_sends.append(fordcan.create_acc_mode_msg(self.packer, self.CAN, 0, CS.pers_index))
      self.acc_cancel_frames += 1
      self.acc_restore_frames = 0
      self.acc_stale_frames = 0
    elif not CS.out.cruiseState.enabled and self.acc_restore_mode is not None:
      if (self.acc_restore_frames % CarControllerParams.BUTTONS_STEP) == 0:
        can_sends.append(fordcan.create_acc_mode_msg(self.packer, self.CAN, self.acc_restore_mode, CS.pers_index))
      self.acc_restore_frames += 1
      if (self.acc_restore_frames >= ACC_RESTORE_MIN_FRAMES and CS.acc_adaptive) or self.acc_restore_frames >= ACC_RESTORE_MAX_FRAMES:
        self.acc_restore_mode = None
        self.acc_restore_frames = 0
    elif CS.out.cruiseState.enabled and not canceling and self.acc_restore_mode is not None:
      self.acc_stale_frames += 1
      if self.acc_restore_frames > 0 or self.acc_stale_frames >= ACC_RESTORE_MAX_FRAMES:
        self.acc_restore_mode = None
        self.acc_restore_frames = 0
        self.acc_stale_frames = 0
    return can_sends
