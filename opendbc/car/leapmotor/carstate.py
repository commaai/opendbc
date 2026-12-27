from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.values import DBC, CarControllerParams

GearShifter = structs.CarState.GearShifter
GEARS = {0: GearShifter.park, 1: GearShifter.reverse, 2: GearShifter.neutral, 3: GearShifter.drive}


def get_adas_values(camera: dict) -> dict:
  # Stock ACC and warnings share ADDC_83 with our steering command.
  return {s: camera[s] for s in (
    "addc_acc_fun_type", "addc_acc_mode", "addc_driveoff_request", "addc_dec_to_stop", "addc_acc_available",
    "fsc_iacc_speed_change_request", "addc_acc_target_acc", "addc_acc_target_acc_vd", "addc_acc_recording_pulse",
    "addc_vehicle_speed_ctl_vd", "addc_vehicle_speed_ctl", "addc_acc_epb_req", "addc_acc_vehicle_direct_ctl",
    "addc_acc_vehicle_direct_ctl_vd", "addc_acc_hold_sts", "addc_acc_avh_req", "addc_acc_vlc_ctl_req", "addc_acc_ovrd_sts",
    "addc_ab_alevel", "addc_ab_aavailable", "addc_aw_blevel", "addc_aw_bavailable", "addc_esp_prefill",
    "addc_aeb_mode", "addc_aeb_available", "addc_aeb_target_dec", "addc_aeb_de_mode", "addc_laeb_mode", "addc_raeb_mode",
    "addc_fctb_mode", "addc_rctb_mode", "addc_rctb_available", "addc_raeb_available", "addc_meb_available", "addc_target_decel",
    "addc_lk_amode", "fsc_lka_warning_type", "fsc_lka_escape_level", "fsc_lka_recording_pulse", "addc_ldw_req",
    "fsc_lateral_control_mode", "addc_lka_dil_mode",
  )}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.steering_angle_last = 0.0
    self.steering_timestamp = 0
    self.camera_timestamp = 0
    self.camera_counter = 0
    # Before the first camera frame, use the B10's inactive startup values.
    self.adas_lka = {
      "addc_acc_target_acc": 0, "addc_acc_target_acc_vd": 1, "addc_vehicle_speed_ctl_vd": 1,
      "addc_acc_vehicle_direct_ctl_vd": 1, "addc_aeb_target_dec": 0, "fsc_lateral_control_mode": 0,
    }
    self.camera_aeb = False
    self.steer_loopback: dict | None = None
    self.steer_loopback_timestamp = 0
    self.lateral_available_seen = False
    self.steering_pressed = False
    self.driver_override_frames = 0
    self.driver_override = False
    self.powertrain_state: dict | None = None

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    wheel_speeds = cp.vl['IBC_184']
    self.parse_wheel_speeds(ret, wheel_speeds['ibc_fl_wheel_speed_kph'], wheel_speeds['ibc_fr_wheel_speed_kph'],
                           wheel_speeds['ibc_rl_wheel_speed_kph'], wheel_speeds['ibc_rr_wheel_speed_kph'])
    ret.vEgoCluster = cp.vl['CLUSTER']['DISPLAY_SPEED'] * CV.KPH_TO_MS
    ret.standstill = ret.vEgoRaw == 0
    imu = cp.vl['ACU_233']
    if not imu['acu_yaw_rate_valid']:
      ret.yawRate = imu['acu_yaw_rate'] * CV.DEG_TO_RAD

    vehicle = cp.vl['VCU_B6']
    ret.gasPressed = vehicle['vcu_throttle_position'] > 0
    ret.brakePressed = bool(vehicle['vcu_brake_pedal_sts'])
    ret.gearShifter = GEARS.get(int(vehicle['vcu_gear_level_pos_sts']), GearShifter.unknown)

    # The EPS reports unsigned steering speed.
    eps = cp.vl['EPS_18D']
    timestamp = cp.ts_nanos['EPS_18D']['COUNTER']
    angle = eps['eps_steer_wheel_angle']
    sign = 1.0 if angle > self.steering_angle_last else (-1.0 if angle < self.steering_angle_last else 0.0)
    ret.steeringAngleDeg = angle
    ret.steeringRateDeg = sign * eps['eps_steer_wheel_rot_spd']
    self.steering_angle_last = angle
    ret.steeringTorque = eps['eps_steering_torque']
    ret.steeringTorqueEps = eps['eps_motor_torque']
    # A lane-change nudge needs less torque than a takeover.
    # The V35 valid-data flags are zero for valid measurements.
    invalid = bool(eps['eps_steering_torque_valid_data'] or eps['eps_steering_angle_valid_data'])
    if timestamp != self.steering_timestamp:
      self.steering_timestamp = timestamp
      torque = abs(ret.steeringTorque)
      self.steering_pressed = self.update_steering_pressed(torque > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
      self.driver_override_frames = self.driver_override_frames + 1 if torque > CarControllerParams.DRIVER_OVERRIDE_TORQUE else 0
    ret.steeringPressed = self.steering_pressed and not invalid
    self.driver_override = invalid or self.driver_override_frames >= 3 or eps['eps_lateral_not_available_reason'] == 2
    ret.steerFaultPermanent = bool(eps['eps_fault'] or eps['eps_failure_sts'])
    available = bool(eps['eps_lateral_available'])
    self.lateral_available_seen |= available
    ret.steerFaultTemporary = invalid or (self.lateral_available_seen and not available)

    body = cp.vl['HPCBCM_290']
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, body['bcm_turn_left_ctrl'] == 1, body['bcm_turn_right_ctrl'] == 1)
    ret.doorOpen = any(body[f'bcm_{door}_door_sts'] for door in ('driver', 'fl', 'fr', 'rl', 'rr', 'back'))
    ret.seatbeltUnlatched = cp.vl['ACU_2A3']['acu_fl_seat_belt_r_st'] != 0

    # The blind-spot radars stop transmitting at standstill.
    ret.leftBlindspot = bool(cp.vl['BSD_LEFT']['OBJECT_DETECTED'])
    ret.rightBlindspot = bool(cp.vl['BSD_RIGHT']['OBJECT_DETECTED'])

    powertrain = cp.vl['VCU_B7']
    self.powertrain_state = dict(powertrain) if cp.ts_nanos['VCU_B7']['COUNTER'] > 0 else None
    camera = cp_cam.vl['ADDC_83']
    self.camera_timestamp = cp_cam.ts_nanos['ADDC_83']['COUNTER']
    if self.camera_timestamp:
      self.camera_counter = int(camera["COUNTER"])
      self.adas_lka = get_adas_values(camera)
    self.camera_aeb = leapmotorcan.stock_aeb(camera)
    ret.accFaulted = camera['addc_acc_mode'] == 7
    ret.cruiseState.enabled = bool(powertrain['vcu_acc_active_sts'])
    # Engaged ACC stays available through a camera accelerator override to avoid wrongCarMode.
    ret.cruiseState.available = ret.cruiseState.enabled or int(camera['addc_acc_mode']) in (leapmotorcan.ACC_STATE_READY, leapmotorcan.ACC_STATE_ENGAGED)
    # The camera reports the dash setpoint. Stock ACC holds 49 km/h at about 47.2 km/h wheel speed.
    ret.cruiseState.speedCluster = camera['addc_vehicle_speed_ctl'] * CV.KPH_TO_MS
    ret.cruiseState.speed = ret.cruiseState.speedCluster / 1.038
    ret.cruiseState.standstill = ret.cruiseState.enabled and ret.standstill and not leapmotorcan.driveoff_allowed(camera)
    brakes = cp.vl['IBC_185']
    ret.stockAeb = self.camera_aeb or bool(brakes['ibc_aeb_active'] or brakes['ibc_low_aeb_active'])
    ret.stockFcw = bool(cp_cam.vl['ROAD_SIGNS']['FCW'])

    loopback = can_parsers[Bus.loopback]
    self.steer_loopback_timestamp = loopback.ts_nanos['ADDC_83']['COUNTER']
    self.steer_loopback = loopback.vl['ADDC_83'] if self.steer_loopback_timestamp else None

    return ret

  @staticmethod
  def get_can_parsers(CP):
    dbc = DBC[CP.carFingerprint][Bus.pt]
    return {
      Bus.pt: CANParser(dbc, [("BSD_LEFT", float('nan')), ("BSD_RIGHT", float('nan'))], 0),
      Bus.cam: CANParser(dbc, [("ADDC_83", 50)], 2),
      Bus.loopback: CANParser(dbc, [("ADDC_83", float('nan'))], 128),
    }
