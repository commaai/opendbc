from opendbc.car import DT_CTRL, Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.interfaces import CarStateBase
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.values import DBC, CarControllerParams

GearShifter = structs.CarState.GearShifter
GEARS = {0: GearShifter.park, 1: GearShifter.reverse, 2: GearShifter.neutral, 3: GearShifter.drive}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.steering_angle_last = 0.0
    self.steering_timestamp = 0
    self.adas_lka: dict | None = None
    self.lka_received_seen = False
    self.driver_override_frames = 0
    self.driver_override = False
    self.tracking_pressed_cnt = 0
    self.tracking_override_frames = 0
    self.driver_override_tracking = False
    self.eps_torque_lagged = FirstOrderFilter(0., CarControllerParams.EPS_TORQUE_LAG, DT_CTRL)
    self.powertrain_state: dict | None = None
    self.vehicle_state: dict | None = None

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    wheel_speeds = cp.vl['WHEEL_SPEEDS']
    self.parse_wheel_speeds(ret, wheel_speeds['WHEEL_SPEED_FL'], wheel_speeds['WHEEL_SPEED_FR'],
                           wheel_speeds['WHEEL_SPEED_RL'], wheel_speeds['WHEEL_SPEED_RR'])
    ret.vEgoCluster = cp.vl['CLUSTER']['DISPLAY_SPEED'] * CV.KPH_TO_MS
    ret.standstill = ret.vEgoRaw < 0.01
    ret.yawRate = cp.vl['IMU']['YAW_RATE'] * CV.DEG_TO_RAD

    vehicle = cp.vl['VEHICLE_STATE']
    ret.gasPressed = vehicle['ACCEL_PEDAL'] > 0
    ret.brakePressed = bool(vehicle['BRAKE_PRESSED'])
    ret.gearShifter = GEARS.get(int(vehicle['GEAR']), GearShifter.unknown)
    self.vehicle_state = dict(vehicle) if cp.ts_nanos['VEHICLE_STATE']['COUNTER'] > 0 else None

    # The EPS reports unsigned steering speed.
    eps = cp.vl['EPS_STEERING']
    self.steering_timestamp = cp.ts_nanos['EPS_STEERING']['COUNTER']
    angle = eps['STEER_ANGLE']
    sign = 1.0 if angle > self.steering_angle_last else (-1.0 if angle < self.steering_angle_last else 0.0)
    ret.steeringAngleDeg = angle
    ret.steeringRateDeg = sign * eps['STEER_SPEED_ABS']
    self.steering_angle_last = angle
    ret.steeringTorqueEps = eps['STEER_TORQUE_EPS']
    driver_torque_raw = eps['STEER_TORQUE_DRIVER']
    eps_share = self.eps_torque_lagged.update(ret.steeringTorqueEps) / CarControllerParams.EPS_TORQUE_PER_DRIVER_TORQUE
    ret.steeringTorque = driver_torque_raw + eps_share
    # At high speed the EPS sets its override flag even without driver input.
    eps_override = eps['DRIVER_OVERRIDE'] and ret.vEgoRaw < 118 * CV.KPH_TO_MS
    self.driver_override_frames = self.driver_override_frames + 1 if eps_override else 0
    torque_pressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    self.driver_override = torque_pressed or self.driver_override_frames >= 2
    ret.steeringPressed = self.driver_override
    # While tracking the command, cap the estimate in the EPS's direction at the raw reading.
    # Its override flag also needs corroborating torque against the EPS.
    tracking_torque = ret.steeringTorque if ret.steeringTorque * eps_share <= 0 else \
                      (driver_torque_raw if driver_torque_raw * eps_share > 0 else 0.)
    pressed = abs(tracking_torque) > CarControllerParams.STEER_DRIVER_ALLOWANCE
    self.tracking_pressed_cnt = min(max(self.tracking_pressed_cnt + (1 if pressed else -1), 0), 11)
    opposing = tracking_torque * eps_share < 0 and abs(tracking_torque) >= CarControllerParams.OVERRIDE_OPPOSING_TORQUE
    self.tracking_override_frames = self.tracking_override_frames + 1 if eps_override and opposing else 0
    self.driver_override_tracking = self.tracking_override_frames >= 2 or self.tracking_pressed_cnt > 5
    # A missing ADAS_LKA is only a fault after the EPS has received one.
    lka_received = bool(eps['ADAS_LKA_RECEIVED'])
    self.lka_received_seen = self.lka_received_seen or lka_received
    ret.steerFaultTemporary = self.lka_received_seen and not lka_received

    body = cp.vl['BODY_CONTROL']
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, body['BLINKER_LEFT'] == 1, body['BLINKER_RIGHT'] == 1)
    ret.doorOpen = bool(body['DRIVER_DOOR_OPEN'])
    ret.seatbeltUnlatched = bool(cp.vl['SEATBELT']['DRIVER_SEATBELT_UNLATCHED'])

    # blind-spot radars: silent when stopped, so they are not timeout-checked (see get_can_parsers)
    ret.leftBlindspot = bool(cp.vl['BSD_LEFT']['OBJECT_DETECTED'])
    ret.rightBlindspot = bool(cp.vl['BSD_RIGHT']['OBJECT_DETECTED'])

    powertrain = cp.vl['POWERTRAIN_STATE']
    self.powertrain_state = dict(powertrain) if cp.ts_nanos['POWERTRAIN_STATE']['COUNTER'] > 0 else None
    camera = cp_cam.vl['ADAS_LKA']
    self.adas_lka = dict(camera) if cp_cam.ts_nanos['ADAS_LKA']['COUNTER'] > 0 else None
    ret.cruiseState.enabled = bool(powertrain['ASSIST_ENGAGED'])
    # Engaged ACC stays available through a camera accelerator override to avoid wrongCarMode.
    ret.cruiseState.available = ret.cruiseState.enabled or int(camera['ACC_STATE']) in (leapmotorcan.ACC_STATE_READY, leapmotorcan.ACC_STATE_ENGAGED)
    ret.cruiseState.speed = camera['ACC_SET_SPEED'] * CV.KPH_TO_MS
    ret.cruiseState.speedCluster = ret.cruiseState.speed
    # openpilot longitudinal handles resuming from the camera hold itself.
    ret.cruiseState.standstill = ret.cruiseState.enabled and ret.standstill and not self.CP.openpilotLongitudinalControl
    ret.stockFcw = bool(cp_cam.vl['ROAD_SIGNS']['FCW'])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [("BSD_LEFT", float('nan')), ("BSD_RIGHT", float('nan'))], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
