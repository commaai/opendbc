import copy

from opendbc.can.parser import CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gac.values import DBC, CarControllerParams

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

GEAR_MAP = {4: GearShifter.park, 3: GearShifter.reverse, 2: GearShifter.neutral, 1: GearShifter.drive}
SPEED_BUTTONS = {1: ButtonType.accelCruise, 2: ButtonType.decelCruise}
DISTANCE_BUTTONS = {0xB: ButtonType.gapAdjustCruise, 0xE: ButtonType.gapAdjustCruise}
LEVER_BUTTONS = {0xB4: ButtonType.setCruise, 0xE1: ButtonType.cancel}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.steering_angle_last = 0.
    self.speed_btn = 0
    self.distance_btn = 0xA
    self.lever = 0xF0
    self.lkas_cmd = {}
    self.set_speed = 0.

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.main]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # speed
    self.parse_wheel_speeds(ret,
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_FL'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_FR'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_RL'],
      cp.vl['WHEEL_SPEEDS']['WHEEL_SPEED_RR'],
    )
    ret.standstill = ret.vEgoRaw < 0.01
    ret.yawRate = cp.vl['YAW_ACCEL']['YAW_RATE'] * CV.DEG_TO_RAD

    # pedals
    ret.gasPressed = cp.vl['PEDALS']['GAS_PEDAL'] > 0
    ret.brakePressed = bool(cp.vl['BRAKE_STATUS']['BRAKE_PRESSED'])
    ret.brakeHoldActive = bool(cp.vl['WHEEL_SPEEDS']['AUTO_HOLD_ACTIVE'])

    # steering: the EPS rate has no sign, take it from the angle change (same as Leapmotor)
    angle = cp.vl['EPS_STEERING']['STEER_ANGLE']
    sign = 1. if angle > self.steering_angle_last else (-1. if angle < self.steering_angle_last else 0.)
    self.steering_angle_last = angle
    ret.steeringAngleDeg = angle
    ret.steeringRateDeg = sign * cp.vl['EPS_STEERING']['STEER_RATE_ABS']
    ret.steeringTorque = cp.vl['EPS_STEERING']['STEER_TORQUE_DRIVER']
    ret.steeringTorqueEps = cp.vl['EPS_STEERING']['STEER_TORQUE_EPS']
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    # 0x80 following, 0x40 standby, 0xC0 LKA refused: latches until the next ignition cycle (seen after the driver fought a 0x80 command)
    ret.steerFaultTemporary = cp.vl['EPS_STEERING']['EPS_LKA_STATE_A'] == 0xC0

    # gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl['GEAR_STATUS']['GEAR']), GearShifter.unknown)

    # body
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl['BODY_LIGHTS']['LEFT_BLINKER'] == 1,
                                                                      cp.vl['BODY_LIGHTS']['RIGHT_BLINKER'] == 1)
    ret.doorOpen = bool(cp.vl['BODY_LIGHTS']['DOOR_OPEN_DRIVER'])
    ret.parkingBrake = cp.vl['EPB_STATUS']['EPB_STATE'] == 5
    ret.seatbeltUnlatched = bool(cp.vl['SRS_STATUS']['SEATBELT_DRIVER_UNLATCHED'])

    # cruise, from the camera
    ret.cruiseState.available = bool(cp_cam.vl['LKAS_CMD']['LKAS_FLAGS_ACC_AVAILABLE'])
    ret.cruiseState.enabled = bool(cp_cam.vl['LKAS_CMD']['LKAS_FLAGS_ACC_ENGAGED'])
    if ret.cruiseState.enabled:
      # the field holds the set speed only while ACC_STATUS is 0x60 (0xA0 while it changes, cluster speed before)
      if cp_cam.vl['ACC_HUD']['ACC_STATUS'] == 0x60:
        self.set_speed = cp_cam.vl['ACC_HUD']['SET_SPEED_OR_CLUSTER_SPEED'] * CV.KPH_TO_MS
      ret.cruiseState.speed = self.set_speed
      # 6: stopped for a few seconds, stock ACC only resumes on the gas pedal
      ret.cruiseState.standstill = cp_cam.vl['LKAS_CMD']['ACC_STATE'] == 6
    else:
      self.set_speed = 0.
      ret.vEgoCluster = cp_cam.vl['ACC_HUD']['SET_SPEED_OR_CLUSTER_SPEED'] * CV.KPH_TO_MS
    # only copy a frame the camera really sent: the panda accepts nothing else (see safety gac.h)
    self.lkas_cmd = copy.copy(cp_cam.vl['LKAS_CMD']) if cp_cam.ts_nanos['LKAS_CMD']['COUNTER'] else {}
    # the camera's lane departure correction while openpilot is off; the panda hands it the EPS (see safety gac.h)
    ret.stockLkas = cp_cam.vl['LKAS_CMD']['LKAS_STATE'] == 0x80

    # blind spot, from the camera (it fuses the rear corner radars and drives the mirror lamps)
    bsd = cp_cam.vl['CAM_BSD']
    ret.leftBlindspot = bool(bsd['BSD_LEFT_OBJECT'] or bsd['BSD_LEFT_WARNING'])
    ret.rightBlindspot = bool(bsd['BSD_RIGHT_OBJECT'] or bsd['BSD_RIGHT_WARNING'])

    # buttons
    prev_speed_btn, prev_distance_btn, prev_lever = self.speed_btn, self.distance_btn, self.lever
    self.speed_btn = int(cp.vl['WHEEL_BUTTONS']['SPEED_BTN'])
    self.distance_btn = int(cp.vl['WHEEL_BUTTONS']['DISTANCE_BTN'])
    self.lever = int(cp.vl['COLUMN_STALK']['ACC_LEVER'])
    ret.buttonEvents = [
      *create_button_events(self.speed_btn, prev_speed_btn, SPEED_BUTTONS),
      *create_button_events(self.distance_btn, prev_distance_btn, DISTANCE_BUTTONS, unpressed_btn=0xA),
      *create_button_events(self.lever, prev_lever, LEVER_BUTTONS, unpressed_btn=0xF0),
    ]
    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
