import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs, uds
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mazda.radar_session import RADAR_CONFIRM_SILENCE, RADAR_STOCK_FRESH, RadarSession
from opendbc.car.mazda.values import DBC, LKAS_LIMITS

ButtonType = structs.CarState.ButtonEvent.Type
CAMERA_FRESH_FRAMES = 150  # CAM_LANEINFO is about 2 Hz
CAMERA_SETTLE_FRAMES = 100  # 1 s after the forward camera finishes booting


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["GEAR"]["GEAR"]

    self.crz_btns_counter = 0
    self.acc_active_last = False
    self.lkas_allowed_speed = False

    self.distance_button = 0
    self.accel_button = 0
    self.decel_button = 0

    self.radar = RadarSession()
    self.radar_age = RADAR_STOCK_FRESH
    self.main_bus_age = RADAR_STOCK_FRESH
    self.camera_age = CAMERA_FRESH_FRAMES
    self.camera_settled_frames = 0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["FL"],
      cp.vl["WHEEL_SPEEDS"]["FR"],
      cp.vl["WHEEL_SPEEDS"]["RL"],
      cp.vl["WHEEL_SPEEDS"]["RR"],
    )

    # Match panda speed reading
    speed_kph = cp.vl["ENGINE_DATA"]["SPEED"]
    ret.standstill = speed_kph <= .1

    can_gear = int(cp.vl["GEAR"]["GEAR"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    ret.genericToggle = bool(cp.vl["BLINK_INFO"]["HIGH_BEAMS"])
    ret.leftBlindspot = cp.vl["BSM"]["LEFT_BS_STATUS"] != 0
    ret.rightBlindspot = cp.vl["BSM"]["RIGHT_BS_STATUS"] != 0
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(40, cp.vl["BLINK_INFO"]["LEFT_BLINK"] == 1,
                                                                      cp.vl["BLINK_INFO"]["RIGHT_BLINK"] == 1)

    ret.steeringAngleDeg = cp.vl["STEER"]["STEER_ANGLE"]
    ret.steeringTorque = cp.vl["STEER_TORQUE"]["STEER_TORQUE_SENSOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > LKAS_LIMITS.STEER_THRESHOLD

    ret.steeringTorqueEps = cp.vl["STEER_TORQUE"]["STEER_TORQUE_MOTOR"]
    ret.steeringRateDeg = cp.vl["STEER_RATE"]["STEER_ANGLE_RATE"]

    ret.brakePressed = cp.vl["PEDALS"]["BRAKE_ON"] == 1

    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["DRIVER_SEATBELT"] == 0
    ret.doorOpen = any([cp.vl["DOORS"]["FL"], cp.vl["DOORS"]["FR"],
                        cp.vl["DOORS"]["BL"], cp.vl["DOORS"]["BR"]])

    # TODO: this should be from 0 - 1.
    ret.gasPressed = cp.vl["ENGINE_DATA"]["PEDAL_GAS"] > 0

    # Either due to low speed or hands off
    lkas_blocked = cp.vl["STEER_RATE"]["LKAS_BLOCK"] == 1

    if self.CP.minSteerSpeed > 0:
      # LKAS is enabled at 52kph going up and disabled at 45kph going down
      # wait for LKAS_BLOCK signal to clear when going up since it lags behind the speed sometimes
      if speed_kph > LKAS_LIMITS.ENABLE_SPEED and not lkas_blocked:
        self.lkas_allowed_speed = True
      elif speed_kph < LKAS_LIMITS.DISABLE_SPEED:
        self.lkas_allowed_speed = False
    else:
      self.lkas_allowed_speed = True

    if self.CP.openpilotLongitudinalControl:
      self.update_radar_state(cp, cp_cam)
      ret.cruiseState.available = self.radar_ready and self.cruise_armed
      ret.cruiseState.enabled = self.radar_ready and self.cruise_engaged
      # PEDALS.STANDSTILL is wheel standstill. The planner must be able to leave stopping before the car moves.
      ret.accFaulted = self.radar.failed or (self.radar.replacing and self.radar_age == 0)
    else:
      # TODO: the signal used for available seems to be the adaptive cruise signal, instead of the main on
      #       it should be used for carState.cruiseState.nonAdaptive instead
      ret.cruiseState.available = cp.vl["CRZ_CTRL"]["CRZ_AVAILABLE"] == 1
      ret.cruiseState.enabled = cp.vl["CRZ_CTRL"]["CRZ_ACTIVE"] == 1
      ret.cruiseState.standstill = cp.vl["PEDALS"]["STANDSTILL"] == 1
    ret.cruiseState.speed = cp.vl["CRZ_EVENTS"]["CRZ_SPEED"] * CV.KPH_TO_MS

    # stock lkas should be on
    # TODO: is this needed?
    ret.invalidLkasSetting = cp_cam.vl["CAM_LANEINFO"]["LANE_LINES"] == 0

    if ret.cruiseState.enabled:
      if not self.lkas_allowed_speed and self.acc_active_last:
        self.low_speed_alert = True
      else:
        self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    # Check if LKAS is disabled due to lack of driver torque when all other states indicate
    # it should be enabled (steer lockout). Don't warn until we actually get lkas active
    # and lose it again, i.e, after initial lkas activation
    ret.steerFaultTemporary = self.lkas_allowed_speed and lkas_blocked

    self.acc_active_last = ret.cruiseState.enabled

    self.crz_btns_counter = cp.vl["CRZ_BTNS"]["CTR"]

    # camera signals
    self.cam_lkas = cp_cam.vl["CAM_LKAS"]
    self.cam_laneinfo = cp_cam.vl["CAM_LANEINFO"]
    ret.steerFaultPermanent = cp_cam.vl["CAM_LKAS"]["ERR_BIT_1"] == 1

    # cruise control button events: distance, inc, and dec
    prev_distance_button = self.distance_button
    prev_accel_button = self.accel_button
    prev_decel_button = self.decel_button
    self.distance_button = cp.vl["CRZ_BTNS"]["DISTANCE_LESS"]
    self.accel_button = cp.vl["CRZ_BTNS"]["RES"]
    self.decel_button = cp.vl["CRZ_BTNS"]["SET_M"]

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.accel_button, prev_accel_button, {1: ButtonType.accelCruise}),
      *create_button_events(self.decel_button, prev_decel_button, {1: ButtonType.decelCruise}),
    ]

    return ret

  def update_radar_state(self, cp, cp_cam):
    self.radar_age = 0 if cp.vl_all["CRZ_INFO"]["CTR"] or cp.vl_all["CRZ_CTRL"]["CRZ_ACTIVE"] else self.radar_age + 1
    self.main_bus_age = 0 if cp.vl_all["ENGINE_DATA"]["SPEED"] else self.main_bus_age + 1
    self.camera_age = 0 if cp_cam.vl_all["CAM_LANEINFO"]["NO_ERR_BIT"] else self.camera_age + 1
    camera = cp_cam.vl["CAM_LANEINFO"]
    camera_fresh = self.camera_age < CAMERA_FRESH_FRAMES
    settled = camera_fresh and not (camera["NO_ERR_BIT"] or camera["ERR_BIT"])
    self.camera_settled_frames = self.camera_settled_frames + 1 if settled else 0
    self.hbc_request = camera_fresh and bool(camera["BIT2"])

    self.radar_response = None
    response = cp.vl_all["RADAR_UDS_RESPONSE"]
    for pci, sid, sub, nrc in zip(response["PCI"], response["SID"], response["SUB"], response["NRC"], strict=True):
      if pci == 6 and sid == 0x50 and sub == uds.SESSION_TYPE.PROGRAMMING:
        self.radar_response = True
      elif pci == 3 and sid == 0x7f and sub == uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL and nrc != 0x78:
        self.radar_response = False

    self.cruise_engaged = bool(cp.vl["PEDALS"]["ACC_ACTIVE"])
    self.cruise_armed = self.cruise_engaged or bool(cp.vl["PEDALS"]["ACC_OFF"])
    self.radar_ready = self.radar.replacing and self.radar_age >= RADAR_CONFIRM_SILENCE and self.main_bus_age < RADAR_STOCK_FRESH
    self.body_hold = cp.vl["EPB"]["HOLD_STATE"] == 3 or bool(cp.vl["GEAR"]["BRAKE_HOLD"])

  @staticmethod
  def get_can_parsers(CP):
    pt_messages = [("CRZ_INFO", math.nan), ("CRZ_CTRL", math.nan), ("RADAR_UDS_RESPONSE", math.nan)] if CP.openpilotLongitudinalControl else []
    cam_messages = [("CAM_LANEINFO", 2)] if CP.openpilotLongitudinalControl else []
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, 2),
    }
