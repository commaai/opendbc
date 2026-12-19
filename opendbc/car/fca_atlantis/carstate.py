from opendbc.car.common.conversions import Conversions as CV
from opendbc.can import CANDefine
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.fca_atlantis.values import DBC, CanBus, CarControllerParams

ButtonType = structs.CarState.ButtonEvent.Type

# ACC_BUTTON signals, each an independent bit
BUTTONS = {
  "CANCEL": ButtonType.cancel,
  "RESUME": ButtonType.resumeCruise,
  "SPEED_PLUS": ButtonType.accelCruise,
  "SPEED_MINUS": ButtonType.decelCruise,
  "DIST_PLUS": ButtonType.gapAdjustCruise,
  "DIST_MINUS": ButtonType.gapAdjustCruise,
}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.frame = 0
    self.CCP = CarControllerParams(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["ENGINE_3"]["GEAR"]
    self.lka_status = 0
    self.button_counter = 0
    self.button_states = dict.fromkeys(BUTTONS, False)

  def update(self, can_parsers) -> structs.CarState:
    pt_cp = can_parsers[Bus.pt]
    pt_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_FL"],
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_FR"],
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_RL"],
      pt_cp.vl["ABS_1"]["WHEEL_SPEED_RR"],
      unit=1,
    )
    ret.standstill = ret.vEgoRaw == 0

    ret.steeringAngleDeg = pt_cp.vl["EPS_1"]["STEERING_ANGLE"]
    ret.steeringRateDeg = pt_cp.vl["EPS_1"]["STEERING_RATE"]
    # DRIVER_TORQUE (torsion bar) reacts to changes in our LKA torque, but barely to steady torque. This causes
    # steeringPressed chatter, and limits fast LKA torque ramps via STEER_DRIVER_ALLOWANCE.
    ret.steeringTorque = pt_cp.vl["EPS_2"]["DRIVER_TORQUE"]
    # ret.steeringTorqueEps = ...
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.CCP.STEER_THRESHOLD, 5)
    ret.yawRate = pt_cp.vl["ABS_2"]["YAW_RATE"]
    # LKA_FAULT latches until the car is restarted
    ret.steerFaultPermanent = bool(pt_cp.vl["EPS_2"]["LKA_FAULT"])
    self.lka_status = pt_cp.vl["EPS_2"]["LKA_STATUS"]

    ret.gasPressed = pt_cp.vl["ENGINE_2"]["ACCEL_PEDAL_USER"] > 0
    ret.brakePressed = bool(pt_cp.vl["ABS_3"]["BRAKE_PEDAL_SWITCH"])
    ret.parkingBrake = bool(pt_cp.vl["BCM_3"]["PARKING_BRAKE_ENABLED"])

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(int(pt_cp.vl["ENGINE_3"]["GEAR"])))

    # CRUISE_STATUS is set for both ACC and manual (non-adaptive) cruise.
    # CRUISE_READY and CRUISE_ENGAGED both clear briefly on engage, and are both set briefly on disengage.
    ret.cruiseState.enabled = bool(pt_cam.vl["ACC_2"]["CRUISE_STATUS"])
    ret.cruiseState.available = bool(pt_cam.vl["ACC_4"]["CRUISE_READY"] or pt_cam.vl["ACC_4"]["CRUISE_ENGAGED"]) or \
                                ret.cruiseState.enabled
    ret.cruiseState.nonAdaptive = bool(pt_cam.vl["ACC_4"]["CRUISE_MANUAL"])
    ret.cruiseState.speed = pt_cam.vl["ACC_4"]["ACC_SET_SPEED_KPH"] * CV.KPH_TO_MS
    # Stock ACC resumes by itself only from stops under ~3 s. After that it needs RESUME, though no signal changes.
    ret.cruiseState.standstill = bool(pt_cam.vl["ACC_5"]["ACC_STANDSTILL"])

    ret.leftBlinker = bool(pt_cp.vl["BCM_1"]["LEFT_BLINKER"])
    ret.rightBlinker = bool(pt_cp.vl["BCM_1"]["RIGHT_BLINKER"])
    ret.buttonEvents = self.create_button_events(pt_cp)
    self.button_counter = pt_cp.vl["ACC_BUTTON"]["COUNTER"]
    # ret.espDisabled = TODO

    ret.leftBlindspot = bool(pt_cp.vl["BCM_4"]["BLIND_SPOT_LEFT"])
    ret.rightBlindspot = bool(pt_cp.vl["BCM_4"]["BLIND_SPOT_RIGHT"])

    ret.doorOpen = bool(pt_cp.vl["BCM_DOORS"]["DOOR_OPEN_FL"] or pt_cp.vl["BCM_DOORS"]["DOOR_OPEN_FR"])
    ret.seatbeltUnlatched = bool(pt_cp.vl["BCM_2"]["SEATBELT_UNBUCKLED_FL"])

    self.frame += 1
    return ret

  def create_button_events(self, pt_cp) -> list[structs.CarState.ButtonEvent]:
    events = []
    for signal, button_type in BUTTONS.items():
      pressed = bool(pt_cp.vl["ACC_BUTTON"][signal])
      if pressed != self.button_states[signal]:
        events.append(structs.CarState.ButtonEvent(pressed=pressed, type=button_type))
        self.button_states[signal] = pressed
    return events

  @staticmethod
  def get_can_parsers(CP):

    # manually configure some optional and variable-rate/edge-triggered messages
    pt_messages, cam_messages = [], []
    pt_messages += [
      ("BCM_4", 1),  # 1Hz, with extra frames when a signal changes
      ("BCM_DOORS", 2),  # 2Hz, with extra frames when a door changes
      ("ENGINE_3", 1),
    ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
    }
