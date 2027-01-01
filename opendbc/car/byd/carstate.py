import copy

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.byd.values import DBC, CarControllerParams as CCP
from opendbc.car.interfaces import CarStateBase

GearShifter = structs.CarState.GearShifter

# BYD gear enum from DRIVE_STATE.GEAR
GEAR_MAP = {
  1: GearShifter.park,
  2: GearShifter.reverse,
  3: GearShifter.neutral,
  4: GearShifter.drive,
}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.lkas_hud = {}
    self.eps_steering = False
    self.eps_fault_frames = 0
    self.eps_sat_frames = 0
    self.pcm_buttons_counter = 0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # speed. WHEELSPEED_CLEAN is 0.069 kph/bit (see the comment on 0x1F0 in the DBC); the
    # 0.1 kph/bit it was originally decoded with overstated speed by 1.45x.
    speed_kph = cp.vl["WHEELSPEED_CLEAN"]["WHEELSPEED_CLEAN"]
    ret.vEgoRaw = speed_kph * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = speed_kph < 0.1

    # The cluster reads ~7% high relative to true speed (the usual speedometer bias), so take
    # the dash's own value rather than vEgo for the number shown to the driver. METER_SPEED is
    # whole kph; it reads 0 whenever WHEELSPEED_CLEAN is 0.
    ret.vEgoCluster = cp.vl["METER_SPEED"]["CLUSTER_SPEED"] * CV.KPH_TO_MS

    # steering wheel. steeringTorque is the driver's and steeringTorqueEps the motor's; these were
    # the other way round, and the override thresholds were applied to STEER_MODULE_2's
    # DRIVER_EPS_TORQUE, which does not see a steady hold (see the comment in values.py).
    # An override is only reported, never acted on here: the car controller drops the angle request
    # while the driver is fighting the EPS. This also set steeringDisengage, which disengaged
    # openpilot on driver torque - something no brand in opendbc but Tesla does.
    eps = cp.vl["STEERING_TORQUE"]
    ret.steeringAngleDeg = cp.vl["STEER_MODULE_2"]["STEER_ANGLE_2"]
    ret.steeringTorque = eps["DRIVER_TORQUE"]
    ret.steeringTorqueEps = eps["MAIN_TORQUE"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CCP.STEER_DRIVER_OVERRIDE, 5)

    # Whether the EPS is executing our angle command. LKS_PREPARED is 0 only while it is, so it is
    # not a fault flag on its own - it is also 1 whenever we aren't requesting - but the car
    # controller knows what it asked for and uses this to notice that the EPS has stopped.
    was_steering = self.eps_steering
    self.eps_steering = int(eps["LKS_PREPARED"]) == 0

    # The driver overpowering the EPS looks like it dropping out of LKA having been at its
    # MAIN_TORQUE limit; a normal disengage drops out with MAIN_TORQUE at 0. Report that for 2 s so
    # the driver is told steering is unavailable rather than inferring it from a saturation warning.
    # The EPS zeroes MAIN_TORQUE as it drops out, so the saturation is only visible in the frames
    # before the transition and has to be held: testing it on the transition frame, as this first
    # did, fired on 0 of 335969 samples over a drive that contained four such drop-outs.
    if abs(ret.steeringTorqueEps) >= CCP.EPS_TORQUE_SATURATED:
      self.eps_sat_frames = CCP.EPS_SAT_HOLD_FRAMES
    self.eps_sat_frames = max(self.eps_sat_frames - 1, 0)
    if was_steering and not self.eps_steering and self.eps_sat_frames > 0:
      self.eps_fault_frames = CCP.EPS_FAULT_HOLD_FRAMES
    self.eps_fault_frames = max(self.eps_fault_frames - 1, 0)
    ret.steerFaultTemporary = self.eps_fault_frames > 0

    # The stock MCU sends PCM_BUTTONS on bus 0 and our button spoof has to continue its counter
    # (see create_buttons). Our own transmissions come back on bus 0x80, not bus 0, so this only
    # ever sees the MCU's.
    self.pcm_buttons_counter = int(cp.vl["PCM_BUTTONS"]["COUNTER"])

    # gas / brake
    ret.gasPressed = cp.vl["DRIVE_STATE"]["RAW_THROTTLE"] > 0
    ret.brakePressed = bool(cp.vl["DRIVE_STATE"]["BRAKE_PRESSED"])

    # gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl["DRIVE_STATE"]["GEAR"]), GearShifter.unknown)

    # blinkers
    ret.leftBlinker = bool(cp.vl["STALKS"]["LEFT_BLINKER"])
    ret.rightBlinker = bool(cp.vl["STALKS"]["RIGHT_BLINKER"])

    # blind spot monitor
    ret.leftBlindspot = cp.vl["BSD_RADAR"]["LEFT_APPROACH"] != 0
    ret.rightBlindspot = cp.vl["BSD_RADAR"]["RIGHT_APPROACH"] != 0

    # doors / belt
    ret.doorOpen = any((
      cp.vl["METER_CLUSTER"]["FRONT_LEFT_DOOR"],
      cp.vl["METER_CLUSTER"]["FRONT_RIGHT_DOOR"],
      cp.vl["METER_CLUSTER"]["BACK_LEFT_DOOR"],
      cp.vl["METER_CLUSTER"]["BACK_RIGHT_DOOR"],
    ))
    ret.seatbeltUnlatched = not bool(cp.vl["METER_CLUSTER"]["SEATBELT_DRIVER"])

    # cruise state: ACC messages come from camera bus on Atto 3
    # ACC_STATE: 0=OFF, 2=ACC_ON (available), 3=ACC_ACTIVE (enabled), 5=FORCE_ACCEL, 7=ERROR
    ret.cruiseState.speed = cp_cam.vl["ACC_HUD_ADAS"]["SET_SPEED"] * CV.KPH_TO_MS
    acc_state = int(cp_cam.vl["ACC_HUD_ADAS"]["ACC_STATE"])
    ret.cruiseState.available = acc_state in (2, 3, 5)
    ret.cruiseState.enabled = acc_state in (3, 5)
    ret.cruiseState.standstill = bool(cp_cam.vl["ACC_CMD"]["STANDSTILL_STATE"])

    # forward stock LKAS HUD
    self.lkas_hud = copy.copy(cp_cam.vl["LKAS_HUD_ADAS"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
