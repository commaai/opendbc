import math
from collections import deque
import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_vm
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


def get_safety_CP():
  # the safety model's vehicle-model limits are computed for this platform
  from opendbc.car.leapmotor.interface import CarInterface
  return CarInterface.get_non_essential_params("LEAPMOTOR_B10")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.apply_angle_last = 0.
    self.lcc_ramp = leapmotorcan.LCC_RAMP_IDLE
    self.blended_lcc_ramp = leapmotorcan.LCC_RAMP_IDLE
    self.steer_angle_history: deque[float | None] = deque(maxlen=CarControllerParams.BLEND_ANGLE_DELAY_FRAMES)
    self.blend_samples = 0
    self.lat_active_last = False
    self.VM = VehicleModel(get_safety_CP())
    self.adas_lka_idle = leapmotorcan.decode_adas_lka_idle()
    self.ramp_boost = 0
    self.tap_frames = 0  # frames of the current resume tap, 0 when not tapping
    self.tap_released_frames = 0
    self.tap_cooldown = 0

  def update_ramp_boost(self, lat_active: bool, CS) -> int:
    if not lat_active or CS.out.vEgoRaw * 3.6 > CarControllerParams.RAMP_BOOST_MAX_SPEED:
      return 0
    behind = abs(self.apply_angle_last - CS.out.steeringAngleDeg)
    eps_torque = abs(CS.out.steeringTorqueEps)
    boost = self.ramp_boost
    if eps_torque >= CarControllerParams.RAMP_BOOST_EPS_TORQUE_BACK or behind < CarControllerParams.RAMP_BOOST_CAUGHT_UP:
      boost -= 1
    elif behind > CarControllerParams.RAMP_BOOST_LAG and eps_torque < CarControllerParams.RAMP_BOOST_EPS_TORQUE_HOLD:
      boost += 1
    return min(max(boost, 0), leapmotorcan.LCC_RAMP_STEPS_MAX - leapmotorcan.LCC_RAMP_STEPS_MIN)

  def update_steer_blend(self, lat_active: bool, CS, now_nanos: int) -> bool:
    if not lat_active:
      self.steer_angle_history.clear()
      self.blend_samples = 0
      self.blended_lcc_ramp = self.lcc_ramp
      return False

    params = CarControllerParams
    eps_fresh = CS.steering_timestamp > 0 and 0 <= now_nanos - CS.steering_timestamp < params.BLEND_MAX_EPS_AGE_NS
    delayed_angle = self.steer_angle_history[0] if len(self.steer_angle_history) == params.BLEND_ANGLE_DELAY_FRAMES else None
    departing = (eps_fresh and delayed_angle is not None and CS.out.vEgoRaw >= params.BLEND_MIN_SPEED * CV.KPH_TO_MS and
                 abs(CS.out.steeringTorque) >= params.BLEND_MIN_DRIVER_TORQUE and
                 abs(CS.out.steeringAngleDeg - delayed_angle) >= params.BLEND_MIN_ANGLE_ERROR)
    self.blend_samples = min(self.blend_samples + 1, params.BLEND_MIN_SAMPLES) if departing else 0
    return eps_fresh

  def long_accel(self, CC, camera_lka: dict) -> float | None:
    # Stock ACC owns engagement and accelerator override.
    if not (self.CP.openpilotLongitudinalControl and CC.longActive and int(camera_lka["ACC_STATE"]) == leapmotorcan.ACC_STATE_ENGAGED):
      return None
    accel = float(np.clip(CC.actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    camera_accel = float(camera_lka["ACC_ACCEL_REQ"])
    if camera_accel <= CarControllerParams.STOCK_BRAKE_PASSTHROUGH:
      accel = min(accel, camera_accel)
    return accel

  def resume_tap(self, CC, CS) -> bool:
    camera = CS.adas_lka
    acc_state = int(camera["ACC_STATE"]) if camera is not None else None
    can_tap = (self.CP.openpilotLongitudinalControl and CC.longActive and not CC.cruiseControl.cancel and
               CC.actuators.accel > CarControllerParams.RESUME_TAP_MIN_ACCEL and CS.vehicle_state is not None and
               CS.out.gearShifter == structs.CarState.GearShifter.drive and not CS.out.brakePressed and not CS.out.gasPressed)
    if self.tap_frames > 0:
      if acc_state == leapmotorcan.ACC_STATE_NOT_READY:
        self.tap_released_frames += 1
      done = (self.tap_released_frames >= CarControllerParams.RESUME_TAP_RELEASED_FRAMES or
              self.tap_frames >= CarControllerParams.RESUME_TAP_MAX_FRAMES or
              not can_tap or CS.out.vEgoRaw > CarControllerParams.RESUME_TAP_MAX_SPEED or
              acc_state not in (leapmotorcan.ACC_STATE_ENGAGED, leapmotorcan.ACC_STATE_NOT_READY))
      if done:
        self.tap_frames = 0
        self.tap_cooldown = CarControllerParams.RESUME_TAP_COOLDOWN_FRAMES
        return False
      self.tap_frames += 1
      return True

    if self.tap_cooldown > 0:
      self.tap_cooldown -= 1
      return False

    holding = (camera is not None and acc_state == leapmotorcan.ACC_STATE_ENGAGED and
               abs(float(camera["ACC_ACCEL_REQ"]) - CarControllerParams.CAMERA_HOLD_ACCEL) < 0.01)
    if can_tap and holding and CS.out.standstill:
      self.tap_frames = 1
      self.tap_released_frames = 0
      return True
    return False

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []
    tracking = (self.lat_active_last and
                abs(self.apply_angle_last - CS.out.steeringAngleDeg) < CarControllerParams.OVERRIDE_TRACKING_ERROR)
    lat_active = CC.latActive and not (CS.driver_override_tracking if tracking else CS.driver_override)
    # Start re-engagement near the requested angle and within the limit panda will accept.
    if lat_active and not self.lat_active_last:
      lat_active = abs(actuators.steeringAngleDeg - CS.out.steeringAngleDeg) < CarControllerParams.TAKE_BACK_MAX_ANGLE_ERROR
      if CS.out.vEgoRaw > 1.:
        max_angle = get_max_angle_vm(CS.out.vEgoRaw, self.VM, CarControllerParams)
        lat_active = lat_active and abs(CS.out.steeringAngleDeg) < max_angle - 1.0

    steer_frame = self.frame % CarControllerParams.STEER_STEP == 0
    eps_fresh = self.update_steer_blend(lat_active, CS, now_nanos)
    if steer_frame:
      camera_lka = CS.adas_lka if CS.adas_lka is not None else self.adas_lka_idle
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
                                                          CS.out.steeringAngleDeg, lat_active, CarControllerParams, self.VM)
      lat_accel = self.VM.calc_curvature(math.radians(self.apply_angle_last), CS.out.vEgoRaw, 0.) * CS.out.vEgoRaw ** 2
      self.ramp_boost = self.update_ramp_boost(lat_active, CS)
      ramp_target = leapmotorcan.lcc_ramp_target(lat_accel, CS.out.vEgoRaw * 3.6, self.ramp_boost)
      self.lcc_ramp = leapmotorcan.lcc_ramp_next(self.lcc_ramp, lat_active, ramp_target)
      if lat_active and self.lat_active_last:
        blend_target = self.lcc_ramp
        min_effort = leapmotorcan.LCC_RAMP_IDLE - leapmotorcan.LCC_RAMP_STEP * leapmotorcan.LCC_RAMP_STEPS_MIN
        if self.blend_samples >= CarControllerParams.BLEND_MIN_SAMPLES and blend_target <= min_effort:
          blend_target = min(blend_target + leapmotorcan.LCC_RAMP_STEP * CarControllerParams.BLEND_REDUCTION_STEPS, min_effort)
        # Keep the original ramp as a reference and recover through the same effort ladder.
        self.blended_lcc_ramp = max(self.lcc_ramp, leapmotorcan.lcc_ramp_next(self.blended_lcc_ramp, True, blend_target))
      else:
        self.blended_lcc_ramp = self.lcc_ramp
      can_sends.append(leapmotorcan.create_steering_control(self.packer, camera_lka, self.apply_angle_last, lat_active,
                                                             self.blended_lcc_ramp, self.long_accel(CC, camera_lka)))

    if lat_active:
      self.steer_angle_history.append(self.apply_angle_last if eps_fresh else None)

    if steer_frame and CC.cruiseControl.cancel and CS.powertrain_state is not None:
      can_sends.append(leapmotorcan.create_cancel(self.packer, CS.powertrain_state))

    # Send resume taps at the same 100 Hz as VEHICLE_STATE.
    if self.resume_tap(CC, CS):
      can_sends.append(leapmotorcan.create_accel_tap(self.packer, CS.vehicle_state, CarControllerParams.RESUME_TAP_PEDAL))

    self.lat_active_last = lat_active
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
