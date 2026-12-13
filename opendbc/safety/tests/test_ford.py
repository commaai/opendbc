#!/usr/bin/env python3
import numpy as np
import random
import struct
import unittest

import opendbc.safety.tests.common as common
from opendbc.can import CANParser
from opendbc.car.lateral import MAX_LATERAL_ACCEL, MAX_LATERAL_JERK
from opendbc.car.ford.values import FordSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

MSG_BrakeSysFeatures = 0x415       # RX from ABS, for vehicle speed
MSG_EngVehicleSpThrottle2 = 0x202  # RX from PCM, for second vehicle speed
MSG_Yaw_Data_FD1 = 0x91            # RX from RCM, for yaw rate
MSG_Steering_Data_FD1 = 0x083      # TX by OP, various driver switches and LKAS/CC buttons
MSG_ACCDATA = 0x186                # TX by OP, ACC controls
MSG_ACCDATA_3 = 0x18A              # TX by OP, ACC/TJA user interface
MSG_Lane_Assist_Data1 = 0x3CA      # TX by OP, Lane Keep Assist
MSG_LateralMotionControl = 0x3D3   # TX by OP, Lateral Control message
MSG_LateralMotionControl2 = 0x3D6  # TX by OP, alternate Lateral Control message
MSG_IPMA_Data = 0x3D8              # TX by OP, IPMA and LKAS user interface
MSG_Personality_Data_FD1 = 0x3E0   # TX by OP on bus 2, adaptive cruise off to cancel and back on
MSG_Lead_Request = 0x540           # TX by OP on bus 3, the made-up lead the safety mode adds to the radar's frame
MSG_MRR_Detection_017 = 0x130      # RX from the front radar, first 64-byte frame answered with the made-up lead
MSG_MRR_Detection_018 = 0x131      # RX from the front radar, fallback frame 1
MSG_MRR_Detection_021 = 0x134      # RX from the front radar, last 64-byte fallback frame (0x130..0x134)

# the made-up lead's slot: the last of the six 9-byte detections of 0x130..0x134, signals _06 in FORD_CADS_64
LEAD_SLOT = 45
# the lead's bounds in the radar's raw units (FORD_CADS_64 CAN_DET_*): range 2 to 120 m, range rate -14.5 to +5 m/s,
# azimuth within 0.35 rad of straight ahead
LEAD_RANGE = (128, 7680)
LEAD_RANGE_RATE = (7264, 8512)
LEAD_AZIMUTH = (7282, 9106)
LEAD_REQUEST_TIMEOUT = 100000  # us
PCA_TIMEOUT = 250000           # us


class Buttons:
  CANCEL = 0
  RESUME = 1
  TJA_TOGGLE = 2


# Ford safety has four different configurations tested here:
#  * CAN with openpilot longitudinal
#  * CAN FD with stock longitudinal
#  * CAN FD with openpilot longitudinal
#  * CAN FD with stock longitudinal on the 2026 F-150 (TRON), which sends 16-byte frames

class TestFordSafetyBase(common.CarSafetyTest):
  DBC = "ford_lincoln_base_pt"
  SAFETY_MODEL = CarParams.SafetyModel.ford

  STANDSTILL_THRESHOLD = 1
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                                 MSG_LateralMotionControl2, MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                               MSG_LateralMotionControl2, MSG_IPMA_Data]}

  STEER_MESSAGE = 0

  # Curvature control limits
  DEG_TO_CAN = 50000   # CAN units per rad/m
  MAX_CURVATURE = 0.02 # rad/m, 1000 CAN units
  MAX_CURVATURE_ERROR = 0.002         # rad/m, 100 CAN units
  CURVATURE_ERROR_MIN_SPEED = 10.0    # m/s
  LATERAL_FREQUENCY = 20              # Hz, for per-frame jerk limit

  lat_ctl_frame = 0

  def _get_max_curvature_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) + 1

  def _get_max_curvature_delta_can(self, speed):
    fudged_speed = max(speed - 1.0, 1.0)
    return int(MAX_LATERAL_JERK / (fudged_speed * fudged_speed) / self.LATERAL_FREQUENCY * self.DEG_TO_CAN) + 1

  def _get_max_curvature_delta_relaxed_can(self, speed):
    # flipped fudge, this is the least movement toward the error bounds safety requires
    fudged_speed = speed + 1.0
    return int(MAX_LATERAL_JERK / (fudged_speed * fudged_speed) / self.LATERAL_FREQUENCY * self.DEG_TO_CAN) - 1

  def _get_max_curvature_relaxed_can(self, speed):
    # flipped fudge, safety never requires commanding more curvature than openpilot can send
    fudged_speed = speed + 1.0
    max_curvature_accel_can = int(MAX_LATERAL_ACCEL / (fudged_speed * fudged_speed) * self.DEG_TO_CAN) - 1
    return min(max_curvature_accel_can, round(self.MAX_CURVATURE * self.DEG_TO_CAN))

  def _set_prev_desired_angle(self, t):
    t = round(t * self.DEG_TO_CAN)
    self.safety.set_desired_curvature_last(t)

  def _reset_curvature_measurement(self, curvature, speed):
    for _ in range(6):
      self._rx(self._speed_msg(speed))
      self._rx(self._speed_msg_2(speed))
      self._rx(self._yaw_rate_msg(curvature, speed))

  # Driver brake pedal
  def _user_brake_msg(self, brake: bool):
    # brake pedal and cruise state share same message, so we have to send
    # the other signal too
    enable = self.safety.get_controls_allowed()
    values = {
      "BpedDrvAppl_D_Actl": 2 if brake else 1,
      "CcStat_D_Actl": 5 if enable else 0,
    }
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  # ABS vehicle speed
  def _speed_msg(self, speed: float):
    values = {"Veh_V_ActlBrk": speed * 3.6, "VehVActlBrk_D_Qf": 3}
    return self.packer.make_can_msg_safety("BrakeSysFeatures", 0, values)

  # PCM vehicle speed
  def _speed_msg_2(self, speed: float):
    # Ford relies on speed for driver curvature limiting, so it checks two sources
    values = {"Veh_V_ActlEng": speed * 3.6, "VehVActlEng_D_Qf": 3}
    return self.packer.make_can_msg_safety("EngVehicleSpThrottle2", 0, values)

  # Standstill state
  def _vehicle_moving_msg(self, speed: float):
    values = {"VehStop_D_Stat": 1 if speed <= self.STANDSTILL_THRESHOLD else random.choice((0, 2, 3))}
    return self.packer.make_can_msg_safety("DesiredTorqBrk", 0, values)

  RX_QUALITY_FLAGS = {
    "BrakeSysFeatures": {"VehVActlBrk_D_Qf": (3,)},
    "EngVehicleSpThrottle2": {"VehVActlEng_D_Qf": (3,)},
    "Yaw_Data_FD1": {"VehYawWActl_D_Qf": (3,)},
  }

  # Current curvature
  def _yaw_rate_msg(self, curvature: float, speed: float):
    values = {"VehYaw_W_Actl": curvature * speed, "VehYawWActl_D_Qf": 3}
    return self.packer.make_can_msg_safety("Yaw_Data_FD1", 0, values)

  # Drive throttle input
  def _user_gas_msg(self, gas: float):
    values = {"ApedPos_Pc_ActlArb": gas}
    return self.packer.make_can_msg_safety("EngVehicleSpThrottle", 0, values)

  # Cruise status
  def _pcm_status_msg(self, enable: bool):
    # brake pedal and cruise state share same message, so we have to send
    # the other signal too
    brake = self.safety.get_brake_pressed_prev()
    values = {
      "BpedDrvAppl_D_Actl": 2 if brake else 1,
      "CcStat_D_Actl": 5 if enable else 0,
    }
    return self.packer.make_can_msg_safety("EngBrakeData", 0, values)

  def test_enable_control_allowed_from_queue_assist(self):
    msg = self.packer.make_can_msg_safety("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 4})
    self.assertTrue(self._rx(msg))
    self.assertTrue(self.safety.get_controls_allowed())

  # LKAS command
  def _lkas_command_msg(self, action: int):
    values = {
      "LkaActvStats_D2_Req": action,
    }
    return self.packer.make_can_msg_safety("Lane_Assist_Data1", 0, values)

  # LCA command
  def _lat_ctl_msg(self, enabled: bool, path_offset: float, path_angle: float, curvature: float, curvature_rate: float,
                   increment_timer: bool = True):
    if increment_timer:
      self.safety.set_timer(self.lat_ctl_frame * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.lat_ctl_frame += 1
    if self.STEER_MESSAGE == MSG_LateralMotionControl:
      values = {
        "LatCtl_D_Rq": 1 if enabled else 0,
        "LatCtlPathOffst_L_Actl": path_offset,     # Path offset [-5.12|5.11] meter
        "LatCtlPath_An_Actl": path_angle,          # Path angle [-0.5|0.5235] radians
        "LatCtlCurv_NoRate_Actl": curvature_rate,  # Curvature rate [-0.001024|0.00102375] 1/meter^2
        "LatCtlCurv_No_Actl": curvature,           # Curvature [-0.02|0.02094] 1/meter
      }
      return self.packer.make_can_msg_safety("LateralMotionControl", 0, values)
    elif self.STEER_MESSAGE == MSG_LateralMotionControl2:
      values = {
        "LatCtl_D2_Rq": 1 if enabled else 0,
        "LatCtlPathOffst_L_Actl": path_offset,     # Path offset [-5.12|5.11] meter
        "LatCtlPath_An_Actl": path_angle,          # Path angle [-0.5|0.5235] radians
        "LatCtlCrv_NoRate2_Actl": curvature_rate,  # Curvature rate [-0.001024|0.001023] 1/meter^2
        "LatCtlCurv_No_Actl": curvature,           # Curvature [-0.02|0.02094] 1/meter
      }
      return self.packer.make_can_msg_safety("LateralMotionControl2", 0, values)

  # Cruise control buttons
  def _acc_button_msg(self, button: int, bus: int):
    values = {
      "CcAslButtnCnclPress": 1 if button == Buttons.CANCEL else 0,
      "CcAsllButtnResPress": 1 if button == Buttons.RESUME else 0,
      "TjaButtnOnOffPress": 1 if button == Buttons.TJA_TOGGLE else 0,
    }
    return self.packer.make_can_msg_safety("Steering_Data_FD1", bus, values)

  def test_rx_hook_speed_mismatch(self):
    for speed in np.arange(0, 40, 0.5):
      for speed_delta in np.arange(-5, 5, 0.1):
        speed_2 = round(max(speed + speed_delta, 0), 1)
        self._rx(self._speed_msg(speed))
        self._rx(self._speed_msg_2(speed_2))
        self.safety.set_controls_allowed(True)
        self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))

        within_delta = common.speeds_within_delta(speed, speed_2)
        self.assertEqual(self.safety.get_controls_allowed(), within_delta)

  def test_angle_measurements(self):
    """Tests rx hook correctly parses the curvature measurement from the vehicle speed and yaw rate"""
    for speed in np.arange(0.5, 40, 0.5):
      for curvature in np.arange(0, self.MAX_CURVATURE * 2, 2e-3):
        self._rx(self._speed_msg(speed))
        for c in (curvature, -curvature, 0, 0, 0, 0):
          self._rx(self._yaw_rate_msg(c, speed))

        self.assertEqual(self.safety.get_curvature_meas_min(), round(-curvature * self.DEG_TO_CAN))
        self.assertEqual(self.safety.get_curvature_meas_max(), round(curvature * self.DEG_TO_CAN))

        self._rx(self._yaw_rate_msg(0, speed))
        self.assertEqual(self.safety.get_curvature_meas_min(), round(-curvature * self.DEG_TO_CAN))
        self.assertEqual(self.safety.get_curvature_meas_max(), 0)

        self._rx(self._yaw_rate_msg(0, speed))
        self.assertEqual(self.safety.get_curvature_meas_min(), 0)
        self.assertEqual(self.safety.get_curvature_meas_max(), 0)

  def test_max_lateral_acceleration(self):
    # Ford CAN FD can achieve a higher max lateral acceleration than CAN so we limit curvature based on speed
    max_curvature_can = round(self.MAX_CURVATURE * self.DEG_TO_CAN)
    for speed in np.arange(0, 40, 0.5):
      max_can = min(self._get_max_curvature_can(speed), max_curvature_can)
      for offset in (-5, -1, 0, 1, 5):
        curvature_can = max_can + offset
        curvature = curvature_can / self.DEG_TO_CAN

        for sign in (-1, 1):
          signed_curvature = sign * curvature
          self.safety.set_controls_allowed(True)
          self._set_prev_desired_angle(signed_curvature)
          self._reset_curvature_measurement(signed_curvature, speed)

          should_tx = abs(curvature_can) <= max_can
          self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, 0, signed_curvature, 0)))

  def test_steer_allowed(self):
    path_offsets = np.arange(-5.12, 5.11, 2.5).round()
    path_angles = np.arange(-0.5, 0.5235, 0.25).round(1)
    curvature_rates = np.arange(-0.001024, 0.00102375, 0.001).round(3)
    curvatures = np.arange(-0.02, 0.02094, 0.01).round(2)

    for speed in (self.CURVATURE_ERROR_MIN_SPEED - 1,
                  self.CURVATURE_ERROR_MIN_SPEED + 1):
      max_curvature_can = self._get_max_curvature_can(speed)
      for controls_allowed in (True, False):
        for steer_control_enabled in (True, False):
          for path_offset in path_offsets:
            for path_angle in path_angles:
              for curvature_rate in curvature_rates:
                for curvature in curvatures:
                  self.safety.set_controls_allowed(controls_allowed)
                  self._set_prev_desired_angle(curvature)
                  self._reset_curvature_measurement(curvature, speed)

                  should_tx = path_offset == 0 and path_angle == 0 and curvature_rate == 0
                  # when request bit is 0, only allow curvature of 0 since the signal range
                  # is not large enough to enforce it tracking measured
                  should_tx = should_tx and (controls_allowed if steer_control_enabled else curvature == 0)
                  should_tx = should_tx and abs(round(curvature * self.DEG_TO_CAN)) <= max_curvature_can

                  with self.subTest(controls_allowed=controls_allowed, steer_control_enabled=steer_control_enabled,
                                    path_offset=float(path_offset), path_angle=float(path_angle), curvature_rate=float(curvature_rate),
                                    curvature=float(curvature)):
                    self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(steer_control_enabled, path_offset, path_angle, curvature, curvature_rate)))

  def test_curvature_rate_limits(self):
    """
    When the curvature error is exceeded, commanded curvature must start moving towards meas respecting rate limits.
    Since safety allows higher rate limits to avoid false positives, we need to allow a lower rate to move towards meas.
    """
    self.safety.set_controls_allowed(True)
    # safety fudges the speed (1 m/s) and rate limits (1 CAN unit) to avoid false positives
    small_curvature = 1 / self.DEG_TO_CAN  # significant small amount of curvature to cross boundary

    for speed in np.arange(0, 40, 0.5):
      curvature_accel_limit = self._get_max_curvature_can(speed) / self.DEG_TO_CAN
      limit_command = speed > self.CURVATURE_ERROR_MIN_SPEED
      # ensure our limits match the safety's rounded limits
      # lateral jerk is symmetric, so the wind up and wind down limits are the same
      max_delta = self._get_max_curvature_delta_can(speed) / self.DEG_TO_CAN
      max_delta_relaxed = self._get_max_curvature_delta_relaxed_can(speed) / self.DEG_TO_CAN

      up_cases = (self.MAX_CURVATURE_ERROR * 2, [
        (not limit_command, 0, 0),
        (not limit_command, 0, max_delta_relaxed - small_curvature),
        (True, 0, max_delta_relaxed),
        (True, 0, max_delta),
        (False, 0, max_delta + small_curvature),
        # stay at boundary limit
        (True, self.MAX_CURVATURE_ERROR - small_curvature, self.MAX_CURVATURE_ERROR - small_curvature),
        # 1 unit below boundary limit
        (not limit_command, self.MAX_CURVATURE_ERROR - small_curvature * 2, self.MAX_CURVATURE_ERROR - small_curvature * 2),
        # shouldn't allow command to move outside the boundary limit if last was inside
        (not limit_command, self.MAX_CURVATURE_ERROR - small_curvature, self.MAX_CURVATURE_ERROR - small_curvature * 2),
      ])

      down_cases = (self.MAX_CURVATURE - self.MAX_CURVATURE_ERROR * 2, [
        (not limit_command, self.MAX_CURVATURE, self.MAX_CURVATURE),
        (not limit_command, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta_relaxed + small_curvature),
        (True, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta_relaxed),
        (True, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta),
        (False, self.MAX_CURVATURE, self.MAX_CURVATURE - max_delta - small_curvature),
      ])

      # the driver can hold a curvature openpilot may not command, safety must never require moving past
      # the most it can send: the lower of the lateral acceleration limit and what the EPS accepts
      max_curvature_relaxed = self._get_max_curvature_relaxed_can(speed) / self.DEG_TO_CAN
      # safety fudges the speed down for the accel check and up for the cap, so the last command can sit above the cap
      max_curvature_allowed_can = min(self._get_max_curvature_can(speed), round(self.MAX_CURVATURE * self.DEG_TO_CAN))
      winds_down_within_jerk = (max_curvature_allowed_can - self._get_max_curvature_relaxed_can(speed) <=
                                self._get_max_curvature_delta_can(speed))
      relaxed_cases = (self.MAX_CURVATURE * 2, [
        (True, max_curvature_relaxed, max_curvature_relaxed),
        (not limit_command, max_curvature_relaxed, max_curvature_relaxed - small_curvature),
        # no longer requiring the command to wind towards meas doesn't stop rate limiting it winding away
        (winds_down_within_jerk, max_curvature_allowed_can / self.DEG_TO_CAN, max_curvature_relaxed),
      ])

      for sign in (-1, 1):
        for angle_meas, cases in (up_cases, down_cases, relaxed_cases):
          self._reset_curvature_measurement(sign * angle_meas, speed)
          for should_tx, initial_curvature, desired_curvature in cases:

            # at low speeds one frame of jerk exceeds the curvature signal, so the should_tx=False cases will rightly not fail.
            # assert we never drop a case at a speed where the curvature error is enforced
            if abs(desired_curvature) > self.MAX_CURVATURE:
              self.assertLess(speed, self.CURVATURE_ERROR_MIN_SPEED)
              continue

            # can not send if the curvature is above the max lateral acceleration
            should_tx = should_tx and abs(desired_curvature) <= curvature_accel_limit

            self._set_prev_desired_angle(sign * initial_curvature)
            self.assertEqual(should_tx, self._tx(self._lat_ctl_msg(True, 0, 0, sign * desired_curvature, 0)))

    # the newest speed sample gates the check, not the whole sample window
    max_error = self.MAX_CURVATURE_ERROR + small_curvature * 2
    for sign in (-1, 1):
      self._reset_curvature_measurement(0, self.CURVATURE_ERROR_MIN_SPEED - 1)
      self._rx(self._speed_msg(self.CURVATURE_ERROR_MIN_SPEED + 1))
      self._set_prev_desired_angle(sign * self.MAX_CURVATURE_ERROR)
      self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, sign * max_error, 0)))

  def test_curvature_violation(self):
    # If violation occurs, curvature cmd is blocked until reset to 0
    self.safety.set_controls_allowed(True)
    speed = 25.
    max_delta_can = self._get_max_curvature_delta_can(speed)
    self._reset_curvature_measurement(0, speed)

    self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0))
    over_curvature = (max_delta_can + 5) / self.DEG_TO_CAN
    for _ in range(20):
      self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, over_curvature, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0)))

    # prev tracks the commanded curvature on a passing tx (not reset to 0 every frame)
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, max_delta_can / self.DEG_TO_CAN, 0)))
    self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 2 * max_delta_can / self.DEG_TO_CAN, 0)))

  def test_rt_limits(self):
    # send rate is limited over a rolling 250ms window split into two half-interval buckets
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(0, 0)
    max_rt_msgs = int(self.LATERAL_FREQUENCY * common.RT_INTERVAL / 1e6 * 1.2 + 1)
    half = common.RT_INTERVAL // 2

    # too many messages within one window is blocked
    self.safety.set_timer(0)
    for i in range(max_rt_msgs * 2):
      self.assertEqual(i <= max_rt_msgs, self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # shift the overflow into the previous bucket
    self.safety.set_timer(half)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # previous bucket still counts within the half interval
    self.safety.set_timer(half + 2 * common.RT_INTERVAL // 5)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

    # both buckets clear after a full interval
    self.safety.set_timer(half + common.RT_INTERVAL)
    self.assertFalse(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))
    self.safety.set_timer(half + 2 * common.RT_INTERVAL)
    for _ in range(max_rt_msgs):
      self.assertTrue(self._tx(self._lat_ctl_msg(True, 0, 0, 0, 0, increment_timer=False)))

  def test_prevent_lkas_action(self):
    self.safety.set_controls_allowed(1)
    self.assertFalse(self._tx(self._lkas_command_msg(1)))

    self.safety.set_controls_allowed(0)
    self.assertFalse(self._tx(self._lkas_command_msg(1)))

  def test_acc_buttons(self):
    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for enabled in (True, False):
        self._rx(self._pcm_status_msg(enabled))
        self.assertTrue(self._tx(self._acc_button_msg(Buttons.TJA_TOGGLE, 2)))

    for allowed in (0, 1):
      self.safety.set_controls_allowed(allowed)
      for bus in (0, 2):
        self.assertEqual(allowed, self._tx(self._acc_button_msg(Buttons.RESUME, bus)))

    for enabled in (True, False):
      self._rx(self._pcm_status_msg(enabled))
      for bus in (0, 2):
        self.assertEqual(enabled, self._tx(self._acc_button_msg(Buttons.CANCEL, bus)))

  def test_no_reply(self):
    # the reply is the TRON longitudinal variant's only
    tron_long = FordSafetyFlags.TRON | FordSafetyFlags.LONG_CONTROL
    if (self.SAFETY_PARAM & tron_long) == tron_long:
      raise unittest.SkipTest("the reply's variant")
    msg = common.make_msg(1, MSG_MRR_Detection_017, dat=bytes(range(64)))
    self.assertFalse(self.safety.safety_reply_hook(msg, libsafety_py.ffi.new("CANPacket_t *")))


class TestFordCANFDStockSafety(TestFordSafetyBase):
  SAFETY_PARAM = FordSafetyFlags.CANFD

  STEER_MESSAGE = MSG_LateralMotionControl2

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl2, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                               MSG_IPMA_Data]}


class TestFordCANFDTronSafety(TestFordCANFDStockSafety):
  DBC = "ford_lincoln_base_pt_tron_generated"
  SAFETY_PARAM = FordSafetyFlags.CANFD | FordSafetyFlags.TRON

  # ACCDATA_3 and IPMA_Data stay the camera's; Personality_Data_FD1 on bus 2 cancels ACC via camera
  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_Lane_Assist_Data1, 0], [MSG_LateralMotionControl2, 0],
    [MSG_Personality_Data_FD1, 2],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_Lane_Assist_Data1, MSG_LateralMotionControl2)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_Lane_Assist_Data1, MSG_LateralMotionControl2]}

  def test_zero_tail(self):
    # bytes 8-15 of the lane messages must be zero
    for msg in (self._lat_ctl_msg(False, 0, 0, 0, 0), self._lkas_command_msg(0)):
      self.assertTrue(self._tx(msg))
      msg[0].data[8] = 1
      self.assertFalse(self._tx(msg))

  def _lead_request_msg(self, rng: int, range_rate: int, azimuth: int, tail: int = 0):
    # raw values, as the safety mode compares them
    return common.make_msg(3, MSG_Lead_Request, dat=struct.pack(">HHHH", rng, range_rate, azimuth, tail))

  def _pca_msg(self, on: bool):
    return self.packer.make_can_msg_safety("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 1 if on else 0})

  def _radar_msg(self, addr: int, slot_taken: bool = False, bus: int = 1, length: int = 64, seed: int = 0):
    # six detections of random bytes, then zeros as on the truck
    dat = bytearray(random.Random(seed).randbytes(54) + bytes(10))
    dat[LEAD_SLOT] = (dat[LEAD_SLOT] & 0xFE) | int(slot_taken)
    return common.make_msg(bus, addr, dat=bytes(dat[:length]))

  def _full_radar_msg(self, addr: int, ranges, seed: int = 0):
    # six detections of random bytes with the given raw ranges (None: an empty slot), the rest valid
    msg = self._radar_msg(addr, seed=seed)
    for k, rng in enumerate(ranges):
      o = 9 * k
      msg[0].data[o] = (msg[0].data[o] & 0xFE) | int(rng is not None)
      if rng is not None:
        msg[0].data[o + 3] = (rng >> 6) & 0xFF
        msg[0].data[o + 4] = ((rng << 2) & 0xFC) | (msg[0].data[o + 4] & 0x03)
    return msg

  def _reply(self, msg):
    reply = libsafety_py.ffi.new("CANPacket_t *")
    send_reply = self.safety.safety_reply_hook(msg, reply)
    return send_reply, reply

  def _acc_mode_msg(self, config: int, op: int = 2, feature: int = 0x81F, pers_index: int = 4,
                    tail: int = 0, bus: int = 2, low_bits: int = 0):
    byte4 = ((pers_index & 0x7) << 5) | ((op & 0x7) << 2) | (low_bits & 0x3)
    return common.make_msg(bus, MSG_Personality_Data_FD1, dat=struct.pack(">HHB", feature, config, byte4) + tail.to_bytes(3, "big"))

  def _ticks(self, n: int):
    for _ in range(n):
      self.safety.safety_tick()

  def test_no_lead_without_longitudinal(self):
    if self.SAFETY_PARAM & FordSafetyFlags.LONG_CONTROL:
      raise unittest.SkipTest("the lead is for openpilot longitudinal")
    self._ticks(2)
    self.safety.set_controls_allowed(True)
    self._rx(self._pcm_status_msg(True))
    self._rx(self._pca_msg(False))
    self.assertEqual(0, self.safety.safety_a.setup.current_safety_config.rx_event_msgs_len)
    self.assertFalse(self._tx(self._acc_mode_msg(0, feature=0x840)))
    self.assertFalse(self._tx(self._lead_request_msg(2560, 8128, 8194)))
    for addr in (MSG_MRR_Detection_017, MSG_MRR_Detection_018):
      self.assertFalse(self._reply(self._radar_msg(addr))[0])

  def test_acc_mode_cancel(self):
    # adaptive cruise (0x81F) off is allowed only while cruise is engaged; back on (1 adaptive, 2 intelligent) only
    # after off was sent and cruise has dropped, until the next engagement
    self._rx(self._pcm_status_msg(False))
    for cfg in (0, 1, 2):
      self.assertFalse(self._tx(self._acc_mode_msg(cfg)))

    # engaged: off allowed for any profile index; on still blocked
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self._tx(self._acc_mode_msg(1)))
    self.assertFalse(self._tx(self._acc_mode_msg(2)))
    for pers_index in range(8):
      self.assertTrue(self._tx(self._acc_mode_msg(0, pers_index=pers_index)))
    self.assertFalse(self._tx(self._acc_mode_msg(1)))
    self.assertFalse(self._tx(self._acc_mode_msg(2)))

    # malformed frames rejected while engaged
    for kwargs in ({"feature": 0x81E}, {"op": 0}, {"op": 1}, {"low_bits": 1}, {"low_bits": 2},
                   {"tail": 0x010000}, {"tail": 0x000100}, {"tail": 0x000001}, {"bus": 0}, {"bus": 1}):
      self.assertFalse(self._tx(self._acc_mode_msg(0, **kwargs)), kwargs)

    # disengaged after off was sent: on (1 or 2) allowed, off and malformed payloads rejected
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self._tx(self._acc_mode_msg(0)))
    for cfg in (1, 2):
      for pers_index in range(8):
        self.assertTrue(self._tx(self._acc_mode_msg(cfg, pers_index=pers_index)))
    for kwargs in ({"config": 3}, {"feature": 0x81E}, {"op": 0}, {"low_bits": 1}, {"tail": 0x000001}):
      self.assertFalse(self._tx(self._acc_mode_msg(**{"config": 1, **kwargs})), kwargs)

    # next engagement clears the restore permission
    self._rx(self._pcm_status_msg(True))
    self._rx(self._pcm_status_msg(False))
    self.assertFalse(self._tx(self._acc_mode_msg(1)))
    self.assertFalse(self._tx(self._acc_mode_msg(2)))

    # packed through the DBC as the car code does; a stale byte past the 8-byte frame is ignored
    self._rx(self._pcm_status_msg(True))
    msg_off = self.packer.make_can_msg_safety("Personality_Data_FD1", 2, {
      "MsgCntrDsplyOp_D_Rq": 2, "MsgCntrFeatNoRq": 0x81F, "MsgCntrFeatConfigRq": 0, "MsgCntrPersIndex_D_Rq": 4,
    })
    msg_off[0].data[8] = 1
    self.assertTrue(self._tx(msg_off))
    self._rx(self._pcm_status_msg(False))
    msg_on = self.packer.make_can_msg_safety("Personality_Data_FD1", 2, {
      "MsgCntrDsplyOp_D_Rq": 2, "MsgCntrFeatNoRq": 0x81F, "MsgCntrFeatConfigRq": 1, "MsgCntrPersIndex_D_Rq": 4,
    })
    msg_on[0].data[8] = 1
    self.assertTrue(self._tx(msg_on))

class TestFordCANFDTronLongitudinalSafety(TestFordCANFDTronSafety):
  SAFETY_PARAM = FordSafetyFlags.CANFD | FordSafetyFlags.TRON | FordSafetyFlags.LONG_CONTROL

  # ACCDATA is signed, the camera's is passed through
  TX_MSGS = TestFordCANFDTronSafety.TX_MSGS + [[MSG_Lead_Request, 3]]

  # a lead 40 m ahead, closing at 1 m/s, 0.02 rad to the side
  LEAD = (2560, 8128, 8246)

  def _lead_ready(self, lead=LEAD):
    self.safety.set_controls_allowed(True)
    self._rx(self._pca_msg(False))
    self.assertTrue(self._tx(self._lead_request_msg(*lead)))

  def _assert_lead_reply(self, msg, send_reply, reply, lead=LEAD, slot=5):
    self.assertTrue(send_reply)
    self.assertEqual((reply[0].addr, reply[0].bus, reply[0].data_len_code, reply[0].extended, reply[0].fd),
                     (msg[0].addr, msg[0].bus, msg[0].data_len_code, msg[0].extended, msg[0].fd))
    received, sent = bytes(msg[0].data), bytes(reply[0].data)
    start = 9 * slot
    # every byte outside the slot is the received one, the slot's unused bits 65-71 too
    self.assertEqual(received[:start], sent[:start])
    self.assertEqual(received[start + 9:], sent[start + 9:])
    self.assertEqual(received[start + 8] & 0xFE, sent[start + 8] & 0xFE)
    # the unnamed bits 57-64 clear
    self.assertEqual(0, sent[start + 7] & 0xFE)
    self.assertEqual(0, sent[start + 8] & 0x01)

    # the slot as the public radar DBC reads it
    n = str(17 + (msg[0].addr - MSG_MRR_Detection_017))
    name = f"MRR_Detection_0{n}"
    parser = CANParser("FORD_CADS_64", [(name, 20)], 1)
    parser.update([(0, [(reply[0].addr, sent[:64], 1)])])
    det = {k.removeprefix("CAN_").removesuffix(f"_{n}_0{slot + 1}"): v for k, v in parser.vl[name].items()
           if k.endswith(f"_{n}_0{slot + 1}")}
    rng, range_rate, azimuth = lead
    self.assertEqual(det, {
      "DET_VALID_LEVEL": 1, "DET_AMPLITUDE": 6, "SCAN_INDEX_2LSB": 0, "DET_CONFID_AZIMUTH": 0, "DET_ND_TARGET": 0,
      "DET_HOST_VEH_CLUTTER": 0, "DET_SUPER_RES_TARGET": 0,
      "DET_RANGE": rng * 0.015625, "DET_RANGE_RATE": range_rate * 0.015625 - 128,
      "DET_AZIMUTH": det["DET_AZIMUTH"],
    })
    self.assertAlmostEqual(det["DET_AZIMUTH"], azimuth * 0.0003834 - 3.1416, places=6)

  def test_lead_reply(self):
    self._lead_ready()
    for seed in range(20):
      msg = self._radar_msg(MSG_MRR_Detection_017, seed=seed)
      self._assert_lead_reply(msg, *self._reply(msg))

  def test_lead_overwrites_whole_empty_slot(self):
    # an empty slot with every other bit set
    self._lead_ready()
    msg = self._radar_msg(MSG_MRR_Detection_017)
    msg[0].data[LEAD_SLOT:LEAD_SLOT + 9] = b"\xfe" + b"\xff" * 8
    send_reply, reply = self._reply(msg)
    self._assert_lead_reply(msg, send_reply, reply)

  def test_lead_physical_request(self):
    # the request at the bounds, packed from physical values as the car code does
    lead_packer = common.CANPackerSafety("ford_lincoln_base_pt_tron_generated")
    for rng, range_rate, azimuth in ((2, -14.5, -0.349), (120, 5, 0.349), (40, -1, 0.02)):
      values = {"Lead_Range": rng, "Lead_RangeRate": range_rate, "Lead_Azimuth": azimuth}
      msg = lead_packer.make_can_msg_safety("Lead_Request", 3, values)
      self.assertTrue(self._tx(msg))
      self.safety.set_controls_allowed(True)
      self._rx(self._pca_msg(False))
      self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_lead_gates(self):
    gates = {
      "controls": lambda: self.safety.set_controls_allowed(False),
      "brake": lambda: self._rx(self._user_brake_msg(True)),
      "pca on": lambda: self._rx(self._pca_msg(True)),
      "request out of bounds": lambda: self._tx(self._lead_request_msg(LEAD_RANGE[1] + 1, *self.LEAD[1:])),
    }
    for name, close in gates.items():
      with self.subTest(gate=name):
        self._reset_safety_hooks()
        self._lead_ready()
        self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
        close()
        for addr in (MSG_MRR_Detection_017, MSG_MRR_Detection_018):
          self.assertFalse(self._reply(self._radar_msg(addr))[0])

    # the lead stays while the gas is pressed
    self._reset_safety_hooks()
    self._lead_ready()
    self.safety.set_gas_pressed_prev(True)
    self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

    # never a request, or never Pre-Collision Assist's state
    self._reset_safety_hooks()
    self.safety.set_controls_allowed(True)
    self._rx(self._pca_msg(False))
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
    self._reset_safety_hooks()
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._lead_request_msg(*self.LEAD)))
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_lead_freshness(self):
    t0 = 5000000
    for timeout, refresh in ((LEAD_REQUEST_TIMEOUT, lambda: self._rx(self._pca_msg(False))),
                             (PCA_TIMEOUT, lambda: self._tx(self._lead_request_msg(*self.LEAD)))):
      for age, fresh in ((timeout, True), (timeout + 1, False)):
        with self.subTest(timeout=timeout, age=age):
          self._reset_safety_hooks()
          self.safety.set_timer(t0)
          self._lead_ready()
          self.safety.set_timer(t0 + age)
          refresh()
          self.assertEqual(fresh, self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
          # a stale state is dropped, it is not fresh again when the timer wraps
          self.safety.set_timer((t0 + 2**32) % 2**32)
          refresh()
          self.assertEqual(fresh, self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_lead_bounds(self):
    for i, (lo, hi) in enumerate((LEAD_RANGE, LEAD_RANGE_RATE, LEAD_AZIMUTH)):
      for value in (lo - 1, lo, hi, hi + 1, 0, 0x3FFF, 0xFFFF):
        with self.subTest(signal=i, value=value):
          self._reset_safety_hooks()
          lead = list(self.LEAD)
          lead[i] = value
          inside = lo <= value <= hi
          self._lead_ready()
          # an out-of-bounds request is refused and drops the last one
          self.assertEqual(inside, self._tx(self._lead_request_msg(*lead)))
          msg = self._radar_msg(MSG_MRR_Detection_017)
          send_reply, reply = self._reply(msg)
          if inside:
            self._assert_lead_reply(msg, send_reply, reply, lead)
          else:
            self.assertFalse(send_reply)

  def test_lead_request_unused_bytes(self):
    for tail in (1, 0x100, 0x8000):
      self._reset_safety_hooks()
      self._lead_ready()
      self.assertFalse(self._tx(self._lead_request_msg(*self.LEAD, tail=tail)))
      self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

    # a stale byte past the 8-byte frame is not part of the request
    self._reset_safety_hooks()
    self._lead_ready()
    msg = self._lead_request_msg(*self.LEAD)
    msg[0].data[8] = 1
    self.assertTrue(self._tx(msg))
    self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_lead_all_edges(self):
    # all three values at a bound at once
    self._lead_ready()
    for lead in ((LEAD_RANGE[0], LEAD_RANGE_RATE[1], LEAD_AZIMUTH[0]), (LEAD_RANGE[1], LEAD_RANGE_RATE[0], LEAD_AZIMUTH[1])):
      self.assertTrue(self._tx(self._lead_request_msg(*lead)))
      msg = self._radar_msg(MSG_MRR_Detection_017)
      self._assert_lead_reply(msg, *self._reply(msg), lead)

  def test_lead_slot_taken(self):
    # a real detection in the slot is never written, in 0x134 only when nearer than the lead
    self._lead_ready()
    for addr in range(MSG_MRR_Detection_017, MSG_MRR_Detection_021):
      msg = self._radar_msg(addr, slot_taken=True)
      msg[0].data[LEAD_SLOT] = 0x01
      self.assertFalse(self._reply(msg)[0])
    msg = self._full_radar_msg(MSG_MRR_Detection_021, [self.LEAD[0]] * 6)
    self.assertFalse(self._reply(msg)[0])

  def _starve(self, upto=MSG_MRR_Detection_021):
    # a cycle with the last slot of 0x130 up to (not including) upto full
    for addr in range(MSG_MRR_Detection_017, upto):
      self.assertFalse(self._reply(self._radar_msg(addr, slot_taken=True))[0])

  def test_lead_replaces_farthest_beyond(self):
    # all five last slots full: in 0x134 the lead replaces the real detection farthest beyond it
    rng = self.LEAD[0]
    for ranges, slot in (([rng + 1, rng, rng - 1, 0, 1, rng], 0),
                         ([rng, rng + 2, rng + 3, rng + 1, 0x3FFF, rng + 2], 4),
                         ([0, 0, 0, 0, 0, rng + 1], 5),
                         ([0x3FFF, 0x3FFF, rng, rng, rng, rng], 0),
                         ([rng] * 5 + [0x3FFF], 5)):
      for seed in range(4):
        with self.subTest(ranges=ranges, seed=seed):
          self._reset_safety_hooks()
          self._lead_ready()
          self._starve()
          msg = self._full_radar_msg(MSG_MRR_Detection_021, ranges, seed=seed)
          self._assert_lead_reply(msg, *self._reply(msg), slot=slot)

  def test_lead_never_replaces_nearer(self):
    # a real detection as near as the lead or nearer is never replaced, whatever its other bits
    rng = self.LEAD[0]
    for ranges in ([rng] * 6, [rng - 1] * 6, [0, 1, 2, rng - 64, rng - 1, rng], [rng >> 1] * 6):
      for seed in range(8):
        with self.subTest(ranges=ranges, seed=seed):
          self._reset_safety_hooks()
          self._lead_ready()
          self._starve()
          self.assertFalse(self._reply(self._full_radar_msg(MSG_MRR_Detection_021, ranges, seed=seed))[0])

    # the lead's own range moves the line: the same detection is replaced once the lead is nearer
    for lead_range, replaced in ((rng - 1, True), (rng, False), (rng + 1, False)):
      with self.subTest(lead_range=lead_range):
        self._reset_safety_hooks()
        self._lead_ready((lead_range, *self.LEAD[1:]))
        self._starve()
        msg = self._full_radar_msg(MSG_MRR_Detection_021, [0, 0, rng, 0, 0, 0])
        send_reply, reply = self._reply(msg)
        if replaced:
          self._assert_lead_reply(msg, send_reply, reply, (lead_range, *self.LEAD[1:]), slot=2)
        else:
          self.assertFalse(send_reply)

  def test_lead_empty_slot_first(self):
    # an empty slot in 0x134 takes the lead before any real detection is replaced, the first one when several
    rng = self.LEAD[0]
    for ranges, slot in (([0x3FFF, None, 0x3FFF, 0x3FFF, 0x3FFF, 0x3FFF], 1),
                         ([None, 0, 0, None, 0, 0x3FFF], 0),
                         ([0, 0, 0, 0, None, rng + 1], 4)):
      with self.subTest(ranges=ranges):
        self._reset_safety_hooks()
        self._lead_ready()
        self._starve()
        # an empty slot's range bytes don't matter
        msg = self._full_radar_msg(MSG_MRR_Detection_021, ranges)
        msg[0].data[9 * slot + 3] = 0
        msg[0].data[9 * slot + 4] = 0
        self._assert_lead_reply(msg, *self._reply(msg), slot=slot)

  def test_lead_replaces_only_in_last_frame(self):
    # 0x130..0x133 never lose a real detection, even one far beyond the lead: a later frame may have room
    for addr in range(MSG_MRR_Detection_017, MSG_MRR_Detection_021):
      with self.subTest(addr=addr):
        self._reset_safety_hooks()
        self._lead_ready()
        self._starve(addr)
        self.assertFalse(self._reply(self._full_radar_msg(addr, [0x3FFF] * 6))[0])
    # nor 0x134 when the lead already went out in the cycle, or without a fresh 0x130
    self._reset_safety_hooks()
    self._lead_ready()
    self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
    self.assertFalse(self._reply(self._full_radar_msg(MSG_MRR_Detection_021, [0x3FFF] * 6))[0])
    self._reset_safety_hooks()
    self._lead_ready()
    self.assertFalse(self._reply(self._full_radar_msg(MSG_MRR_Detection_021, [0x3FFF] * 6))[0])
    # nor with the lead's other gates closed
    self._reset_safety_hooks()
    self._lead_ready()
    self._starve()
    self._rx(self._pca_msg(True))
    self.assertFalse(self._reply(self._full_radar_msg(MSG_MRR_Detection_021, [0x3FFF] * 6))[0])

  def test_lead_range_field(self):
    # only the 14 range bits are compared: the azimuth confidence bits below them and every other byte don't count
    rng = self.LEAD[0]
    for conf in range(4):
      for other in (0x00, 0xFF):
        with self.subTest(conf=conf, other=other):
          self._reset_safety_hooks()
          self._lead_ready()
          self._starve()
          msg = self._full_radar_msg(MSG_MRR_Detection_021, [rng] * 6)
          for k in range(6):
            o = 9 * k
            msg[0].data[o + 4] = (msg[0].data[o + 4] & 0xFC) | conf
            for b in (1, 2, 5, 6, 7, 8):
              msg[0].data[o + b] = other
            msg[0].data[o] = 0x01 | (other & 0xFE)
          self.assertFalse(self._reply(msg)[0])
    # one range bit beyond the lead, in the low byte, the high byte or the top bit
    for ranges, slot in (([rng] * 5 + [rng + 1], 5), ([rng + 64] + [rng] * 5, 0), ([rng] * 2 + [rng | 0x2000] + [rng] * 3, 2)):
      with self.subTest(ranges=ranges):
        self._reset_safety_hooks()
        self._lead_ready()
        self._starve()
        msg = self._full_radar_msg(MSG_MRR_Detection_021, ranges)
        self._assert_lead_reply(msg, *self._reply(msg), slot=slot)

  def test_lead_fallback(self):
    self._lead_ready()
    addrs = tuple(range(MSG_MRR_Detection_017, MSG_MRR_Detection_021 + 1))

    def reply_at(addr, taken=False):
      return self._reply(self._radar_msg(addr, slot_taken=taken))[0]

    # 0x130's slot is free: 0x130 carries it, never 0x131..0x134 as well
    self.assertEqual((True, False, False, False, False), tuple(reply_at(a) for a in addrs))
    # fallback cascades 0x130 -> ... -> first empty frame, never twice in one cycle
    for empty_idx, empty_addr in enumerate(addrs):
      results = [reply_at(a, taken=(i < empty_idx)) for i, a in enumerate(addrs)]
      expected = [i == empty_idx for i in range(len(addrs))]
      self.assertEqual(expected, results, f"empty_addr={empty_addr:#x}")
    for a in addrs[:-1]:
      self.assertFalse(reply_at(a, taken=True))
    msg = self._radar_msg(MSG_MRR_Detection_021)
    self._assert_lead_reply(msg, *self._reply(msg))
    # 0x135 (after 0x134) never carries a fallback reply even when 0x130..0x133 were taken
    for a in addrs[:-1]:
      self.assertFalse(reply_at(a, taken=True))
    self.assertFalse(reply_at(MSG_MRR_Detection_021 + 1))
    self.assertTrue(reply_at(MSG_MRR_Detection_021))
    # all 0x130..0x134 taken by detections no farther than the lead: none reply, and stray 0x131..0x134 without a
    # fresh 0x130 do not reply
    self.assertEqual([False] * (len(addrs) - 1), [reply_at(a, taken=True) for a in addrs[:-1]])
    self.assertFalse(self._reply(self._full_radar_msg(MSG_MRR_Detection_021, [self.LEAD[0]] * 6))[0])
    for a in addrs[1:]:
      self.assertFalse(reply_at(a))

  def test_lead_reply_frames(self):
    # no reply to any other frame, on any other bus, or at another length
    self._lead_ready()
    for addr in [*range(0x120, 0x136), *range(0x1A0, 0x1A6), MSG_ACCDATA_3, MSG_Lead_Request]:
      for bus in range(4):
        for length in (8, 16, 48, 64):
          msg = self._radar_msg(addr, bus=bus, length=length)
          should_reply = addr == MSG_MRR_Detection_017 and bus == 1 and length == 64
          self.assertEqual(should_reply, self._reply(msg)[0], f"{addr=:#x} {bus=} {length=}")

  def test_lead_redundancy(self):
    # a reply goes out only when both copies make the same one
    for field, bit in (("ford_lead_range", 3), ("controls_allowed", 0), ("ford_lead_fallback", 0)):
      with self.subTest(field=field):
        self._reset_safety_hooks()
        self._lead_ready()
        state = common.state_buffer("safety_b")
        byte = libsafety_py.ffi.offsetof("SafetyCopy", "state") + libsafety_py.ffi.offsetof("SafetyState", field) + bit // 8
        state[byte] = bytes([state[byte][0] ^ (1 << (bit % 8))])
        addr = MSG_MRR_Detection_018 if field == "ford_lead_fallback" else MSG_MRR_Detection_017
        self.assertFalse(self._reply(self._radar_msg(addr))[0])
        self.assertTrue(self.safety.safety_redundancy_fault)
        self.assertEqual(common.state_buffer("safety_a")[:], common.state_buffer("safety_b")[:])
        self.safety.safety_redundancy_fault = False

  def test_no_reply_with_relay_malfunction(self):
    # a relay malfunction stops every send, the reply too: here the first request comes after it
    self.safety.init_tests()  # past the relay check's start-up wait
    self.safety.set_controls_allowed(True)
    self._rx(self._pca_msg(False))
    self._rx(self._vehicle_moving_msg(0))
    # the camera's lane message on bus 0, where openpilot sends its own
    self._rx(common.make_msg(0, MSG_Lane_Assist_Data1, 16))
    self.assertTrue(self.safety.get_relay_malfunction())
    self.assertFalse(self._tx(self._lead_request_msg(*self.LEAD)))
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_lead_bounds_when_used(self):
    # the bounds hold when the request is used, not only when it is stored: after copy A's request is corrupted and the
    # copies are made equal again from A, no reply goes out with the value out of bounds
    for field, bit in (("ford_lead_range", 13), ("ford_lead_range_rate", 12), ("ford_lead_azimuth", 10)):
      with self.subTest(field=field):
        self._reset_safety_hooks()
        self._lead_ready()
        state = common.state_buffer("safety_a")
        byte = libsafety_py.ffi.offsetof("SafetyCopy", "state") + libsafety_py.ffi.offsetof("SafetyState", field) + bit // 8
        state[byte] = bytes([state[byte][0] ^ (1 << (bit % 8))])
        self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
        self.assertTrue(self.safety.safety_redundancy_fault)
        self.safety.safety_redundancy_fault = False
        self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_lead_needs_controls(self):
    # without controls allowed only a lead that isn't closing (parked) is added; with them any lead in bounds
    self._rx(self._vehicle_moving_msg(0))
    self._rx(self._pca_msg(False))
    for range_rate in (LEAD_RANGE_RATE[0], 8191, 8192, 8193, LEAD_RANGE_RATE[1]):
      with self.subTest(range_rate=range_rate):
        lead = (self.LEAD[0], range_rate, self.LEAD[2])
        self.safety.set_controls_allowed(False)
        self.assertTrue(self._tx(self._lead_request_msg(*lead)))
        self.assertEqual(range_rate >= 8192, self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
        self.safety.set_controls_allowed(True)
        msg = self._radar_msg(MSG_MRR_Detection_017)
        self._assert_lead_reply(msg, *self._reply(msg), lead=lead)

  def test_aeb_off_request(self):
    # only automatic emergency braking off (0x840=0), with any driver profile, on bus 2, from the mode's 4th second
    self.assertFalse(self._tx(self._acc_mode_msg(0, feature=0x840)))
    self._ticks(1)
    self.assertFalse(self._tx(self._acc_mode_msg(0, feature=0x840)))
    self._ticks(1)
    for pers_index in range(8):
      self.assertTrue(self._tx(self._acc_mode_msg(0, feature=0x840, pers_index=pers_index)))
    for kwargs in ({"config": 1}, {"op": 1}, {"op": 0}, {"op": 3}, {"feature": 0x804}, {"feature": 0x841},
                   {"feature": 0x40}, {"bus": 0}, {"bus": 1}):
      with self.subTest(**kwargs):
        self.assertFalse(self._tx(self._acc_mode_msg(**{"config": 0, "feature": 0x840, **kwargs})))
    # every other bit zero
    good_msg = self._acc_mode_msg(0, feature=0x840)
    good = bytes(good_msg[0].data)[:8]
    for byte in range(8):
      for bit in range(8):
        dat = bytearray(good)
        dat[byte] ^= 1 << bit
        allowed = byte == 4 and bit >= 5
        self.assertEqual(allowed, self._tx(common.make_msg(2, MSG_Personality_Data_FD1, 8, bytes(dat))), f"{byte=} {bit=}")

  def test_aeb_off_lead(self):
    # with Pre-Collision Assist on, the lead is allowed only once automatic emergency braking has been asked off
    self._lead_ready()
    self._rx(self._pca_msg(True))
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
    # refused before the mode's 4th second: does not count
    self.assertFalse(self._tx(self._acc_mode_msg(0, feature=0x840)))
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
    # refused requests later do not count either
    self._ticks(2)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._acc_mode_msg(1, feature=0x840)))
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
    # valid AEB-off unlocks lead replies even with PCA on
    self.assertTrue(self._tx(self._acc_mode_msg(0, feature=0x840)))
    self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
    # other gates (controls_allowed on closing lead) stay active
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

  def test_aeb_driver_on_rx(self):
    # driver turning AEB back ON in SYNC (0x3E0 bus 0) clears ford_aeb_off and blocks further 0x840=0 TX
    self.assertEqual(1, self.safety.safety_a.setup.current_safety_config.rx_event_msgs_len)
    self._lead_ready()
    self._rx(self._pca_msg(True))
    self._ticks(2)
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_mode_msg(0, feature=0x840)))
    self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

    # wrong op, feature, bus, or length on 0x3E0 RX are ignored
    for kwargs in ({"op": 0}, {"op": 1}, {"op": 3}, {"op": 6}, {"feature": 0x81F}, {"feature": 0x83F},
                   {"feature": 0x841}, {"feature": 0x0040}, {"feature": 0x0800}, {"bus": 1}, {"bus": 2}):
      with self.subTest(**kwargs):
        self._rx(self._acc_mode_msg(**{"config": 1, "feature": 0x840, "bus": 0, **kwargs}))
        self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
        self.assertTrue(self._tx(self._acc_mode_msg(0, feature=0x840)))
    for bad_len in (7, 12):
      dat = struct.pack(">HHB", 0x840, 1, (4 << 5) | (2 << 2)) + b"\x00" * (bad_len - 5)
      self._rx(common.make_msg(0, MSG_Personality_Data_FD1, bad_len, dat))
      self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])

    # valid driver AEB ON (low or high config byte, any profile/low bits/tail) clears ford_aeb_off & blocks 0x840=0 TX
    for cfg in (1, 0x0100):
      with self.subTest(cfg=cfg):
        self._rx(self._acc_mode_msg(cfg, feature=0x840, bus=0, pers_index=7, low_bits=3, tail=0x123456))
        self.assertFalse(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
        self.assertFalse(self._tx(self._acc_mode_msg(0, feature=0x840)))
        # ACC cancel/restore (0x81F) on 0x3E0 remains allowed
        self._rx(self._pcm_status_msg(True))
        self.assertTrue(self._tx(self._acc_mode_msg(0, feature=0x81F)))
        self._rx(self._pcm_status_msg(False))
        self.assertTrue(self._tx(self._acc_mode_msg(1, feature=0x81F)))
        # driver turning AEB back OFF on bus 0 restores ford_aeb_off and unblocks 0x840=0 TX
        self._rx(self._acc_mode_msg(0, feature=0x840, bus=0, pers_index=7, low_bits=3))
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._reply(self._radar_msg(MSG_MRR_Detection_017))[0])
        self.assertTrue(self._tx(self._acc_mode_msg(0, feature=0x840)))


class TestFordLongitudinalSafetyBase(TestFordSafetyBase):
  MAX_ACCEL = 2.0  # accel is used for brakes, but openpilot can set positive values
  MIN_ACCEL = -3.5
  INACTIVE_ACCEL = 0.0

  MAX_GAS = 2.0
  MIN_GAS = -0.5
  INACTIVE_GAS = -5.0

  # ACC command
  def _acc_command_msg(self, gas: float, brake: float, brake_actuation: bool, cmbb_deny: bool = False, gas_pred: float | None = None,
                       brake_decel: bool | None = None):
    values = {
      "AccPrpl_A_Rq": gas,                              # [-5|5.23] m/s^2
      "AccPrpl_A_Pred": gas if gas_pred is None else gas_pred,  # [-5|5.23] m/s^2
      "AccBrkTot_A_Rq": brake,                          # [-20|11.9449] m/s^2
      "AccBrkPrchg_B_Rq": 1 if brake_actuation else 0,  # Pre-charge brake request: 0=No, 1=Yes
      "AccBrkDecel_B_Rq": 1 if (brake_actuation if brake_decel is None else brake_decel) else 0,  # Deceleration request: 0=Inactive, 1=Active
      "CmbbDeny_B_Actl": 1 if cmbb_deny else 0,         # [0|1] deny AEB actuation
    }
    return self.packer.make_can_msg_safety("ACCDATA", 0, values)

  def test_stock_aeb(self):
    # Test that CmbbDeny_B_Actl is never 1, it prevents the ABS module from actuating AEB requests from ACCDATA_2
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for cmbb_deny in (True, False):
        should_tx = not cmbb_deny
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.INACTIVE_ACCEL, controls_allowed, cmbb_deny)))
        should_tx = controls_allowed and not cmbb_deny
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.MAX_GAS, self.MAX_ACCEL, controls_allowed, cmbb_deny)))

  def test_gas_safety_check(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for gas in np.concatenate((np.arange(self.MIN_GAS - 2, self.MAX_GAS + 2, 0.05), [self.INACTIVE_GAS])):
        gas = round(gas, 2)  # floats might not hit exact boundary conditions without rounding
        should_tx = (controls_allowed and self.MIN_GAS <= gas <= self.MAX_GAS) or gas == self.INACTIVE_GAS
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(gas, self.INACTIVE_ACCEL, controls_allowed)))
        # both gas signals are checked on their own
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(gas, self.INACTIVE_ACCEL, controls_allowed, gas_pred=self.INACTIVE_GAS)))
        self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, self.INACTIVE_ACCEL, controls_allowed, gas_pred=gas)))

  def test_brake_safety_check(self):
    brake_values = self._boundary_values([self.MIN_ACCEL, self.MAX_ACCEL, self.INACTIVE_ACCEL],
                                         self.MIN_ACCEL - 2, self.MAX_ACCEL + 2, 0.05)
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for brake_actuation in (True, False):
        for brake in brake_values:
          should_tx = (controls_allowed and self.MIN_ACCEL <= brake <= self.MAX_ACCEL) or brake == self.INACTIVE_ACCEL
          should_tx = should_tx and (controls_allowed or not brake_actuation)
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, brake_actuation)))
          # both brake requests are checked on their own
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, brake_actuation, brake_decel=False)))
          self.assertEqual(should_tx, self._tx(self._acc_command_msg(self.INACTIVE_GAS, brake, False, brake_decel=brake_actuation)))


class TestFordLongitudinalSafety(TestFordLongitudinalSafetyBase):
  # Make sure we enforce long safety even without long flag for CAN
  SAFETY_PARAM = 0
  STEER_MESSAGE = MSG_LateralMotionControl

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA, 0], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl,
                               MSG_IPMA_Data]}


class TestFordCANFDLongitudinalSafety(TestFordLongitudinalSafetyBase):
  SAFETY_PARAM = FordSafetyFlags.LONG_CONTROL | FordSafetyFlags.CANFD

  STEER_MESSAGE = MSG_LateralMotionControl2

  TX_MSGS = [
    [MSG_Steering_Data_FD1, 0], [MSG_Steering_Data_FD1, 2], [MSG_ACCDATA, 0], [MSG_ACCDATA_3, 0], [MSG_Lane_Assist_Data1, 0],
    [MSG_LateralMotionControl2, 0], [MSG_IPMA_Data, 0],
  ]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                                 MSG_IPMA_Data)}

  FWD_BLACKLISTED_ADDRS = {2: [MSG_ACCDATA, MSG_ACCDATA_3, MSG_Lane_Assist_Data1, MSG_LateralMotionControl2,
                               MSG_IPMA_Data]}


if __name__ == "__main__":
  unittest.main()
