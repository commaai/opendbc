#!/usr/bin/env python3
import math
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.carcontroller import get_safety_CP
from opendbc.car.leapmotor.values import CarControllerParams, LeapmotorSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety, away_round, round_speed

ADAS_LKA = 0x83
POWERTRAIN_STATE = 0xB7
VEHICLE_STATE = 0xB6
# ADAS_LKA.LCC_RAMP bounds while steering, as in leapmotor.h
LCC_RAMP_IDLE = 0x7801
LCC_RAMP_DEEPEST = 0x4A5D


def round_angle(apply_angle, can_offset=0):
  # STEER_ANGLE_REQ is -0.02 deg per bit, offset 649.8 deg, so 0 deg is exactly representable (raw 32490).
  # can_offset is in angle units of 0.02 deg (positive = larger angle)
  raw = math.floor((apply_angle - 649.8) / -0.02 + 0.5) - can_offset
  return raw * -0.02 + 649.8

REAL_FRAMES = {  # 20 consecutive frames per message from a 2025 global B10, route 00000232 (driving with ACC/LCC)
  0x184: [
    "14044E1E7D1EF41D061E55201CF3004FEB02CE59A8DE808888000800000000F0",
    "BF056B1E881EF41D021E55601D063150FE021C2678DF878888000800000000F0",
    "06066E1E801EF81DFB1D55901E1A615112030302C8217C8888000800000000F0",
    "2607521E791E111EED1D55D01F2DA1522503EAF597E0798888000800000000F0",
    "AA08671E801E0A1EFB1D55002141D153380310EA479E778888000800000000F0",
    "AB098F1E791EF41D111E5540225401554B03065A08DF808888000800000000F0",
    "6D0A601E791EFF1D1F1E5570236831565F03D41998A18C8888000800000000F0",
    "B40B591E961E0D1EE21D55B0247B6157720313EA27E2758888000800000000F0",
    "B40C801E921EFB1DED1D55E0258FA1588503221AA85E7F8888000800000000F0",
    "5D0D841E8B1E061E0A1E552027A2D159980303C2D79E778888000800000000F0",
    "8B0E791E8B1E061EFF1D555028B6015BAB03002638E07D8888000800000000F0",
    "0A0F6E1E881EF01D0D1E559029CA315CBF03ED01481F878888000800000000F0",
    "9300641E8F1EED1DF41D55C02ADD615DD203FAF5C7A2778888000800000000F0",
    "B301761E8F1E111EFF1D55002CF1A15EE503133638617F8888000800000000F0",
    "B802791E801E0A1EFB1D55302D04D25FF80309D2E71D758888000800000000F0",
    "7C03761E791EE91D021E55702E1802610B040926B85D838888000800000000F0",
    "B104591E791EED1DFB1D55A02F2B32621F04E70DA81F848888000800000000F0",
    "4505591E801EE91DF41D55E0303F6263320413F6C7217D8888000800000000F0",
    "1406671E761E0A1EF81D55103252A26445040DDE67E0798888000800000000F0",
    "F0076E1E641E061EF81D55503366D2655804FD7947DE768888000800000000F0",
  ],
  0x18D: [
    "300A02717E01F7438EAF4C0104030000F6018807A3D403000000000000000000",
    "4F0B026E7E00F5438E834C0104040000F4018808A3D503000000000000000000",
    "440C026E7E00F5438E8B4C0103040000F5018808A3D303000000000000000000",
    "490D026B7E00F8438EB24C0104030000F7018807A3D403000000000000000000",
    "A40E026B7E00FB438E984C0103040000F5018808A3D203000000000000000000",
    "A80F02687E00F9438E924C0104040000F5018808A3D203000000000000000000",
    "B90002687E01F6438E634C0104040000F3018809A3D303000000000000000000",
    "530102657E00F6438E9A4C0104040000F5018808A3D003000000000000000000",
    "840202627E00FB438EA34C0103040000F6018808A3D403000000000000000000",
    "A20302627E00FC438E694C0104040000F3018809A3CE03000000000000000000",
    "2704025E7E00F8438E6F4C0104040000F3018809A3D103000000000000000000",
    "EB05025E7E00F3438E2F4C0105050000F001880AA3CF03000000000000000000",
    "A606025B7E01F2438E4C4C0104040000F2018809A3D303000000000000000000",
    "5707025B7E00F9438E7E4C0104040000F4018808A3D103000000000000000000",
    "930802587E00FE438E824C0103040000F4018808A3D103000000000000000000",
    "7B0902587E00FC438E514C0105040000F2018809A3CE03000000000000000000",
    "060A02557E00F7438E454C0104050000F101880AA3D103000000000000000000",
    "650B02557E00F4438E1C4C0105050000EF01880AA3CD03000000000000000000",
    "F50C02527E00F6438E604C0104040000F3018809A3D003000000000000000000",
    "C50D02527E00FB438E3C4C0104050000F101880AA3CC03000000000000000000",
  ],
  0xB6: [
    "7C0E2C142C1488138813000060000000",
    "7C0F2B142B1488138813000060000000",
    "B2002B142B1488138813000060000000",
    "60012B142B1488138813000060000000",
    "84022B142B1488138813000060000000",
    "FB032B142B1488138813000060000000",
    "11042C142C1488138813000060000000",
    "E2052D142D1488138813000060000000",
    "E7062D142D1488138813000060000000",
    "C1072D142D1488138813000060000000",
    "58082D142D1488138813000060000000",
    "09092C142C1488138813000060000000",
    "500A2B142B1488138813000060000000",
    "1E0B2B142B1488138813000060000000",
    "270C2A142A1488138813000060000000",
    "490D2B142B1488138813000060000000",
    "940E2B142B1488138813000060000000",
    "940F2C142C1488138813000060000000",
    "5A002C142C1488138813000060000000",
    "88012C142C1488138813000060000000",
  ],
  0xB7: [
    "450B04401004B42C000000800000000055E2048D5E2013000000000000000000",
    "070C04401004B42C000000800000000055E204855E2A13000000000000000000",
    "230D04401004B42C000000800000000055E204855E2A13000000000000000000",
    "A30E04401004B42C000000800000000055E204955E2C13000000000000000000",
    "370F04401004B42C000000800000000055E204955E2813000000000000000000",
    "460004401004B42C000000800000000055E204915E2613000000000000000000",
    "A00104401004B42C000000800000000055E204895E2613000000000000000000",
    "BC0204401004B42C000000800000000055E204855E1C13000000000000000000",
    "5A0304401004B42C000000800000000055E204795E2C13000000000000000000",
    "E50404401004B42C000000800000000055E2047D5E2E13000000000000000000",
    "240504401004B42C000000800000000055E204895E2013000000000000000000",
    "130604401004B42C000000800000000055E204855E2413000000000000000000",
    "2B0704401004B42C000000800000000055E204715E2813000000000000000000",
    "A60804401004B42C000000800000000055E204715E3013000000000000000000",
    "E30904401004B42C000000800000000055E2047D5E2213000000000000000000",
    "890A04401004B42C000000800000000055E204895E2413000000000000000000",
    "810B04401004B42C000000800000000055E204815E2E13000000000000000000",
    "8F0C04401004B42C000000800000000055E2047D5E2E13000000000000000000",
    "7F0D04401004B42C000000800000000055E204855E3213000000000000000000",
    "260E04401004B42C000000800000000055E204895E2613000000000000000000",
  ],
}


class TestLeapmotorSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  RELAY_MALFUNCTION_ADDRS = {0: (ADAS_LKA,)}
  FWD_BLACKLISTED_ADDRS = {2: [ADAS_LKA]}
  TX_MSGS = [[ADAS_LKA, 0], [POWERTRAIN_STATE, 2], [VEHICLE_STATE, 2]]

  MAIN_BUS = 0

  STEER_ANGLE_MAX = 500
  # the 16-bit request field only spans -661..649.8 deg, so test within it
  STEER_ANGLE_TEST_MAX = 645
  DEG_TO_CAN = 50

  LATERAL_FREQUENCY = 50  # Hz

  cnt_angle_cmd = 0

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  SAFETY_PARAM = 0

  def setUp(self):
    self.VM = VehicleModel(get_safety_CP())
    self.packer = CANPackerSafety("leapmotor_b10")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.leapmotor, self.SAFETY_PARAM)
    self.safety.init_tests()

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    values = {"STEER_ANGLE_REQ": angle, "LCC_STEERING_ACTIVE_COPY": enabled, "ACC_ACCEL_REQ": 0, "LCC_RAMP": LCC_RAMP_IDLE}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ADAS_LKA", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    return self.packer.make_can_msg_safety("EPS_STEERING", self.MAIN_BUS, {"STEER_ANGLE": angle})

  def _pcm_status_msg(self, enable):
    return self.packer.make_can_msg_safety("POWERTRAIN_STATE", self.MAIN_BUS, {"ASSIST_ENGAGED": enable})

  def _speed_msg(self, speed):
    kph = speed * 3.6
    values = {"WHEEL_SPEED_FL": kph, "WHEEL_SPEED_FR": kph, "WHEEL_SPEED_RL": kph, "WHEEL_SPEED_RR": kph}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("VEHICLE_STATE", self.MAIN_BUS, {"BRAKE_PRESSED": brake})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("VEHICLE_STATE", self.MAIN_BUS, {"ACCEL_PEDAL": gas * 100})

  def test_angle_cmd_when_enabled(self):
    # lateral acceleration and jerk are tested below
    pass

  @staticmethod
  def _can_speed(speed):
    # match WHEEL_SPEEDS rounding (0.01 km/h)
    return round_speed(away_round(speed * 3.6 / 0.01) * 0.01 / 3.6)

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._can_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # at the limit: safety truncates the limit to CAN units and adds 1 unit of tolerance
        limit_raw = int(get_max_angle_vm(speed, self.VM, CarControllerParams) * self.DEG_TO_CAN) + 1
        max_angle = np.clip(sign * limit_raw / self.DEG_TO_CAN, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self.safety.set_desired_angle_last(round(max_angle * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # one unit above the limit, unless the limit is above the EPS maximum (low speed)
        max_angle_raw = sign * (limit_raw + 1) / self.DEG_TO_CAN
        max_angle = np.clip(max_angle_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._tx(self._angle_cmd_msg(max_angle, True))
        should_tx = abs(max_angle_raw) >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._can_speed(max(speed, 1))
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        # within limits: up, hold, down
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams) * sign)
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # too fast: up, then down
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams) * sign, 2 * sign)
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.safety.set_desired_angle_last(round(max_angle_delta * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def _tap_msg(self, pedal_raw: int, brake_bit: bool = False):
    # own packer: the copy must not advance the counter of the car's VEHICLE_STATE, or its next frame is rejected
    if not hasattr(self, "tap_packer"):
      self.tap_packer = CANPackerSafety("leapmotor_b10")
    return self.tap_packer.make_can_msg_safety("VEHICLE_STATE", 2, {"ACCEL_PEDAL": pedal_raw * 0.4, "BRAKE_PRESSED": brake_bit})

  def _set_speed(self, speed):
    for _ in range(10):
      self.assertTrue(self._rx(self._speed_msg(speed)))

  def test_resume_tap_needs_longitudinal(self):
    # without openpilot longitudinal control, never
    if self.SAFETY_PARAM & LeapmotorSafetyFlags.LONG_CONTROL:
      return
    self._set_speed(0)
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertFalse(self._tx(self._tap_msg(30)))

  def test_cancel_only(self):
    # the camera copy of POWERTRAIN_STATE may only carry the stalk-up cancel, and only while stock ACC is engaged
    for engaged in (False, True):
      self.safety.set_cruise_engaged_prev(engaged)
      for stalk in range(4):
        msg = self.packer.make_can_msg_safety("POWERTRAIN_STATE", 2, {"STALK_PUSH": stalk})
        self.assertEqual(engaged and stalk == 3, self._tx(msg), (engaged, stalk))

  def test_rx_hook(self):
    # a valid frame passes; a bad checksum or a skipped counter is rejected
    for _ in range(10):
      self.assertTrue(self._rx(self._speed_msg(0)))
    msg = self._speed_msg(0)
    msg[0].data[0] ^= 0xFF
    self.assertFalse(self._rx(msg))

  def test_angle_sign_matches_dbc(self):
    # a real frame at right lock must give a negative measured angle in C, as in the DBC (positive = left)
    right_lock = "0B0602CAE4009EC5869A5E012C2C0000D5128658A3E803000000000000000000"  # raw 58570, about -521.6 deg
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x18D, self.MAIN_BUS, bytes.fromhex(right_lock))))
    # one frame into an empty sample history: the new value is the minimum, the old zeros are the maximum
    self.assertEqual(self.safety.get_angle_meas_min(), 32490 - 58570)

  def test_real_frames(self):
    # unmodified frames from a real car must pass the C checksum and counter checks
    for addr, frames in REAL_FRAMES.items():
      for hexdata in frames:
        self.assertTrue(self._rx(libsafety_py.make_CANPacket(addr, self.MAIN_BUS, bytes.fromhex(hexdata))), hex(addr))
      bad = bytearray.fromhex(frames[-1])
      bad[0] ^= 0x01
      self.assertFalse(self._rx(libsafety_py.make_CANPacket(addr, self.MAIN_BUS, bytes(bad))), hex(addr))

  def test_lcc_ramp_limit(self):
    # while steering, the EPS effort word must be between idle and the deepest stock value; otherwise it is free
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    for lka_active in (True, False):
      for ramp in (LCC_RAMP_IDLE + 1, LCC_RAMP_IDLE, LCC_RAMP_DEEPEST, LCC_RAMP_DEEPEST - 1, 0, 0xFFFF):
        values = {"STEER_ANGLE_REQ": 0, "LCC_STEERING_ACTIVE_COPY": lka_active, "ACC_ACCEL_REQ": 0, "LCC_RAMP": ramp}
        self.safety.set_desired_angle_last(0)
        msg = self.packer.make_can_msg_safety("ADAS_LKA", self.MAIN_BUS, values)
        allowed = not lka_active or LCC_RAMP_DEEPEST <= ramp <= LCC_RAMP_IDLE
        self.assertEqual(allowed, self._tx(msg), (lka_active, hex(ramp)))

  def test_lcc_ramp_limit_matches_car_code(self):
    self.assertEqual(LCC_RAMP_IDLE, leapmotorcan.LCC_RAMP_IDLE)
    self.assertEqual(LCC_RAMP_DEEPEST, leapmotorcan.LCC_RAMP_IDLE - leapmotorcan.LCC_RAMP_STEP * leapmotorcan.LCC_RAMP_STEPS_MAX)

  def test_accel_request_unchecked_without_longitudinal(self):
    # only with the longitudinal flag is the acceleration request checked: an unknown hard request is then blocked
    self.safety.set_controls_allowed(False)
    values = {"STEER_ANGLE_REQ": 0, "LCC_STEERING_ACTIVE_COPY": 0, "ACC_ACCEL_REQ": -5.0}
    msg = self.packer.make_can_msg_safety("ADAS_LKA", self.MAIN_BUS, values)
    self.assertEqual(not (self.SAFETY_PARAM & LeapmotorSafetyFlags.LONG_CONTROL), self._tx(msg))


class TestLeapmotorLongitudinalSafety(TestLeapmotorSafety, common.LongitudinalAccelSafetyTest):
  SAFETY_PARAM = LeapmotorSafetyFlags.LONG_CONTROL
  MAX_ACCEL = CarControllerParams.ACCEL_MAX
  MIN_ACCEL = CarControllerParams.ACCEL_MIN

  def _accel_msg(self, accel: float, bus: int = 0):
    # steering inactive, so only the acceleration request is checked
    values = {"STEER_ANGLE_REQ": 0, "LCC_STEERING_ACTIVE_COPY": 0, "ACC_ACCEL_REQ": accel}
    return self.packer.make_can_msg_safety("ADAS_LKA", bus, values)

  CAMERA_ACCEL_HISTORY = 8  # LEAPMOTOR_CAMERA_ACCEL_HISTORY

  def _camera_accel(self, *accels):
    for accel in accels:
      self.assertTrue(self._rx(self._accel_msg(accel, bus=2)))

  def test_camera_accel_passthrough(self):
    # without controls allowed, only the camera's own request (or 0) may be sent
    self.safety.set_controls_allowed(False)
    self._camera_accel(-1.0)
    self.assertTrue(self._tx(self._accel_msg(-1.0)))
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(-1.5)))
    self.assertFalse(self._tx(self._accel_msg(0.5)))

  def test_camera_accel_passthrough_lags(self):
    # openpilot's frame can carry a camera request a few frames older than the panda's latest: any of the last 8 passes
    self.safety.set_controls_allowed(False)
    self._camera_accel(0.55)
    self._camera_accel(*[0.6] * (self.CAMERA_ACCEL_HISTORY - 1))
    self.assertTrue(self._tx(self._accel_msg(0.55)))
    self._camera_accel(0.6)
    self.assertFalse(self._tx(self._accel_msg(0.55)))

  def test_camera_accel_beyond_limits(self):
    # the camera's emergency braking (beyond openpilot's -3.5) is passed on, also as it releases
    self.safety.set_controls_allowed(True)
    self._camera_accel(-4.5, -3.6)
    self.assertTrue(self._tx(self._accel_msg(-4.5)))
    self._camera_accel(-1.3)
    self.assertTrue(self._tx(self._accel_msg(-3.6)))
    self.assertFalse(self._tx(self._accel_msg(-4.0)))

  def test_accel_with_gas_pressed(self):
    # the panda sees an accelerator press a frame before openpilot hands back to the stock ACC: its own request stays allowed
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self._tx(self._accel_msg(-1.15)))
    self.assertFalse(self._tx(self._accel_msg(-3.6)))

  def test_stock_brake_floor(self):
    # while all the camera's recent requests are hard braking, openpilot may not ask for less than the least of them
    self.safety.set_controls_allowed(True)
    for camera_accel in (-1.95, -2.0, -2.5, -3.0):
      self._camera_accel(*[camera_accel] * self.CAMERA_ACCEL_HISTORY)
      hard = camera_accel <= CarControllerParams.STOCK_BRAKE_PASSTHROUGH
      self.assertTrue(self._tx(self._accel_msg(camera_accel)))
      self.assertTrue(self._tx(self._accel_msg(-3.5)))
      self.assertEqual(not hard, self._tx(self._accel_msg(camera_accel + 0.05)), camera_accel)
      self.assertEqual(not hard, self._tx(self._accel_msg(1.0)), camera_accel)

  def test_resume_tap(self):
    # the camera copy of VEHICLE_STATE: only with controls allowed, at a standstill, with the brake released and at most
    # LEAPMOTOR_TAP_MAX_PEDAL (raw 30, 12%)
    for allowed in (False, True):
      for speed in (0., 0.5, 0.6, 5.):
        for brake in (False, True):
          for brake_bit in (False, True):
            for pedal_raw in (0, 13, 30, 31, 254):
              self.safety.set_controls_allowed(allowed)
              self._set_speed(speed)
              self.assertTrue(self._rx(self._user_brake_msg(brake)))
              self.safety.set_controls_allowed(allowed)
              expected = allowed and speed <= 0.5 and not brake and not brake_bit and pedal_raw <= 30
              self.assertEqual(expected, self._tx(self._tap_msg(pedal_raw, brake_bit)),
                               (allowed, speed, brake, brake_bit, pedal_raw))

  def test_resume_tap_speed_boundary(self):
    # 0.500 m/s is a standstill for the tap, 0.501 m/s is not (vehicle_speed in mm/s: 1.80 km/h on every wheel is 500,
    # one wheel at 1.81 km/h makes the mean 1.8025 km/h, 501)
    self.safety.set_controls_allowed(True)
    for rr, allowed in ((1.80, True), (1.81, False)):
      values = {"WHEEL_SPEED_FL": 1.80, "WHEEL_SPEED_FR": 1.80, "WHEEL_SPEED_RL": 1.80, "WHEEL_SPEED_RR": rr}
      for _ in range(10):
        self.assertTrue(self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.MAIN_BUS, values)))
      self.assertEqual(allowed, self._tx(self._tap_msg(30)), rr)

  def test_resume_tap_speed_history(self):
    # any recent speed sample above the limit blocks it
    self.safety.set_controls_allowed(True)
    self._set_speed(0)
    self.assertTrue(self._tx(self._tap_msg(30)))
    self.assertTrue(self._rx(self._speed_msg(0.6)))
    self.assertTrue(self._rx(self._speed_msg(0)))
    self.assertFalse(self._tx(self._tap_msg(30)))

  def test_resume_tap_holds_back_the_car_frame(self):
    # while openpilot taps, the car's own VEHICLE_STATE does not reach the camera, for 30 ms after each copy
    self.safety.set_controls_allowed(True)
    self._set_speed(0)
    self.safety.set_timer(1_000_000)
    self.assertEqual(2, self.safety.safety_fwd_hook(0, VEHICLE_STATE))
    self.assertTrue(self._tx(self._tap_msg(30)))
    for dt, fwd in ((0, -1), (29_999, -1), (30_000, 2), (100_000, 2)):
      self.safety.set_timer(1_000_000 + dt)
      self.assertEqual(fwd, self.safety.safety_fwd_hook(0, VEHICLE_STATE), dt)
      self.assertEqual(2, self.safety.safety_fwd_hook(0, POWERTRAIN_STATE), dt)
    # a copy the safety blocks does not hold anything back
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._tap_msg(30)))
    self.assertEqual(2, self.safety.safety_fwd_hook(0, VEHICLE_STATE))

  def test_stock_brake_floor_ramp(self):
    # the camera starts braking hard: openpilot, a frame behind, still sent its own request when it saw -1.95
    self.safety.set_controls_allowed(True)
    self._camera_accel(*[-1.5] * self.CAMERA_ACCEL_HISTORY)
    self._camera_accel(-1.95, -2.0)
    self.assertTrue(self._tx(self._accel_msg(-0.7)))
    # once every recent request is hard braking, the floor holds
    self._camera_accel(*[-2.6] * self.CAMERA_ACCEL_HISTORY)
    self.assertFalse(self._tx(self._accel_msg(-0.7)))
    self.assertTrue(self._tx(self._accel_msg(-2.6)))

  def test_camera_accel_history_starts_inactive(self):
    # every slot starts inactive, not at raw 0 (-5.0 m/s^2), so no camera request is assumed before the camera sends one
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._accel_msg(-5.0)))
    self.assertTrue(self._tx(self._accel_msg(0)))

  def test_stock_brake_floor_whole_history(self):
    # the floor is the least braking of all the recent requests, wherever it is in the history
    self.safety.set_controls_allowed(True)
    self._camera_accel(*[-2.5] * 5, -1.0, *[-2.5] * 2)
    self.assertTrue(self._tx(self._accel_msg(1.0)))
    self._camera_accel(-2.5)  # -1.0 is still within the last 8
    self.assertTrue(self._tx(self._accel_msg(1.0)))

  def test_inactive_request_always_allowed(self):
    # openpilot may always send the inactive request, also when the camera asks for something else
    self.safety.set_controls_allowed(False)
    self._camera_accel(*[-1.0] * self.CAMERA_ACCEL_HISTORY)
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0.5)))

  def test_other_camera_messages_ignored(self):
    # only the camera's ADAS_LKA is a camera request: the same byte in another camera frame is not
    self.safety.set_controls_allowed(False)
    raw = int(round((-4.0 + 5.0) / 0.05))
    dat = bytearray(16)
    dat[4] = raw
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x142, 2, bytes(dat))))
    self.assertFalse(self._tx(self._accel_msg(-4.0)))


class TestLeapmotorIgnition(common.CanIgnitionSafetyTest):
  DBC = "leapmotor_b10"
  IGNITION_VALUES = range(4)
  IGNITION_ON_VALUES = {1}  # READY
  IGNITION_COUNTER_MOD = 16

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("POWERTRAIN_STATE", bus, {"UNKNOWN_36": value, "COUNTER": counter})

  def test_wake_ready_shutdown(self):
    self.assertFalse(self._send_first(0, 0))
    self.assertFalse(self._send(2, 1))  # body awake, drive system off
    self.assertTrue(self._send(1, 2))   # READY
    self.assertFalse(self._send(2, 3))  # shutdown, still awake


if __name__ == "__main__":
  unittest.main()
