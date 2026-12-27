#!/usr/bin/env python3
import math
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.leapmotor.carcontroller import get_safety_CP
from opendbc.car.leapmotor.values import CarControllerParams, LeapmotorSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety, away_round, round_speed

ADDC_83 = 0x83
VCU_B7 = 0xB7
VCU_B6 = 0xB6


def round_angle(apply_angle, can_offset=0):
  # addc_lka_steering_wheel_angle is -0.02 deg per bit, offset 650.0 deg, so 0 deg is exactly representable (raw 32500).
  # can_offset is in angle units of 0.02 deg (positive = larger angle)
  raw = math.floor((apply_angle - 650.0) / -0.02 + 0.5) - can_offset
  return raw * -0.02 + 650.0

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
  RELAY_MALFUNCTION_ADDRS = {0: (ADDC_83,)}
  FWD_BLACKLISTED_ADDRS = {2: [ADDC_83]}
  TX_MSGS = [[ADDC_83, 0], [VCU_B7, 2]]

  MAIN_BUS = 0

  STEER_ANGLE_MAX = 500
  # the 16-bit request field only spans -661..650.0 deg, so test within it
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
    values = {"addc_lka_steering_wheel_angle": angle, "addc_lka_steer_wheel_ang_req": enabled, "addc_acc_target_acc": 0,
              "fsc_lateral_control_mode": 1, "addc_ang_ctrl_trq_lowr_lim": 0}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("ADDC_83", self.MAIN_BUS, values)

  def _angle_meas_msg(self, angle: float):
    return self.packer.make_can_msg_safety("EPS_18D", self.MAIN_BUS, {"eps_steer_wheel_angle": angle})

  def _pcm_status_msg(self, enable):
    return self.packer.make_can_msg_safety("VCU_B7", self.MAIN_BUS, {"vcu_acc_active_sts": enable})

  def _speed_msg(self, speed):
    kph = speed * 3.6
    values = {"ibc_fl_wheel_speed_kph": kph, "ibc_fr_wheel_speed_kph": kph, "ibc_rl_wheel_speed_kph": kph, "ibc_rr_wheel_speed_kph": kph}
    return self.packer.make_can_msg_safety("IBC_184", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("VCU_B6", self.MAIN_BUS, {"vcu_brake_pedal_sts": brake})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("VCU_B6", self.MAIN_BUS, {"vcu_throttle_position": gas * 100})

  def test_angle_cmd_when_enabled(self):
    # lateral acceleration and jerk are tested below
    pass

  @staticmethod
  def _can_speed(speed):
    # match IBC_184 rounding (0.01 km/h)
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

  def test_pedal_is_never_replaced(self):
    self.safety.set_controls_allowed(True)
    msg = self.packer.make_can_msg_safety("VCU_B6", 2, {"vcu_throttle_position": 12})
    self.assertFalse(self._tx(msg))
    self.assertEqual(self.safety.safety_fwd_hook(0, VCU_B6), 2)

  def test_stock_aeb_forwarding(self):
    self.safety.set_controls_allowed(True)
    camera = CANPackerSafety("leapmotor_b10")
    for field, value in (("addc_aeb_mode", 2), ("addc_aeb_mode", 3), ("addc_aeb_mode", 4), ("addc_aeb_dec_ctrl", 1),
                         ("addc_laeb_mode", 2), ("addc_raeb_mode", 3), ("addc_fctb_mode", 4), ("addc_rctb_mode", 3),
                         ("addc_aebl_vehiclehold", 1), ("fsc_aeb_eba_req", 1), ("addc_rctb_dec_req", 1),
                         ("addc_raeb_dec_req", 1), ("addc_meb_dec_req", 1)):
      with self.subTest(field=field, value=value):
        values = {field: value, "addc_lka_steering_wheel_angle": 0, "addc_acc_target_acc": 0}
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("ADDC_83", 0, values)))
        self.assertTrue(self._rx(camera.make_can_msg_safety("ADDC_83", 2, values)))
        self.assertEqual(self.safety.safety_fwd_hook(2, ADDC_83), 0)
        self.assertFalse(self._tx(self._angle_cmd_msg(0, False)))
        self.assertTrue(self._rx(camera.make_can_msg_safety("ADDC_83", 2, {"addc_aeb_mode": 6, "addc_acc_target_acc": 0})))
        self.assertEqual(self.safety.safety_fwd_hook(2, ADDC_83), -1)
        self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))

  def test_cancel_only(self):
    # the camera copy of VCU_B7 may only carry the stalk-up cancel, and only while stock ACC is engaged
    for engaged in (False, True):
      self.safety.set_cruise_engaged_prev(engaged)
      for stalk in range(4):
        msg = self.packer.make_can_msg_safety("VCU_B7", 2, {"vcu_auto_drive_request": stalk})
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
    self.assertEqual(self.safety.get_angle_meas_min(), 32500 - 58570)

  def test_real_frames(self):
    # unmodified frames from a real car must pass the C checksum and counter checks
    for addr, frames in REAL_FRAMES.items():
      for hexdata in frames:
        self.assertTrue(self._rx(libsafety_py.make_CANPacket(addr, self.MAIN_BUS, bytes.fromhex(hexdata))), hex(addr))
      bad = bytearray.fromhex(frames[-1])
      bad[0] ^= 0x01
      self.assertFalse(self._rx(libsafety_py.make_CANPacket(addr, self.MAIN_BUS, bytes(bad))), hex(addr))

  def test_torque_limits(self):
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    limit = CarControllerParams.TORQUE_MAX
    for active in (True, False):
      for upper, lower, mode, allowed in ((0, 0, 1, True), (limit, -limit, 1, True), (limit + 0.05, -limit - 0.05, 1, False),
                                           (3, -1, 1, False), (1, -3, 1, False), (1, -1, 0, False)):
        values = {"addc_lka_steering_wheel_angle": 0, "addc_lka_steer_wheel_ang_req": active, "addc_acc_target_acc": 0, "fsc_lateral_control_mode": mode,
                  "addc_ang_ctrl_trq_uppr_lim": upper, "addc_ang_ctrl_trq_lowr_lim": lower}
        self.safety.set_desired_angle_last(0)
        msg = self.packer.make_can_msg_safety("ADDC_83", self.MAIN_BUS, values)
        self.assertEqual(not active or allowed, self._tx(msg), (active, upper, lower, mode))

  def test_accel_requires_camera_or_longitudinal_control(self):
    self.safety.set_controls_allowed(False)
    values = {"addc_lka_steering_wheel_angle": 0, "addc_lka_steer_wheel_ang_req": 0, "addc_acc_target_acc": -5.0}
    msg = self.packer.make_can_msg_safety("ADDC_83", self.MAIN_BUS, values)
    self.assertFalse(self._tx(msg))
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("ADDC_83", 2, values)))
    self.assertTrue(self._tx(msg))
    self.safety.set_controls_allowed(True)
    values["addc_acc_target_acc"] = 1.
    self.assertEqual(bool(self.SAFETY_PARAM & LeapmotorSafetyFlags.LONG_CONTROL), self._tx(self.packer.make_can_msg_safety("ADDC_83", 0, values)))


class TestLeapmotorLongitudinalSafety(TestLeapmotorSafety, common.LongitudinalAccelSafetyTest):
  SAFETY_PARAM = LeapmotorSafetyFlags.LONG_CONTROL
  MAX_ACCEL = CarControllerParams.ACCEL_MAX
  MIN_ACCEL = CarControllerParams.ACCEL_MIN

  def _accel_msg(self, accel: float, bus: int = 0):
    # steering inactive, so only the acceleration request is checked
    values = {"addc_lka_steering_wheel_angle": 0, "addc_lka_steer_wheel_ang_req": 0, "addc_acc_target_acc": accel}
    return self.packer.make_can_msg_safety("ADDC_83", bus, values)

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
    # only the camera's ADDC_83 is a camera request: the same byte in another camera frame is not
    self.safety.set_controls_allowed(False)
    raw = int(round((-4.0 + 5.0) / 0.05))
    dat = bytearray(16)
    dat[4] = raw
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x142, 2, bytes(dat))))
    self.assertFalse(self._tx(self._accel_msg(-4.0)))


class TestLeapmotorIgnition(common.CanIgnitionSafetyTest):
  DBC = "leapmotor_b10"
  IGNITION_VALUES = range(2)
  IGNITION_ON_VALUES = {1}  # READY
  IGNITION_COUNTER_MOD = 16

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("VCU_B7", bus, {"vcu_vehicle_sts": value, "COUNTER": counter})

  def test_wake_ready_shutdown(self):
    # On route 3b speed validity changes before READY and clears after shutdown.
    self.assertFalse(self._send_first(0, 0))
    for counter, ready in enumerate((0, 1, 0), 1):
      msg = self.packer.make_can_msg_safety("VCU_B7", 0, {"vcu_vehicle_sts": ready, "vcu_vehicle_speed_vd": 1, "COUNTER": counter})
      self.assertEqual(self._ignition(msg, read=True), bool(ready))


if __name__ == "__main__":
  unittest.main()
