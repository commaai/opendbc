#!/usr/bin/env python3
import unittest

from opendbc.car.nissan.values import CarControllerParams, NissanSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common


class TestNissanSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):

  DBC = "nissan_x_trail_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.nissan

  TX_MSGS = [[0x169, 0], [0x2b1, 0], [0x4cc, 0], [0x20b, 2], [0x280, 2]]
  GAS_PRESSED_THRESHOLD = 3
  RELAY_MALFUNCTION_ADDRS = {0: (0x169, 0x2b1, 0x4cc), 2: (0x280,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x280], 2: [0x169, 0x2b1, 0x4cc]}

  EPS_BUS = 0
  CRUISE_BUS = 2

  # Angle control limits
  STEER_ANGLE_MAX = 600  # deg, reasonable limit
  DEG_TO_CAN = 100

  ANGLE_RATE_BP = [0., 5., 15.]
  ANGLE_RATE_UP = [5., .8, .15]  # windup limit
  ANGLE_RATE_DOWN = [5., 3.5, .4]  # unwind limit

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"DESIRED_ANGLE": angle, "LKA_ACTIVE": 1 if enabled else 0}
    return self.packer.make_can_msg_safety("LKAS", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"STEER_ANGLE": angle}
    return self.packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRUISE_ENABLED": enable}
    return self.packer.make_can_msg_safety("CRUISE_STATE", self.CRUISE_BUS, values)

  def _speed_msg(self, speed):
    values = {"WHEEL_SPEED_%s" % s: speed * 3.6 for s in ["RR", "RL"]}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS_REAR", self.EPS_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"USER_BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("DOORS_LIGHTS", self.EPS_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": gas}
    return self.packer.make_can_msg_safety("GAS_PEDAL", self.EPS_BUS, values)

  def _acc_button_cmd(self, cancel=0, propilot=0, flw_dist=0, _set=0, res=0):
    no_button = not any([cancel, propilot, flw_dist, _set, res])
    values = {"CANCEL_BUTTON": cancel, "PROPILOT_BUTTON": propilot,
              "FOLLOW_DISTANCE_BUTTON": flw_dist, "SET_BUTTON": _set,
              "RES_BUTTON": res, "NO_BUTTON_PRESSED": no_button}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", 2, values)

  def test_acc_buttons(self):
    btns = [
      ("cancel", True),
      ("propilot", False),
      ("flw_dist", False),
      ("_set", False),
      ("res", False),
      (None, False),
    ]
    for controls_allowed in (True, False):
      for btn, should_tx in btns:
        self.safety.set_controls_allowed(controls_allowed)
        args = {} if btn is None else {btn: 1}
        tx = self._tx(self._acc_button_cmd(**args))
        self.assertEqual(tx, should_tx)

  def test_lkas_max_torque(self):
    # the EPS torque limit the LKAS msg sets is at most what openpilot sends, which the driver can easily overpower
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      for raw in range(256):
        values = {"DESIRED_ANGLE": 0, "LKA_ACTIVE": enabled, "MAX_TORQUE": raw * 0.01}
        should_tx = raw * 0.01 <= CarControllerParams.LKAS_MAX_TORQUE
        self.assertEqual(should_tx, self._tx(self.packer.make_can_msg_safety("LKAS", 0, values)), raw)

  def test_other_bus_rx_ignored(self):
    # Messages on the other platform's bus must not lock RX check slots or update state
    other_eps_bus = 1 if self.EPS_BUS == 0 else 0
    other_cruise_bus = 1 if self.CRUISE_BUS == 2 else 2

    self.assertTrue(self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS_REAR", other_eps_bus, {"WHEEL_SPEED_RR": 100, "WHEEL_SPEED_RL": 100})))
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("CRUISE_STATE", other_cruise_bus, {"CRUISE_ENABLED": 1})))
    if self.DBC == "nissan_x_trail_2017_generated":
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("GAS_PEDAL", other_eps_bus, {"GAS_PEDAL": 100})))
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("DOORS_LIGHTS", other_eps_bus, {"USER_BRAKE_PRESSED": 1})))
    else:
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("CRUISE_THROTTLE", other_eps_bus, {"GAS_PEDAL": 100, "USER_BRAKE_PRESSED": 1})))

    if self.SAFETY_PARAM & NissanSafetyFlags.ALT_EPS_BUS:
      # Leaf messages must not lock Altima RX slots or update state
      self.assertTrue(self._rx(common.make_msg(0, 0x239, 8, b'\xff' * 8)))
      self.assertTrue(self._rx(common.make_msg(1, 0x239, 8, b'\xff' * 8)))
      self.assertTrue(self._rx(common.make_msg(0, 0x1cc, 4, b'\xff' * 4)))

    for i in range(self.safety.get_rx_checks_len()):
      self.assertFalse(self.safety.safety_a.state.rx_status[i].msg_seen, i)

    self.assertFalse(self.safety.get_vehicle_moving())
    self.assertFalse(self.safety.get_cruise_engaged_prev())
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self.assertFalse(self.safety.get_brake_pressed_prev())

    # Real messages on the configured buses still update state after seeing other-bus traffic
    self.assertTrue(self._rx(self._speed_msg(10)))
    self.assertTrue(self.safety.get_vehicle_moving())
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self.safety.get_cruise_engaged_prev())
    self.assertTrue(self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1)))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self.assertTrue(self._rx(self._user_brake_msg(True)))
    self.assertTrue(self.safety.get_brake_pressed_prev())


class TestNissanSafetyAltEpsBus(TestNissanSafety):
  """Altima uses different buses"""
  SAFETY_PARAM = NissanSafetyFlags.ALT_EPS_BUS

  EPS_BUS = 1
  CRUISE_BUS = 1

class TestNissanLeafSafety(TestNissanSafety):

  DBC = "nissan_leaf_2018_generated"

  def _user_brake_msg(self, brake):
    values = {"USER_BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", 0, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": gas}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", 0, values)

  # TODO: leaf should use its own safety param
  def test_acc_buttons(self):
    pass


if __name__ == "__main__":
  unittest.main()
