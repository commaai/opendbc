#!/usr/bin/env python3
import itertools
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import make_msg


class TestMazdaSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):

  DBC = "mazda_2017"
  SAFETY_MODEL = CarParams.SafetyModel.mazda

  TX_MSGS = [[0x243, 0], [0x09d, 0], [0x440, 0]]
  STANDSTILL_THRESHOLD = .1
  RELAY_MALFUNCTION_ADDRS = {0: (0x243, 0x440)}
  FWD_BLACKLISTED_ADDRS = {2: [0x243, 0x440]}

  MAX_RATE_UP = 10
  MAX_RATE_DOWN = 25
  MAX_TORQUE_LOOKUP = [0], [800]

  MAX_RT_DELTA = 300

  DRIVER_TORQUE_ALLOWANCE = 15
  DRIVER_TORQUE_FACTOR = 1

  # Mazda actually does not set any bit when requesting torque
  NO_STEER_REQ_BIT = True

  # PEDALS is valid while each brake switch's inverted copy disagrees with it; these are the copies with BRAKE_ON = BRAKE_ON_2 = 0
  RX_QUALITY_FLAGS = {
    "PEDALS": {"BRAKE_ON_INV": (1,), "BRAKE_ON_2_INV": (1,)},
  }

  def _torque_driver_msg(self, torque):
    values = {"STEER_TORQUE_SENSOR": torque}
    return self.packer.make_can_msg_safety("STEER_TORQUE", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_REQUEST": torque}
    return self.packer.make_can_msg_safety("CAM_LKAS", 0, values)

  def _speed_msg(self, speed):
    values = {"SPEED": speed}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_ON": brake, "BRAKE_ON_INV": not brake, "BRAKE_ON_2": brake, "BRAKE_ON_2_INV": not brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

  def test_brake_copies(self):
    # a PEDALS frame is valid exactly when both brake switches agree with their inverted copies
    for brake_on, brake_on_inv, brake_on_2, brake_on_2_inv in itertools.product((0, 1), repeat=4):
      values = {"BRAKE_ON": brake_on, "BRAKE_ON_INV": brake_on_inv, "BRAKE_ON_2": brake_on_2, "BRAKE_ON_2_INV": brake_on_2_inv}
      valid = brake_on != brake_on_inv and brake_on_2 != brake_on_2_inv
      self._reset_safety_hooks()
      self.assertEqual(valid, self._rx(self.packer.make_can_msg_safety("PEDALS", 0, values)), values)

  def _user_gas_msg(self, gas):
    values = {"PEDAL_GAS": gas}
    return self.packer.make_can_msg_safety("ENGINE_DATA", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRZ_ACTIVE": enable}
    return self.packer.make_can_msg_safety("CRZ_CTRL", 0, values)

  def _button_msg(self, resume=False, cancel=False):
    values = {
      "CAN_OFF": cancel,
      "CAN_OFF_INV": (cancel + 1) % 2,
      "RES": resume,
      "RES_INV": (resume + 1) % 2,
    }
    return self.packer.make_can_msg_safety("CRZ_BTNS", 0, values)

  def test_buttons(self):
    # only cancel allows while controls not allowed
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertFalse(self._tx(self._button_msg(resume=True)))

    # do not block resume if we are engaged already
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(cancel=True)))
    self.assertTrue(self._tx(self._button_msg(resume=True)))


class TestMazdaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(8)
  IGNITION_ON_VALUES = {6}  # 0x9E byte 0 high 3 bits

  def _ignition_msg(self, value, counter=None, bus=0):
    return make_msg(bus, 0x9E, dat=bytes([value << 5]) + b"\x00" * 7)


if __name__ == "__main__":
  unittest.main()
