#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.values import MazdaSafetyFlags
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import make_msg
from opendbc.safety.tests.libsafety.libsafety_py import make_CANPacket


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
    values = {"BRAKE_ON": brake}
    return self.packer.make_can_msg_safety("PEDALS", 0, values)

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

  def test_alpha_messages_blocked_in_stock_mode(self):
    if self.SAFETY_PARAM == 0:
      for addr in (0x21b, 0x21c, 0x499, 0x361, 0x764):
        for bus in (0, 2):
          self.assertFalse(self._tx(make_msg(bus, addr)))


class TestMazdaLongitudinalSafety(common.LongitudinalAccelSafetyTest, TestMazdaSafety):
  SAFETY_PARAM = MazdaSafetyFlags.LONGITUDINAL
  TX_MSGS = [*TestMazdaSafety.TX_MSGS, [0x764, 0], *[[addr, bus] for bus in (0, 2)
                                                   for addr in (0x21b, 0x21c, 0x499, *range(0x361, 0x367))]]
  INACTIVE_ACCEL = 4.0  # The rounded test input maps to Mazda's raw 8190 sentinel.

  def _pcm_status_msg(self, enable):
    return self.packer.make_can_msg_safety("PEDALS", 0, {"ACC_ACTIVE": enable})

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("PEDALS", 0, {"BRAKE_ON": brake, "ACC_ACTIVE": 1})

  def _accel_msg(self, accel, bus=0, stopping=False, resume=False):
    addr, dat, bus = mazdacan.create_acc_command(self.packer, bus, 0, accel, engaged=accel != self.INACTIVE_ACCEL,
                                                 available=True, brake_pressed=False, stopping=stopping, resume=resume)
    return make_CANPacket(addr, bus, dat)

  def test_enable_control_allowed_from_cruise(self):
    for button in ("SET_P", "SET_M", "RES"):
      self._rx(self._pcm_status_msg(False))
      self._rx(self._pcm_status_msg(True))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._pcm_status_msg(False))
      self._rx(self.packer.make_can_msg_safety("CRZ_BTNS", 0, {button: 1}))
      self._rx(self._pcm_status_msg(True))
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._button_msg(cancel=True))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_engage_button_window(self):
    for elapsed_frames, allowed in ((9, True), (10, False)):
      self._rx(self._pcm_status_msg(False))
      self._rx(self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"SET_P": 1}))
      for _ in range(elapsed_frames):
        self._rx(self._button_msg())
      self._rx(self._pcm_status_msg(True))
      self.assertEqual(self.safety.get_controls_allowed(), allowed, f"{elapsed_frames=}")

  def test_buttons(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertTrue(self._tx(self._button_msg(cancel=True)))
      self.assertFalse(self._tx(self._button_msg(resume=True)))

  def test_radar_diagnostics(self):
    program = make_msg(0, 0x764, dat=bytes.fromhex("0210020000000000"))
    self.assertFalse(self._tx(program))
    self._rx(self._speed_msg(1))
    self.assertFalse(self._tx(program))
    self._rx(self._speed_msg(0))
    self.assertTrue(self._tx(program))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self._tx(program))
    self._rx(self._pcm_status_msg(False))
    self.safety.set_timer(150_000)
    self.assertFalse(self._tx(program))
    for payload in ("0210010000000000", "023e800000000000"):
      self.assertTrue(self._tx(make_msg(0, 0x764, dat=bytes.fromhex(payload))))
    for payload in ("0210030000000000", "0234000000000000"):
      self.assertFalse(self._tx(make_msg(0, 0x764, dat=bytes.fromhex(payload))))

  def test_radar_diagnostic_padding(self):
    self._rx(self._speed_msg(0))
    for payload in ("0210020000000000", "0210010000000000", "023e800000000000"):
      dat = bytes.fromhex(payload)
      self.assertTrue(self._tx(make_CANPacket(0x764, 0, dat, fill=0xff)))
      for index in range(4, 8):
        malformed = bytearray(dat)
        malformed[index] = 1
        self.assertFalse(self._tx(make_msg(0, 0x764, dat=malformed)), f"{payload=}, {index=}")

  def test_replacement_radar_traffic(self):
    for bus in (0, 2):
      for addr, dat, _ in mazdacan.create_radar_frames(bus, 15):
        self.assertTrue(self._tx(make_CANPacket(addr, bus, dat, fill=0xff)))
        for index in range(8):
          malformed = bytearray(dat)
          malformed[index] ^= 0x10 if index == 7 else 1  # Leave the track counter nibble intact.
          self.assertFalse(self._tx(make_msg(bus, addr, dat=malformed)), f"{bus=}, {addr=:#x}, {index=}")

  def test_standby_counters(self):
    for bus in (0, 2):
      for counter in range(16):
        addr, dat, _ = mazdacan.create_acc_command(self.packer, bus, counter, 0, engaged=False, available=True,
                                                  brake_pressed=False, stopping=False, resume=False)
        self.assertTrue(self._tx(make_msg(bus, addr, dat=dat)), f"{bus=}, {counter=}")

  def test_hold_and_release_checks_on_both_buses(self):
    for bus in (0, 2):
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(self._accel_msg(0, bus, resume=True)))
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(self._accel_msg(-1, bus, stopping=True)))
      self.assertTrue(self._tx(self._accel_msg(-1 / 1024, bus, resume=True)))
      self.assertFalse(self._tx(self._accel_msg(0, bus, stopping=True, resume=True)))
      frame = self._accel_msg(2 + 1 / 1024, bus, resume=True)
      self.assertFalse(self._tx(frame))
      _, dat, _ = mazdacan.create_acc_command(self.packer, bus, 0, 0, engaged=True, available=True, brake_pressed=False,
                                               stopping=False, resume=True)
      self.assertFalse(self._tx(make_msg(bus, 0x21b, dat=dat[:-1] + bytes([dat[-1] ^ 0x40]))))

  def test_standby_and_inconsistent_cruise_flags(self):
    _, dat, _ = mazdacan.create_acc_command(self.packer, 0, 0, 0, engaged=False, available=True, brake_pressed=False,
                                             stopping=False, resume=False)
    self.assertEqual(dat, bytes.fromhex("01ffe3ffc48000d9"))
    self.assertTrue(self._tx(make_msg(0, 0x21b, dat=dat)))
    for index, mask in ((4, 0x20), (5, 0x01), (6, 0x10)):
      malformed = bytearray(dat)
      malformed[index] ^= mask
      malformed[7] = ~sum(malformed[:7]) & 0xff
      self.assertFalse(self._tx(make_msg(0, 0x21b, dat=bytes(malformed))))

    self.safety.set_controls_allowed(True)
    frame = self._accel_msg(-1, stopping=True)
    self.assertTrue(self._tx(frame))
    stop = bytearray(frame[0].data[0:8])
    stop[6] ^= 0x10  # A well-checksummed frame with mismatched stop bits is still invalid.
    stop[7] = ~(sum(stop[:7]) - 0x04) & 0xff
    self.assertFalse(self._tx(make_msg(0, 0x21b, dat=bytes(stop))))
    self._rx(self._user_gas_msg(1))
    self.assertFalse(self._tx(self._accel_msg(0, resume=True)))
    self._rx(self._user_brake_msg(True))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._accel_msg(0.5)))

    for bit in (3, 52):
      dat = (1 << bit).to_bytes(8, "little")
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(make_msg(0, 0x21c, dat=dat)))
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(make_msg(0, 0x21c, dat=dat)))


class TestMazdaIgnition(common.CanIgnitionSafetyTest):
  IGNITION_VALUES = range(8)
  IGNITION_ON_VALUES = {6}  # 0x9E byte 0 high 3 bits

  def _ignition_msg(self, value, counter=None, bus=0):
    return make_msg(bus, 0x9E, dat=bytes([value << 5]) + b"\x00" * 7)


if __name__ == "__main__":
  unittest.main()
