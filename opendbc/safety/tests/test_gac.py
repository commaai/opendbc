#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common

LKAS_CMD = 0x17C


class TestGacSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  DBC = "gac_aion_ut"
  SAFETY_MODEL = CarParams.SafetyModel.gac

  RELAY_MALFUNCTION_ADDRS = {0: (LKAS_CMD,)}
  FWD_BLACKLISTED_ADDRS = {2: [LKAS_CMD]}
  TX_MSGS = [[LKAS_CMD, 0]]

  MAIN_BUS = 0
  CAM_BUS = 2

  STEER_ANGLE_MAX = 530
  STEER_ANGLE_TEST_MAX = 775  # the CAN field holds at most +780 deg
  DEG_TO_CAN = 10

  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, .2]
  ANGLE_RATE_DOWN = [5., 2., .3]

  cam_lkas = bytes(64)  # the camera's last LKAS_CMD frame

  def setUp(self):
    super().setUp()
    self.tx_packer = common.CANPackerSafety("gac_aion_ut")  # own LKAS_CMD counter, apart from the camera's
    self.cam_lkas = bytes(64)
    self._rx(self._cam_lkas_msg(0x40))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))  # openpilot is sending: the camera's frames are blocked

  def _rx(self, msg):
    ok = super()._rx(msg)
    if ok and msg[0].addr == LKAS_CMD and msg[0].bus == self.CAM_BUS:
      self.cam_lkas = bytes(msg[0].data[0:64])
    return ok

  def _angle_cmd_msg(self, angle: float, enabled: bool, cam_lkas: bytes | None = None):
    # like the car controller: a copy of the camera's frame with only the steering part replaced
    values = {"STEER_ANGLE_CMD": angle, "LKAS_STATE": 0x80 if enabled else 0x40, "LKAS_FLAGS_ICA": enabled}
    msg = self.tx_packer.make_can_msg_safety("LKAS_CMD", self.MAIN_BUS, values)
    cam = self.cam_lkas if cam_lkas is None else cam_lkas
    for i in range(6, 64):
      msg[0].data[i] = (msg[0].data[i] & 0x80) | (cam[i] & 0x7F) if i == 8 else cam[i]
    return msg

  def _angle_meas_msg(self, angle: float):
    values = {"STEER_ANGLE": angle}
    return self.packer.make_can_msg_safety("EPS_STEERING", self.MAIN_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"LKAS_FLAGS_ACC_ENGAGED": enable}
    return self.packer.make_can_msg_safety("LKAS_CMD", self.CAM_BUS, values)

  def _speed_msg(self, speed):
    kph = speed * 3.6
    values = {"WHEEL_SPEED_FL": kph, "WHEEL_SPEED_FR": kph, "WHEEL_SPEED_RL": kph, "WHEEL_SPEED_RR": kph}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("BRAKE_STATUS", self.MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": int(gas * 100)}
    return self.packer.make_can_msg_safety("PEDALS", self.MAIN_BUS, values)

  def test_rx_checksum(self):
    # a frame with a wrong CRC must not be read
    msg = self._user_brake_msg(True)
    self.assertTrue(self._rx(msg))
    bad = self._user_brake_msg(True)
    bad[0].data[0] ^= 0xFF
    self.assertFalse(self._rx(bad))

  def _cam_lkas_msg(self, state, acc_engaged=False):
    return self.packer.make_can_msg_safety("LKAS_CMD", self.CAM_BUS, {"LKAS_STATE": state, "LKAS_FLAGS_ACC_ENGAGED": acc_engaged})

  def _stock_lkas(self, active, acc_engaged=False):
    self.assertTrue(self._rx(self._cam_lkas_msg(0x80 if active else 0x40, acc_engaged)))

  def test_stock_lkas_handover(self):
    # camera's lane departure correction while openpilot is off: its frames pass, ours are blocked
    self.safety.set_controls_allowed(False)
    self._stock_lkas(False)
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)
    self._stock_lkas(True)
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), self.MAIN_BUS)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, False)))
    self._stock_lkas(False)
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))

  def test_stock_lkas_ignored_while_engaged(self):
    # a request that starts while openpilot controls steering does not take the EPS away
    self.safety.set_controls_allowed(True)
    self._stock_lkas(False, acc_engaged=True)
    self._stock_lkas(True, acc_engaged=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)
    self._stock_lkas(True)  # ACC drops, openpilot disengages: still the same request, no new rising edge
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)

  def test_copies_camera_frame(self):
    # every byte outside the steering part must come from one of the camera's last 16 frames
    self._stock_lkas(False)
    older = self.cam_lkas
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("LKAS_CMD", self.CAM_BUS, {"LKAS_STATE": 0x40, "BYTE_17": 3})))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False, cam_lkas=older)))
    for i in range(6, 64):
      for bit in range(8):
        if (i, bit) == (8, 7):
          continue  # LKAS_FLAGS_ICA is ours
        msg = self._angle_cmd_msg(0, False)
        msg[0].data[i] ^= 1 << bit
        self.assertFalse(self._tx(msg), (i, bit))
    for n in range(16):
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("LKAS_CMD", self.CAM_BUS, {"LKAS_STATE": 0x40, "BYTE_17": 4 + n})))
      self.assertEqual(self._tx(self._angle_cmd_msg(0, False, cam_lkas=older)), n < 14, n)  # 16 frames back at most

  def test_camera_takes_over_when_openpilot_stops(self):
    # without openpilot frames coming through for 25 ms the camera's own LKAS_CMD goes to the EPS again
    self.safety.set_timer(1_000_000)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)
    # the forwarding decision follows the camera frame's rx
    self.safety.set_timer(1_025_000)
    self._stock_lkas(False)
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)
    self.safety.set_timer(1_025_001)
    self._stock_lkas(False)
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), self.MAIN_BUS)
    # a blocked frame (here a copy of nothing the camera sent) does not take the EPS back
    msg = self._angle_cmd_msg(0, False)
    msg[0].data[20] ^= 1
    self.assertFalse(self._tx(msg))
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), self.MAIN_BUS)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), -1)

  def test_camera_forwarded_until_openpilot_sends(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.gac, 0)
    self.assertEqual(self.safety.safety_fwd_hook(self.CAM_BUS, LKAS_CMD), self.MAIN_BUS)

  def test_rx_checks_unused_msgs(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.gac, 0)  # setUp already read a camera frame
    super().test_rx_checks_unused_msgs()

  def test_no_tx_before_camera(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.gac, 0)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, False)))
    zeros = bytes(64)
    self.assertTrue(self._rx(self.packer.make_can_msg_safety("LKAS_CMD", self.CAM_BUS, {"LKAS_STATE": 0x40, "BYTE_17": 3})))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, False, cam_lkas=zeros)))  # no frame before the first one


if __name__ == "__main__":
  unittest.main()
