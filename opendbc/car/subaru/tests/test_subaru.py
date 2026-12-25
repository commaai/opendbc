import unittest
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import create_dashlights
from opendbc.car.subaru.values import CAR, DBC, CanBus


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruAngleControl(unittest.TestCase):
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_CROSSTREK_2025)
    self.CC = CarController(DBC[CP.carFingerprint], CP)

  def _steering(self, v_ego, angle):
    CS = structs.CarState(vEgo=v_ego, vEgoRaw=v_ego, steeringAngleDeg=angle)
    self.CC.update_angle_steering(structs.CarControl(latActive=True), SimpleNamespace(out=CS))
    return self.CC.lat_active

  def test_engage_within_lateral_accel_limit(self):
    max_angle = get_max_angle_vm(25, self.CC.VM, self.CC.p)
    for sign in (-1, 1):
      self.setUp()
      self.assertFalse(self._steering(25, sign * (max_angle + 1)))
      self._steering(25, sign * (max_angle - 1))
      self.assertTrue(self._steering(25, sign * (max_angle - 1)))
      # keep steering once active
      self.assertTrue(self._steering(25, sign * (max_angle + 1)))

  def test_release_past_max_angle(self):
    max_angle = self.CC.p.ANGLE_LIMITS.STEER_ANGLE_MAX
    for sign in (-1, 1):
      self.setUp()
      self.assertTrue(self._steering(2, sign * (max_angle - 1)))
      self.assertFalse(self._steering(2, sign * (max_angle + 1)))

  def test_dashlights(self):
    # EyeSight gets the car's message, only the seatbelt and checksum change to cancel
    parser = CANParser(DBC[CAR.SUBARU_CROSSTREK_2025][Bus.pt], [("Dashlights", 10)], CanBus.main)
    parser.update([(1, [(0x390, bytes.fromhex("c10a118782fa1000"), CanBus.main)])])
    for cancel, dat in ((False, "c10a118782fa1000"), (True, "c20a118782fa1100")):
      self.assertEqual(create_dashlights(self.CC.packer, parser.vl["Dashlights"], cancel), (0x390, bytes.fromhex(dat), CanBus.camera))
