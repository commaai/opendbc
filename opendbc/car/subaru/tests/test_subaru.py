import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import CarController
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruAngleControl(unittest.TestCase):
  # a frame blocked by panda desyncs it from the controller, and the EPS faults after ~0.3s without a message
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_CROSSTREK_2025)
    self.CC = CarController(DBC[CP.carFingerprint], CP)

  def _update(self, v_ego, angle, desired, pressed=False):
    CC = structs.CarControl(latActive=True)
    CC.actuators.steeringAngleDeg = desired
    CS = structs.CarState(vEgo=v_ego, vEgoRaw=v_ego, steeringAngleDeg=angle, steeringPressed=pressed)
    self.CC.frame = 0
    self.CC.update_angle_steering(CC, SimpleNamespace(out=CS))

  def test_jerk_limit_at_lateral_accel_limit(self):
    # speed noise moves the lateral accel limit while the driver holds the wheel past it
    for sign in (-1, 1):
      self.setUp()
      for _ in range(200):
        self._update(12.5, 0, sign * 100)
      last = self.CC.apply_angle_last
      self.assertAlmostEqual(abs(last), get_max_angle_vm(12.5, self.CC.VM, self.CC.p), places=3)
      self._update(12.7, sign * 75, sign * 100, pressed=True)
      self.assertLessEqual(abs(self.CC.apply_angle_last - last), get_max_angle_delta_vm(12.7, self.CC.VM, self.CC.p) + 1e-6)

  def test_engage(self):
    # lateral accel limit at speed, EPS max angle when slow
    for v_ego, max_angle in ((25, get_max_angle_vm(25, self.CC.VM, self.CC.p)), (2, self.CC.p.ANGLE_LIMITS.STEER_ANGLE_MAX)):
      for sign in (-1, 1):
        for angle, pressed, active in ((0.9, False, True), (0.9, True, False), (1.1, False, False), (1.1, True, False)):
          with self.subTest(v_ego=v_ego, sign=sign, angle=angle, pressed=pressed):
            self.setUp()
            self._update(v_ego, sign * angle * max_angle, 0, pressed)
            self.assertFalse(self.CC.lat_active_last)  # syncs panda first
            self._update(v_ego, sign * angle * max_angle, 0, pressed)
            self.assertEqual(self.CC.lat_active_last, active)

  def test_release_starts_from_wheel(self):
    # the model wants another angle while the driver holds the wheel, steering starts from the wheel on release
    for sign in (-1, 1):
      self.setUp()
      for _ in range(50):
        self._update(3, sign * 100, 0, pressed=True)
      self._update(3, sign * 100, 0)
      self.assertTrue(self.CC.lat_active_last)
      self.assertAlmostEqual(self.CC.apply_angle_last, sign * 100, places=3)
