import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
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
  # a frame blocked by panda desyncs it from the controller, and the EPS faults after ~0.3s without a message
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.SUBARU_CROSSTREK_2025)
    self.CC = CarController(DBC[CP.carFingerprint], CP)

  def _update(self, v_ego, angle, desired, pressed=False, lat_active=True, frame=0):
    CC = structs.CarControl(latActive=lat_active)
    CC.actuators.steeringAngleDeg = desired
    CS = structs.CarState(vEgo=v_ego, vEgoRaw=v_ego, steeringAngleDeg=angle, steeringPressed=pressed)
    self.CC.frame = frame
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

  def test_release_when_limit_drops(self):
    # accelerating hard at the limit, the jerk limit can't follow the lateral accel limit
    for sign in (-1, 1):
      self.setUp()
      for _ in range(200):
        self._update(10, 0, sign * 100)
      self.assertTrue(self.CC.lat_active_last)
      self._update(13, sign * 60, sign * 100)
      self.assertFalse(self.CC.lat_active_last)
      self.assertEqual(self.CC.apply_angle_last, sign * 60)

  def test_release_past_max_angle(self):
    max_angle = self.CC.p.ANGLE_LIMITS.STEER_ANGLE_MAX
    for sign in (-1, 1):
      self.setUp()
      for _ in range(2):
        self._update(2, sign * (max_angle - 5), sign * max_angle)
      self.assertTrue(self.CC.lat_active_last)
      self._update(2, sign * (max_angle + 1), sign * max_angle, pressed=True)
      self.assertFalse(self.CC.lat_active_last)

  def test_drop_between_messages(self):
    for _ in range(2):
      self._update(10, 0, 0)
    self.assertTrue(self.CC.lat_active_last)
    self._update(10, 0, 0, lat_active=False, frame=1)
    self._update(10, 0, 0, pressed=True)
    self.assertFalse(self.CC.lat_active_last)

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


class TestSubaruCan(unittest.TestCase):
  def test_dashlights(self):
    # EyeSight gets the car's message, only the seatbelt and checksum change to cancel
    dbc = DBC[CAR.SUBARU_OUTBACK_2023][Bus.pt]
    parser = CANParser(dbc, [("Dashlights", 10)], CanBus.main)
    parser.update([(1, [(0x390, bytes.fromhex("c10a118782fa1000"), CanBus.main)])])
    for cancel, dat in ((False, "c10a118782fa1000"), (True, "c20a118782fa1100")):
      self.assertEqual(create_dashlights(CANPacker(dbc), parser.vl["Dashlights"], cancel), (0x390, bytes.fromhex(dat), CanBus.camera))
