import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.gm.fingerprints import FINGERPRINTS
from opendbc.car.gm.interface import CarInterface
from opendbc.car.gm.values import ALT_ACCS, CAMERA_ACC_CAR, CAR, GM_RX_OFFSET, GMSafetyFlags, SDGM_CAR
from opendbc.testing import parameterized

CAMERA_DIAGNOSTIC_ADDRESS = 0x24b


class TestGMFingerprint(unittest.TestCase):
  @parameterized("car_model, fingerprints", FINGERPRINTS.items())
  def test_can_fingerprints(self, car_model, fingerprints):
    assert len(fingerprints) > 0

    assert all(len(finger) for finger in fingerprints)

    # The camera can sometimes be communicating on startup
    if car_model in CAMERA_ACC_CAR:
      for finger in fingerprints:
        for required_addr in (CAMERA_DIAGNOSTIC_ADDRESS, CAMERA_DIAGNOSTIC_ADDRESS + GM_RX_OFFSET):
          assert finger.get(required_addr) == 8, required_addr


class TestGMInterface(unittest.TestCase):
  @parameterized("car_model", CAR)
  def test_alpha_long(self, car_model):
    fingerprint = gen_empty_fingerprint()
    for alpha_long in (False, True):
      CP = CarInterface.get_params(car_model, fingerprint, [], alpha_long, is_release=False, docs=False)
      safety_param = CP.safetyConfigs[0].safetyParam
      if car_model in (CAMERA_ACC_CAR | SDGM_CAR):
        expected_avail = car_model not in (SDGM_CAR | ALT_ACCS)
        expected_long = alpha_long and expected_avail
        assert CP.alphaLongitudinalAvailable == expected_avail
        assert CP.openpilotLongitudinalControl == expected_long
        assert CP.pcmCruise == (not expected_long)
        assert bool(safety_param & GMSafetyFlags.HW_CAM)
        assert bool(safety_param & GMSafetyFlags.HW_CAM_LONG) == expected_long
      else:
        assert not CP.alphaLongitudinalAvailable
        assert CP.openpilotLongitudinalControl
        assert not CP.pcmCruise
        assert not (safety_param & (GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG))
