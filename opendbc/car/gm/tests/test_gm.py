import unittest
from unittest.mock import patch

from opendbc.car import fw_versions
from opendbc.car.gm.fingerprints import FINGERPRINTS, FW_VERSIONS
from opendbc.car.gm.values import CAMERA_ACC_CAR, FW_QUERY_CONFIG, FW_REQUESTS_USED_FOR_FINGERPRINTING, GM_RX_OFFSET, \
                                  GM_SOFTWARE_MODULE_1_REQUEST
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


class TestGMFirmware(unittest.TestCase):
  def test_only_fingerprinting_requests_are_matched_on(self):
    matched_on = set()
    for request in FW_QUERY_CONFIG.requests:
      if not request.logging:
        # a request is [tester present, data request], the reply answers the data request
        matched_on.add(request.request[-1])

    assert matched_on == set(FW_REQUESTS_USED_FOR_FINGERPRINTING)

  @parameterized("car_model, ecus", FW_VERSIONS.items())
  def test_fw_versions_identify_the_car(self, car_model, ecus):
    for part_numbers in ecus.values():
      for part_number in part_numbers:
        class FakeQuery:
          """Stands in for the CAN query: only software module 1 returns the part number"""
          version = part_number

          def __init__(self, can_send, can_recv, bus, addrs, request, response, rx_offset):
            self.addrs, self.request = addrs, request

          def get_data(self, timeout):
            version = self.version if self.request[-1] == GM_SOFTWARE_MODULE_1_REQUEST else b"\x00"
            return {addr: version for addr in self.addrs}

        with patch.object(fw_versions, "IsoTpParallelQuery", FakeQuery):
          car_fw = fw_versions.get_fw_versions(lambda wait_for_one=False: [], lambda _: None, lambda _: None, query_brand="gm")

        _, candidates = fw_versions.match_fw_to_car(car_fw, vin="", allow_fuzzy=False)
        assert candidates == {car_model}
