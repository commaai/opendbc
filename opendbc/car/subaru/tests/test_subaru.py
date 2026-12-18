import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.subaru.carstate import CarState
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestForesterStockLkas(unittest.TestCase):
  def test_camera_steering_request(self):
    car = CAR.SUBARU_FORESTER_2022
    CP = CarInterface.get_non_essential_params(car)
    cs = CarState(CP)
    parsers = cs.get_can_parsers(CP)
    packer = CANPacker(DBC[car][Bus.pt])
    cs.update(parsers)  # register signals

    # The angle field follows the wheel even with no request. EyeSight can steer with ACC off.
    for i, (cruise, request) in enumerate(((False, False), (False, True), (True, False), (True, True)), start=1):
      messages = [
        packer.make_can_msg("ES_LKAS_ANGLE", CanBus.camera, {"COUNTER": i, "LKAS_Request": request, "LKAS_Output": 2.5}),
        packer.make_can_msg("ES_LKAS_ANGLE", CanBus.main, {"COUNTER": i, "LKAS_Request": not request}),
        packer.make_can_msg("ES_Brake", CanBus.camera, {"Cruise_Activated": cruise}),
        packer.make_can_msg("ES_Status", CanBus.camera, {"Cruise_Activated": cruise}),
        packer.make_can_msg("ES_DashStatus", CanBus.camera, {"Cruise_On": cruise}),
      ]
      for parser in parsers.values():
        parser.update([(i * 20_000_000, messages)])
      state = cs.update(parsers)
      self.assertEqual(state.cruiseState.enabled, cruise)
      self.assertEqual(state.stockLkas, request)
