import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.subarucan import create_dashlights
from opendbc.car.subaru.values import CAR, DBC, CanBus


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruCan(unittest.TestCase):
  def test_dashlights(self):
    # EyeSight gets the car's message, only the seatbelt and checksum change to cancel
    dbc = DBC[CAR.SUBARU_OUTBACK_2023][Bus.pt]
    parser = CANParser(dbc, [("Dashlights", 10)], CanBus.main)
    parser.update([(1, [(0x390, bytes.fromhex("c10a118782fa1000"), CanBus.main)])])
    for cancel, dat in ((False, "c10a118782fa1000"), (True, "c20a118782fa1100")):
      self.assertEqual(create_dashlights(CANPacker(dbc), parser.vl["Dashlights"], cancel), (0x390, bytes.fromhex(dat), CanBus.camera))
