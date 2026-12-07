import unittest

from opendbc.car.ford.fingerprints import Fingerprints
from opendbc.car.ford.values import Values


class TestFordDBCParser(unittest.TestCase):
  def test_dbc_parser(self):
    fingerprints = Fingerprints()
    values = Values()

    # Test parsing of DBC file
    dbc_file = "path/to/ford/f-150 dbc file"
    parser = DBCParser(dbc_file)
    parsed_dbc = parser.parse()

    # Test parsing of ECU addresses
    ecu_addrs = fingerprints.get_ecu_addrs()
    for addr in ecu_addrs.values():
      assert addr in parsed_dbc

    # Test parsing of FW versions
    fw_versions = fingerprints.get_fw_versions()
    for version in fw_versions.values():
      assert version in parsed_dbc

    # Test parsing of platform codes
    platform_codes = values.get_platform_codes()
    for code in platform_codes.values():
      assert code in parsed_dbc
