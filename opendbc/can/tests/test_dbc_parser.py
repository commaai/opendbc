import unittest
from opendbc.can import CANParser
from opendbc.can.tests import ALL_DBCS


class TestDBCParser(unittest.TestCase):
  def test_enough_dbcs(self):
    # sanity check that we're running on the real DBCs
    assert len(ALL_DBCS) > 20

  def test_parse_all_dbcs(self):
    """
      Dynamic DBC parser checks:
        - Checksum and counter length, start bit, endianness
        - Duplicate message addresses and names
        - Signal out of bounds
        - All BO_, SG_, VAL_ lines for syntax errors
    """

    for dbc in ALL_DBCS:
      with self.subTest(dbc=dbc):
        CANParser(dbc, [], 0)

  def test_tundra_body_diagnostic_response(self):
    address = 0x758
    parser = CANParser("toyota_tundra_2023_body_diagnostics", [(address, 0)], 0)
    examples = (
      ("40 04 62 10 1A 00 00 00", 0x101A, 0),
      ("40 04 62 11 E5 01 00 00", 0x11E5, 1),
      ("40 04 62 10 73 01", 0x1073, 1),
    )
    for timestamp, (frame, identifier, value) in enumerate(examples, start=1):
      self.assertIn(address, parser.update([(timestamp, [(address, bytes.fromhex(frame), 0)])]))
      self.assertEqual(parser.vl[address], {
        "EXTENDED_ADDRESS": 0x40,
        "ISO_TP_HEADER": 0x04,
        "SERVICE": 0x62,
        "DATA_IDENTIFIER": identifier,
        "RECORD_BYTE_0": value,
      })
