import os
import tempfile
import unittest

from opendbc.can import CANDefine, CANPacker, CANParser
from opendbc.can.dbc import DBC
from opendbc.can.tests import TEST_DBC


class TestCanParserPackerExceptions(unittest.TestCase):
  def test_civic_exceptions(self):
    dbc_file = "honda_civic_touring_2016_can_generated"
    dbc_invalid = dbc_file + "abcdef"
    msgs = [("STEERING_CONTROL", 50)]
    with self.assertRaises(FileNotFoundError):
      CANParser(dbc_invalid, msgs, 0)
    with self.assertRaises(FileNotFoundError):
      CANPacker(dbc_invalid)
    with self.assertRaises(FileNotFoundError):
      CANDefine(dbc_invalid)
    with self.assertRaises(KeyError):
      CANDefine(TEST_DBC)

    parser = CANParser(dbc_file, msgs, 0)
    with self.assertRaises(IndexError):
      parser.update([b''])

    # Everything is supposed to work below
    CANParser(dbc_file, msgs, 0)
    CANParser(dbc_file, [], 0)
    CANPacker(dbc_file)
    CANDefine(dbc_file)

  def test_malformed_lines(self):
    good = 'BO_ 100 MSG: 8 XXX\n SG_ SIG : 0|8@1+ (1,0) [0|255] "" XXX\n'
    bad_lines = [
      'BO_ 100 MSG 8 XXX',                            # missing colon
      ' SG_ SIG : 0|8@1+ (1,0) "" XXX',               # missing range
      'VAL_ 100 SIG 0 "OFF" 1 "ON"',                  # missing semicolon
    ]
    with tempfile.TemporaryDirectory() as d:
      for i, bad in enumerate(bad_lines):
        path = os.path.join(d, f"bad_{i}.dbc")  # DBC() is cached by path
        with self.subTest(line=bad):
          with open(path, "w") as f:
            f.write(good + bad + "\n")
          with self.assertRaises(RuntimeError):
            DBC(path)
