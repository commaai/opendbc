import unittest
from unittest import mock

from opendbc.car import uds


class TestIsoTpStMin(unittest.TestCase):
  def _make_client(self) -> uds.CanClient:
    return uds.CanClient(lambda *args: None, list, 0x7E0, 0x7E8, 0)

  def test_tx_st_min_microseconds(self):
    client = self._make_client()
    for us_100 in range(1, 10):
      separation_time = us_100 / 10000
      with self.subTest(separation_time=separation_time):
        msg = uds.IsoTpMessage(client, separation_time=separation_time)
        self.assertEqual(msg.flow_control_msg[2], 0xF0 + us_100)

  def test_tx_st_min_milliseconds(self):
    client = self._make_client()
    cases = [
      (0, 0x00),
      (0.001, 0x01),
      (0.01, 0x0A),
      (0.05, 0x32),
      (0.127, 0x7F),
    ]
    for separation_time, expected in cases:
      with self.subTest(separation_time=separation_time):
        msg = uds.IsoTpMessage(client, separation_time=separation_time)
        self.assertEqual(msg.flow_control_msg[2], expected)

  def test_tx_st_min_out_of_range(self):
    client = self._make_client()
    for invalid in (-0.001, 0.128, 1.0):
      with self.subTest(separation_time=invalid):
        with self.assertRaisesRegex(Exception, "Separation time not in range"):
          uds.IsoTpMessage(client, separation_time=invalid)

  def test_rx_st_min_all_values(self):
    client = self._make_client()
    for st_min in range(256):
      if st_min <= 0x7F:
        expected = st_min / 1000.
      elif 0xF1 <= st_min <= 0xF9:
        expected = (st_min - 0xF0) / 10000.
      else:
        expected = 0.127

      with self.subTest(st_min=hex(st_min)):
        msg = uds.IsoTpMessage(client)
        msg.send(bytes(20))
        with mock.patch.object(client, "send") as send:
          msg._isotp_rx_next(bytes([0x30, 0x00, st_min, 0, 0, 0, 0, 0]))
        self.assertAlmostEqual(send.call_args.kwargs["delay"], expected, places=9)

  def test_st_min_round_trip(self):
    client = self._make_client()
    for separation_time in (0, 0.0001, 0.0003, 0.0006, 0.0009, 0.001, 0.01, 0.127):
      with self.subTest(separation_time=separation_time):
        fc_msg = uds.IsoTpMessage(client, separation_time=separation_time).flow_control_msg
        rx_msg = uds.IsoTpMessage(client)
        rx_msg.send(bytes(20))
        with mock.patch.object(client, "send") as send:
          rx_msg._isotp_rx_next(fc_msg)
        self.assertAlmostEqual(send.call_args.kwargs["delay"], separation_time, places=9)
