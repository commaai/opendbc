import unittest

from opendbc.car import uds


class TestIsoTpMessage(unittest.TestCase):
  def _make_msg(self):
    sent: list[bytes] = []
    client = uds.CanClient(lambda addr, dat, bus: sent.append(dat), list, 0x7B7, 0x7BF, 0)
    return uds.IsoTpMessage(client), sent

  def test_flow_control_block_size_exceeds_remaining(self):
    msg, sent = self._make_msg()
    payload = bytes(range(8))
    msg.send(payload)
    sent.clear()

    msg._isotp_rx_next(bytes([0x30, 0x08, 0x14, 0, 0, 0, 0, 0]))
    self.assertEqual(sent, [b"\x21" + payload[6:8] + b"\x00" * 5])
    self.assertTrue(msg.tx_done)

  def test_flow_control_multi_block_transfer(self):
    msg, sent = self._make_msg()
    payload = bytes(range(25))
    msg.send(payload)
    sent.clear()

    msg._isotp_rx_next(bytes([0x30, 0x02, 0x00, 0, 0, 0, 0, 0]))
    self.assertEqual(sent, [
      b"\x21" + payload[6:13],
      b"\x22" + payload[13:20],
    ])
    self.assertFalse(msg.tx_done)
    sent.clear()

    msg._isotp_rx_next(bytes([0x30, 0x02, 0x00, 0, 0, 0, 0, 0]))
    self.assertEqual(sent, [
      b"\x23" + payload[20:25] + b"\x00" * 2,
    ])
    self.assertTrue(msg.tx_done)

  def test_flow_control_block_size_zero(self):
    msg, sent = self._make_msg()
    payload = bytes(range(20))
    msg.send(payload)
    sent.clear()

    msg._isotp_rx_next(bytes([0x30, 0x00, 0x00, 0, 0, 0, 0, 0]))
    self.assertEqual(sent, [
      b"\x21" + payload[6:13],
      b"\x22" + payload[13:20],
    ])
    self.assertTrue(msg.tx_done)
