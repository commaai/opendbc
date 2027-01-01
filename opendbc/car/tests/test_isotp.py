import unittest

from opendbc.car.isotp import isotp_send


class FakePanda:
  def __init__(self, flow_control: bytes, rx_addr: int, bus: int):
    self.rx = (rx_addr, flow_control, bus)
    self.sent: list[tuple[int, bytes, int]] = []

  def can_send(self, addr, dat, bus):
    self.sent.append((addr, dat, bus))

  def can_send_many(self, msgs):
    self.sent.extend(msgs)

  def can_recv(self):
    return [self.rx]


class TestIsoTp(unittest.TestCase):
  def test_send_multi_frame_bus(self):
    dat = bytes(range(20))
    # block size 0 (send everything) and block size 1 (flow control after each frame)
    for flow_control in (b"\x30\x00\x00", b"\x30\x01\x00"):
      for bus in (0, 1):
        with self.subTest(flow_control=flow_control, bus=bus):
          panda = FakePanda(flow_control.ljust(8, b"\x00"), 0x7E8, bus)
          isotp_send(panda, dat, 0x7E0, bus=bus)
          self.assertEqual(panda.sent, [
            (0x7E0, b"\x10\x14" + dat[:6], bus),
            (0x7E0, b"\x21" + dat[6:13], bus),
            (0x7E0, b"\x22" + dat[13:20], bus),
          ])


if __name__ == "__main__":
  unittest.main()
