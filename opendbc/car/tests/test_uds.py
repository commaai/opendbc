import unittest

from opendbc.car.uds import CanClient, IsoTpMessage

# ISO 15765-2: STmin 0x00-0x7F is 0-127 ms, 0xF1-0xF9 is 100-900 us.
# Any other received value is reserved and the sender must use 127 ms.
_RESERVED_STMIN_DELAY = 0.127


class _RecordingClient(CanClient):
  def __init__(self):
    super().__init__(lambda *_args: None, list, 0x7E0, 0x7E8, 0)
    self.delays: list[float] = []

  def send(self, msgs, delay=0):
    self.delays.append(delay)


def _flow_control(st_min: int) -> bytes:
  return bytes([0x30, 0x00, st_min, 0x00, 0x00, 0x00, 0x00, 0x00])


class TestIsoTpSeparationTime(unittest.TestCase):
  def test_flow_control_encodes_microsecond_stmin(self):
    for hundred_us in range(1, 10):
      with self.subTest(microseconds=hundred_us * 100):
        msg = IsoTpMessage(_RecordingClient(), separation_time=hundred_us * 100e-6)
        self.assertEqual(msg.flow_control_msg[2], 0xF0 + hundred_us)

  def test_flow_control_encodes_millisecond_stmin(self):
    cases = {0.0: 0x00, 0.01: 0x0A, 0.127: 0x7F}
    for separation_time, st_min in cases.items():
      with self.subTest(separation_time=separation_time):
        msg = IsoTpMessage(_RecordingClient(), separation_time=separation_time)
        self.assertEqual(msg.flow_control_msg[2], st_min)

  def test_received_stmin_sets_consecutive_frame_delay(self):
    cases = {
      0x00: 0.0,
      0x0A: 0.01,
      0x7F: 0.127,
      0xF1: 100e-6,
      0xF3: 300e-6,
      0xF6: 600e-6,
      0xF9: 900e-6,
      0x80: _RESERVED_STMIN_DELAY,
      0xF0: _RESERVED_STMIN_DELAY,
      0xFA: _RESERVED_STMIN_DELAY,
      0xFF: _RESERVED_STMIN_DELAY,
    }
    for st_min, expected in cases.items():
      with self.subTest(st_min=hex(st_min)):
        client = _RecordingClient()
        msg = IsoTpMessage(client)
        # Multi-frame request, so the ECU's flow-control STmin applies to the rest.
        msg.send(bytes(20), setup_only=True)
        msg._isotp_rx_next(_flow_control(st_min))
        self.assertEqual(len(client.delays), 1)
        self.assertAlmostEqual(client.delays[0], expected, delta=1e-9)
