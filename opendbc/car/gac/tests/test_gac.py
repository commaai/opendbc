import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car import Bus, structs
from opendbc.car.gac.carcontroller import CarController
from opendbc.car.gac.gaccan import create_lkas_cmd, gac_checksum

DBC_NAME = "gac_aion_ut"

# Real frames from route 6ce39a91e8d24b65/0000008e--5faa2a0e3d, one per message with an E2E CRC.
# CAM_BSD (0x19B) is left out: its CRC constant changes, so it is read without a checksum check
REAL_FRAMES = {
  0x160: "2A4C39091C00FF00033FFE1770048000FFFE0000FFFE003FD77057702000FFFF00000020000000C1000400800000000000000000000000000000000000000000",
  0x16B: "791504AE6F0220AD80000080400020BD9402BF36680000276166640274000105005CC800011002004007D4000000000000000000000000000000000000000000",
  0x17B: "CE426DC0004000000000040FFF030000000000C000000000000087D0000000000000000000000000000000000000000000000000000000000000000000000000",
  0x17C: "D176AA4020AAF40A05641388000000001303FF001003FE0000000000000007D00001300001F40000000000000000138813880030000000000000000000000000",
  0x188: "44846D0000001428E100FF199B1C8A62000CB409C9A4285114C4007FFF7FF80114C42FFC0000888102003FC23C00134C00003FF4013800000000000000000000",
  0x193: "02A0D530000000000000010000000000000000000000000000000000762860000000000000000000000000000000000000000000000000000000000000000000",
  0x1C5: "8655370000000070DCE00015C6000000012FFFE0053883430000002B8C24B3572000A3F800000000000000962595C800000003C0000000000000000000000000",
  0x20B: "68895608468621302830001FA3FE00008A327C487E8030001FA3FE00000020000000000020000000000020000000000000000000000000000000000000000000",
  0x20F: "0CB0567FEFFDFFBFF00000983096DC00083203577A9849002203FF7FEFFC000007FEFFDFF8000000000000000000000000000000000000000000000000000000",
  0x263: "B9651D00000000000000000000000000000000000000000001000000000008000000000000000000000000000000000000000000000000000000000000000000",
  0x267: "05E31D08F5094508FD093504B8E00E536AFCF550C255000000000000000000000000000000000000000000000001900001000000000000290000000000000000",
  0x2C2: "EFF63F10643A40000000023444000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
  0x338: "B2923F04913002C0020C803FF1FFE0022000080641401F10240040000000000000000001A00000000000010000043C00C480200A000000060000000000000000",
  0x343: "DD1E3B0000FEFEFEFEFEFEFEFEFEFEFEFE1000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
  0x3B3: "312E2B00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000",
}
# the camera's LKAS_CMD just after its counter wrapped from 255 to 0
REAL_LKAS_CMD_COUNTER_WRAP = "63C50040215BF40A056414500000000012040D001003FE0000000000000007D00000000001F40000000000000000138813880030000000000000000000000000"

# the camera's LKAS_CMD in standby (0x40) with stock ACC engaged and requesting acceleration
REAL_CAMERA_LKAS_CMD = "F605D440212BF40A0564140000000000120406001003FE0000000000000007D00000000001F40000000000000000138813880030000000000000000000000000"

# EPS_STEERING and WHEEL_SPEEDS at the same moment of a hard left turn (+116 deg) at 22 km/h, and a gentle right at 36 km/h
TURNS = {
  "left": ("1839BFB6070123008000004020002301D402582B0000002580EA6402A100010D006BB800021002004007D6000000000000000000000000000000000000000000",
           "2000FA0C250D0D0BAD0CE504F3D3EE8DFED7F550C255000000000000000000000000000000000000000000000001900001000000000000290000000000000000"),
  "right": ("5FCB55A91F001DCF8000004020001DD0D40258306000002580CF640235000106005158000210020040082A000000000000000000000000000000000000000000",
            "27E34414551445147D145504F2B38C8C7E92F550C455000000000000000000000000000000000000000000000001900001000000000000290000000000000000"),
}

# what openpilot may change in LKAS_CMD: CHECKSUM/COUNTER (bytes 0-2), LKAS_STATE (3), STEER_ANGLE_CMD (4-5), LKAS_FLAGS_ICA (byte 8 bit 7)
OWN_BITS = {0: 0xFF, 1: 0xFF, 2: 0xFF, 3: 0xFF, 4: 0xFF, 5: 0xFF, 8: 0x80}


def decode(addr: int, hexdata: str) -> dict[str, float]:
  msg = DBC(DBC_NAME).addr_to_msg[addr]
  dat = bytes.fromhex(hexdata)
  return {name: sig.get_raw_value(dat) * sig.factor + sig.offset for name, sig in msg.sigs.items()}


class TestGacCan(unittest.TestCase):
  def test_checksums(self):
    crc16 = SimpleNamespace(size=16)  # the CRC-16 in bytes 0-1 (not every one of these messages is in the DBC)
    for addr, hexdata in [*REAL_FRAMES.items(), (0x17C, REAL_LKAS_CMD_COUNTER_WRAP)]:
      dat = bytearray.fromhex(hexdata)
      self.assertEqual(gac_checksum(addr, crc16, dat), dat[0] | (dat[1] << 8), hex(addr))

  def test_sign_convention(self):
    # positive steering angle is left: in a left turn the right wheels are on the outside and turn faster
    for turn, (eps, wheels) in TURNS.items():
      angle = decode(0x16B, eps)["STEER_ANGLE"]
      w = decode(0x267, wheels)
      right_faster = (w["WHEEL_SPEED_FR"] + w["WHEEL_SPEED_RR"]) > (w["WHEEL_SPEED_FL"] + w["WHEEL_SPEED_RL"])
      self.assertEqual(angle > 0, turn == "left", turn)
      self.assertEqual(right_faster, turn == "left", turn)

  def test_lkas_cmd_copies_camera(self):
    packer = CANPacker(DBC_NAME)
    camera = bytes.fromhex(REAL_CAMERA_LKAS_CMD)
    lkas_cmd = decode(0x17C, REAL_CAMERA_LKAS_CMD)
    for lat_active in (False, True):
      _, dat, _ = create_lkas_cmd(packer, lkas_cmd, lat_active, -12.3, counter=7)
      self.assertEqual(len(dat), 64)
      for i, (ours, theirs) in enumerate(zip(dat, camera, strict=True)):
        self.assertEqual(ours & ~OWN_BITS.get(i, 0) & 0xFF, theirs & ~OWN_BITS.get(i, 0) & 0xFF, (lat_active, i))
      sent = decode(0x17C, dat.hex())
      self.assertEqual(sent["COUNTER"], 7)
      if lat_active:
        self.assertEqual((sent["LKAS_STATE"], sent["LKAS_FLAGS_ICA"]), (0x80, 1))
        self.assertAlmostEqual(sent["STEER_ANGLE_CMD"], -12.3, places=5)
      else:
        self.assertEqual(dat[3:], camera[3:])  # standby: the camera's frame, only the counter and CRC are ours


class TestGacCarController(unittest.TestCase):
  def setUp(self):
    self.CC = CarController({Bus.main: DBC_NAME}, structs.CarParams())

  def update(self, lat_active: bool, angle: float, wheel: float = 0., steering_pressed: bool = False, camera: dict | None = None):
    CS = SimpleNamespace(out=SimpleNamespace(vEgoRaw=20., steeringAngleDeg=wheel, steeringPressed=steering_pressed),
                         lkas_cmd=decode(0x17C, REAL_CAMERA_LKAS_CMD) if camera is None else camera)
    CC = SimpleNamespace(latActive=lat_active, actuators=structs.CarControl.Actuators(steeringAngleDeg=angle).as_reader())
    _, sends = self.CC.update(CC, CS, 0)
    return [decode(0x17C, dat.hex()) for _, dat, _ in sends]

  def test_nothing_sent_without_a_camera_frame(self):
    self.assertEqual(self.update(True, 5., camera={}), [])

  def test_hands_back_when_driver_steers(self):
    sent, = self.update(True, 5., steering_pressed=True)
    self.assertEqual(sent["LKAS_STATE"], 0x40)
    self.assertEqual(sent["STEER_ANGLE_CMD"], decode(0x17C, REAL_CAMERA_LKAS_CMD)["STEER_ANGLE_CMD"])

  def test_ramps_from_the_angle_sent(self):
    # the camera's standby angle goes out while not steering; the first steering frame must ramp from it (as the panda
    # checks), not from the wheel angle
    camera_angle = decode(0x17C, REAL_CAMERA_LKAS_CMD)["STEER_ANGLE_CMD"]
    self.update(False, 0., wheel=camera_angle + 5.)
    sent, = self.update(True, camera_angle + 5., wheel=camera_angle + 5.)
    self.assertEqual(sent["LKAS_STATE"], 0x80)
    self.assertLessEqual(abs(sent["STEER_ANGLE_CMD"] - camera_angle), 0.5 + 1e-3)


if __name__ == "__main__":
  unittest.main()
