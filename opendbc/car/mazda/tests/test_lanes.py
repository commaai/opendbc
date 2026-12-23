import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.mazda import mazdacan

# the camera's CAM_LANEINFO, from commaCarSegments MAZDA_CX5_2022, by FSC_LANE_RECOGNITION_STATE and HBC_INDICATOR
CAMERA = {
  "off": "4002000000001040",  # 1694d5373140d661/0000026a--b2642cac9f/13
  "active": "4102000000001040",  # 05b33d4c702e25e4/00000000--7d2f6b6191/1
  "standby": "4201000000001040",  # 05b33d4c702e25e4/00000000--7d2f6b6191/1
  "unavailable, hbc orange": "036000000004F060",  # 065646b93d7bbb2b/0000006a--0a45426e29/12
  "hbc green": "0122000A00000040",  # 238faddb17f2b830/00000001--0a9ce8f6f5/11
}
FIELDS = ["FSC_LANE_RECOGNITION_STATE", "LANE_LINES", "HBC_INDICATOR"]
BITS = (0b11 << 0) | (0b111 << 8) | (0b11 << 13)  # their bits: 1-0, 10-8, 14-13


class TestMazdaLanes(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("mazda_2017")

  def parse(self, dat: bytes, bus: int) -> dict:
    cp = CANParser("mazda_2017", [("CAM_LANEINFO", float("nan"))], bus)
    cp.update([(0, [(0x440, dat, bus)])])
    return dict(cp.vl["CAM_LANEINFO"])

  def sent(self, cam: str) -> bytes:
    _, dat, bus = mazdacan.create_alert_command(self.packer, self.parse(bytes.fromhex(cam), 2), False, False)
    assert bus == 0
    return dat

  def test_the_cameras_lane_and_hbc_state_is_copied(self):
    # openpilot's frame carries the camera's three fields, bit for bit
    for kind, cam in CAMERA.items():
      with self.subTest(kind=kind):
        dat = self.sent(cam)
        assert int.from_bytes(dat[:2], "little") & BITS == int.from_bytes(bytes.fromhex(cam)[:2], "little") & BITS
        msg, out = self.parse(bytes.fromhex(cam), 2), self.parse(dat, 0)
        for f in FIELDS:
          assert out[f] == msg[f], f

  def test_openpilots_lanes_while_it_steers(self):
    # the camera's frame in standby (both lines hollow) and active: while openpilot steers, the lane lines are the ones
    # hudControl asks for (both, today), and the camera's state and lamp stay
    for kind in ("standby", "active"):
      msg = self.parse(bytes.fromhex(CAMERA[kind]), 2)
      for (left, right), want in {(True, True): 2, (True, False): 3, (False, True): 4, (False, False): 1}.items():
        with self.subTest(kind=kind, left=left, right=right):
          _, dat, _ = mazdacan.create_alert_command(self.packer, msg, False, False, True, left, right)
          out = self.parse(dat, 0)
          assert out["LANE_LINES"] == want
          assert (out["FSC_LANE_RECOGNITION_STATE"], out["HBC_INDICATOR"]) == \
                 (msg["FSC_LANE_RECOGNITION_STATE"], msg["HBC_INDICATOR"])

  def test_the_cameras_lanes_when_openpilot_doesnt_steer(self):
    msg = self.parse(bytes.fromhex(CAMERA["standby"]), 2)
    _, dat, _ = mazdacan.create_alert_command(self.packer, msg, False, False, False, True, True)
    assert self.parse(dat, 0)["LANE_LINES"] == msg["LANE_LINES"] == 1


if __name__ == "__main__":
  unittest.main()
