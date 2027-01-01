import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR

# the camera's CAM_LKAS during a lane departure warning set to vibration (LDW_VIBRATION, byte 2 bit 7), from
# commaCarSegments MAZDA_CX5_2022: with the lines visible (089b3bf222c1f0f0/0000041a--a218e9cc11/8), and with
# LINE_NOT_VISIBLE set too (byte 2 bit 3, 4c29401091968353/0000004b--1109d20785/10)
CAM_LDW = "38B080200200009C"
CAM_LDW_LINE_NOT_VISIBLE = "6800882002000041"


class TestMazdaSteeringControl(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], False, False, False)
    self.packer = CANPacker("mazda_2017")

  def parse(self, dat: bytes, bus: int) -> dict:
    cp = CANParser("mazda_2017", [("CAM_LKAS", float("nan"))], bus)
    cp.update([(0, [(0x243, dat, bus)])])
    return dict(cp.vl["CAM_LKAS"])

  def from_camera(self, lkas: dict) -> bytes:
    """openpilot's CAM_LKAS for this camera frame, with the camera's own torque request and counter"""
    _, dat, bus = mazdacan.create_steering_control(self.packer, self.CP, int(lkas["CTR"]), int(lkas["LKAS_REQUEST"]),
                                                   lkas)
    assert bus == 0
    return dat

  def test_camera_ldw_vibration_is_kept(self):
    # every bit and the checksum are the camera's
    cam = bytes.fromhex(CAM_LDW)
    dat = self.from_camera(self.parse(cam, 2))
    assert dat == cam
    assert self.parse(dat, 0)["LDW_VIBRATION"] == 1

  def test_line_not_visible_is_not_copied(self):
    # the camera's frame but for LINE_NOT_VISIBLE, cleared, and the checksum, which subtracts it, 8 more
    cam = bytes.fromhex(CAM_LDW_LINE_NOT_VISIBLE)
    dat = self.from_camera(self.parse(cam, 2))
    want = bytearray(cam)
    want[2] &= ~0x08
    want[7] = (want[7] + 0x08) % 256
    assert dat == bytes(want)
    out = self.parse(dat, 0)
    assert out["LINE_NOT_VISIBLE"] == 0
    assert out["LDW_VIBRATION"] == 1

  def test_no_vibration_without_the_camera(self):
    # openpilot never asks for the vibration itself
    lkas = self.parse(bytes.fromhex(CAM_LDW), 2)
    lkas["LDW_VIBRATION"] = 0
    assert self.parse(self.from_camera(lkas), 0)["LDW_VIBRATION"] == 0


if __name__ == "__main__":
  unittest.main()
