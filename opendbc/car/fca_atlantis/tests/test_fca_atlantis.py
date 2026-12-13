import unittest

from opendbc.car.fca_atlantis.values import CAR
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu

EPS_ADDR = 0x18da30f1
ABS_ADDR = 0x18da28f1
CAMERA_ADDR = 0x18da31f1

EPS_2022 = b'\x01\x01S2FI04EB00\x00\x0b'
ABS_2022 = b'\x01\x01\x18\x06\x01\x00      \x00\x01'
CAM_2022 = b'\x01\x01\x06\x00\x06 \x00\x03 \x00\x00\x01\x00&'
EPS_NEW = b'\x01\x01FI07AA00-0\x00\x0b'
CAM_NEW = b'\x01\x01\x06\x00\x07 \x00\x03 \x00\x00\x01\x00&'


def car_fw(versions):
  ecus = {EPS_ADDR: Ecu.eps, ABS_ADDR: Ecu.abs, CAMERA_ADDR: Ecu.fwdCamera}
  return [CarParams.CarFw(ecu=ecus[addr], fwVersion=v, address=addr, subAddress=0, brand='fca_atlantis')
          for addr, v in versions.items()]


class TestFcaAtlantis(unittest.TestCase):
  def test_abs_not_needed(self):
    for versions in ({EPS_ADDR: EPS_2022, CAMERA_ADDR: CAM_2022},
                     {EPS_ADDR: EPS_2022, CAMERA_ADDR: CAM_2022, ABS_ADDR: ABS_2022}):
      exact, matches = match_fw_to_car(car_fw(versions), '')
      assert exact and matches == {CAR.RAM_PROMASTER}, versions

  def test_eps_and_camera_required(self):
    # a van without the ADAS camera must not fingerprint
    for versions in ({},
                     {EPS_ADDR: EPS_2022, ABS_ADDR: ABS_2022},
                     {CAMERA_ADDR: CAM_2022, ABS_ADDR: ABS_2022},
                     {EPS_ADDR: EPS_2022, ABS_ADDR: ABS_2022, CAMERA_ADDR: CAM_NEW},
                     {EPS_ADDR: EPS_NEW, ABS_ADDR: ABS_2022, CAMERA_ADDR: CAM_2022}):
      _, matches = match_fw_to_car(car_fw(versions), '')
      assert matches == set(), versions
