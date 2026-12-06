from opendbc.car.structs import CarParams
from opendbc.car.byd.values import CAR

Ecu = CarParams.Ecu

# Read off a 2022 India-spec Atto 3 (VIN LGXCE4CB7P2000372) with a UDS version request on
# bus 0. Both versions were identical before and after a BYD software update that changed
# 16 of the car's CAN addresses, so they are stable where a CAN fingerprint is not.
FW_VERSIONS = {
  CAR.BYD_ATTO_3: {
    (Ecu.engine, 0x7e0, None): [
      b'H7\x00\x11V\xfd\x00\x12!',
    ],
    (Ecu.hvac, 0x7b3, None): [
      b'\xf1\x8b\x00\x00\x00\xff',
    ],
  },
}
