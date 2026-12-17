from opendbc.car.structs import CarParams
from opendbc.car.byd.values import CAR

Ecu = CarParams.Ecu


# Read off a 2022 India-spec Atto 3 (VIN LGXCE4CB7P2000372). The engine ECU is the only one on
# the car that returns a software version: a read of DID 0xF194 at 0x7e0 on bus 0. Its value was
# byte-identical before and after a BYD software update that changed 16 of the car's CAN
# addresses, which is why this port fingerprints on firmware rather than on the CAN message set.
FW_VERSIONS = {
  CAR.BYD_ATTO_3: {
    (Ecu.engine, 0x7e0, None): [
      b'H7\x00\x11V\xfd\x00\x12!',
    ],
  },
}
