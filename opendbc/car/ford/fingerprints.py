from opendbc.car.fingerprints import FingerprintsBase


class Fingerprints(FingerprintsBase):
  def __init__(self):
    super().__init__()

  def get_ecu_addrs(self):
    return {
      "EPS": 0x730,  # Power Steering Control Module (PSCM)
      "ABS": 0x760,  # Anti-Lock Brake System (ABS)
      "FWD_Radar": 0x764,  # Cruise Control Module (CCM)
      "FWD_Camera": 0x706,  # Image Processing Module A (IPMA)
      "Engine": 0x7E0,  # Powertrain Control Module (PCM)
      "ShiftByWire": 0x732,  # Gear Shift Module (GSM)
      "Debug": 0x7D0,  # Accessory Protocol Interface Module (APIM)
    }

  def get_fw_versions(self):
    return {
      "EPS": [
        b"14D003",
      ],
      "ABS": [
        b"2D053",
      ],
      "FWD_Radar": [
        b"14D049",
      ],
      "FWD_Camera": [
        b"14F397",  # Ford Q3
        b"14H102",  # Ford Q4
      ],
    }
