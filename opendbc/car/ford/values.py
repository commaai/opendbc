from opendbc.car.values import ValuesBase


class Values(ValuesBase):
  def __init__(self):
    super().__init__()

  def get_platform_codes(self):
    return {
      "EPS": [
        0x1234,
        0x5678,
      ],
      "ABS": [
        0x9012,
        0x3456,
      ],
      "FWD_Radar": [
        0x7890,
        0x2345,
      ],
      "FWD_Camera": [
        0x6789,
        0x4567,
      ],
    }
