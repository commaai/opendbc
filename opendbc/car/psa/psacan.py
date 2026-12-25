def psa_checksum(address: int, sig, d: bytearray) -> int:
  chk_ini = {0x452: 0x4, 0x38D: 0x7, 0x42D: 0xC}.get(address, 0xB)
  byte = sig.start_bit // 8
  d[byte] &= 0x0F if sig.start_bit % 8 >= 4 else 0xF0
  checksum = sum((b >> 4) + (b & 0xF) for b in d)
  return (chk_ini - checksum) & 0xF


def create_lka_steering(packer, lat_active: bool, apply_angle: float, status: int):
  values = {
    'DRIVE': 1,
    'STATUS': status,
    'LXA_ACTIVATION': 1,
    'TORQUE_FACTOR': lat_active * 100,
    'SET_ANGLE': apply_angle,
  }

  return packer.make_can_msg('LANE_KEEP_ASSIST', 0, values)


def create_acc_cancel(packer, cruise_stock_values):
  # same as the stock message when ACC turns off
  values = cruise_stock_values | {
    'COUNTER': (cruise_stock_values['COUNTER'] + 1) % 16,
    'RVV_ACC_ACTIVATION_REQ': 0,
    'SPEED_SETPOINT': 255,
    'CHECKSUM_CONS_RVV_LVV2': 0,
    'INTER_VEHICLE_TIME_SETPOINT': 6.2,
  }

  return packer.make_can_msg('HS2_DAT_MDD_CMD_452', 1, values)
