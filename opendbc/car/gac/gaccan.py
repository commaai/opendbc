from opendbc.car.crc import CRC16_XMODEM, CRC8J1850

# 64-byte ACANFD frames, AUTOSAR E2E profile 5 style: CRC-16 (poly 0x1021) over bytes 2..57, stored little-endian in
# bytes 0..1, counter in byte 2. The E2E init value and data ID fold into one constant per message.
E2E_P5_END = 58
E2E_P5_XOR = {
  0x160: 0x63B3, 0x16B: 0x26DE, 0x17B: 0x50DF, 0x17C: 0x9752, 0x188: 0x9731, 0x193: 0xFCFC, 0x19B: 0x7555, 0x1C5: 0xFA79,
  0x20B: 0xC201, 0x20F: 0xA463, 0x263: 0xE969, 0x267: 0xEA1A, 0x2C2: 0x63EE, 0x338: 0x1E98, 0x343: 0xB144, 0x3B3: 0x7BEA,
}
YAW_ACCEL = 0x208


def gac_checksum(address: int, sig, d: bytearray) -> int:
  if sig.size == 16:
    crc = 0
    for b in d[2:E2E_P5_END]:
      crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ b]) & 0xFFFF
    return crc ^ E2E_P5_XOR[address]
  if address == YAW_ACCEL:
    crc = 0
    for b in d[1:8]:
      crc = CRC8J1850[crc ^ b]
    return crc ^ 0xDB
  # remaining 8-byte frames
  return (~sum(d[:7])) & 0xFF


def create_lkas_cmd(packer, lkas_cmd: dict, lat_active: bool, apply_angle: float, counter: int):
  # copy the camera's frame (it also carries the ACC state) and replace only the steering part.
  # not steering: keep the camera's own state (0x00 off / 0x40 standby) and command, any mismatch makes
  # the car report the front safety assist (AEB) as unavailable
  # not steering: send the camera's frame unchanged. the car flags front assist unavailable (and pulses the left
  # blinker) when this frame differs from what the camera would send, even only in the standby angle
  values = {k: v for k, v in lkas_cmd.items() if k not in ("CHECKSUM", "COUNTER")}
  if lat_active:
    values["LKAS_STATE"] = 0x80
    values["LKAS_FLAGS_ICA"] = 1
    values["STEER_ANGLE_CMD"] = apply_angle
  values["COUNTER"] = counter
  return packer.make_can_msg("LKAS_CMD", 0, values)
