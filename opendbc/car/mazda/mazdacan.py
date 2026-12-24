from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import Buttons, MazdaFlags

# Keep the camera's radar inputs alive during takeover. These are stock empty slots, with only
# the low counter nibble in the last byte varying. Never put a model-derived object in them.
EMPTY_RADAR_TRACKS = (
  bytes.fromhex("fff7fefe1fc00080"),
  bytes.fromhex("fff7fefe1fc78c80"),
  bytes.fromhex("fff7fefe1fc00000"),
  bytes.fromhex("fff7fefe1fc00000"),
  bytes.fromhex("fff7fe7ffbff3fc0"),
  bytes.fromhex("fff7fe7ffbff3fc0"),
)


def create_radar_frames(bus, counter):
  return [CanData(0x499, b"\x00\x08\xc0\x00\x00\x00\x00\x00", bus)] + [
    CanData(addr, data[:7] + bytes([data[7] | (counter % 16)]), bus)
    for addr, data in enumerate(EMPTY_RADAR_TRACKS, start=0x361)
  ]


def create_acc_command(packer, bus, counter, accel, *, engaged, available, brake_pressed, stopping, resume):
  values = {
    "ERROR_STATUS": 1,
    "STATIC_1": 0x7ff,
    "CTR": counter % 16,
    "ACCEL_CMD": accel if engaged else 8190 / 1024 - 4,  # stock standby sentinel
    "NEW_SIGNAL_7": int(available or engaged),
    "ACC_ACTIVE": int(engaged),
    "ACC_SET_ALLOWED": int(engaged or (available and not brake_pressed)),
    "STOPPING": int(engaged and stopping),
    "STOPPING_2": int(engaged and stopping),
    "RESUME_UNLATCHING": int(engaged and resume),
  }
  _, dat, _ = packer.make_can_msg("CRZ_INFO", bus, values)
  # Mazda excludes the STOPPING and RESUME_UNLATCHING bits from the inverted checksum.
  values["CHKSUM"] = ~(sum(dat[:7]) - (dat[5] & 0x04) - (dat[6] & 0x40)) & 0xff
  return packer.make_can_msg("CRZ_INFO", bus, values)


def create_crz_ctrl(packer, bus, *, engaged, available, gap, body_hold, hbc_request, steer_required):
  return packer.make_can_msg("CRZ_CTRL", bus, {
    "MSG_1_INV": 1,
    "MSG_1_INV_COPY": 1,
    "NEW_SIGNAL_8": 1,
    "CRZ_ACTIVE": int(engaged),
    "CRZ_AVAILABLE": int(available or engaged),
    "DISTANCE_SETTING": gap if available or engaged else 0,
    "ACC_ACTIVE_2": int(engaged and not body_hold),
    "NEW_SIGNAL_3": int(hbc_request),  # stock radar relays the front camera's high-beam request
    "HANDS_OFF_STEERING": int(steer_required),
    "HANDS_ON_STEER_WARN": 9 if steer_required else 0,
  })


def create_steering_control(packer, CP, frame, apply_torque, lkas):

  tmp = apply_torque + 2048

  lo = tmp & 0xFF
  hi = tmp >> 8

  # copy values from camera
  b1 = int(lkas["BIT_1"])
  er1 = int(lkas["ERR_BIT_1"])
  lnv = 0
  ldw = 0
  er2 = int(lkas["ERR_BIT_2"])

  # Some older models do have these, newer models don't.
  # Either way, they all work just fine if set to zero.
  steering_angle = 0
  b2 = 0

  tmp = steering_angle + 2048
  ahi = tmp >> 10
  amd = (tmp & 0x3FF) >> 2
  amd = (amd >> 4) | ((amd & 0xF) << 4)
  alo = (tmp & 0x3) << 2

  ctr = frame % 16
  # bytes:     [    1  ] [ 2 ] [             3               ]  [           4         ]
  csum = 249 - ctr - hi - lo - (lnv << 3) - er1 - (ldw << 7) - (er2 << 4) - (b1 << 5)

  # bytes      [ 5 ] [ 6 ] [    7   ]
  csum = csum - ahi - amd - alo - b2

  if ahi == 1:
    csum = csum + 15

  if csum < 0:
    if csum < -256:
      csum = csum + 512
    else:
      csum = csum + 256

  csum = csum % 256

  values = {}
  if CP.flags & MazdaFlags.GEN1:
    values = {
      "LKAS_REQUEST": apply_torque,
      "CTR": ctr,
      "ERR_BIT_1": er1,
      "LINE_NOT_VISIBLE": lnv,
      "LDW": ldw,
      "BIT_1": b1,
      "ERR_BIT_2": er2,
      "STEERING_ANGLE": steering_angle,
      "ANGLE_ENABLED": b2,
      "CHKSUM": csum
    }

  return packer.make_can_msg("CAM_LKAS", 0, values)


def create_alert_command(packer, cam_msg: dict, ldw: bool, steer_required: bool, *, radar_replacing: bool = False):
  values = {s: cam_msg[s] for s in [
    "LINE_VISIBLE",
    "LINE_NOT_VISIBLE",
    "LANE_LINES",
    "BIT1",
    "BIT2",
    "BIT3",
    "NO_ERR_BIT",
    "S1",
    "S1_HBEAM",
  ]}
  if radar_replacing:
    values["ERR_BIT"] = cam_msg["ERR_BIT"]
  values.update({
    # TODO: what's the difference between all these? do we need to send all?
    "HANDS_WARN_3_BITS": 0b111 if steer_required else 0,
    "HANDS_ON_STEER_WARN": steer_required,
    "HANDS_ON_STEER_WARN_2": steer_required,

    # TODO: right lane works, left doesn't
    # TODO: need to do something about L/R
    "LDW_WARN_LL": 0,
    "LDW_WARN_RL": 0,
  })
  return packer.make_can_msg("CAM_LANEINFO", 0, values)


def create_button_cmd(packer, CP, counter, button):

  can = int(button == Buttons.CANCEL)
  res = int(button == Buttons.RESUME)

  if CP.flags & MazdaFlags.GEN1:
    values = {
      "CAN_OFF": can,
      "CAN_OFF_INV": (can + 1) % 2,

      "SET_P": 0,
      "SET_P_INV": 1,

      "RES": res,
      "RES_INV": (res + 1) % 2,

      "SET_M": 0,
      "SET_M_INV": 1,

      "DISTANCE_LESS": 0,
      "DISTANCE_LESS_INV": 1,

      "DISTANCE_MORE": 0,
      "DISTANCE_MORE_INV": 1,

      "MODE_X": 0,
      "MODE_X_INV": 1,

      "MODE_Y": 0,
      "MODE_Y_INV": 1,

      "BIT1": 1,
      "BIT2": 1,
      "BIT3": 1,
      "CTR": (counter + 1) % 16,
    }

    return packer.make_can_msg("CRZ_BTNS", 0, values)
