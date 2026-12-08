#ifndef SAFETY_MODES_GAC_H
#define SAFETY_MODES_GAC_H

#include "opendbc/safety/declarations.h"

// GAC AION UT (EEA2.5), ACANFD at the ADAS camera. All frames used here are 64 bytes with an
// E2E profile 5 style CRC-16 in bytes 0..1 (little-endian) and an 8-bit counter in byte 2.
#define GAC_EPS_STEERING   0x16BU  // RX from EPS, steering angle
#define GAC_LKAS_CMD       0x17CU  // TX from camera (blocked) and OP to EPS, also carries the ACC state
#define GAC_PEDALS         0x188U  // RX, gas pedal
#define GAC_BRAKE_STATUS   0x1C5U  // RX, brake pedal
#define GAC_WHEEL_SPEEDS   0x267U  // RX from ESC, wheel speeds

#define GAC_MAIN_BUS 0U
#define GAC_CAM_BUS  2U

#define GAC_E2E_END 58U  // CRC covers bytes 2..57
#define GAC_LKAS_TX_TIMEOUT 25000U  // us, 2.5 frames

static uint8_t gac_get_counter(const CANPacket_t *msg) {
  return msg->data[2];
}

static uint32_t gac_get_checksum(const CANPacket_t *msg) {
  return (uint32_t)msg->data[0] | ((uint32_t)msg->data[1] << 8);
}

static uint32_t gac_compute_checksum(const CANPacket_t *msg) {
  // CRC-16 (init 0) XOR a constant per message, which folds in the E2E init value and data ID
  static const uint32_t xor_table[5][2] = {
    {GAC_EPS_STEERING, 0x26DEU},
    {GAC_LKAS_CMD, 0x9752U},
    {GAC_PEDALS, 0x9731U},
    {GAC_BRAKE_STATUS, 0xFA79U},
    {GAC_WHEEL_SPEEDS, 0xEA1AU},
  };
  uint32_t xor_out = 0U;
  for (uint32_t i = 0U; i < 5U; i++) {
    if (xor_table[i][0] == msg->addr) {
      xor_out = xor_table[i][1];
    }
  }

  // CRC-16 lookup table for poly 0x1021 (same as hyundai_common.h)
  static const uint16_t gac_crc16_lut[256] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U, 0x8108U, 0x9129U, 0xA14AU, 0xB16BU,
    0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU, 0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU, 0x2462U, 0x3443U, 0x0420U, 0x1401U,
    0x64E6U, 0x74C7U, 0x44A4U, 0x5485U, 0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U, 0xB75BU, 0xA77AU, 0x9719U, 0x8738U,
    0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU, 0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU, 0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U,
    0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U, 0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U, 0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU,
    0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U, 0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U, 0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU,
    0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU, 0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU, 0x02B1U, 0x1290U, 0x22F3U, 0x32D2U,
    0x4235U, 0x5214U, 0x6277U, 0x7256U, 0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U, 0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U,
    0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU, 0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU, 0x5844U, 0x4865U, 0x7806U, 0x6827U,
    0x18C0U, 0x08E1U, 0x3882U, 0x28A3U, 0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U, 0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU,
    0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U, 0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U, 0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U,
    0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U,
  };
  uint16_t crc = 0U;
  for (uint32_t i = 2U; i < GAC_E2E_END; i++) {
    crc = (uint16_t)((crc << 8U) ^ gac_crc16_lut[((crc >> 8U) ^ msg->data[i]) & 0xFFU]);
  }
  return (uint32_t)crc ^ xor_out;
}

// raw is 0.1 deg, 7800 at center, left positive like openpilot (checked against the comma IMU yaw)
static int gac_angle_from_raw(uint32_t raw) {
  return (int)raw - 7800;
}

// openpilot copies the camera's frame and replaces only the steering part: checksum/counter (bytes 0..2),
// LKAS_STATE (3), STEER_ANGLE_CMD (4..5) and LKAS_FLAGS_ICA (byte 8 bit 7). The rest is fingerprinted (FNV-1a, 32 bit;
// a change confined to one byte always changes it) to check that openpilot's frame is a copy of a recent camera frame
static uint32_t gac_lkas_hash(const CANPacket_t *msg) {
  uint32_t hash = 2166136261U;
  for (int i = 6; i < 64; i++) {
    uint8_t mask = (i == 8) ? 0x7FU : 0xFFU;
    hash = (hash ^ (uint32_t)(msg->data[i] & mask)) * 16777619U;
  }
  return hash;
}

static void gac_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, GAC_EPS_STEERING, GAC_MAIN_BUS)) {
    update_sample(&safety.angle_meas, gac_angle_from_raw(GET_BYTES_BE(msg, 6, 2)));  // STEER_ANGLE
  }

  if (msg_matches(msg, GAC_WHEEL_SPEEDS, GAC_MAIN_BUS)) {
    // 13 bits per wheel, 0.05625 kph
    uint32_t fr = GET_BYTES_BE(msg, 3, 2) >> 3U;
    uint32_t fl = GET_BYTES_BE(msg, 5, 2) >> 3U;
    uint32_t rr = GET_BYTES_BE(msg, 7, 2) >> 3U;
    uint32_t rl = GET_BYTES_BE(msg, 9, 2) >> 3U;
    uint32_t sum = fr + fl + rr + rl;
    safety.vehicle_moving = sum != 0U;
    UPDATE_VEHICLE_SPEED((float)sum / 4.0f * 0.05625f * KPH_TO_MS);
  }

  if (msg_matches(msg, GAC_PEDALS, GAC_MAIN_BUS)) {
    safety.gas_pressed = msg->data[26] > 0U;  // GAS_PEDAL
  }

  if (msg_matches(msg, GAC_BRAKE_STATUS, GAC_MAIN_BUS)) {
    safety.brake_pressed = GET_BIT(msg, 48U);  // BRAKE_PRESSED
  }

  if (msg_matches(msg, GAC_LKAS_CMD, GAC_CAM_BUS)) {
    pcm_cruise_check(GET_BIT(msg, 66U));  // LKAS_FLAGS_ACC_ENGAGED

    // the camera requests steering (LKAS_STATE 0x80) only for its lane departure correction while openpilot is off,
    // ~0.13 s at a time. hand the EPS to the camera for those, like Tesla's stock LKAS
    bool stock_lkas_now = msg->data[3] == 0x80U;
    if (stock_lkas_now && !safety.gac_stock_lkas_prev && !safety.controls_allowed) {
      safety.gac_stock_lkas = true;
    }
    if (!stock_lkas_now) {
      safety.gac_stock_lkas = false;
    }
    safety.gac_stock_lkas_prev = stock_lkas_now;

    for (int h = GAC_CAM_LKAS_HISTORY - 1; h > 0; h--) {
      safety.gac_cam_lkas_hash[h] = safety.gac_cam_lkas_hash[h - 1];
      safety.gac_cam_lkas_seen[h] = safety.gac_cam_lkas_seen[h - 1];
    }
    safety.gac_cam_lkas_hash[0] = gac_lkas_hash(msg);
    safety.gac_cam_lkas_seen[0] = true;
  }
}

static bool gac_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits GAC_STEERING_LIMITS = {
    .max_angle = 5300,  // full lock is ~513 deg: a lower limit blocks the standby frames there and the EPS faults
    .angle_deg_to_can = 10.0f,
    .angle_rate_up_lookup = {
      {0.f, 5.f, 25.f},
      {2.5f, 1.5f, .2f},
    },
    .angle_rate_down_lookup = {
      {0.f, 5.f, 25.f},
      {5.f, 2.f, .3f},
    },
  };

  // The TX list dispatches only GAC_LKAS_CMD on GAC_MAIN_BUS to this hook.
  int desired_angle = gac_angle_from_raw(GET_BYTES_BE(msg, 4, 2));  // STEER_ANGLE_CMD
  bool lka_active = msg->data[3] == 0x80U;                           // LKAS_STATE

  bool violation = steer_angle_cmd_checks(desired_angle, lka_active, GAC_STEERING_LIMITS);

  // the camera's own frames go through while its lane departure correction runs
  violation |= safety.gac_stock_lkas;

  // a copy of one of the camera's last GAC_CAM_LKAS_HISTORY frames (160 ms: openpilot's copy can fall behind, on route
  // 8e by one frame at most, but a stall of the device's CAN reads leaves it further behind)
  uint32_t hash = gac_lkas_hash(msg);
  bool copy = false;
  for (int h = 0; h < GAC_CAM_LKAS_HISTORY; h++) {
    copy = copy || (safety.gac_cam_lkas_seen[h] && (safety.gac_cam_lkas_hash[h] == hash));
  }
  violation |= !copy;

  if (!violation) {
    safety.gac_lkas_tx_ok = true;
    safety.gac_lkas_tx_ok_ts = safety_ts;  // read once per hook call, so both redundant safety copies store the same
  }
  return !violation;
}

// The camera's LKAS_CMD is replaced only while openpilot's are coming through. When they stop or are blocked for
// longer than GAC_LKAS_TX_TIMEOUT the camera's own frames go to the EPS again: missing frames make the EPS drop LKA and
// the car reports its front assist (AEB) unavailable until the next ignition cycle
// (safety_ts: the time of the latest rx/tx hook call, the frame being forwarded or the one before; the same for both
// redundant safety copies)
static bool gac_fwd_hook(int bus_num, int addr) {
  bool op_sending = safety.gac_lkas_tx_ok &&
                    (safety_get_ts_elapsed(safety_ts, safety.gac_lkas_tx_ok_ts) <= GAC_LKAS_TX_TIMEOUT);
  return (bus_num == (int)GAC_CAM_BUS) && (addr == (int)GAC_LKAS_CMD) && !safety.gac_stock_lkas && op_sending;
}

static safety_config gac_init(uint16_t param) {
  SAFETY_UNUSED(param);

  static const CanMsg GAC_TX_MSGS[] = {
    {GAC_LKAS_CMD, GAC_MAIN_BUS, 64, .check_relay = true, .disable_static_blocking = true},
  };

  static const RxCheck gac_rx_checks[] = {
    {.msg = {{GAC_EPS_STEERING, GAC_MAIN_BUS, 64, 100U, .max_counter = 255U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{GAC_WHEEL_SPEEDS, GAC_MAIN_BUS, 64, 50U, .max_counter = 255U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{GAC_PEDALS, GAC_MAIN_BUS, 64, 100U, .max_counter = 255U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{GAC_BRAKE_STATUS, GAC_MAIN_BUS, 64, 50U, .max_counter = 255U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{GAC_LKAS_CMD, GAC_CAM_BUS, 64, 100U, .max_counter = 255U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  return BUILD_SAFETY_CFG(gac_rx_checks, GAC_TX_MSGS);
}

const safety_hooks gac_hooks = {
  .init = gac_init,
  .rx = gac_rx_hook,
  .tx = gac_tx_hook,
  .fwd = gac_fwd_hook,
  .get_counter = gac_get_counter,
  .get_checksum = gac_get_checksum,
  .compute_checksum = gac_compute_checksum,
};

#endif  // SAFETY_MODES_GAC_H
