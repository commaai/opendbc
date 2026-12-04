#ifndef SAFETY_MODES_MAZDA_H
#define SAFETY_MODES_MAZDA_H

#include "opendbc/safety/declarations.h"

// CAN msgs we care about
#define MAZDA_LKAS          0x243U
#define MAZDA_LKAS_HUD      0x440U
#define MAZDA_CRZ_INFO      0x21bU
#define MAZDA_CRZ_CTRL      0x21cU
#define MAZDA_CRZ_BTNS      0x09dU
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
#define MAZDA_PEDALS        0x165U
#define MAZDA_RADAR_STATIC  0x499U
#define MAZDA_RADAR_TRACK_1 0x361U
#define MAZDA_RADAR_TRACK_6 0x366U
#define MAZDA_RADAR_UDS     0x764U

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

#define MAZDA_BASE_TX_MSGS \
  {MAZDA_LKAS, MAZDA_MAIN, 8, .check_relay = true}, \
  {MAZDA_CRZ_BTNS, MAZDA_MAIN, 8, .check_relay = false}, \
  {MAZDA_LKAS_HUD, MAZDA_MAIN, 8, .check_relay = true},

// Stock radar traffic is expected during camera boot and after hand-back.
#define MAZDA_RADAR_TX_MSGS(bus) \
  {MAZDA_CRZ_INFO, bus, 8, .check_relay = false}, \
  {MAZDA_CRZ_CTRL, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_STATIC, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_TRACK_1, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_TRACK_1 + 1U, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_TRACK_1 + 2U, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_TRACK_1 + 3U, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_TRACK_1 + 4U, bus, 8, .check_relay = false}, \
  {MAZDA_RADAR_TRACK_6, bus, 8, .check_relay = false},

#define MAZDA_COMMON_RX_CHECKS \
  {.msg = {{MAZDA_CRZ_BTNS,    0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_ENGINE_DATA, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MAZDA_PEDALS,      0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
    safety.mazda_speed_ts = safety_ts;
    safety.mazda_speed_seen = true;
  }

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
    bool cruise_engaged = GET_BIT(msg, 3U);
    pcm_cruise_check(cruise_engaged);
  }

  if (safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    if (GET_BIT(msg, 0U)) {
      exit_controls();
      safety.mazda_engage_button_frames = 0U;
    } else if (GET_BIT(msg, 2U) || GET_BIT(msg, 4U) || GET_BIT(msg, 5U)) {  // RES, SET+, SET-
      safety.mazda_engage_button_frames = 10U;
    } else if (safety.mazda_engage_button_frames > 0U) {
      safety.mazda_engage_button_frames--;
    } else {
    }
  }

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xF0U)) != 0U;
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    safety.brake_pressed = GET_BIT(msg, 4U);
    if (safety_setup.mazda_longitudinal) {
      // The body reports ACC after the radar is silenced. Require a physical SET/RES edge.
      bool cruise_engaged = GET_BIT(msg, 3U);
      if (cruise_engaged && !safety.cruise_engaged_prev && (safety.mazda_engage_button_frames > 0U)) {
        enter_controls();
        safety.mazda_engage_button_frames = 0U;
      }
      if (!cruise_engaged) {
        exit_controls();
      }
      safety.cruise_engaged_prev = cruise_engaged;
    }
  }
}

static bool mazda_accel_msg_valid(const CANPacket_t *msg) {
  const LongitudinalLimits limits = {.max_accel = 2048, .min_accel = -3584, .inactive_accel = 0};  // 1/1024 m/s2
  bool engaged = GET_BIT(msg, 33U);
  bool stopping = GET_BIT(msg, 42U);
  bool resume = GET_BIT(msg, 54U);
  uint32_t sum = 0U;
  for (int i = 0; i < 7; i++) {
    sum += msg->data[i];
  }
  sum -= (uint32_t)(msg->data[5] & 0x04U) + (uint32_t)(msg->data[6] & 0x40U);
  bool checksum_valid = msg->data[7] == (0xffU - (sum & 0xffU));
  int accel = from_offset((GET_BYTES_BE(msg, 2, 3) >> 5) & 0x1fffU, 4096);

  // Standby uses a sentinel outside the physical command range. Allow the stock idle formats only.
  bool standby = (GET_BYTES_BE(msg, 0, 4) == 0x01ffe3ffU) && ((msg->data[4] & 0xfbU) == 0xc0U) &&
                 ((msg->data[5] & 0x7fU) == 0U) && ((msg->data[6] & 0xf0U) == 0U);
  bool actuation = safety.controls_allowed && !safety.brake_pressed && !longitudinal_accel_checks(accel, limits) &&
                   (stopping == GET_BIT(msg, 52U)) && !(stopping && resume) &&
                   (!(stopping || resume) || get_longitudinal_allowed());
  return checksum_valid && (engaged ? actuation : standby);
}

static bool mazda_radar_track_msg_valid(const CANPacket_t *msg) {
  static const uint8_t tracks[][8] = {
    {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x80U},
    {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc7U, 0x8cU, 0x80U},
    {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U},
    {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U},
    {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U},
    {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U},
  };
  const uint8_t *track = tracks[msg->addr - MAZDA_RADAR_TRACK_1];
  bool valid = (msg->data[7] & 0xf0U) == track[7];
  for (int i = 0; i < 7; i++) {
    valid = valid && (msg->data[i] == track[i]);
  }
  return valid;
}

static bool mazda_radar_diagnostic_msg_valid(const CANPacket_t *msg) {
  uint32_t payload = GET_BYTES_BE(msg, 0, 4);
  bool parked = safety.mazda_speed_seen && (safety_get_ts_elapsed(safety_ts, safety.mazda_speed_ts) < 150000U) &&
                !safety.vehicle_moving && !safety.cruise_engaged_prev;
  bool allowed = (payload == 0x023e8000U) || (payload == 0x02100100U) || ((payload == 0x02100200U) && parked);
  return allowed && (GET_BYTES_BE(msg, 4, 4) == 0U);
}

static bool mazda_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits MAZDA_STEERING_LIMITS = {
    .max_torque = 800,
    .max_rate_up = 10,
    .max_rate_down = 25,
    .max_rt_delta = 300,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  bool tx = true;
  // Check if msg is sent on the main BUS
  // steer cmd checks
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);

    if (steer_torque_cmd_checks(desired_torque, true, MAZDA_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // cruise buttons check
  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // allow resume spamming while controls allowed, but
    // only allow cancel while controls not allowed
    bool cancel_cmd = (msg->data[0] == 0x1U);
    if ((!safety.controls_allowed || safety_setup.mazda_longitudinal) && !cancel_cmd) {
      tx = false;
    }
  }

  if (safety_setup.mazda_longitudinal) {
    if (msg->addr == MAZDA_CRZ_INFO) {
      tx = mazda_accel_msg_valid(msg);
    } else if (msg->addr == MAZDA_CRZ_CTRL) {
      tx = safety.controls_allowed || !(GET_BIT(msg, 3U) || GET_BIT(msg, 52U));
    } else if (msg->addr == MAZDA_RADAR_STATIC) {
      tx = (GET_BYTES_BE(msg, 0, 4) == 0x0008c000U) && (GET_BYTES_BE(msg, 4, 4) == 0U);
    } else if ((msg->addr == MAZDA_RADAR_TRACK_1) || (msg->addr == (MAZDA_RADAR_TRACK_1 + 1U)) ||
               (msg->addr == (MAZDA_RADAR_TRACK_1 + 2U)) || (msg->addr == (MAZDA_RADAR_TRACK_1 + 3U)) ||
               (msg->addr == (MAZDA_RADAR_TRACK_1 + 4U)) || (msg->addr == MAZDA_RADAR_TRACK_6)) {
      tx = mazda_radar_track_msg_valid(msg);
    } else if (msg->addr == MAZDA_RADAR_UDS) {
      tx = mazda_radar_diagnostic_msg_valid(msg);
    } else {
    }
  }

  return tx;
}

static safety_config mazda_init(uint16_t param) {
  static const CanMsg MAZDA_TX_MSGS[] = {
    MAZDA_BASE_TX_MSGS
  };
  static const CanMsg MAZDA_LONG_TX_MSGS[] = {
    MAZDA_BASE_TX_MSGS
    MAZDA_RADAR_TX_MSGS(MAZDA_MAIN)
    MAZDA_RADAR_TX_MSGS(MAZDA_CAM)
    {MAZDA_RADAR_UDS, MAZDA_MAIN, 8, .check_relay = false},
  };

  static const RxCheck mazda_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    MAZDA_COMMON_RX_CHECKS
  };
  static const RxCheck mazda_long_rx_checks[] = {
    MAZDA_COMMON_RX_CHECKS
  };

#ifdef ALLOW_DEBUG
  const uint16_t MAZDA_PARAM_LONGITUDINAL = 1U;
  safety_setup.mazda_longitudinal = GET_FLAG(param, MAZDA_PARAM_LONGITUDINAL);
#else
  SAFETY_UNUSED(param);
  safety_setup.mazda_longitudinal = false;
#endif
  return safety_setup.mazda_longitudinal ? BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_TX_MSGS) :
                                         BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
};

#endif  // SAFETY_MODES_MAZDA_H
