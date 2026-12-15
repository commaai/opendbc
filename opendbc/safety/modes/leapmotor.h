#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/volkswagen_common.h"

#define LEAPMOTOR_ADAS_LKA          0x83U   // TX: steering angle request (stock: front camera)
#define LEAPMOTOR_VEHICLE_STATE     0xB6U   // RX from VCU: accelerator pedal, brake pressed; TX to the camera: resume tap
#define LEAPMOTOR_POWERTRAIN_STATE  0xB7U   // RX from VCU: stock ACC engaged; TX to the camera: stalk-up cancel only
#define LEAPMOTOR_WHEEL_SPEEDS      0x184U  // RX from ESC: wheel speeds
#define LEAPMOTOR_EPS_STEERING      0x18DU  // RX from EPS: steering angle

#define LEAPMOTOR_MAIN_BUS 0U
#define LEAPMOTOR_CAM_BUS  2U

// Angle is 0.02 deg per bit, with raw values increasing to the right.
#define LEAPMOTOR_ANGLE_CENTER 32490

// Match leapmotorcan.py: idle is 0 steps, deepest stock effort is 46 steps.
#define LEAPMOTOR_LCC_RAMP_IDLE 0x7801
#define LEAPMOTOR_LCC_RAMP_DEEPEST 0x4A5D

// ADAS_LKA.ACC_ACCEL_REQ: byte 4, 0.05 m/s^2 per bit, raw 100 = 0 m/s^2. Must match CarControllerParams.
#define LEAPMOTOR_ACCEL_INACTIVE 100
#define LEAPMOTOR_ACCEL_STOCK_BRAKE 60  // -2.0 m/s^2
#define LEAPMOTOR_FLAG_LONGITUDINAL_CONTROL 1U

// Resume tap limits must match CarControllerParams.
#define LEAPMOTOR_TAP_MAX_SPEED 500  // 0.5 m/s
#define LEAPMOTOR_TAP_MAX_PEDAL 30U  // 12%, at 0.4% per bit
// The camera only accepts the first VEHICLE_STATE frame with a given counter.
#define LEAPMOTOR_TAP_FWD_BLOCK_US 30000U

static void leapmotor_reset_camera_accel(void) {
  for (uint8_t i = 0U; i < LEAPMOTOR_CAMERA_ACCEL_HISTORY; i++) {
    safety.leapmotor_camera_accel[i] = LEAPMOTOR_ACCEL_INACTIVE;
  }
  safety.leapmotor_camera_accel_idx = 0U;
}

static bool leapmotor_accel_allowed(int accel) {
  // openpilot can be a few frames behind panda when copying the camera's request.
  bool camera_request = false;
  int camera_max = safety.leapmotor_camera_accel[0];
  for (uint8_t i = 0U; i < LEAPMOTOR_CAMERA_ACCEL_HISTORY; i++) {
    int request = safety.leapmotor_camera_accel[i];
    camera_request = camera_request || (request == accel);
    if (request > camera_max) {
      camera_max = request;
    }
  }

  // Panda sees a gas press before openpilot can hand back ACC. Blocking that frame cancels ACC.
  bool own_request = safety.controls_allowed && !safety_max_limit_check(accel, 140, 30);
  // Preserve hard braking while every recent camera request is at or below the threshold.
  bool braking_ok = (camera_max > LEAPMOTOR_ACCEL_STOCK_BRAKE) || (accel <= camera_max);
  return braking_ok && (camera_request || own_request || (accel == LEAPMOTOR_ACCEL_INACTIVE));
}

#define LEAPMOTOR_E2E_COUNT 5U

typedef struct {
  uint32_t addr;
  uint8_t constants[16];
} LeapmotorE2EConstants;

static uint32_t leapmotor_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t leapmotor_get_counter(const CANPacket_t *msg) {
  return (uint8_t)msg->data[1] & 0xFU;
}

// AUTOSAR E2E Profile 2, the same CRC as Volkswagen MQB/MEB, with a per-message constant chosen by the counter
static uint32_t leapmotor_compute_checksum(const CANPacket_t *msg) {
  static const LeapmotorE2EConstants E2E[LEAPMOTOR_E2E_COUNT] = {
    {LEAPMOTOR_WHEEL_SPEEDS, {0xD9U, 0x90U, 0x33U, 0xE1U, 0x3AU, 0x1AU, 0xDFU, 0xC6U, 0xB5U, 0xDCU, 0xEEU, 0x04U, 0xFAU, 0xD7U, 0xD4U, 0x99U}},
    {LEAPMOTOR_EPS_STEERING, {0x61U, 0x4BU, 0x17U, 0xE4U, 0x78U, 0x0BU, 0xA1U, 0xB4U, 0xBCU, 0xD8U, 0xEAU, 0xF5U, 0xD9U, 0x21U, 0xCAU, 0x86U}},
    {LEAPMOTOR_VEHICLE_STATE, {0x71U, 0x0DU, 0x0BU, 0xC2U, 0x08U, 0xC6U, 0x63U, 0x4BU, 0x3FU, 0x2BU, 0x06U, 0x10U, 0xF0U, 0xD2U, 0x87U, 0x0DU}},
    {LEAPMOTOR_POWERTRAIN_STATE, {0xEBU, 0x4EU, 0xAEU, 0xCEU, 0x79U, 0x7CU, 0x52U, 0x03U, 0x6AU, 0x84U, 0xC2U, 0x3AU, 0x0AU, 0x64U, 0x2FU, 0x17U}},
    {LEAPMOTOR_ADAS_LKA, {0xCDU, 0x81U, 0x0AU, 0xC1U, 0x99U, 0x7FU, 0x8DU, 0x05U, 0x3BU, 0xA2U, 0x43U, 0xD2U, 0xB6U, 0x72U, 0x2AU, 0xD9U}},
  };

  uint8_t constant = 0U;
  for (uint8_t i = 0U; i < LEAPMOTOR_E2E_COUNT; i++) {
    constant = (E2E[i].addr == msg->addr) ? E2E[i].constants[leapmotor_get_counter(msg)] : constant;
  }
  return volkswagen_compute_crc(msg, GET_LEN(msg), constant);
}

static void leapmotor_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == LEAPMOTOR_MAIN_BUS) {
    if (msg->addr == LEAPMOTOR_WHEEL_SPEEDS) {
      // four 16-bit little-endian wheel speeds at 0.01 km/h: FL, FR, RL, RR
      uint32_t sum = GET_BYTES_LE(msg, 2, 2) + GET_BYTES_LE(msg, 4, 2) + GET_BYTES_LE(msg, 6, 2) + GET_BYTES_LE(msg, 8, 2);
      safety.vehicle_moving = sum > 0U;
      UPDATE_VEHICLE_SPEED((sum / 4.0) * 0.01 * KPH_TO_MS);
    }

    if (msg->addr == LEAPMOTOR_EPS_STEERING) {
      int angle_meas_new = LEAPMOTOR_ANGLE_CENTER - (int)GET_BYTES_LE(msg, 3, 2);  // STEER_ANGLE
      update_sample(&safety.angle_meas, angle_meas_new);
    }

    if (msg->addr == LEAPMOTOR_VEHICLE_STATE) {
      safety.gas_pressed = msg->data[11] > 0U;   // ACCEL_PEDAL
      safety.brake_pressed = GET_BIT(msg, 99U);  // BRAKE_PRESSED
    }

    if (msg->addr == LEAPMOTOR_POWERTRAIN_STATE) {
      pcm_cruise_check(GET_BIT(msg, 30U));       // ASSIST_ENGAGED
    }
  }

  // ADAS_LKA is the only camera RX check and only runs with alpha longitudinal.
  if (msg->bus == LEAPMOTOR_CAM_BUS) {
    safety.leapmotor_camera_accel[safety.leapmotor_camera_accel_idx] = msg->data[4];  // ACC_ACCEL_REQ
    safety.leapmotor_camera_accel_idx++;
    if (safety.leapmotor_camera_accel_idx >= LEAPMOTOR_CAMERA_ACCEL_HISTORY) {
      safety.leapmotor_camera_accel_idx = 0U;
    }
  }
}

static bool leapmotor_tx_hook(const CANPacket_t *msg) {
  // Must match LEAPMOTOR_B10 CarControllerParams.ANGLE_LIMITS
  const AngleSteeringLimits LEAPMOTOR_STEERING_LIMITS = {
    .max_angle = 25000,  // 500 deg; mechanical lock is about 522 deg
    .angle_deg_to_can = 50,
    .frequency = 50U,
  };

  const AngleSteeringParams LEAPMOTOR_STEERING_PARAMS = {
    .slip_factor = -0.0006132659333604452,  // calc_slip_factor(VM)
    .steer_ratio = 15.2,
    .wheelbase = 2.735,
  };

  bool tx = true;

  if (msg->addr == LEAPMOTOR_ADAS_LKA) {
    int desired_angle = LEAPMOTOR_ANGLE_CENTER - (int)GET_BYTES_LE(msg, 13, 2);  // STEER_ANGLE_REQ
    bool steer_req = GET_BIT(msg, 99U);                                          // LCC_STEERING_ACTIVE
    if (steer_angle_cmd_checks_vm(desired_angle, steer_req, LEAPMOTOR_STEERING_LIMITS, LEAPMOTOR_STEERING_PARAMS)) {
      tx = false;
    }

    // Apply the effort limit to openpilot's ramp only. The camera field can contain other data.
    int lcc_ramp = (int)GET_BYTES_LE(msg, 16, 2);  // LCC_RAMP
    if (steer_req && ((lcc_ramp < LEAPMOTOR_LCC_RAMP_DEEPEST) || (lcc_ramp > LEAPMOTOR_LCC_RAMP_IDLE))) {
      tx = false;
    }

    if (safety_setup.leapmotor_longitudinal && !leapmotor_accel_allowed(msg->data[4])) {
      tx = false;
    }
  }

  // The resume tap requires both the real brake and the copy's brake bit to be off.
  if (msg->addr == LEAPMOTOR_VEHICLE_STATE) {
    bool stopped = safety.vehicle_speed.max <= LEAPMOTOR_TAP_MAX_SPEED;
    bool pedal_ok = msg->data[11] <= LEAPMOTOR_TAP_MAX_PEDAL;  // ACCEL_PEDAL
    bool brake_bit = GET_BIT(msg, 99U);                         // BRAKE_PRESSED
    tx = safety_setup.leapmotor_longitudinal && safety.controls_allowed && stopped && !safety.brake_pressed &&
         !brake_bit && pedal_ok;
    if (tx) {
      safety.leapmotor_tap_sent = true;
      safety.leapmotor_tap_last_ts = microsecond_timer_get();
    }
  }

  // The camera's copy of POWERTRAIN_STATE may only carry the stalk pushed up (STALK_PUSH = 3, cancel), while engaged
  if (msg->addr == LEAPMOTOR_POWERTRAIN_STATE) {
    bool cancel = (msg->data[5] & 0x3U) == 3U;
    tx = cancel && safety.cruise_engaged_prev;
  }

  return tx;
}

static bool leapmotor_fwd_hook(int bus_num, int addr) {
  bool block = false;
  if ((bus_num == (int)LEAPMOTOR_MAIN_BUS) && (addr == (int)LEAPMOTOR_VEHICLE_STATE) && safety.leapmotor_tap_sent) {
    block = safety_get_ts_elapsed(microsecond_timer_get(), safety.leapmotor_tap_last_ts) < LEAPMOTOR_TAP_FWD_BLOCK_US;
  }
  return block;
}

static safety_config leapmotor_init(uint16_t param) {
  safety_setup.leapmotor_longitudinal = GET_FLAG(param, LEAPMOTOR_FLAG_LONGITUDINAL_CONTROL);
  leapmotor_reset_camera_accel();
  safety.leapmotor_tap_sent = false;
  safety.leapmotor_tap_last_ts = 0U;

  static const CanMsg LEAPMOTOR_TX_MSGS[] = {
    {LEAPMOTOR_ADAS_LKA, LEAPMOTOR_MAIN_BUS, 32, .check_relay = true},           // ADAS_LKA (steering)
    {LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_CAM_BUS, 32, .check_relay = false},  // POWERTRAIN_STATE (cancel to camera)
    {LEAPMOTOR_VEHICLE_STATE, LEAPMOTOR_CAM_BUS, 16, .check_relay = false},     // VEHICLE_STATE (resume tap to camera)
  };

  static const RxCheck leapmotor_rx_checks[] = {
    {.msg = {{LEAPMOTOR_WHEEL_SPEEDS, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_EPS_STEERING, LEAPMOTOR_MAIN_BUS, 32, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_VEHICLE_STATE, LEAPMOTOR_MAIN_BUS, 16, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    // Keep the alpha longitudinal-only check last.
    {.msg = {{LEAPMOTOR_ADAS_LKA, LEAPMOTOR_CAM_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_config ret = BUILD_SAFETY_CFG(leapmotor_rx_checks, LEAPMOTOR_TX_MSGS);
  if (!safety_setup.leapmotor_longitudinal) {
    ret.rx_checks_len--;
  }
  return ret;
}

const safety_hooks leapmotor_hooks = {
  .init = leapmotor_init,
  .rx = leapmotor_rx_hook,
  .tx = leapmotor_tx_hook,
  .fwd = leapmotor_fwd_hook,
  .get_counter = leapmotor_get_counter,
  .get_checksum = leapmotor_get_checksum,
  .compute_checksum = leapmotor_compute_checksum,
};
