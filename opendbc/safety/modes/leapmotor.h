#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/volkswagen_common.h"

#define LEAPMOTOR_ADAS_LKA          0x83U   // TX: steering angle request (stock: front camera)
#define LEAPMOTOR_VEHICLE_STATE     0xB6U   // RX from VCU: accelerator pedal, brake pressed
#define LEAPMOTOR_POWERTRAIN_STATE  0xB7U   // RX from VCU: stock ACC engaged; TX to the camera: stalk-up cancel only
#define LEAPMOTOR_WHEEL_SPEEDS      0x184U  // RX from ESC: wheel speeds
#define LEAPMOTOR_EPS_STEERING      0x18DU  // RX from EPS: steering angle

#define LEAPMOTOR_MAIN_BUS 0U
#define LEAPMOTOR_CAM_BUS  2U

// Angle is 0.02 deg per bit, with raw values increasing to the right.
#define LEAPMOTOR_ANGLE_CENTER 32500

// Both torque limits use 0.05 Nm per bit, with the lower limit offset by -6 Nm.
#define LEAPMOTOR_MAX_TORQUE_STEPS 46U  // 2.30 Nm
#define LEAPMOTOR_ZERO_LOWER_LIMIT 120U

// ADDC_83.addc_acc_target_acc: byte 4, 0.05 m/s^2 per bit, raw 100 = 0 m/s^2. Must match CarControllerParams.
#define LEAPMOTOR_ACCEL_ZERO 100
#define LEAPMOTOR_ACCEL_STOCK_BRAKE 60  // -2.0 m/s^2
#define LEAPMOTOR_FLAG_LONGITUDINAL_CONTROL 1U

static bool leapmotor_accel_allowed(int accel) {
  const uint8_t *camera = safety.leapmotor_camera;
  int stock = camera[4];
  bool engaged = (((camera[3] >> 1) & 7U) == 3U) && ((camera[5] & 1U) == 0U);
  bool driveoff = ((camera[3] & 0x30U) == 0x10U) && ((camera[7] & 0x20U) == 0U);
  bool hold = !safety.vehicle_moving && !driveoff;
  bool braking_ok = (stock > LEAPMOTOR_ACCEL_STOCK_BRAKE) || (accel <= stock);
  bool hold_ok = !hold || ((accel <= stock) && (accel <= LEAPMOTOR_ACCEL_ZERO));
  bool own_request = safety_setup.leapmotor_longitudinal && get_longitudinal_allowed() && engaged &&
                     !safety_max_limit_check(accel, 140, 30) && braking_ok && hold_ok;
  return (accel == stock) || own_request;
}

#define LEAPMOTOR_E2E_COUNT 5U

typedef struct {
  uint32_t addr;
  uint8_t constants[16];
} LeapmotorE2EConstants;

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
    constant = (E2E[i].addr == msg->addr) ? E2E[i].constants[volkswagen_mxb_get_counter(msg)] : constant;
  }
  return volkswagen_compute_crc(msg, GET_LEN(msg), constant);
}

static bool leapmotor_braking_mode(uint32_t mode) {
  return (mode >= 2U) && (mode <= 4U);  // partial braking, full braking or stop
}

// ADDC_83 carries steering, ACC and emergency braking in a single frame.
// Forward the camera frame intact for partial/full braking, hold, EBA and rear/cross-traffic braking.
static bool leapmotor_aeb_active(const CANPacket_t *msg) {
  return leapmotor_braking_mode((msg->data[11] >> 3) & 7U) ||  // AEB
         leapmotor_braking_mode((msg->data[20] >> 2) & 7U) || leapmotor_braking_mode(msg->data[20] >> 5) ||  // LAEB, RAEB
         leapmotor_braking_mode(msg->data[21] & 7U) || leapmotor_braking_mode((msg->data[21] >> 3) & 7U) ||  // FCTB, RCTB
         GET_BIT(msg, 80U) || GET_BIT(msg, 89U) || GET_BIT(msg, 95U) ||
         GET_BIT(msg, 181U) || GET_BIT(msg, 193U) || GET_BIT(msg, 195U);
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
      pcm_cruise_check(GET_BIT(msg, 30U));
      for (uint8_t i = 0U; i < 32U; i++) {
        safety.leapmotor_vcu[i] = msg->data[i];
      }
      safety.leapmotor_vcu_pending = true;
    }
  }

  // The RX allowlist accepts ADDC_83 only from the camera bus.
  if (msg->addr == LEAPMOTOR_ADAS_LKA) {
    safety.leapmotor_stock_aeb = leapmotor_aeb_active(msg);
    // A command in flight can cross the next camera frame. Only consecutive, unsent counters are eligible.
    bool consecutive = volkswagen_mxb_get_counter(msg) == ((safety.leapmotor_camera[1] + 1U) & 0xFU);
    bool pending = consecutive && (safety.leapmotor_camera_pending > 0U);
    safety.leapmotor_camera_pending = safety.leapmotor_stock_aeb ? 0U : (pending ? 2U : 1U);
    safety.leapmotor_camera_prev_ts = safety.leapmotor_camera_ts;
    for (uint8_t i = 0U; i < 32U; i++) {
      safety.leapmotor_camera[i] = msg->data[i];
    }
    safety.leapmotor_camera_seen = true;
    safety.leapmotor_camera_ts = safety_ts;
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
    // Only the camera may request AEB. Never compete with a forwarded emergency frame.
    if (safety.leapmotor_stock_aeb || leapmotor_aeb_active(msg)) {
      tx = false;
    }
    int desired_angle = LEAPMOTOR_ANGLE_CENTER - (int)GET_BYTES_LE(msg, 13, 2);
    bool steer_req = GET_BIT(msg, 99U);
    uint32_t lag = (safety.leapmotor_camera[1] - volkswagen_mxb_get_counter(msg)) & 0xFU;
    if (safety.leapmotor_camera_seen) {
      uint32_t ts = (lag == 0U) ? safety.leapmotor_camera_ts : safety.leapmotor_camera_prev_ts;
      if ((lag >= safety.leapmotor_camera_pending) || (safety_get_ts_elapsed(safety_ts, ts) >= 40000U)) {
        tx = false;
      }
    }

    // Even an in-flight command must match the latest ACC and warning fields.
    static const uint8_t editable[32] = {[1] = 0x0FU, [4] = 0xFFU, [12] = 8U, [13] = 0xFFU, [14] = 0xFFU, [16] = 0xFFU, [17] = 0x7FU};
    for (uint8_t i = 1U; i < 32U; i++) {
      if (((msg->data[i] ^ safety.leapmotor_camera[i]) & (0xFFU ^ editable[i])) != 0U) {
        tx = false;
      }
    }

    // Cap the step at 5 degrees even at walking speed.
    int delta = desired_angle - safety.desired_angle_last;
    if (steer_req && (safety_max_limit_check(delta, 250, -250) || safety_max_limit_check(desired_angle, LEAPMOTOR_STEERING_LIMITS.max_angle, -LEAPMOTOR_STEERING_LIMITS.max_angle))) {
      tx = false;
    }

    // The signed torque limits must be symmetric around zero.
    uint32_t upper = msg->data[16] >> 1;
    uint32_t lower = msg->data[17] & 0x7FU;
    bool angle_mode = GET_BIT(msg, 128U);
    bool active_limits = safety.leapmotor_camera_seen && angle_mode && (upper <= LEAPMOTOR_MAX_TORQUE_STEPS) && ((upper + lower) == LEAPMOTOR_ZERO_LOWER_LIMIT);
    bool stock_mode = (safety.leapmotor_camera[16] & 1U) != 0U;
    bool inactive_limits = (angle_mode == stock_mode) && (upper == 0U) && (lower == (angle_mode ? LEAPMOTOR_ZERO_LOWER_LIMIT : 0U));
    if (steer_req ? !active_limits : !inactive_limits) {
      tx = false;
    }

    if (!leapmotor_accel_allowed(msg->data[4])) {
      tx = false;
    }
    // A rejected command must not advance the angle used by the next rate check.
    if (tx) {
      tx = !steer_angle_cmd_checks_vm(desired_angle, steer_req, LEAPMOTOR_STEERING_LIMITS, LEAPMOTOR_STEERING_PARAMS);
      if (tx && safety.leapmotor_camera_seen) {
        safety.leapmotor_camera_pending = (uint8_t)lag;
      }
    }
  }

  // Cancel copies VCU_B7 to the camera with the next counter and a stalk-up request.
  if (msg->addr == LEAPMOTOR_POWERTRAIN_STATE) {
    bool cancel = (msg->data[5] & 0x3U) == 3U;
    uint8_t next_counter = (safety.leapmotor_vcu[1] + 1U) & 0xFU;
    tx = cancel && safety.cruise_engaged_prev && safety.leapmotor_vcu_pending && (volkswagen_mxb_get_counter(msg) == next_counter);
    for (uint8_t i = 1U; i < 32U; i++) {
      uint8_t mask = (i == 1U) ? 0xF0U : ((i == 5U) ? 0xFCU : 0xFFU);
      if (((msg->data[i] ^ safety.leapmotor_vcu[i]) & mask) != 0U) {
        tx = false;
      }
    }
    if (tx) {
      safety.leapmotor_vcu_pending = false;
    }
  }

  return tx;
}

static bool leapmotor_fwd_hook(int bus_num, int addr) {
  return (bus_num == (int)LEAPMOTOR_CAM_BUS) && (addr == (int)LEAPMOTOR_ADAS_LKA) && !safety.leapmotor_stock_aeb;
}

static safety_config leapmotor_init(uint16_t param) {
  safety_setup.leapmotor_longitudinal = GET_FLAG(param, LEAPMOTOR_FLAG_LONGITUDINAL_CONTROL);

  // Until the first valid camera message, only allow the B10 startup state.
  safety.leapmotor_camera[4] = LEAPMOTOR_ACCEL_ZERO;
  safety.leapmotor_camera[5] = 0x11U;  // acceleration and set speed invalid
  safety.leapmotor_camera[7] = 0x10U;  // direction invalid
  safety.leapmotor_camera[9] = 0x7DU;  // zero AEB deceleration
  safety.leapmotor_camera[19] = 0x7DU;  // zero ESS torque

  static const CanMsg LEAPMOTOR_TX_MSGS[] = {
    {LEAPMOTOR_ADAS_LKA, LEAPMOTOR_MAIN_BUS, 32, .check_relay = true, .disable_static_blocking = true},  // selective AEB forwarding
    {LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_CAM_BUS, 32, .check_relay = false},  // POWERTRAIN_STATE (cancel to camera)
  };

  static const RxCheck leapmotor_rx_checks[] = {
    {.msg = {{LEAPMOTOR_WHEEL_SPEEDS, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_EPS_STEERING, LEAPMOTOR_MAIN_BUS, 32, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_VEHICLE_STATE, LEAPMOTOR_MAIN_BUS, 16, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{LEAPMOTOR_ADAS_LKA, LEAPMOTOR_CAM_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  return BUILD_SAFETY_CFG(leapmotor_rx_checks, LEAPMOTOR_TX_MSGS);
}

const safety_hooks leapmotor_hooks = {
  .init = leapmotor_init,
  .rx = leapmotor_rx_hook,
  .tx = leapmotor_tx_hook,
  .fwd = leapmotor_fwd_hook,
  .get_counter = volkswagen_mxb_get_counter,
  .get_checksum = volkswagen_mxb_get_checksum,
  .compute_checksum = leapmotor_compute_checksum,
};
