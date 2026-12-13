#ifndef SAFETY_MODES_FORD_H
#define SAFETY_MODES_FORD_H

#include "opendbc/safety/declarations.h"

// Safety-relevant CAN messages for Ford vehicles.
#define FORD_EngBrakeData          0x165U   // RX from PCM, for driver brake pedal and cruise state
#define FORD_EngVehicleSpThrottle  0x204U   // RX from PCM, for driver throttle input
#define FORD_DesiredTorqBrk        0x213U   // RX from ABS, for standstill state
#define FORD_BrakeSysFeatures      0x415U   // RX from ABS, for vehicle speed
#define FORD_EngVehicleSpThrottle2 0x202U   // RX from PCM, for second vehicle speed
#define FORD_Yaw_Data_FD1          0x91U    // RX from RCM, for yaw rate
#define FORD_Steering_Data_FD1     0x083U   // TX by OP, various driver switches and LKAS/CC buttons
#define FORD_ACCDATA               0x186U   // TX by OP, ACC controls
#define FORD_ACCDATA_3             0x18AU   // TX by OP, ACC/TJA user interface
#define FORD_Lane_Assist_Data1     0x3CAU   // TX by OP, Lane Keep Assist
#define FORD_LateralMotionControl  0x3D3U   // TX by OP, Lateral Control message
#define FORD_LateralMotionControl2 0x3D6U   // TX by OP, alternate Lateral Control message
#define FORD_IPMA_Data             0x3D8U   // TX by OP, IPMA and LKAS user interface
#define FORD_Personality_Data_FD1  0x3E0U   // TX by OP, the menu's request: adaptive cruise off to cancel, then back on
#define FORD_Lead_Request          0x540U   // TX by OP on bus 3, which the panda never sends: the made-up lead (TRON alpha longitudinal)
#define FORD_MRR_Detection_017     0x130U   // RX from the front radar, first 64-byte frame answered with the made-up lead
#define FORD_MRR_Detection_021     0x134U   // RX from the front radar, last 64-byte fallback frame (0x130..0x134)

// CAN bus numbers.
#define FORD_MAIN_BUS 0U
#define FORD_RADAR_BUS 1U
#define FORD_CAM_BUS 2U

// TRON alpha longitudinal: the made-up lead goes in the last of the six 9-byte detections of 0x130..0x134 (when all
// five are full, in place of the real detection in 0x134 farthest beyond it).
// A detection's bytes: 0 valid (bit 0) and amplitude + 64 (bits 1-7); 1-2 range rate << 2 and two flags;
// 3-4 range << 2 and the azimuth confidence; 5-6 azimuth << 2, CAN_DET_HOST_VEH_CLUTTER and CAN_DET_ND_TARGET;
// 7 super resolution and unnamed bits; 8 an unnamed flag (bit 0) and unused bits
#define FORD_LEAD_SLOT 45U
#define FORD_DETECTIONS 6U
#define FORD_DET_SIZE 9U
#define FORD_NO_SLOT 64U
#define FORD_EMPTY_SLOT_RANK 0x4000U  // above any 14-bit range
// the lead's bounds in the radar's raw units: range 2 to 120 m (0.015625 m), range rate -14.5 to +5 m/s
// (0.015625 m/s, offset -128), azimuth within 0.35 rad of straight ahead (0.0003834 rad, offset -3.1416)
#define FORD_LEAD_MIN_RANGE 128
#define FORD_LEAD_MAX_RANGE 7680
#define FORD_LEAD_MIN_RANGE_RATE 7264
#define FORD_LEAD_MAX_RANGE_RATE 8512
#define FORD_LEAD_STILL_RANGE_RATE 8192U  // range rate 0
#define FORD_LEAD_MIN_AZIMUTH 7282
#define FORD_LEAD_MAX_AZIMUTH 9106
#define FORD_LEAD_AMPLITUDE 70U  // amplitude 6 dBsm
// The menu request for automatic emergency braking off is passed once the safety mode has run this many seconds
#define FORD_AEB_OFF_WAIT 4U

static uint8_t ford_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cnt
    cnt = (msg->data[2] >> 2) & 0xFU;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYaw_No_Cnt
    cnt = msg->data[5];
  }
  return cnt;
}

static uint32_t ford_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cs
    chksum = msg->data[3];
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYawW_No_Cs
    chksum = msg->data[4];
  }
  return chksum;
}

static uint32_t ford_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    chksum += msg->data[0] + msg->data[1];  // Veh_V_ActlBrk
    chksum += msg->data[2] >> 6;                    // VehVActlBrk_D_Qf
    chksum += (msg->data[2] >> 2) & 0xFU;           // VehVActlBrk_No_Cnt
    chksum = 0xFFU - chksum;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    chksum += msg->data[0] + msg->data[1];  // VehRol_W_Actl
    chksum += msg->data[2] + msg->data[3];  // VehYaw_W_Actl
    chksum += msg->data[5];                         // VehRollYaw_No_Cnt
    chksum += msg->data[6] >> 6;                    // VehRolWActl_D_Qf
    chksum += (msg->data[6] >> 4) & 0x3U;           // VehYawWActl_D_Qf
    chksum = 0xFFU - chksum;
  }
  return chksum;
}

static bool ford_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == FORD_BrakeSysFeatures) {
    valid = (msg->data[2] >> 6) == 0x3U;           // VehVActlBrk_D_Qf
  }
  if (msg->addr == FORD_EngVehicleSpThrottle2) {
    valid = ((msg->data[4] >> 5) & 0x3U) == 0x3U;  // VehVActlEng_D_Qf
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    valid = ((msg->data[6] >> 4) & 0x3U) == 0x3U;  // VehYawWActl_D_Qf
  }
  return valid;
}

#define FORD_INACTIVE_CURVATURE 1000
#define FORD_INACTIVE_CURVATURE_RATE 4096U
#define FORD_INACTIVE_PATH_OFFSET 512U
#define FORD_INACTIVE_PATH_ANGLE 1000U

#define FORD_CANFD_INACTIVE_CURVATURE_RATE 1024U

static const CurvatureSteeringLimits FORD_STEERING_LIMITS = {
  .max_curvature = 1000,              // 0.02 rad/m * curvature_to_can
  .curvature_to_can = 50000.0f,       // CAN units per rad/m
  .frequency = 20,                    // Hz
  .max_curvature_error = 100,         // 0.002 rad/m * curvature_to_can
  .curvature_error_min_speed = 10.0f,  // m/s
  .max_steer_power = 0,               // disabled, Ford has no steed power signal
};

static void ford_rx_hook(const CANPacket_t *msg) {
  // Update in motion state from standstill signal
  if (msg_matches(msg, FORD_DesiredTorqBrk, FORD_MAIN_BUS)) {
    // Signal: VehStop_D_Stat
    safety.vehicle_moving = ((msg->data[3] >> 3) & 0x3U) != 1U;
  }

  // Update vehicle speed
  if (msg_matches(msg, FORD_BrakeSysFeatures, FORD_MAIN_BUS)) {
    // Signal: Veh_V_ActlBrk
    UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 0, 2) * 0.01f * KPH_TO_MS);
  }

  // Check vehicle speed against a second source
  if (msg_matches(msg, FORD_EngVehicleSpThrottle2, FORD_MAIN_BUS)) {
    // Disable controls if speeds from ABS and PCM ECUs are too far apart.
    // Signal: Veh_V_ActlEng
    float filtered_pcm_speed = (float)GET_BYTES_BE(msg, 6, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED_2(filtered_pcm_speed);
  }

  // Update vehicle yaw rate
  if (msg_matches(msg, FORD_Yaw_Data_FD1, FORD_MAIN_BUS)) {
    // FIXME: safety can receive yaw before new vehicle speed, it should recompute meas on either received
    // Signal: VehYaw_W_Actl
    // TODO: we should use the speed which results in the closest angle measurement to the desired angle
    float ford_yaw_rate = ((float)GET_BYTES_BE(msg, 2, 2) * 0.0002f) - 6.5f;
    float current_curvature = ford_yaw_rate / safety_max_float(vehicle_speed_ms(safety.vehicle_speed.values[0]), 0.1f);
    // convert current curvature into units on CAN for comparison with desired curvature
    update_sample(&safety.curvature_state.meas, ROUND(current_curvature * FORD_STEERING_LIMITS.curvature_to_can));
  }

  // Update gas pedal
  if (msg_matches(msg, FORD_EngVehicleSpThrottle, FORD_MAIN_BUS)) {
    // Pedal position: (0.1 * val) in percent
    // Signal: ApedPos_Pc_ActlArb
    safety.gas_pressed = (GET_BYTES_BE(msg, 0, 2) & 0x3FFU) > 0U;
  }

  // Update brake pedal and cruise state
  if (msg_matches(msg, FORD_EngBrakeData, FORD_MAIN_BUS)) {
    // Signal: BpedDrvAppl_D_Actl
    safety.brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 2U;

    // Signal: CcStat_D_Actl
    uint8_t cruise_state = msg->data[1] & 0x07U;
    bool cruise_engaged = (cruise_state == 4U) || (cruise_state == 5U);
    if (cruise_engaged && !safety.cruise_engaged_prev) {
      safety.ford_acc_off_sent = false;
    }
    pcm_cruise_check(cruise_engaged);
  }

  // TRON alpha longitudinal: Pre-Collision Assist, an RX check in that variant only
  if (msg_matches(msg, FORD_ACCDATA_3, FORD_CAM_BUS, 16U)) {
    // Signal: FcwMemStat_B_Actl (0 is off)
    safety.ford_pca_off = !GET_BIT(msg, 13U);
    safety.ford_pca_ts = safety_ts;
  }

  // TRON alpha longitudinal: driver menu writes on bus 0 (0x3E0), whitelisted in that variant only
  if (msg_matches(msg, FORD_Personality_Data_FD1, FORD_MAIN_BUS)) {
    const bool op_set = ((msg->data[4] >> 2) & 0x7U) == 2U;
    const bool feat_aeb = GET_BYTES_BE(msg, 0, 2) == 0x0840U;
    if (op_set && feat_aeb) {
      const bool driver_on = GET_BYTES_BE(msg, 2, 2) != 0U;
      safety.ford_aeb_driver_on = driver_on;
      safety.ford_aeb_off = !driver_on;
    }
  }
}

// the made-up lead's bounds, checked when the request is stored and again when it is used
static bool ford_lead_in_bounds(uint32_t range, uint32_t range_rate, uint32_t azimuth) {
  const bool range_violation = safety_max_limit_check((int)range, FORD_LEAD_MAX_RANGE, FORD_LEAD_MIN_RANGE);
  const bool range_rate_violation = safety_max_limit_check((int)range_rate, FORD_LEAD_MAX_RANGE_RATE, FORD_LEAD_MIN_RANGE_RATE);
  const bool azimuth_violation = safety_max_limit_check((int)azimuth, FORD_LEAD_MAX_AZIMUTH, FORD_LEAD_MIN_AZIMUTH);
  return !range_violation && !range_rate_violation && !azimuth_violation;
}

static void ford_put_be16(uint8_t *data, uint32_t start, uint32_t value) {
  data[start] = (uint8_t)(value >> 8);
  data[start + 1U] = (uint8_t)(value & 0xFFU);
}

// the byte the made-up lead starts at in the radar's frame, FORD_NO_SLOT for none: the last slot when it is empty. In
// 0x134, the cycle's last chance, otherwise an empty slot or else the real detection farthest beyond the lead, so no real
// detection as near as the lead or nearer is ever replaced. Only called after in_radar_range verifies 64 bytes
static uint32_t ford_lead_slot(const CANPacket_t *msg) {
  uint32_t slot = FORD_NO_SLOT;
  if ((msg->data[FORD_LEAD_SLOT] & 0x1U) == 0U) {
    slot = FORD_LEAD_SLOT;
  } else if (msg->addr == FORD_MRR_Detection_021) {
    uint32_t farthest = safety.ford_lead_range;
    for (uint32_t k = 0U; k < FORD_DETECTIONS; k++) {
      const uint32_t i = k * FORD_DET_SIZE;
      // Signals: CAN_DET_VALID_LEVEL and CAN_DET_RANGE of the slot
      uint32_t rank = ((uint32_t)msg->data[i + 3U] << 6) | ((uint32_t)msg->data[i + 4U] >> 2);
      if ((msg->data[i] & 0x1U) == 0U) {
        rank = FORD_EMPTY_SLOT_RANK;
      }
      if (rank > farthest) {
        farthest = rank;
        slot = i;
      }
    }
  } else {
    // slot 6 full before the cycle's last frame: the next frame may have room
  }
  return slot;
}

// TRON alpha longitudinal: the radar's frame with the made-up lead in it, which the panda sends right after it
static bool ford_reply_hook(const CANPacket_t *msg, uint8_t *data) {
  const uint32_t FORD_LEAD_REQUEST_TIMEOUT = 100000U;  // us
  const uint32_t FORD_PCA_TIMEOUT = 250000U;           // us, 0x18A comes about every 43 ms with gaps of up to 0.2 s

  if (safety_get_ts_elapsed(safety_ts, safety.ford_lead_ts) > FORD_LEAD_REQUEST_TIMEOUT) {
    safety.ford_lead_valid = false;
  }
  if (safety_get_ts_elapsed(safety_ts, safety.ford_pca_ts) > FORD_PCA_TIMEOUT) {
    safety.ford_pca_off = false;
  }

  // the lead goes in the first frame of 0x130..0x134 whose last slot is empty (or, failing that, in 0x134 as
  // ford_lead_slot allows), at most once per cycle
  const bool in_radar_range = (msg->bus == FORD_RADAR_BUS) && (GET_LEN(msg) == 64U) &&
                              (msg->addr >= FORD_MRR_Detection_017) && (msg->addr <= FORD_MRR_Detection_021);
  // Signal: CAN_DET_VALID_LEVEL of the slot (only read after in_radar_range verifies 64 bytes)
  const bool slot_empty = in_radar_range && ((msg->data[FORD_LEAD_SLOT] & 0x1U) == 0U);
  const uint32_t slot = in_radar_range ? ford_lead_slot(msg) : FORD_NO_SLOT;
  const bool frame_017 = in_radar_range && (msg->addr == FORD_MRR_Detection_017);
  const bool radar_frame = frame_017 || (in_radar_range && safety.ford_lead_fallback);
  if (frame_017) {
    safety.ford_lead_fallback = !slot_empty;
  } else if (in_radar_range && safety.ford_lead_fallback) {
    safety.ford_lead_fallback = !slot_empty && (msg->addr < FORD_MRR_Detection_021);
  } else {
    // non-fallback frames leave the cycle fallback state unchanged
  }

  // the variant check is a second guard: elsewhere the request and 0x18A never reach the hooks (TX and RX lists)
  bool send_reply = false;
  // without controls allowed, only a lead that isn't closing (parked); with them, also while the gas is pressed, as the
  // radar keeps seeing the car ahead: the pedal overrides cruise
  const bool parked = safety.ford_lead_range_rate >= FORD_LEAD_STILL_RANGE_RATE;
  const bool lead_allowed = (safety.controls_allowed || parked) && safety_setup.ford_tron_longitudinal &&
                            (safety.ford_pca_off || safety.ford_aeb_off) && safety.ford_lead_valid && (slot != FORD_NO_SLOT) &&
                            ford_lead_in_bounds(safety.ford_lead_range, safety.ford_lead_range_rate, safety.ford_lead_azimuth);
  if (radar_frame && lead_allowed) {
    send_reply = true;
    data[slot] = (uint8_t)((FORD_LEAD_AMPLITUDE << 1) | 1U);           // valid
    ford_put_be16(data, slot + 1U, safety.ford_lead_range_rate << 2);  // the two flags clear
    ford_put_be16(data, slot + 3U, safety.ford_lead_range << 2);       // azimuth confidence 0, the best
    ford_put_be16(data, slot + 5U, safety.ford_lead_azimuth << 2);     // CAN_DET_HOST_VEH_CLUTTER and CAN_DET_ND_TARGET clear
    data[slot + 7U] = 0U;
    data[slot + 8U] &= 0xFEU;
  }
  return send_reply;
}

// TRON: the camera's menu requests on bus 2: automatic emergency braking (feature 0x840) off once the safety mode has
// run FORD_AEB_OFF_WAIT seconds with alpha longitudinal, and adaptive cruise (feature 0x81F) off to cancel while cruise
// is engaged then back on (1 adaptive, 2 intelligent) once cruise is off, until the next engagement. Signals:
// MsgCntrFeatNoRq, MsgCntrFeatConfigRq, MsgCntrDsplyOp_D_Rq 2 (set), MsgCntrPersIndex_D_Rq any, bytes 5-7 zero
static bool ford_personality_tx(const CANPacket_t *msg) {
  const uint32_t req = GET_BYTES_BE(msg, 0, 4);
  const bool header_ok = ((msg->data[4] & 0x1FU) == 0x08U) && (GET_BYTES_BE(msg, 5, 3) == 0U);
  const bool aeb_off = safety_setup.ford_tron_longitudinal && header_ok && (req == 0x08400000U) &&
                       (safety.safety_mode_cnt >= FORD_AEB_OFF_WAIT) && !safety.ford_aeb_driver_on;
  const bool acc_off = header_ok && (req == 0x081F0000U) && safety.cruise_engaged_prev;
  const bool acc_on = header_ok && ((req == 0x081F0001U) || (req == 0x081F0002U)) &&
                      safety.ford_acc_off_sent && !safety.cruise_engaged_prev;
  // the made-up lead is allowed from then on, as with Pre-Collision Assist off
  safety.ford_aeb_off = safety.ford_aeb_off || aeb_off;
  if (acc_off) {
    safety.ford_acc_off_sent = true;
  }
  return aeb_off || acc_off || acc_on;
}

static bool ford_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits FORD_LONG_LIMITS = {
    // acceleration cmd limits (used for brakes)
    // Signal: AccBrkTot_A_Rq
    .max_accel = 5641,       //  1.9999 m/s^s
    .min_accel = 4231,       // -3.4991 m/s^2
    .inactive_accel = 5128,  // -0.0008 m/s^2

    // gas cmd limits
    // Signal: AccPrpl_A_Rq & AccPrpl_A_Pred
    .max_gas = 700,          //  2.0 m/s^2
    .min_gas = 450,          // -0.5 m/s^2
    .inactive_gas = 0,       // -5.0 m/s^2
  };

  bool tx = true;

  // 2026 F-150 (TRON): the 16-byte lane messages carry the DBC payload in bytes 0-7, the rest must be zero
  if ((GET_LEN(msg) == 16U) && (GET_BYTES_64_LE(msg, 8, 8) != 0U)) {
    tx = false;
  }

  // Safety check for ACCDATA accel and brake requests
  if (msg->addr == FORD_ACCDATA) {
    // Signal: AccPrpl_A_Rq
    uint32_t gas = GET_BYTES_BE(msg, 6, 2) & 0x3FFU;
    // Signal: AccPrpl_A_Pred
    uint32_t gas_pred = GET_BYTES_BE(msg, 2, 2) & 0x3FFU;
    // Signal: AccBrkTot_A_Rq
    uint32_t accel = GET_BYTES_BE(msg, 0, 2) & 0x1FFFU;
    // Signal: CmbbDeny_B_Actl
    bool cmbb_deny = GET_BIT(msg, 37U);

    // Signal: AccBrkPrchg_B_Rq & AccBrkDecel_B_Rq
    bool brake_actuation = GET_BIT(msg, 54U) || GET_BIT(msg, 55U);

    const bool accel_violation = longitudinal_accel_checks((int)accel, FORD_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks((int)gas, FORD_LONG_LIMITS);
    const bool gas_pred_violation = longitudinal_gas_checks((int)gas_pred, FORD_LONG_LIMITS);
    const bool brake_violation = !get_longitudinal_allowed() && brake_actuation;

    // Safety check for stock AEB: do not prevent stock AEB actuation
    bool violation = accel_violation || gas_violation || gas_pred_violation || cmbb_deny || brake_violation;

    if (violation) {
      tx = false;
    }
  }

  // TRON alpha longitudinal: openpilot's lead request, kept for the reply to the radar's frame
  if (msg->addr == FORD_Lead_Request) {
    const uint32_t range = GET_BYTES_BE(msg, 0, 2);
    const uint32_t range_rate = GET_BYTES_BE(msg, 2, 2);
    const uint32_t azimuth = GET_BYTES_BE(msg, 4, 2);
    // no signals in bytes 6-7
    const bool unused_violation = GET_BYTES_BE(msg, 6, 2) != 0U;

    safety.ford_lead_valid = ford_lead_in_bounds(range, range_rate, azimuth) && !unused_violation;
    safety.ford_lead_range = range;
    safety.ford_lead_range_rate = range_rate;
    safety.ford_lead_azimuth = azimuth;
    safety.ford_lead_ts = safety_ts;
    if (!safety.ford_lead_valid) {
      tx = false;
    }
  }

  if (msg->addr == FORD_Personality_Data_FD1) {
    tx = ford_personality_tx(msg);
  }

  // Safety check for Steering_Data_FD1 button signals
  // Note: Many other signals in this message are not relevant to safety (e.g. blinkers, wiper switches, high beam)
  // which we passthru in OP.
  if (msg->addr == FORD_Steering_Data_FD1) {
    // Violation if resume button is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    const bool cancel_violation = GET_BIT(msg, 8U) && !safety.cruise_engaged_prev;   // Signal: CcAslButtnCnclPress (cancel)
    const bool resume_violation = GET_BIT(msg, 25U) && !safety.controls_allowed;     // Signal: CcAsllButtnResPress (resume)
    bool violation = cancel_violation || resume_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Lane_Assist_Data1 action
  if (msg->addr == FORD_Lane_Assist_Data1) {
    // Do not allow steering using Lane_Assist_Data1 (Lane-Departure Aid).
    // This message must be sent for Lane Centering to work, and can include
    // values such as the steering angle or lane curvature for debugging,
    // but the action (LkaActvStats_D2_Req) must be set to zero.
    uint8_t action = msg->data[0] >> 5;
    if (action != 0U) {
      tx = false;
    }
  }

  // Safety check for LateralMotionControl action
  if (msg->addr == FORD_LateralMotionControl) {
    // Signal: LatCtl_D_Rq
    bool steer_control_enabled = ((msg->data[4] >> 2) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 0, 2) >> 5;
    unsigned int raw_curvature_rate = GET_BYTES_BE(msg, 1, 2) & 0x1FFFU;
    uint32_t raw_path_angle = GET_BYTES_BE(msg, 3, 2) >> 5;
    uint32_t raw_path_offset = GET_BYTES_BE(msg, 5, 2) >> 6;

    // These signals are not yet tested with the current safety limits
    bool violation = (raw_curvature_rate != FORD_INACTIVE_CURVATURE_RATE) || (raw_path_angle != FORD_INACTIVE_PATH_ANGLE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

    // Check angle error and steer_control_enabled
    int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
    const bool curvature_violation = steer_curvature_cmd_checks(desired_curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
    violation = violation || curvature_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for LateralMotionControl2 action
  if (msg->addr == FORD_LateralMotionControl2) {
    // Signal: LatCtl_D2_Rq
    bool steer_control_enabled = ((msg->data[0] >> 4) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 2, 2) >> 5;
    uint32_t raw_curvature_rate = GET_BYTES_BE(msg, 6, 2) >> 5;
    uint32_t raw_path_angle = (GET_BYTES_BE(msg, 3, 2) >> 2) & 0x7FFU;
    unsigned int raw_path_offset = GET_BYTES_BE(msg, 4, 2) & 0x3FFU;

    // These signals are not yet tested with the current safety limits
    bool violation = (raw_curvature_rate != FORD_CANFD_INACTIVE_CURVATURE_RATE) || (raw_path_angle != FORD_INACTIVE_PATH_ANGLE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

    // Check angle error and steer_control_enabled
    int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
    const bool curvature_violation = steer_curvature_cmd_checks(desired_curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
    violation = violation || curvature_violation;

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static safety_config ford_init(uint16_t param) {
  // warning: quality flags are not yet checked in openpilot's CAN parser,
  // this may be the cause of blocked messages
  static const RxCheck ford_rx_checks[] = {
    {.msg = {{FORD_BrakeSysFeatures, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},
    // FORD_EngVehicleSpThrottle2 has a counter that either randomly skips or by 2, likely ECU bug
    // Some hybrid models also experience a bug where this checksum mismatches for one or two frames under heavy acceleration with ACC
    // It has been confirmed that the Bronco Sport's camera only disallows ACC for bad quality flags, not counters or checksums, so we match that
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}},
    // These messages have no counter or checksum
    {.msg = {{FORD_EngBrakeData, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_DesiredTorqBrk, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  #define FORD_COMMON_TX_MSGS \
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false}, \
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false}, \
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},          \
    {FORD_Lane_Assist_Data1, 0, 8, .check_relay = true},  \
    {FORD_IPMA_Data, 0, 8, .check_relay = true},          \

#ifdef ALLOW_DEBUG
  static const CanMsg FORD_CANFD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  // 2026 F-150 (TRON): these are 16 bytes with the DBC payload in bytes 0-7, only Yaw_Data_FD1 is still 8 bytes
  static const RxCheck ford_tron_rx_checks[] = {
    {.msg = {{FORD_BrakeSysFeatures, 0, 16, 50U, .max_counter = 15U}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngBrakeData, 0, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_DesiredTorqBrk, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // the lane messages are 16 bytes too, ACCDATA_3 and IPMA_Data stay the camera's;
  // Personality_Data_FD1 on bus 2 cancels adaptive cruise via the camera when 0x083 does not reach PCM
  static const CanMsg FORD_TRON_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lane_Assist_Data1, 0, 16, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 16, .check_relay = true},
    {FORD_Personality_Data_FD1, 2, 8, .check_relay = false},
  };

  // alpha longitudinal: Pre-Collision Assist's state gates the made-up lead. Its frames come about every 43 ms with
  // gaps of up to 0.2 s, so it is checked at the lowest rate allowed; a stale check takes 1 s whatever the rate
  static const RxCheck ford_tron_long_rx_checks[] = {
    {.msg = {{FORD_BrakeSysFeatures, 0, 16, 50U, .max_counter = 15U}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngBrakeData, 0, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_DesiredTorqBrk, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    // signed: its counter and MAC are not checked
    {.msg = {{FORD_ACCDATA_3, 2, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const CanMsg FORD_TRON_LONG_RX_EVENT_MSGS[] = {
    {FORD_Personality_Data_FD1, FORD_MAIN_BUS, 8, .check_relay = false},
  };

  // alpha longitudinal: the lead request goes to the safety mode on bus 3, which the panda never sends;
  // Personality_Data_FD1 on bus 2 cancels adaptive cruise via the camera when 0x083 does not reach PCM
  static const CanMsg FORD_TRON_LONG_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lane_Assist_Data1, 0, 16, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 16, .check_relay = true},
    {FORD_Personality_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lead_Request, 3, 8, .check_relay = false},
  };
#endif

  static const CanMsg FORD_CANFD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  const uint16_t FORD_PARAM_CANFD = 2;
  const bool ford_canfd = GET_FLAG(param, FORD_PARAM_CANFD);

  safety_setup.ford_tron_longitudinal = false;
  safety_config ret;
  if (ford_canfd) {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_TX_MSGS);
#ifdef ALLOW_DEBUG
    const uint16_t FORD_PARAM_LONGITUDINAL = 1;
    if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_TX_MSGS);
    }
    const uint16_t FORD_PARAM_TRON = 4;
    if (GET_FLAG(param, FORD_PARAM_TRON)) {
      ret = BUILD_SAFETY_CFG(ford_tron_rx_checks, FORD_TRON_TX_MSGS);
      if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
        ret = BUILD_SAFETY_CFG(ford_tron_long_rx_checks, FORD_TRON_LONG_TX_MSGS);
        ret.rx_event_msgs = FORD_TRON_LONG_RX_EVENT_MSGS;
        ret.rx_event_msgs_len = SAFETY_ARRAY_LEN(FORD_TRON_LONG_RX_EVENT_MSGS);
        safety_setup.ford_tron_longitudinal = true;
      }
    }
#endif
  } else {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_LONG_TX_MSGS);
  }
  return ret;
}

static const safety_hooks ford_hooks = {
  .init = ford_init,
  .rx = ford_rx_hook,
  .tx = ford_tx_hook,
  .reply = ford_reply_hook,
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_FORD_H
