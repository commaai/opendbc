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
#define FORD_Personality_Data_FD1  0x3E0U   // TX by OP, the menu's request: AEB off or adaptive cruise cancel/restore

// TRON radar silence: openpilot stands in for the silenced front radar on its pair (bus 1)
#define FORD_IPMA_Radar_HostMotion 0x10FU   // RX from the camera on the radar's pair, 16 bytes: always FD
#define FORD_MRR_Detection_001     0x120U   // TX by OP, the first of the 22 detection frames, the lead in its slot 0
#define FORD_MRR_Detection_022     0x135U   // TX by OP, the last, with 2 detections instead of 6
#define FORD_MRR_Header_Detections 0x1A0U   // TX by OP, the first id after the detections
#define FORD_MRR_Diag              0x764U   // TX by OP, tester present to the radar

// CAN bus numbers.
#define FORD_MAIN_BUS 0U
#define FORD_RADAR_BUS 1U
#define FORD_CAM_BUS 2U

// A detection is 9 bytes, 6 to a frame (2 in 0x135): valid and amplitude, range rate, range, azimuth, flags
#define FORD_DET_LEN 9U
#define FORD_LEAD_VALID_AMPLITUDE 0x8DU  // valid, amplitude 6
// The lead's bounds in the radar's raw units: range 2 to 120 m, range rate -14.5 to +5 m/s, azimuth within 0.35 rad
// (the lead sits on the truck's own arc in a bend)
#define FORD_LEAD_MIN_RANGE 128
#define FORD_LEAD_MAX_RANGE 7680
#define FORD_LEAD_MIN_RANGE_RATE 7264
#define FORD_LEAD_MAX_RANGE_RATE 8512
#define FORD_LEAD_STILL_RANGE_RATE 8192U  // range rate 0
#define FORD_LEAD_MIN_AZIMUTH 7282
#define FORD_LEAD_MAX_AZIMUTH 9106
// The radar's own frames on its pair: no stand-in frame for this long after the last one
#define FORD_RADAR_LIVE_TIMEOUT 200000U  // us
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

static void ford_radar_silence_rx(const CANPacket_t *msg) {
  // Pre-Collision Assist: the lead only while it is off. Signal: FcwMemStat_B_Actl
  if (msg_matches(msg, FORD_ACCDATA_3, FORD_CAM_BUS, 16U)) {
    safety.ford_pca_off = !GET_BIT(msg, 13U);
  }
  // Driver AEB menu writes on bus 0 (0x3E0), whitelisted in radar silence only
  if (msg_matches(msg, FORD_Personality_Data_FD1, FORD_MAIN_BUS)) {
    const bool op_set = ((msg->data[4] >> 2) & 0x7U) == 2U;
    const bool feat_aeb = GET_BYTES_BE(msg, 0, 2) == 0x0840U;
    if (op_set && feat_aeb) {
      const bool driver_on = GET_BYTES_BE(msg, 2, 2) != 0U;
      safety.ford_aeb_driver_on = driver_on;
      safety.ford_aeb_off = !driver_on;
    }
  }
  // No stand-in until the pair carries FD frames (0x10F, its RX check), so none goes out as a classic frame
  if (msg->bus == FORD_RADAR_BUS) {
    safety.ford_fd_seen = safety.ford_fd_seen || (msg->fd != 0U);
  }
}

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

  ford_radar_silence_rx(msg);
}

// One of the radar's 35 ids, which the stand-in sends in its place
static bool ford_radar_addr(int addr) {
  return ((addr >= 0x021) && (addr <= 0x023)) || (addr == 0x100) || (addr == 0x101) || (addr == 0x108) ||
         (addr == 0x10A) || ((addr >= (int)FORD_MRR_Detection_001) && (addr <= (int)FORD_MRR_Detection_022)) ||
         ((addr >= (int)FORD_MRR_Header_Detections) && (addr <= 0x1A5));
}

// TRON radar silence: the radar may still be sending after the request that silences it. The fwd hook
// sees every frame on the pair, the rx hook only the checked ones, so the radar's frames are noted here in place of
// comma's relay check, which would block every frame openpilot sends, lateral included
static bool ford_fwd_hook(int bus_num, int addr) {
  if ((bus_num == (int)FORD_RADAR_BUS) && ford_radar_addr(addr)) {
    safety.ford_radar_seen = true;
    safety.ford_radar_ts = safety_ts;
  }
  return false;
}

static bool ford_radar_live(void) {
  // forgotten once the window has passed, so the clock wrapping round can't bring it back
  if (safety.ford_radar_seen && (safety_get_ts_elapsed(safety_ts, safety.ford_radar_ts) > FORD_RADAR_LIVE_TIMEOUT)) {
    safety.ford_radar_seen = false;
  }
  return safety.ford_radar_seen;
}

static bool ford_lead_in_bounds(uint32_t range, uint32_t range_rate, uint32_t azimuth) {
  const bool range_violation = safety_max_limit_check((int)range, FORD_LEAD_MAX_RANGE, FORD_LEAD_MIN_RANGE);
  const bool range_rate_violation = safety_max_limit_check((int)range_rate, FORD_LEAD_MAX_RANGE_RATE, FORD_LEAD_MIN_RANGE_RATE);
  const bool azimuth_violation = safety_max_limit_check((int)azimuth, FORD_LEAD_MAX_AZIMUTH, FORD_LEAD_MIN_AZIMUTH);
  return !range_violation && !range_rate_violation && !azimuth_violation;
}

// The radar's empty slot
static bool ford_det_empty(const CANPacket_t *msg, uint32_t start) {
  static const uint8_t FORD_DET_EMPTY[FORD_DET_LEN] = {0x80U, 0x80U, 0x00U, 0x00U, 0x00U, 0x80U, 0x08U, 0x80U, 0x00U};
  bool empty = true;
  for (uint32_t i = 0U; i < FORD_DET_LEN; i++) {
    if (msg->data[start + i] != FORD_DET_EMPTY[i]) {
      empty = false;
    }
  }
  return empty;
}

// The made-up lead: valid, amplitude 6, inside the bounds, every flag and confidence 0
static bool ford_det_lead(const CANPacket_t *msg, uint32_t start) {
  const int s = (int)start;
  const uint32_t range_rate = GET_BYTES_BE(msg, s + 1, 2) >> 2;
  const uint32_t range = GET_BYTES_BE(msg, s + 3, 2) >> 2;
  const uint32_t azimuth = GET_BYTES_BE(msg, s + 5, 2) >> 2;
  const bool flags_clear = ((msg->data[start + 2U] & 0x3U) == 0U) && ((msg->data[start + 4U] & 0x3U) == 0U) &&
                           ((msg->data[start + 6U] & 0x3U) == 0U) && (msg->data[start + 7U] == 0U) &&
                           (msg->data[start + 8U] == 0U);
  return (msg->data[start] == FORD_LEAD_VALID_AMPLITUDE) && flags_clear && ford_lead_in_bounds(range, range_rate, azimuth);
}

// Every slot empty but slot 0 of 0x120, which may hold the lead: with Pre-Collision Assist off or automatic emergency
// braking asked off, and without controls allowed only a lead that isn't closing (parked). The bytes after the slots zero
static bool ford_detection_check(const CANPacket_t *msg) {
  const uint32_t slots = (msg->addr == FORD_MRR_Detection_022) ? 2U : 6U;
  bool allowed = true;
  for (uint32_t slot = 0U; slot < slots; slot++) {
    const uint32_t start = slot * FORD_DET_LEN;
    if ((msg->addr == FORD_MRR_Detection_001) && (slot == 0U) && ford_det_lead(msg, start)) {
      const bool closing = (GET_BYTES_BE(msg, (int)start + 1, 2) >> 2) < FORD_LEAD_STILL_RANGE_RATE;
      allowed = (safety.ford_pca_off || safety.ford_aeb_off) && (safety.controls_allowed || !closing);
    } else if (!ford_det_empty(msg, start)) {
      allowed = false;
    } else {
      // an empty slot
    }
  }
  for (uint32_t i = slots * FORD_DET_LEN; i < GET_LEN(msg); i++) {
    if (msg->data[i] != 0U) {
      allowed = false;
    }
  }
  return allowed;
}

// TRON radar silence: the camera's menu requests on bus 2: automatic emergency braking (feature 0x840) off once the
// radar is silent, and adaptive cruise (feature 0x81F) off to cancel while cruise is engaged then back on (1 adaptive,
// 2 intelligent) once cruise is off, until the next engagement. Signals: MsgCntrFeatNoRq, MsgCntrFeatConfigRq,
// MsgCntrDsplyOp_D_Rq 2 (set), MsgCntrPersIndex_D_Rq any, bytes 5-7 zero
static bool ford_personality_tx(const CANPacket_t *msg) {
  const uint32_t req = GET_BYTES_BE(msg, 0, 4);
  const bool header_ok = ((msg->data[4] & 0x1FU) == 0x08U) && (GET_BYTES_BE(msg, 5, 3) == 0U);
  // only with radar silence enabled and the radar silent: while it still sends, stock cruise and braking work as usual
  const bool aeb_off = safety_setup.ford_tron_radar_silence && header_ok && (req == 0x08400000U) &&
                       (safety.safety_mode_cnt >= FORD_AEB_OFF_WAIT) && !ford_radar_live() && !safety.ford_aeb_driver_on;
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

// TRON radar silence: tester present, the request that silences the radar at a standstill, and the stand-in once the
// pair carries FD frames and the radar is quiet
static bool ford_radar_silence_tx(const CANPacket_t *msg) {
  bool allowed;
  if (msg->addr == FORD_MRR_Diag) {
    const uint64_t request = GET_BYTES_64_LE(msg, 0, 8);
    // Tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00"), or the extended ("\x02\x10\x03") and programming
    // ("\x02\x10\x02") sessions while the truck stands, openpilot isn't engaged and cruise is off
    const bool session = (request == 0x0000000000031002ULL) || (request == 0x0000000000021002ULL);
    allowed = (request == 0x0000000000803E02ULL) ||
              (session && !safety.vehicle_moving && !safety.controls_allowed && !safety.cruise_engaged_prev);
  } else if (ford_radar_live()) {
    allowed = false;
  } else if ((msg->addr >= FORD_MRR_Detection_001) && (msg->addr < FORD_MRR_Header_Detections)) {
    // the lead stays while the gas is pressed, as the radar keeps seeing the car ahead: the pedal overrides cruise
    allowed = safety.ford_fd_seen && ford_detection_check(msg);
  } else {
    allowed = safety.ford_fd_seen;
  }
  return allowed;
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

  // TRON radar silence: the only frames on the radar's pair
  if (msg->bus == FORD_RADAR_BUS) {
    tx = ford_radar_silence_tx(msg);
  }
  if (msg->addr == FORD_Personality_Data_FD1) {
    tx = ford_personality_tx(msg);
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

  // TRON radar silence: also ACCDATA_3 (Pre-Collision Assist) and the camera's 0x10F (the radar's pair is FD), neither
  // with a counter or checksum; ACCDATA_3 at the lowest rate allowed
  static const RxCheck ford_tron_radar_silence_rx_checks[] = {
    {.msg = {{FORD_BrakeSysFeatures, 0, 16, 50U, .max_counter = 15U}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngBrakeData, 0, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_DesiredTorqBrk, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_ACCDATA_3, 2, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_IPMA_Radar_HostMotion, 1, 16, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const CanMsg FORD_TRON_RADAR_SILENCE_RX_EVENT_MSGS[] = {
    {FORD_Personality_Data_FD1, FORD_MAIN_BUS, 8, .check_relay = false},
  };

  // The radar's 35 frames the stand-in sends, at the radar's lengths. A frame from the radar itself stops the stand-in
  // (ford_fwd_hook): not a relay malfunction, which would also stop lateral
  static const CanMsg FORD_TRON_RADAR_SILENCE_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lane_Assist_Data1, 0, 16, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 16, .check_relay = true},
    {FORD_MRR_Diag, 1, 8, .check_relay = false},
    {FORD_Personality_Data_FD1, 2, 8, .check_relay = false},
    {0x021U, 1, 16, .check_relay = false},
    {0x022U, 1, 16, .check_relay = false},
    {0x023U, 1, 8, .check_relay = false},
    {0x100U, 1, 8, .check_relay = false},
    {0x101U, 1, 32, .check_relay = false},
    {0x108U, 1, 32, .check_relay = false},
    {0x10AU, 1, 64, .check_relay = false},
    {FORD_MRR_Detection_001, 1, 64, .check_relay = false},
    {0x121U, 1, 64, .check_relay = false},
    {0x122U, 1, 64, .check_relay = false},
    {0x123U, 1, 64, .check_relay = false},
    {0x124U, 1, 64, .check_relay = false},
    {0x125U, 1, 64, .check_relay = false},
    {0x126U, 1, 64, .check_relay = false},
    {0x127U, 1, 64, .check_relay = false},
    {0x128U, 1, 64, .check_relay = false},
    {0x129U, 1, 64, .check_relay = false},
    {0x12AU, 1, 64, .check_relay = false},
    {0x12BU, 1, 64, .check_relay = false},
    {0x12CU, 1, 64, .check_relay = false},
    {0x12DU, 1, 64, .check_relay = false},
    {0x12EU, 1, 64, .check_relay = false},
    {0x12FU, 1, 64, .check_relay = false},
    {0x130U, 1, 64, .check_relay = false},
    {0x131U, 1, 64, .check_relay = false},
    {0x132U, 1, 64, .check_relay = false},
    {0x133U, 1, 64, .check_relay = false},
    {0x134U, 1, 64, .check_relay = false},
    {FORD_MRR_Detection_022, 1, 24, .check_relay = false},
    {FORD_MRR_Header_Detections, 1, 8, .check_relay = false},
    {0x1A1U, 1, 8, .check_relay = false},
    {0x1A2U, 1, 8, .check_relay = false},
    {0x1A3U, 1, 8, .check_relay = false},
    {0x1A4U, 1, 16, .check_relay = false},
    {0x1A5U, 1, 8, .check_relay = false},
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

  safety_setup.ford_tron_radar_silence = false;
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
      // TRON radar silence: the alpha longitudinal toggle's own bit
      const uint16_t FORD_PARAM_RADAR_SILENCE = 8;
      if (GET_FLAG(param, FORD_PARAM_RADAR_SILENCE)) {
        ret = BUILD_SAFETY_CFG(ford_tron_radar_silence_rx_checks, FORD_TRON_RADAR_SILENCE_TX_MSGS);
        ret.rx_event_msgs = FORD_TRON_RADAR_SILENCE_RX_EVENT_MSGS;
        ret.rx_event_msgs_len = SAFETY_ARRAY_LEN(FORD_TRON_RADAR_SILENCE_RX_EVENT_MSGS);
        safety_setup.ford_tron_radar_silence = true;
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
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
  .fwd = ford_fwd_hook,
};

#endif  // SAFETY_MODES_FORD_H
