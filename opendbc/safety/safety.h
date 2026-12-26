#ifndef SAFETY_H
#define SAFETY_H

#include <stddef.h>

#include "opendbc/safety/helpers.h"
#include "opendbc/safety/lateral.h"
#include "opendbc/safety/longitudinal.h"
#include "opendbc/safety/declarations.h"
#include "opendbc/safety/can.h"

// all the safety modes
#include "opendbc/safety/modes/defaults.h"
#include "opendbc/safety/modes/honda.h"
#include "opendbc/safety/modes/toyota.h"
#include "opendbc/safety/modes/tesla.h"
#include "opendbc/safety/modes/gm.h"
#include "opendbc/safety/modes/ford.h"
#include "opendbc/safety/modes/hyundai.h"
#include "opendbc/safety/modes/chrysler.h"
#include "opendbc/safety/modes/rivian.h"
#include "opendbc/safety/modes/subaru.h"
#include "opendbc/safety/modes/mazda.h"
#include "opendbc/safety/modes/nissan.h"
#include "opendbc/safety/modes/volkswagen_mqb.h"
#include "opendbc/safety/modes/volkswagen_meb.h"
#include "opendbc/safety/modes/elm327.h"
#include "opendbc/safety/modes/body.h"
#include "opendbc/safety/modes/hyundai_canfd.h"

// Safety modes available only in debug builds
#ifdef ALLOW_DEBUG
#include "opendbc/safety/modes/chrysler_cusw.h"
#include "opendbc/safety/modes/mg.h"
#include "opendbc/safety/modes/subaru_preglobal.h"
#include "opendbc/safety/modes/volkswagen_mlb.h"
#include "opendbc/safety/modes/volkswagen_pq.h"
#include "opendbc/safety/modes/psa.h"
#include "opendbc/safety/modes/byd.h"
#endif

static bool GET_BIT(const CANPacket_t *msg, uint32_t b) {
  return ((msg->data[b / 8U] >> (b % 8U)) & 0x1U) != 0U;
}

static uint32_t GET_BYTES_LE(const CANPacket_t *msg, int32_t start, int32_t len) {
  uint32_t ret = 0U;
  for (int32_t i = 0; i < len; i++) {
    const uint32_t shift = (uint32_t)i * 8U;
    ret |= (((uint32_t)msg->data[start + i]) << shift);
  }
  return ret;
}

// Read up to four bytes in big-endian order.
static uint32_t GET_BYTES_BE(const CANPacket_t *msg, int32_t start, int32_t len) {
  uint32_t ret = 0U;
  for (int32_t i = 0; i < len; i++) {
    ret = (ret << 8) | (uint32_t)msg->data[start + i];
  }
  return ret;
}

// Read up to eight bytes in little-endian order, without alignment assumptions.
static uint64_t GET_BYTES_64_LE(const CANPacket_t *msg, int32_t start, int32_t len) {
  uint64_t ret = 0U;
  for (int32_t i = 0; i < len; i++) {
    const uint32_t shift = (uint32_t)i * 8U;
    ret |= ((uint64_t)msg->data[start + i]) << shift;
  }
  return ret;
}

// Read the n-th byte from the end of the message (n = 1 is the last byte), or 0 if the message is shorter.
static uint8_t GET_BYTE_FROM_END(const CANPacket_t *msg, uint32_t n) {
  const uint32_t index = GET_LEN(msg) - n;  // wraps around when the message is shorter than n bytes
  return (index < CANPACKET_DATA_SIZE_MAX) ? msg->data[index] : 0U;
}

static const int32_t MAX_WRONG_COUNTERS = 5;

// UM2331 CPU_SM_2 and RAM_SM_3: rx, tx, fwd and tick run on two copies of the state and config and compare the decisions, the tick also compares the copies
SafetyCopy safety_a = {.setup = {.current_hooks = &nooutput_hooks}};
SafetyCopy safety_b = {.setup = {.current_hooks = &nooutput_hooks}};
SafetyCopy *current_copy = &safety_a;
bool safety_redundancy_fault = false;

static void generic_rx_checks(void);
static void stock_ecu_check(bool stock_ecu_detected);

static bool safety_states_equal(void) {
  const uint8_t *a = (const uint8_t *)&safety_a;
  const uint8_t *b = (const uint8_t *)&safety_b;
  bool equal = true;
  for (uint32_t i = 0U; i < sizeof(SafetyCopy); i++) {
    if (a[i] != b[i]) {
      equal = false;
    }
  }
  return equal;
}

// TODO: block on a mismatch
static bool safety_redundancy_check(bool same) {
  if (!same) {
    safety_b = safety_a;
    safety_redundancy_fault = true;
  }
  return same;
}

static bool is_msg_valid(int32_t index) {
  bool valid = true;
  if (index != -1) {
    const RxStatus *status = &safety.rx_status[index];
    if (!status->valid_checksum || !status->valid_quality_flag || (status->wrong_counters >= MAX_WRONG_COUNTERS)) {
      valid = false;
    }
  }
  return valid;
}

static int32_t get_addr_check_index(const CANPacket_t *msg, const RxCheck addr_list[], const int32_t len) {
  int32_t index = -1;
  for (int32_t i = 0; i < len; i++) {
    RxStatus *status = &safety.rx_status[i];
    // if multiple msgs are allowed, determine which one is present on the bus
    if (!status->msg_seen) {
      for (uint8_t j = 0U; (j < MAX_ADDR_CHECK_MSGS) && (addr_list[i].msg[j].addr != 0U); j++) {
        if (msg_matches_len(msg, addr_list[i].msg[j].addr, addr_list[i].msg[j].bus, addr_list[i].msg[j].len)) {
          status->index = j;
          status->msg_seen = true;
          break;
        }
      }
    }

    if (status->msg_seen) {
      const CanMsgCheck *m = &addr_list[i].msg[status->index];
      if (msg_matches_len(msg, m->addr, m->bus, m->len)) {
        index = i;
        break;
      }
    }
  }
  return index;
}

static void update_counter(RxStatus *status, const CanMsgCheck *m, uint8_t counter) {
  uint8_t expected_counter = (status->last_counter + 1U) % (m->max_counter + 1U);
  status->wrong_counters += (expected_counter == counter) ? -1 : 1;
  status->wrong_counters = safety_clamp_int(status->wrong_counters, 0, MAX_WRONG_COUNTERS);
  status->last_counter = counter;
}

static bool rx_msg_safety_check(const CANPacket_t *msg,
                                const safety_config *cfg,
                                const safety_hooks *hooks) {

  int32_t index = get_addr_check_index(msg, cfg->rx_checks, cfg->rx_checks_len);

  if (index != -1) {
    RxStatus *status = &safety.rx_status[index];
    const CanMsgCheck *m = &cfg->rx_checks[index].msg[status->index];
    status->last_timestamp = safety_ts;

    // the hooks are set for every check that isn't ignored, see TestSafetyConfigs. A check without its hook fails
    // checksum check
    if (m->ignore_checksum) {
      status->valid_checksum = true;
    } else if (hooks->get_checksum != NULL) {
      uint32_t checksum = hooks->get_checksum(msg);
      uint32_t checksum_comp = hooks->compute_checksum(msg);
      status->valid_checksum = checksum_comp == checksum;
    } else {
      // stays false from set_hooks_copy
    }

    // counter check
    if (m->ignore_counter) {
      // stays 0 from set_hooks_copy
    } else if (hooks->get_counter != NULL) {
      uint8_t counter = hooks->get_counter(msg);
      update_counter(status, m, counter);
    } else {
      status->wrong_counters = MAX_WRONG_COUNTERS;
    }

    // quality flag check
    if (m->ignore_quality_flag) {
      status->valid_quality_flag = true;
    } else if (hooks->get_quality_flag_valid != NULL) {
      status->valid_quality_flag = hooks->get_quality_flag_valid(msg);
    } else {
      // stays false from set_hooks_copy
    }
  }
  bool valid = is_msg_valid(index);
  if (!valid) {
    exit_controls();
  }
  return valid;
}

static bool rx_hook_copy(const CANPacket_t *msg) {
  bool valid = rx_msg_safety_check(msg, &safety_setup.current_safety_config, safety_setup.current_hooks);
  bool whitelisted = get_addr_check_index(msg, safety_setup.current_safety_config.rx_checks, safety_setup.current_safety_config.rx_checks_len) != -1;
  if (valid && whitelisted && (safety_setup.current_hooks->rx != NULL)) {
    safety_setup.current_hooks->rx(msg);
  }

  // Handles gas, brake, and regen paddle
  generic_rx_checks();

  // the relay malfunction hook runs on all incoming rx messages.
  // check all applicable tx msgs for liveness on sending bus.
  // used to detect a relay malfunction or control messages from disabled ECUs like the radar
  const uint32_t addr = msg->addr;
  for (int32_t i = 0; i < safety_setup.current_safety_config.tx_msgs_len; i++) {
    const CanMsg *m = &safety_setup.current_safety_config.tx_msgs[i];
    if (m->check_relay) {
      stock_ecu_check((m->addr == addr) && (m->bus == msg->bus));
    }
  }

  return valid;
}

static bool tx_msg_safety_check(const CANPacket_t *msg, const CanMsg msg_list[], int32_t len) {
  bool whitelisted = false;
  for (int32_t i = 0; i < len; i++) {
    if (msg_matches_len(msg, msg_list[i].addr, msg_list[i].bus, msg_list[i].len)) {
      whitelisted = true;
      break;
    }
  }
  return whitelisted;
}

static bool tx_hook_copy(const CANPacket_t *msg) {
  bool whitelisted = tx_msg_safety_check(msg, safety_setup.current_safety_config.tx_msgs, safety_setup.current_safety_config.tx_msgs_len);
  if (safety_setup.current_safety_mode == SAFETY_ELM327) {
    whitelisted = true;
  }
#ifdef ALLOW_DEBUG
  if (safety_setup.current_safety_mode == SAFETY_ALLOUTPUT) {
    whitelisted = true;
  }
#endif

  bool safety_allowed = false;
  if (whitelisted && (safety_setup.current_hooks->tx != NULL)) {
    safety_allowed = safety_setup.current_hooks->tx(msg);
  }

  return !safety.relay_malfunction && safety_allowed;
}

static int32_t get_fwd_bus(int32_t bus_num) {
  int32_t destination_bus;
  if (bus_num == 0) {
    destination_bus = 2;
  } else if (bus_num == 2) {
    destination_bus = 0;
  } else {
    destination_bus = -1;
  }
  return destination_bus;
}

static int32_t fwd_hook_copy(int32_t bus_num, int32_t addr) {
  bool blocked = safety.relay_malfunction || safety_setup.current_safety_config.disable_forwarding;

  // Block messages that are being checked for relay malfunctions. Safety modes can opt out of this
  // in the case of selective AEB forwarding
  const int32_t destination_bus = get_fwd_bus(bus_num);
  if (!blocked) {
    for (int32_t i = 0; i < safety_setup.current_safety_config.tx_msgs_len; i++) {
      const CanMsg *m = &safety_setup.current_safety_config.tx_msgs[i];
      if (m->check_relay && !m->disable_static_blocking && (m->addr == (uint32_t)addr) && (m->bus == (uint32_t)destination_bus)) {
        blocked = true;
        break;
      }
    }
  }

  if (!blocked && (safety_setup.current_hooks->fwd != NULL)) {
    blocked = safety_setup.current_hooks->fwd(bus_num, addr);
  }

  return blocked ? -1 : destination_bus;
}

static void tick_copy(void) {
  safety.safety_mode_cnt += 1U;

  bool rx_checks_invalid = false;
  uint32_t ts = safety_ts;
  for (int32_t i=0; i < safety_setup.current_safety_config.rx_checks_len; i++) {
    RxStatus *status = &safety.rx_status[i];
    uint32_t elapsed_time = safety_get_ts_elapsed(ts, status->last_timestamp);
    // lagging after 1s, at least 10 missed messages since RX checks are >= 10Hz (see TestSafetyConfigs)
    // 2s of lag is worst case, since the function is called at 1Hz
    status->lagging = elapsed_time > 1000000U;
    if (status->lagging || !is_msg_valid(i)) {
      rx_checks_invalid = true;
      exit_controls();
    }
  }

  safety.safety_rx_checks_invalid = rx_checks_invalid;
}

static void heartbeat_check_copy(void) {
  // exit controls allowed if unused by openpilot for a few seconds
  if (safety.controls_allowed && !safety.heartbeat_engaged) {
    safety.heartbeat_engaged_mismatches += 1U;
    if (safety.heartbeat_engaged_mismatches >= 3U) {
      exit_controls();
    }
  } else {
    safety.heartbeat_engaged_mismatches = 0U;
  }
}

static void relay_malfunction_set(void) {
  safety.relay_malfunction = true;
}

// exit controls on rising edge of a press, or on any press when while_held
static void disengage_on_press(bool pressed, bool *pressed_prev, bool while_held) {
  if (pressed && (!*pressed_prev || while_held)) {
    exit_controls();
  }
  *pressed_prev = pressed;
}

static void generic_rx_checks(void) {
  safety.gas_pressed_prev = safety.gas_pressed;
  // brake and regen also exit controls while held and moving
  disengage_on_press(safety.brake_pressed, &safety.brake_pressed_prev, safety.vehicle_moving);
  disengage_on_press(safety.regen_braking, &safety.regen_braking_prev, safety.vehicle_moving);
  disengage_on_press(safety.steering_disengage, &safety.steering_disengage_prev, false);
}

static void stock_ecu_check(bool stock_ecu_detected) {
  // allow 1s of transition timeout after relay changes state before assessing malfunctioning
  const uint32_t RELAY_TRNS_TIMEOUT = 1U;

  // check if stock ECU is on bus broken by car harness
  if ((safety.safety_mode_cnt > RELAY_TRNS_TIMEOUT) && stock_ecu_detected) {
    relay_malfunction_set();
  }
}

// the hooks of each safety mode, defined in its header
static const safety_hook_config safety_hook_registry[] = {
  {SAFETY_SILENT, &nooutput_hooks},
  {SAFETY_HONDA_NIDEC, &honda_nidec_hooks},
  {SAFETY_TOYOTA, &toyota_hooks},
  {SAFETY_ELM327, &elm327_hooks},
  {SAFETY_GM, &gm_hooks},
  {SAFETY_HONDA_BOSCH, &honda_bosch_hooks},
  {SAFETY_HYUNDAI, &hyundai_hooks},
  {SAFETY_CHRYSLER, &chrysler_hooks},
  {SAFETY_SUBARU, &subaru_hooks},
  {SAFETY_VOLKSWAGEN_MQB, &volkswagen_mqb_hooks},
  {SAFETY_VOLKSWAGEN_MEB, &volkswagen_meb_hooks},
  {SAFETY_NISSAN, &nissan_hooks},
  {SAFETY_NOOUTPUT, &nooutput_hooks},
  {SAFETY_HYUNDAI_LEGACY, &hyundai_legacy_hooks},
  {SAFETY_MAZDA, &mazda_hooks},
  {SAFETY_BODY, &body_hooks},
  {SAFETY_FORD, &ford_hooks},
  {SAFETY_RIVIAN, &rivian_hooks},
  {SAFETY_TESLA, &tesla_hooks},
  {SAFETY_HYUNDAI_CANFD, &hyundai_canfd_hooks},
#ifdef ALLOW_DEBUG
  {SAFETY_MG, &mg_hooks},
  {SAFETY_CHRYSLER_CUSW, &chrysler_cusw_hooks},
  {SAFETY_PSA, &psa_hooks},
  {SAFETY_BYD, &byd_hooks},
  {SAFETY_SUBARU_PREGLOBAL, &subaru_preglobal_hooks},
  {SAFETY_VOLKSWAGEN_MLB, &volkswagen_mlb_hooks},
  {SAFETY_VOLKSWAGEN_PQ, &volkswagen_pq_hooks},
  {SAFETY_ALLOUTPUT, &alloutput_hooks},
#endif
};

// the index of a mode in safety_hook_registry, -1 if there is no such mode
static int32_t get_hook_config_index(uint16_t mode) {
  int32_t index = -1;
  int32_t hook_config_count = SAFETY_ARRAY_LEN(safety_hook_registry);
  for (int32_t i = 0; i < hook_config_count; i++) {
    if (safety_hook_registry[i].id == mode) {
      index = i;
    }
  }
  return index;
}

static int32_t set_hooks_copy(uint16_t mode, uint16_t param) {
  // reset state set by safety mode
  safety = (SafetyState){
    .heartbeat_engaged = safety.heartbeat_engaged,
    .heartbeat_engaged_mismatches = safety.heartbeat_engaged_mismatches,
  };

  safety_config cfg = {0};

  int32_t set_status = -1;  // not set
  int32_t index = get_hook_config_index(mode);
  if (index != -1) {
    safety_setup.current_hooks = safety_hook_registry[index].hooks;
    safety_setup.current_safety_mode = mode;
    safety_setup.current_safety_param = param;
    cfg = safety_setup.current_hooks->init(param);
    set_status = 0;  // set
  }

  // by field, the copies are compared by byte and the padding of cfg is unspecified
  safety_setup.current_safety_config.rx_checks = cfg.rx_checks;
  safety_setup.current_safety_config.rx_checks_len = cfg.rx_checks_len;
  safety_setup.current_safety_config.tx_msgs = cfg.tx_msgs;
  safety_setup.current_safety_config.tx_msgs_len = cfg.tx_msgs_len;
  safety_setup.current_safety_config.disable_forwarding = cfg.disable_forwarding;
  return set_status;
}

// an entry point is running, see the execution model in declarations.h. Volatile, so the compiler keeps both
// stores when it inlines an entry point. It detects a broken execution model, it doesn't make one safe
static volatile bool safety_busy = false;

// returns false, and sets the fault, when called while another entry point runs
static bool safety_enter(void) {
  const bool enter = !safety_busy;
  if (enter) {
    safety_busy = true;
  } else {
    safety_redundancy_fault = true;
  }
  return enter;
}

static void safety_exit(void) {
  safety_busy = false;
}

// B runs first, so safety is A again once a hook returns
bool safety_rx_hook(const CANPacket_t *msg) {
  bool valid = false;
  if (safety_enter()) {
    safety_ts = microsecond_timer_get();
    current_copy = &safety_b;
    bool valid_b = rx_hook_copy(msg);
    current_copy = &safety_a;
    valid = rx_hook_copy(msg);
    (void)safety_redundancy_check(valid == valid_b);
    safety_exit();
  }
  return valid;
}

bool safety_tx_hook(const CANPacket_t *msg) {
  bool allowed = false;
  if (safety_enter()) {
    safety_ts = microsecond_timer_get();
    current_copy = &safety_b;
    bool allowed_b = tx_hook_copy(msg);
    current_copy = &safety_a;
    allowed = tx_hook_copy(msg);
    (void)safety_redundancy_check(allowed == allowed_b);
    safety_exit();
  }
  return allowed;
}

int32_t safety_fwd_hook(int32_t bus_num, int32_t addr) {
  int32_t destination_bus = -1;
  if (safety_enter()) {
    current_copy = &safety_b;
    int32_t destination_bus_b = fwd_hook_copy(bus_num, addr);
    current_copy = &safety_a;
    destination_bus = fwd_hook_copy(bus_num, addr);
    (void)safety_redundancy_check(destination_bus == destination_bus_b);
    safety_exit();
  }
  return destination_bus;
}

// 1Hz safety function called by main
void safety_tick(void) {
  if (safety_enter()) {
    safety_ts = microsecond_timer_get();
    current_copy = &safety_b;
    tick_copy();
    current_copy = &safety_a;
    tick_copy();
    (void)safety_redundancy_check(safety_states_equal());
    safety_exit();
  }
}

void safety_heartbeat(bool engaged) {
  if (safety_enter()) {
    safety_a.state.heartbeat_engaged = engaged;
    safety_b.state.heartbeat_engaged = engaged;
    safety_exit();
  }
}

void safety_alternative_experience(int32_t alt_exp) {
  if (safety_enter()) {
    safety_a.setup.alternative_experience = alt_exp;
    safety_b.setup.alternative_experience = alt_exp;
    safety_exit();
  }
}

void safety_heartbeat_check(void) {
  if (safety_enter()) {
    current_copy = &safety_b;
    heartbeat_check_copy();
    current_copy = &safety_a;
    heartbeat_check_copy();
    safety_exit();
  }
}

int32_t set_safety_hooks(uint16_t mode, uint16_t param) {
  int32_t set_status = -1;
  if (safety_enter()) {
    current_copy = &safety_b;
    (void)set_hooks_copy(mode, param);
    current_copy = &safety_a;
    set_status = set_hooks_copy(mode, param);
    safety_exit();
  }
  return set_status;
}

// convert a trimmed integer to signed 32 bit int
static int32_t to_signed(uint32_t d, int32_t bits) {
  const uint32_t sign_bit = (uint32_t)1U << ((uint32_t)bits - 1U);
  int32_t d_signed = (int32_t)d;
  if (d >= sign_bit) {
    d_signed = (int32_t)d - (2 * (int32_t)sign_bit);
  }
  return d_signed;
}

// convert a magnitude and a separate sign bit to a signed int
static int32_t sign_magnitude(uint32_t magnitude, bool negative) {
  const int32_t value = (int32_t)magnitude;
  return negative ? -value : value;
}

// convert an offset-encoded raw value to a signed int
static int32_t from_offset(uint32_t raw, int32_t offset) {
  return (int32_t)raw - offset;
}

// given a new sample, update the sample_t struct
static void update_sample(struct sample_t *sample, int32_t sample_new) {
  for (int32_t i = MAX_SAMPLE_VALS - 1; i > 0; i--) {
    sample->values[i] = sample->values[i-1];
  }
  sample->values[0] = sample_new;

  // get the minimum and maximum measured samples
  sample->min = sample->values[0];
  sample->max = sample->values[0];
  for (int32_t i = 1; i < MAX_SAMPLE_VALS; i++) {
    if (sample->values[i] < sample->min) {
      sample->min = sample->values[i];
    }
    if (sample->values[i] > sample->max) {
      sample->max = sample->values[i];
    }
  }
}

static int32_t ROUND(float val) {
  const float rounded = val + ((val > 0.0f) ? 0.5f : -0.5f);
  return (int32_t)rounded;
}

// add a vehicle speed sample in m/s
static void UPDATE_VEHICLE_SPEED(float speed) {
  update_sample(&safety.vehicle_speed, ROUND(speed * VEHICLE_SPEED_FACTOR));
}

static void UPDATE_VEHICLE_SPEED_2(float speed) {
  update_sample(&safety.vehicle_speed_2, ROUND(speed * VEHICLE_SPEED_FACTOR));
}

// the only writers of controls_allowed (see test_globals.py)
// every engagement resets the heartbeat mismatches, even if controls are already allowed from one openpilot refused
static void enter_controls(void) {
  safety.controls_allowed = true;
  safety.heartbeat_engaged_mismatches = 0U;
}

static void exit_controls(void) {
  safety.controls_allowed = false;
}

static void pcm_cruise_check(bool cruise_engaged) {
  // Enter controls on rising edge of stock ACC, exit controls if stock ACC disengages
  if (!cruise_engaged) {
    exit_controls();
  }
  if (cruise_engaged && !safety.cruise_engaged_prev) {
    enter_controls();
  }
  safety.cruise_engaged_prev = cruise_engaged;
}

static void speed_mismatch_check(const float speed_2) {
  // Disable controls if speeds from two sources are too far apart.
  // For safety modes that use speed to adjust torque or angle limits
  // compared in vehicle_speed's integer units, so the limit is exact
  const int32_t MAX_SPEED_DELTA = 2 * (int32_t)VEHICLE_SPEED_FACTOR;  // 2 m/s
  const int32_t speed_delta = ROUND(speed_2 * VEHICLE_SPEED_FACTOR) - safety.vehicle_speed.values[0];
  if (safety_max_limit_check(speed_delta, MAX_SPEED_DELTA, -MAX_SPEED_DELTA)) {
    exit_controls();
  }
}

#endif  // SAFETY_H
