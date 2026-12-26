#include "opendbc/safety/safety.h"
// panda's firmware includes ignition.h after safety.h
#include "opendbc/safety/ignition.h"

// this file is checked by misrable and cppcheck, see test_misra.sh

uint32_t microsecond_timer_get(void) {
  return 0U;
}

// Stands in for the firmware and libsafety, the callers of the safety API
// declared in declarations.h. Referencing the entry points here keeps
// misra-c2025-8.7 from asking for them to have internal linkage.
int main(void) {
  SAFETY_UNUSED(safety.heartbeat_engaged);

  SAFETY_UNUSED(&safety_rx_hook);
  SAFETY_UNUSED(&safety_tx_hook);
  SAFETY_UNUSED(&safety_fwd_hook);
  SAFETY_UNUSED(&safety_tick);
  SAFETY_UNUSED(&safety_heartbeat);
  SAFETY_UNUSED(&safety_heartbeat_check);
  SAFETY_UNUSED(&safety_alternative_experience);
  SAFETY_UNUSED(&set_safety_hooks);
  SAFETY_UNUSED(&ignition_can_hook);
  SAFETY_UNUSED(&ignition_can_reset);
  return 0;
}
