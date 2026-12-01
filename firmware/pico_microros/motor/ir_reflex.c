#include "motor/ir_reflex.h"

#include <stddef.h>

#include "config/cmd_vel_config.h"

void ir_reflex_state_init(ir_reflex_state_t *state) {
  if (state != NULL) {
    state->active = false;
  }
}

ir_reflex_events_t ir_reflex_apply(ir_reflex_state_t *state,
                                   bool blocked,
                                   float in_linear_m_s,
                                   float in_angular_rad_s,
                                   float *out_linear_m_s,
                                   float *out_angular_rad_s) {
  if (state == NULL || out_linear_m_s == NULL || out_angular_rad_s == NULL) {
    return 0u;
  }

#if !CMD_VEL_IR_REFLEX
  state->active = false;
  *out_linear_m_s = in_linear_m_s;
  *out_angular_rad_s = in_angular_rad_s;
  return 0u;
#endif

  ir_reflex_events_t events = 0u;
  if (blocked && !state->active) {
    state->active = true;
    events = IR_REFLEX_EVENT_ENGAGED;
  } else if (!blocked && state->active) {
    state->active = false;
    events = IR_REFLEX_EVENT_CLEARED;
  }

  // The sensor faces forward: veto forward motion only. Angular commands and
  // reverse are unchanged so ROS stays in charge of recovery and reverse
  // policy. No motor command is originated here.
  *out_linear_m_s = blocked && in_linear_m_s > 0.0f ? 0.0f : in_linear_m_s;
  *out_angular_rad_s = in_angular_rad_s;
  return events;
}
