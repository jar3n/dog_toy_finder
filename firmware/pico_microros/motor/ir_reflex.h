#pragma once

#include <stdbool.h>

// Events reported by ir_reflex_apply(). Logging only on transitions keeps a
// steady obstacle from flooding the log.
#define IR_REFLEX_EVENT_ENGAGED (1u << 0)
#define IR_REFLEX_EVENT_CLEARED (1u << 1)

typedef unsigned int ir_reflex_events_t;

typedef struct {
  bool active;
} ir_reflex_state_t;

/** Reset the reflex state to "path clear". */
void ir_reflex_state_init(ir_reflex_state_t *state);

/**
 * Filter one Twist command through the local IR failsafe.
 *
 * The sensor faces forward, so the only hardware-level safety rule is to veto
 * positive linear velocity while an obstacle is detected. Rotation and
 * reverse are passed through unchanged; the ROS motion layer decides when to
 * rotate in place and when reverse is allowed.
 *
 * @param state persistent reflex state across control cycles.
 * @param blocked debounced IR obstacle state.
 * @param in_linear_m_s commanded forward speed; negative means reverse.
 * @param in_angular_rad_s commanded turn rate.
 * @param out_linear_m_s filtered forward speed.
 * @param out_angular_rad_s filtered turn rate.
 * @return flags describing state changes worth logging.
 */
ir_reflex_events_t ir_reflex_apply(ir_reflex_state_t *state,
                                   bool blocked,
                                   float in_linear_m_s,
                                   float in_angular_rad_s,
                                   float *out_linear_m_s,
                                   float *out_angular_rad_s);
