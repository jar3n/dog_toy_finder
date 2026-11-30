// Host-runnable tests for the Pico IR reflex. No SDK or micro-ROS headers are
// needed: ir_reflex.c is deliberately hardware independent.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "config/cmd_vel_config.h"
#include "motor/ir_reflex.h"

typedef struct {
  float linear;
  float angular;
  ir_reflex_events_t events;
} reflex_result_t;

static void fail(const char *message) {
  fprintf(stderr, "FAIL: %s\n", message);
  exit(1);
}

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      fail(#condition); \
    } \
  } while (0)

static reflex_result_t tick(ir_reflex_state_t *state,
                            bool blocked,
                            float linear,
                            float angular) {
  reflex_result_t result;
  result.linear = 99.0f;
  result.angular = 99.0f;
  result.events = ir_reflex_apply(state, blocked, linear, angular,
                                  &result.linear, &result.angular);
  return result;
}

/** With a clear path every command passes through unchanged. */
static void test_clear_path_passes_all_commands(void) {
  ir_reflex_state_t state;
  ir_reflex_state_init(&state);

  reflex_result_t r = tick(&state, false, 0.3f, 0.8f);
  CHECK(r.linear == 0.3f);
  CHECK(r.angular == 0.8f);
  CHECK(r.events == 0u);
}

/** A forward-facing IR sensor vetoes only forward motion. */
static void test_blocked_path_vetoes_forward_only(void) {
  ir_reflex_state_t state;
  ir_reflex_state_init(&state);

  reflex_result_t r = tick(&state, true, 0.4f, 0.0f);
  CHECK(r.linear == 0.0f);
  CHECK(r.angular == 0.0f);
  CHECK((r.events & IR_REFLEX_EVENT_ENGAGED) != 0u);

  // Turn-in-place is passed through, even with a forward component mixed in.
  r = tick(&state, true, 0.4f, -1.0f);
  CHECK(r.linear == 0.0f);
  CHECK(r.angular == -1.0f);
  CHECK(r.events == 0u);

  // Reverse is a ROS policy decision and must pass through unchanged.
  r = tick(&state, true, -0.25f, 0.0f);
  CHECK(r.linear == -0.25f);
  CHECK(r.angular == 0.0f);
  CHECK(r.events == 0u);

  // A pure turn still passes unchanged.
  r = tick(&state, true, 0.0f, 0.75f);
  CHECK(r.linear == 0.0f);
  CHECK(r.angular == 0.75f);
}

/** Reflex engage/clear events are reported only on transitions. */
static void test_events_only_on_transitions(void) {
  ir_reflex_state_t state;
  ir_reflex_state_init(&state);

  reflex_result_t r = tick(&state, true, 0.2f, 0.0f);
  CHECK((r.events & IR_REFLEX_EVENT_ENGAGED) != 0u);

  r = tick(&state, true, 0.2f, 0.0f);
  CHECK(r.events == 0u);

  r = tick(&state, false, 0.2f, 0.0f);
  CHECK((r.events & IR_REFLEX_EVENT_CLEARED) != 0u);
  CHECK(r.linear == 0.2f);

  r = tick(&state, false, 0.2f, 0.0f);
  CHECK(r.events == 0u);
}

int main(void) {
  test_clear_path_passes_all_commands();
  test_blocked_path_vetoes_forward_only();
  test_events_only_on_transitions();
  printf("ir_reflex: all host tests passed\n");
  return 0;
}
