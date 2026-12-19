#include "control/multi/turtle_mode.h"

#include <math.h>

#include "control/control.h"
#include "control/output.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/motor.h"
#include "driver/time.h"

#define TURTLE_TIMEOUT 1000 // 1 second timeout for auto turtle

typedef enum {
  TURTLE_STAGE_IDLE,
  TURTLE_STAGE_START,
  TURTLE_STAGE_ROTATING,
  TURTLE_STAGE_EXIT,
} turtle_mode_stage_t;

static turtle_mode_stage_t turtle_state = TURTLE_STAGE_IDLE;
static uint32_t turtle_time = 0;
static uint8_t turtle_axis = 0;
static uint8_t turtle_dir = 0;
static uint8_t last_armed_state_turtle = 0;

COLD_CODE void turtle_mode_start() {
  if (output_masks.protocol_slots[OUTPUT_PROTOCOL_DSHOT] == 0) {
    return;
  }

  // Only while disarmed: the sequence starts on the arming edge, and a
  // sequence that ended while armed must stay not ready so arming latches the
  // arm switch instead of handing an inverted quad to the mixer.
  if (!flags.arm_state && flags.on_ground && turtle_state == TURTLE_STAGE_IDLE) {
    if (state.GEstG.yaw < 0) {
      // only enable turtle if we are onground
      flags.turtle_ready = 1;
    } else {
      flags.turtle_ready = 0;
    }
  }
}

void turtle_mode_cancel() {
  if (output_masks.protocol_slots[OUTPUT_PROTOCOL_DSHOT] == 0) {
    return;
  }

  flags.turtle_ready = 0;
}

// Runs the active turtle sequence; idle passes never get here.
COLD_CODE static void turtle_mode_step() {
  flags.turtle = 1;

  if (
      !flags.turtle_ready ||        // turtle was canceled
      state.GEstG.yaw > 0.5f ||     // quad was flipped
      !flags.arm_state ||           // quad was disarmed
      flags.failsafe ||             // link lost or failsafe engaged
      flags.failsafe_signal_lost
  ) {
    turtle_state = TURTLE_STAGE_EXIT;
  }

  switch (turtle_state) {
  case TURTLE_STAGE_START:
    flags.controls_override = 1;
    flags.motortest_override = 1;
    state.rx_override = {};

    if (!motor_direction_change_done()) {
      // wait for the motor to successfully change
      break;
    }

    if (fabsf(state.rx.roll) > 0.5f || fabsf(state.rx.pitch) > 0.5f) {
      if (fabsf(state.rx.roll) < fabsf(state.rx.pitch)) {
        turtle_axis = 1;

        if (state.rx.pitch > 0) {
          turtle_dir = 1;
        } else {
          turtle_dir = 0;
        }
      } else {
        turtle_axis = 0;

        if (state.rx.roll > 0) {
          turtle_dir = 1;
        } else {
          turtle_dir = 0;
        }
      }

      turtle_state = TURTLE_STAGE_ROTATING;
      turtle_time = time_millis();
    }
    break;

  case TURTLE_STAGE_ROTATING:
    state.rx_override.throttle = profile.motor.turtle_throttle_percent / 100.0f;
    if (turtle_dir) {
      state.rx_override.axis[turtle_axis] = 1.0f;
    } else {
      state.rx_override.axis[turtle_axis] = -1.0f;
    }

    if (time_millis() - turtle_time > TURTLE_TIMEOUT) {
      turtle_state = TURTLE_STAGE_START;
    }
    break;

  case TURTLE_STAGE_EXIT:
    motor_set_direction(MOTOR_FORWARD);
    state.rx_override = {};
    flags.controls_override = 0;
    flags.motortest_override = 0;
    turtle_state = TURTLE_STAGE_IDLE;
    flags.turtle_ready = 0;
    break;
  default:
    break;
  }
}

void turtle_mode_update() {
  if (output_masks.protocol_slots[OUTPUT_PROTOCOL_DSHOT] == 0) {
    return;
  }

  const uint8_t prev_armed = last_armed_state_turtle;
  last_armed_state_turtle = flags.arm_state;

  if (turtle_state != TURTLE_STAGE_IDLE) {
    turtle_mode_step();
    return;
  }
  flags.turtle = 0;

  // quad was just armed and upside down, begin the turtle sequence
  if (flags.arm_state != prev_armed && flags.turtle_ready && flags.arm_state && (state.GEstG.yaw < 0)) {
    motor_set_direction(MOTOR_REVERSE);
    turtle_state = TURTLE_STAGE_START;
    turtle_mode_step();
  }
}
