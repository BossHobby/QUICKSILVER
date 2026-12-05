#include "control/wing/autotrim.h"

#include <math.h>
#include <stdint.h>

#include "control/control.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/wing/airspeed.h"
#include "control/wing/autolaunch.h"
#include "control/wing/navigation.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/time.h"
#include "util/util.h"

static constexpr uint32_t WING_AUTOTRIM_CAPTURE_MS = 2000;
static constexpr float WING_AUTOTRIM_MAX_RATE = 20.0f * DEGTORAD;

// The pilot chooses the trimmed attitude by turning the switch on in straight
// flight; turns and corrections show as rotation. Outside Manual the
// integrator holds the trim, so the sticks must also be centered.
static constexpr float AUTOTRIM_STICK_CENTER = 0.05f;

static struct {
  // The switch was seen off while armed, so turning it on asks for a capture.
  bool ready;
  bool steady;
  uint32_t last_ms;
  uint32_t capture_ms;
  uint32_t samples;
  struct {
    bool selected;
    int16_t backup;
    int16_t trim; // captured, applied once the sticks center
    float sum;
  } outputs[MOTOR_PIN_MAX];
} autotrim;

static bool wing_autotrim_surface(uint8_t index) {
  const profile_output_t *output = &profile.outputs[index];
  if (output->protocol != OUTPUT_PROTOCOL_PWM || output->target_output >= MOTOR_PIN_MAX ||
      target.outputs[output->target_output].pin == PIN_NONE ||
      !(target.outputs[output->target_output].caps & OUTPUT_CAP_PWM) || !state.output_active[index]) {
    return false;
  }
  bool surface = false;
  for (uint8_t i = 0; i < MIXER_RULE_MAX; i++) {
    const profile_mixer_rule_t *rule = &profile.mixer[i];
    if (rule->output_index != index || rule->weight == 0) {
      continue;
    }
    if (rule->source == OUTPUT_SOURCE_THROTTLE) {
      return false;
    }
    surface |= rule->source == OUTPUT_SOURCE_ROLL || rule->source == OUTPUT_SOURCE_PITCH || rule->source == OUTPUT_SOURCE_YAW;
  }
  return surface;
}

// Roll, pitch and yaw share of a surface command. Channel mixes such as flaps
// remain in the mix after trimming, so the trim must not absorb them.
static float wing_autotrim_surface_command(uint8_t index) {
  float value = 0.0f;
  for (uint8_t i = 0; i < MIXER_RULE_MAX; i++) {
    const profile_mixer_rule_t *rule = &profile.mixer[i];
    if (rule->output_index != index)
      continue;
    if (rule->source == OUTPUT_SOURCE_ROLL || rule->source == OUTPUT_SOURCE_PITCH || rule->source == OUTPUT_SOURCE_YAW)
      value += state.mixer_source[rule->source] * ((float)rule->weight / 100.0f);
  }
  return value;
}

static void wing_cancel_autotrim() {
  if (state.wing_autotrim_state == WING_AUTOTRIM_SAVE_PENDING) {
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
      if (autotrim.outputs[i].selected) {
        profile.outputs[i].trim = autotrim.outputs[i].backup;
      }
    }
  }
  state.wing_autotrim_state = WING_AUTOTRIM_IDLE;
}

static bool wing_autotrim_sticks_centered() {
  return fabsf(state.rx_filtered.roll) < AUTOTRIM_STICK_CENTER &&
         fabsf(state.rx_filtered.pitch) < AUTOTRIM_STICK_CENTER &&
         fabsf(state.rx_filtered.yaw) < AUTOTRIM_STICK_CENTER;
}

static bool wing_autotrim_steady(wing_mode_t mode) {
  // Trim is the command that holds straight flight: not during autolaunch,
  // while navigating, turning or still rotating. As in INAV, flying is the
  // pilot's call, made by cycling the switch while armed.
  if (wing_launch_in_progress() || state.wing_nav_state != WING_NAV_INACTIVE) {
    return false;
  }
  // Stabilized modes capture the integrator's correction, not stick commands.
  // In Manual the sticks themselves hold the trim.
  if (mode != WING_MODE_MANUAL && !wing_autotrim_sticks_centered()) {
    return false;
  }
  return fabsf(state.gyro.roll) < WING_AUTOTRIM_MAX_RATE &&
         fabsf(state.gyro.pitch) < WING_AUTOTRIM_MAX_RATE &&
         fabsf(state.gyro.yaw) < WING_AUTOTRIM_MAX_RATE;
}

// In Manual the held sticks are the captured trim, so applying it under them
// would double the deflection until they center.
static void wing_autotrim_apply() {
  if (flags.arm_state && !wing_autotrim_sticks_centered()) {
    return;
  }
  for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
    if (autotrim.outputs[i].selected) {
      profile.outputs[i].trim = autotrim.outputs[i].trim;
    }
  }
  // The trim now holds the correction the integrator carried.
  pid_reset_i();
  state.wing_autotrim_state = WING_AUTOTRIM_SAVE_PENDING;
}

void wing_update_autotrim(bool armed_at_start, wing_mode_t mode) {
  if (!rx_aux_on(AUX_AUTOTRIM)) {
    wing_cancel_autotrim();
    // A switch already on at arming must be cycled, so the pilot chooses
    // the moment in flight.
    autotrim.ready = flags.arm_state;
    return;
  }
  if (flags.failsafe || flags.failsafe_outputs_blocked || flags.motortest_override) {
    // A captured trim survives a link loss; an interrupted capture needs the
    // switch cycled.
    if (state.wing_autotrim_state == WING_AUTOTRIM_ACTIVE) {
      wing_cancel_autotrim();
    }
    autotrim.ready = false;
    return;
  }
  if (state.wing_autotrim_state == WING_AUTOTRIM_CENTER_STICKS) {
    wing_autotrim_apply();
  }
  if (state.wing_autotrim_state == WING_AUTOTRIM_SAVE_PENDING) {
    // Flight holds profile_mutex only for passes that start disarmed. The save
    // blocks with interrupts masked, so wait while GPS shows a gliding wing.
    const bool moving = state.gps_health.lock && state.gps_speed >= WING_FLYING_MIN_SPEED;
    if (!flags.arm_state && !armed_at_start && !moving) {
      flash_save();
      flight_reset_runtime();
      state.wing_autotrim_state = WING_AUTOTRIM_SAVED;
      // The profile write includes the learned cruise speed.
      wing_airspeed_mark_saved();
    }
    return;
  }
  if (!flags.arm_state) {
    // Disarming mid-capture ends the request; cycle the switch in flight.
    if (state.wing_autotrim_state == WING_AUTOTRIM_ACTIVE) {
      wing_cancel_autotrim();
    }
    return;
  }
  if (autotrim.ready) {
    autotrim.ready = false;
    autotrim.steady = false;
    autotrim.capture_ms = 0;
    autotrim.samples = 0;
    bool has_surface = false;
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
      autotrim.outputs[i].selected = wing_autotrim_surface(i);
      has_surface |= autotrim.outputs[i].selected;
      autotrim.outputs[i].backup = profile.outputs[i].trim;
      autotrim.outputs[i].sum = 0.0f;
    }
    state.wing_autotrim_state = has_surface ? WING_AUTOTRIM_ACTIVE : WING_AUTOTRIM_NO_SURFACE;
  }
  if (state.wing_autotrim_state != WING_AUTOTRIM_ACTIVE) {
    return;
  }

  // Capture time only accumulates across consecutive steady passes.
  const uint32_t now_ms = time_millis();
  const bool steady = wing_autotrim_steady(mode);
  if (steady && autotrim.steady) {
    autotrim.capture_ms += now_ms - autotrim.last_ms;
  }
  autotrim.steady = steady;
  autotrim.last_ms = now_ms;
  if (!steady) {
    return;
  }

  // Sample each surface's attitude command once, after inversion, trim and
  // travel limits. These are commanded positions, not servo feedback.
  for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
    if (autotrim.outputs[i].selected) {
      autotrim.outputs[i].sum += output_apply_config(&profile.outputs[i], wing_autotrim_surface_command(i));
    }
  }
  autotrim.samples++;
  if (autotrim.capture_ms >= WING_AUTOTRIM_CAPTURE_MS) {
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
      if (autotrim.outputs[i].selected) {
        autotrim.outputs[i].trim = constrain((int32_t)lrintf(1000.0f * autotrim.outputs[i].sum / autotrim.samples), -500, 500);
      }
    }
    state.wing_autotrim_state = WING_AUTOTRIM_CENTER_STICKS;
    wing_autotrim_apply();
  }
}
