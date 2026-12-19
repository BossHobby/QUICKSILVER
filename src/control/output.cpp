#include "control/output.h"

#include <math.h>

#include "control/control.h"
#include "core/project.h"
#include "driver/motor.h"
#include "driver/servo.h"
#include "util/util.h"

output_masks_t output_masks;
static_assert(MOTOR_PIN_MAX <= 16 && MIXER_RULE_MAX <= 64);

static bool output_usable(const profile_output_t *output) {
  if (output->target_output >= MOTOR_PIN_MAX) {
    return false;
  }
  const target_output_t *slot = &target.outputs[output->target_output];
  if (slot->pin == PIN_NONE) {
    return false;
  }
  switch (output->protocol) {
  case OUTPUT_PROTOCOL_DSHOT:
    return (slot->caps & OUTPUT_CAP_DSHOT) != 0;
  case OUTPUT_PROTOCOL_BRUSHED:
    return (slot->caps & OUTPUT_CAP_BRUSHED) != 0;
  case OUTPUT_PROTOCOL_PWM:
    return (slot->caps & OUTPUT_CAP_PWM) != 0;
  default:
    return false;
  }
}

COLD_CODE void output_masks_update() {
  output_masks = {};

  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    const profile_output_t *output = &profile.outputs[i];
    if (!output_usable(output)) {
      continue;
    }
    output_masks.outputs |= 1U << i;
    output_masks.protocol_slots[output->protocol] |= 1U << output->target_output;
    if (output->protocol != OUTPUT_PROTOCOL_PWM) {
      output_masks.motors |= 1U << i;
    }
  }

  for (uint32_t i = 0; i < MIXER_RULE_MAX; i++) {
    const profile_mixer_rule_t *rule = &profile.mixer[i];
    if (rule->source == OUTPUT_SOURCE_NONE || rule->source >= OUTPUT_SOURCE_MAX || rule->weight == 0 ||
        rule->output_index >= MOTOR_PIN_MAX || !(output_masks.outputs & (1U << rule->output_index)) ||
        (rule->source == OUTPUT_SOURCE_RX_CHANNEL && rule->source_index >= RX_CHANNEL_MAX)) {
      continue;
    }
    output_masks.rules |= 1ULL << i;
    if (profile.outputs[rule->output_index].protocol != OUTPUT_PROTOCOL_PWM) {
      output_masks.mixed_motors |= 1U << rule->output_index;
    }
    if (rule->source == OUTPUT_SOURCE_THROTTLE) {
      output_masks.motors |= 1U << rule->output_index;
    }
  }
}

float output_apply_config(const profile_output_t *output, float value) {
  if (output->invert) {
    value = -value;
  }
  value += (float)output->trim / 1000.0f;
  const float min = (float)output->min / 1000.0f;
  const float max = (float)output->max / 1000.0f;
  return constrain(value, min, max);
}

float output_pwm_stop_value(uint8_t index) {
  if (!(output_masks.motors & (1U << index))) {
    return 0.0f;
  }
#ifdef VEHICLE_ROVER
  if (profile.rover.reversible) {
    return 0.0f;
  }
#endif
  return -1.0f;
}

// PWM stop position as written to the servo driver.
static float output_pwm_stop_position(uint8_t index, const profile_output_t *output) {
  const float value = output_pwm_stop_value(index);
  // Surfaces stop at their trimmed center within the configured travel.
  return (output_masks.motors & (1U << index)) ? value : output_apply_config(output, value);
}

void output_apply_mixer_rules(void) {
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    state.output[i] = 0.0f;
    state.output_active[i] = false;
  }

  for (const uint32_t i : set_bits(output_masks.rules)) {
    const profile_mixer_rule_t *rule = &profile.mixer[i];
    float value = state.mixer_source[rule->source];
    if (rule->source == OUTPUT_SOURCE_RX_CHANNEL) {
      value = (float)state.rx_channels[rule->source_index] / (float)AUX_VALUE_MAX;
      value = value * 2.0f - 1.0f;
    }

    state.output[rule->output_index] += value * ((float)rule->weight / 100.0f);
    state.output_active[rule->output_index] = true;
  }
}

void output_activate_count(uint8_t count) {
  if (count > MOTOR_PIN_MAX) {
    count = MOTOR_PIN_MAX;
  }

  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    state.output_active[i] = i < count;
  }
}

static float output_scale_pwm_motor(float *value, float motor_limit) {
#ifdef VEHICLE_ROVER
  if (profile.rover.reversible) {
    *value = constrain(*value, -1.0f, 1.0f) * motor_limit;
    return fabsf(*value);
  }

  *value = constrain(*value, -1.0f, (motor_limit * 2.0f) - 1.0f);
  return (*value + 1.0f) * 0.5f;
#elif defined(VEHICLE_WING)
  *value = constrain(*value, 0.0f, 1.0f) * motor_limit;
  return *value;
#else
  *value = constrain(*value, -1.0f, 1.0f) * motor_limit;
  return fabsf(*value);
#endif
}

HOT_CODE void output_scale_motors(void) {
  state.thrsum = 0.0f;
  uint8_t motor_count = 0;

  float motor_min_value = 0.0f;
  if (!flags.on_ground && flags.arm_state && !flags.motortest_override) {
    // 0.0001 for legacy purposes, force motor drivers downstream to round up
    motor_min_value = 0.0001f + (float)profile.motor.digital_idle * 0.01f;
  }

  const float motor_limit = profile.motor.motor_limit * 0.01f;
  for (const uint32_t i : set_bits(output_masks.motors)) {
    if (!state.output_active[i]) {
      continue;
    }

    if (profile.outputs[i].protocol == OUTPUT_PROTOCOL_PWM) {
      state.thrsum += output_scale_pwm_motor(&state.output[i], motor_limit);
#ifdef VEHICLE_WING
    } else if (state.output[i] <= 0.0f) {
      state.output[i] = MOTOR_OFF;
#endif
    } else if (!flags.motortest_override) {
      state.output[i] = constrain(state.output[i], 0.0f, 1.0f);
      state.output[i] = mapf(state.output[i], 0.0f, 1.0f, motor_min_value, motor_limit);
      state.thrsum += state.output[i];
    } else if (state.output[i] <= 0.0f) {
      // Zero throttle in motor test must send stop rather than min throttle.
      state.output[i] = MOTOR_OFF;
    } else {
      state.thrsum += state.output[i];
    }

    motor_count++;
  }

  if (motor_count > 0) {
    state.thrsum = state.thrsum / motor_count;
  }
}

HOT_CODE void output_write_values() {
  // Decided once for all outputs: motors need arming, surfaces only no failsafe.
  const bool surfaces_allowed = flags.motortest_override || !control_failsafe_active();
  const bool motors_allowed = surfaces_allowed && (flags.arm_state || flags.motortest_override);

  for (const uint32_t i : set_bits(output_masks.outputs)) {
    const profile_output_t *output = &profile.outputs[i];
    const bool pwm = output->protocol == OUTPUT_PROTOCOL_PWM;
    const bool motor = (output_masks.motors & (1U << i)) != 0;
    const bool running = state.output_active[i] && (motor ? motors_allowed : surfaces_allowed) && state.output[i] != MOTOR_OFF;

    // MOTOR_OFF is no pulse width: a stopped PWM output gets its stop value.
    float value = running ? state.output[i] : (pwm ? output_pwm_stop_value(i) : MOTOR_OFF);
    if (running || !motor) {
      value = output_apply_config(output, value);
    }
#ifdef VEHICLE_WING
    if (running && pwm && motor) {
      value = constrain(value, 0.0f, 1.0f) * 2.0f - 1.0f;
    }
#endif

    if (pwm) {
      servo_set(output->target_output, value);
    } else {
      motor_set(output->target_output, value);
    }
  }
}

void output_write_all() {
  motor_update();
  servo_update();
}

void output_stop_all() {
  motor_set_all(MOTOR_OFF);
  motor_update();
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    servo_set(i, 0.0f);
  }
  for (const uint32_t i : set_bits(output_masks.outputs)) {
    if (profile.outputs[i].protocol == OUTPUT_PROTOCOL_PWM) {
      servo_set(profile.outputs[i].target_output, output_pwm_stop_position(i, &profile.outputs[i]));
    }
  }
  servo_update();
}
