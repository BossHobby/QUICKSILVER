#pragma once

#include <stdbool.h>

#include "core/profile.h"
#include "util/bits.h"

// Which entries of profile.outputs and profile.mixer take effect on this
// target, one bit per entry, so nothing else validates or searches them. The
// settings themselves are always read from the profile.
typedef struct {
  uint64_t rules;                                   // weighted mixer rules that feed one of the outputs below
  uint16_t outputs;                                 // the target slot has a pin that can drive the protocol
  uint16_t motors;                                  // of those: DShot, brushed, or PWM fed by a throttle rule
  uint16_t mixed_motors;                            // DShot and brushed outputs with a rule
  uint16_t protocol_slots[OUTPUT_PROTOCOL_PWM + 1]; // target slots in use
} output_masks_t;

extern output_masks_t output_masks;

// Call after changing profile.outputs or profile.mixer.
void output_masks_update();

void output_apply_mixer_rules(void);
void output_activate_count(uint8_t count);
void output_scale_motors(void);
void output_write_values();
void output_write_all();
void output_stop_all();

// Apply inversion, trim and travel limits to a normalized mixer output.
float output_apply_config(const profile_output_t *output, float value);

// PWM stop command in normalized servo units; throttle outputs respect reversibility.
float output_pwm_stop_value(uint8_t index);
