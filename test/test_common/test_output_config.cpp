#include <string.h>
#include <unity.h>

#include "control/control.h"
#include "control/output.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/target.h"

void test_output_masks_hold_only_usable_outputs_and_rules() {
  const profile_t saved_profile = profile;
  const target_t saved_target = target;
  memset(profile.outputs, 0, sizeof(profile.outputs));
  memset(profile.mixer, 0, sizeof(profile.mixer));
  memset(target.outputs, 0, sizeof(target.outputs));
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    target.outputs[i].pin = PIN_NONE;
  }
  target.outputs[6] = {.pin = PIN_A6, .caps = OUTPUT_CAP_DSHOT};
  target.outputs[12] = {.pin = PIN_A12, .caps = OUTPUT_CAP_PWM};
  target.outputs[13] = {.pin = PIN_A13, .caps = OUTPUT_CAP_PWM};

  profile.outputs[1] = {.target_output = 6, .protocol = OUTPUT_PROTOCOL_DSHOT, .min = 0, .max = 1000};
  profile.outputs[2] = {.target_output = MOTOR_PIN_MAX, .protocol = OUTPUT_PROTOCOL_BRUSHED};
  profile.outputs[3] = {.target_output = 5, .protocol = OUTPUT_PROTOCOL_DSHOT};  // no pin
  profile.outputs[4] = {.target_output = 12, .protocol = OUTPUT_PROTOCOL_DSHOT}; // PWM only
  profile.outputs[5] = {.target_output = 12, .protocol = OUTPUT_PROTOCOL_PWM, .invert = 1, .min = -500, .max = 400};
  profile.outputs[MOTOR_PIN_MAX - 1] = {.target_output = 13, .protocol = OUTPUT_PROTOCOL_PWM, .min = -1000, .max = 1000};

  profile.mixer[2] = {.output_index = 5, .source = OUTPUT_SOURCE_ROLL, .weight = -50};
  profile.mixer[3] = {.output_index = 5, .source = OUTPUT_SOURCE_THROTTLE, .weight = 0};
  profile.mixer[4] = {.output_index = 4, .source = OUTPUT_SOURCE_ROLL, .weight = 100};
  profile.mixer[5] = {.output_index = MOTOR_PIN_MAX, .source = OUTPUT_SOURCE_ROLL, .weight = 100};
  profile.mixer[6] = {.output_index = 5, .source = OUTPUT_SOURCE_RX_CHANNEL, .source_index = RX_CHANNEL_MAX, .weight = 100};
  profile.mixer[MIXER_RULE_MAX - 1] = {.output_index = MOTOR_PIN_MAX - 1, .source = OUTPUT_SOURCE_THROTTLE, .weight = 100};
  output_masks_update();

  TEST_ASSERT_EQUAL_HEX16((1U << 1) | (1U << 5) | (1U << (MOTOR_PIN_MAX - 1)), output_masks.outputs);
  TEST_ASSERT_EQUAL_HEX16((1U << 1) | (1U << (MOTOR_PIN_MAX - 1)), output_masks.motors);
  TEST_ASSERT_EQUAL_HEX16(0, output_masks.mixed_motors); // output 1 has no rule
  TEST_ASSERT_EQUAL_HEX16(1U << 6, output_masks.protocol_slots[OUTPUT_PROTOCOL_DSHOT]);
  TEST_ASSERT_EQUAL_HEX16(0, output_masks.protocol_slots[OUTPUT_PROTOCOL_BRUSHED]);
  TEST_ASSERT_EQUAL_HEX16((1U << 12) | (1U << 13), output_masks.protocol_slots[OUTPUT_PROTOCOL_PWM]);
  TEST_ASSERT_TRUE(output_masks.rules == ((1ULL << 2) | (1ULL << (MIXER_RULE_MAX - 1))));

  // The mixer reaches the last rule and output behind the gaps.
  state.mixer_source[OUTPUT_SOURCE_ROLL] = 0.4f;
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = 0.7f;
  output_apply_mixer_rules();
  TEST_ASSERT_EQUAL_FLOAT(-0.2f, state.output[5]);
  TEST_ASSERT_EQUAL_FLOAT(0.7f, state.output[MOTOR_PIN_MAX - 1]);
  TEST_ASSERT_FALSE(state.output_active[4]);

  profile.mixer[0] = {.output_index = 1, .source = OUTPUT_SOURCE_YAW, .weight = 100};
  output_masks_update();
  TEST_ASSERT_EQUAL_HEX16(1U << 1, output_masks.mixed_motors);

  profile = saved_profile;
  target = saved_target;
  output_masks_update();
}

void test_target_decode_keeps_dshot_on_the_first_outputs() {
  target_t source = {};
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    source.outputs[i] = {.pin = (gpio_pins_t)(PIN_A0 + i), .caps = OUTPUT_CAP_PWM | OUTPUT_CAP_DSHOT};
  }

  uint8_t buffer[TARGET_STORAGE_SIZE];
  cbor_value_t codec;
  cbor_encoder_init(&codec, buffer, sizeof(buffer));
  TEST_ASSERT_TRUE(cbor_encode_target_t(&codec, &source) >= CBOR_OK);

  target_t decoded = {};
  cbor_decoder_init(&codec, buffer, cbor_encoder_len(&codec));
  TEST_ASSERT_TRUE(cbor_decode_target_t(&codec, &decoded) >= CBOR_OK);
  TEST_ASSERT_EQUAL(OUTPUT_CAP_PWM | OUTPUT_CAP_DSHOT, decoded.outputs[DSHOT_OUTPUT_MAX - 1].caps);
  TEST_ASSERT_EQUAL(OUTPUT_CAP_PWM, decoded.outputs[DSHOT_OUTPUT_MAX].caps);
  TEST_ASSERT_EQUAL(OUTPUT_CAP_PWM, decoded.outputs[MOTOR_PIN_MAX - 1].caps);
}
