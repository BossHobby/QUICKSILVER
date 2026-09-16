#include <string.h>
#include <unity.h>

#include "core/profile.h"
#include "util/cbor_helper.h"

extern const profile_t default_profile;

void test_cbor_profile_servo_rate_roundtrip(void) {
  profile_t source = default_profile;
  source.servo.pwm_rate_hz = 333;
#ifdef VEHICLE_WING
  source.wing.turn_coordination = 0;
  source.wing.sport_hold = 0;
#endif
  source.navigation.loiter_radius = 80.0f;
  source.navigation.cruise_speed = 18.0f;
  source.navigation.loiter_direction = NAV_LOITER_LEFT;
  source.pid.pid_rates[0].kff = (vec3_t){{44, 30, 10}};
  source.pid.pid_rates[1].kff = (vec3_t){{20, 15, 0}};
  uint8_t buffer[4096] = {}; // QUIC profile response capacity.
  cbor_value_t codec;
  cbor_encoder_init(&codec, buffer, sizeof(buffer));
  TEST_ASSERT_TRUE(cbor_encode_profile_t(&codec, &source) >= CBOR_OK);
  const auto size = cbor_encoder_len(&codec);
  profile_t decoded = {};
  cbor_decoder_init(&codec, buffer, size);
  TEST_ASSERT_TRUE(cbor_decode_profile_t(&codec, &decoded) >= CBOR_OK);
  TEST_ASSERT_EQUAL_UINT16(333, decoded.servo.pwm_rate_hz);
#ifdef VEHICLE_WING
  TEST_ASSERT_EQUAL_UINT8(0, decoded.wing.turn_coordination);
  TEST_ASSERT_EQUAL_UINT8(0, decoded.wing.sport_hold);
#endif
  TEST_ASSERT_EQUAL_FLOAT(80.0f, decoded.navigation.loiter_radius);
  TEST_ASSERT_EQUAL_FLOAT(18.0f, decoded.navigation.cruise_speed);
  TEST_ASSERT_EQUAL_UINT8(NAV_LOITER_LEFT, decoded.navigation.loiter_direction);
  TEST_ASSERT_EQUAL(source.outputs[0].protocol, decoded.outputs[0].protocol);
#ifndef VEHICLE_ROVER
  for (unsigned i = 0; i < PID_PROFILE_MAX; i++) {
    TEST_ASSERT_EQUAL_MEMORY(&source.pid.pid_rates[i].kff, &decoded.pid.pid_rates[i].kff, sizeof(vec3_t));
  }
#endif
}

// Positions dec at the value of key in the map at dec.
static bool cbor_find_key(cbor_value_t *dec, const char *key) {
  cbor_container_t map;
  if (cbor_decode_map(dec, &map) < CBOR_OK)
    return false;
  for (uint32_t i = 0; i < cbor_decode_map_size(dec, &map); i++) {
    const uint8_t *name;
    uint32_t name_len;
    if (cbor_decode_tstr(dec, &name, &name_len) < CBOR_OK)
      return false;
    if (name_len == strlen(key) && memcmp(name, key, name_len) == 0)
      return true;
    if (cbor_decode_skip(dec) < CBOR_OK)
      return false;
  }
  return false;
}

void test_cbor_profile_metadata_reports_firmware(void) {
  profile_t source = default_profile;
  source.meta.datetime = 1792670400;
  static uint8_t buffer[4096]; // QUIC profile response capacity.
  cbor_value_t codec;
  cbor_encoder_init(&codec, buffer, sizeof(buffer));
  TEST_ASSERT_TRUE(cbor_encode_profile_t(&codec, &source) >= CBOR_OK);
  const auto size = cbor_encoder_len(&codec);

  cbor_decoder_init(&codec, buffer, size);
  TEST_ASSERT_TRUE(cbor_find_key(&codec, "meta"));
  TEST_ASSERT_TRUE(cbor_find_key(&codec, "firmware"));
  const uint8_t *firmware;
  uint32_t firmware_len;
  TEST_ASSERT_TRUE(cbor_decode_tstr(&codec, &firmware, &firmware_len) >= CBOR_OK);
  TEST_ASSERT_EQUAL_UINT32(strlen(target_info.git_version), firmware_len);
  TEST_ASSERT_EQUAL_MEMORY(target_info.git_version, firmware, firmware_len);

  // Decoding skips the build; the stored metadata is unchanged.
  profile_t decoded = {};
  cbor_decoder_init(&codec, buffer, size);
  TEST_ASSERT_TRUE(cbor_decode_profile_t(&codec, &decoded) >= CBOR_OK);
  TEST_ASSERT_EQUAL_MEMORY(&source.meta, &decoded.meta, sizeof(source.meta));
}

// Both ordinary members and enum storage must match the selected wire codec.
template <typename T, typename Wire>
concept cbor_codec_matches = requires(cbor_value_t *codec, T *value,
                                      cbor_result_t (*encode)(cbor_value_t *, const Wire *),
                                      cbor_result_t (*decode)(cbor_value_t *, Wire *)) {
  cbor_encode_member(codec, value, encode);
  cbor_decode_member(codec, value, decode);
};

static_assert(cbor_codec_matches<uint8_t, uint8_t>);
static_assert(cbor_codec_matches<dshot_time_t, uint16_t>);
static_assert(cbor_codec_matches<rx_channel_t, uint8_t>);
static_assert(!cbor_codec_matches<uint16_t, uint8_t>);
static_assert(!cbor_codec_matches<float, uint32_t>);
static_assert(!cbor_codec_matches<int8_t, uint8_t>);
static_assert(!cbor_codec_matches<dshot_time_t, uint8_t>);
static_assert(!cbor_codec_matches<rx_channel_t, uint16_t>);

struct cbor_test_settings_t {
  dshot_time_t rate;
  rx_channel_t channels[2];
  uint8_t guard;
};

CBOR_START_STRUCT_ENCODER(cbor_test_settings_t)
CBOR_ENCODE_MEMBER(rate, uint16_t)
CBOR_ENCODE_ARRAY_MEMBER(channels, 2, uint8_t)
CBOR_ENCODE_MEMBER(guard, uint8_t)
CBOR_END_STRUCT_ENCODER()

CBOR_START_STRUCT_DECODER(cbor_test_settings_t)
CBOR_DECODE_MEMBER(rate, uint16_t)
CBOR_DECODE_ARRAY_MEMBER(channels, 2, uint8_t)
CBOR_DECODE_MEMBER(guard, uint8_t)
CBOR_END_STRUCT_DECODER()

void test_cbor_enum_wire_format(void) {
  const cbor_test_settings_t settings = {DSHOT_TIME_600, {RX_CHANNEL_1, RX_CHANNEL_2}, 0xa5};
  uint8_t buffer[64] = {};
  cbor_value_t codec;
  cbor_encoder_init(&codec, buffer, sizeof(buffer));
  TEST_ASSERT_TRUE(cbor_encode_cbor_test_settings_t(&codec, &settings) >= CBOR_OK);

  const uint8_t expected[] = {
      0xbf,
      0x64,
      'r',
      'a',
      't',
      'e',
      0x19,
      0x02,
      0x58,
      0x68,
      'c',
      'h',
      'a',
      'n',
      'n',
      'e',
      'l',
      's',
      0x82,
      0x00,
      0x01,
      0x65,
      'g',
      'u',
      'a',
      'r',
      'd',
      0x18,
      0xa5,
      0xff,
  };
  TEST_ASSERT_EQUAL_UINT32(sizeof(expected), cbor_encoder_len(&codec));
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, buffer, sizeof(expected));

  cbor_test_settings_t decoded = {};
  cbor_decoder_init(&codec, buffer, sizeof(expected));
  TEST_ASSERT_TRUE(cbor_decode_cbor_test_settings_t(&codec, &decoded) >= CBOR_OK);
  TEST_ASSERT_EQUAL(DSHOT_TIME_600, decoded.rate);
  TEST_ASSERT_EQUAL(RX_CHANNEL_1, decoded.channels[0]);
  TEST_ASSERT_EQUAL(RX_CHANNEL_2, decoded.channels[1]);
  TEST_ASSERT_EQUAL_HEX8(0xa5, decoded.guard);
}

void test_cbor_failed_enum_decode_preserves_value(void) {
  // The integer decoder clears its destination before detecting a truncated value.
  uint8_t truncated[] = {0x19, 0x02};
  dshot_time_t rate = DSHOT_TIME_600;
  cbor_value_t codec;
  cbor_decoder_init(&codec, truncated, sizeof(truncated));
  TEST_ASSERT_EQUAL(CBOR_ERR_EOF, cbor_decode_member(&codec, &rate, cbor_decode_uint16_t));
  TEST_ASSERT_EQUAL(DSHOT_TIME_600, rate);

  uint8_t overflow[] = {0x19, 0x01, 0x00};
  rx_channel_t channel = RX_CHANNEL_2;
  cbor_decoder_init(&codec, overflow, sizeof(overflow));
  TEST_ASSERT_EQUAL(CBOR_ERR_OVERFLOW, cbor_decode_member(&codec, &channel, cbor_decode_uint8_t));
  TEST_ASSERT_EQUAL(RX_CHANNEL_2, channel);
}

struct cbor_tstr_array_test_t {
  char labels[2][4];
  uint8_t marker;
};

CBOR_START_STRUCT_DECODER(cbor_tstr_array_test_t)
CBOR_DECODE_TSTR_ARRAY_MEMBER(labels, 2, 4)
CBOR_DECODE_MEMBER(marker, uint8_t)
CBOR_END_STRUCT_DECODER()

void test_cbor_gpio_and_array_bounds(void) {
  uint8_t buf[128] = {};
  cbor_value_t codec;

  const char *invalid_pins[] = {"P00", "PZ0", "PA99", "PAX", "A10"};
  for (const char *s : invalid_pins) {
    cbor_encoder_init(&codec, buf, sizeof(buf));
    TEST_ASSERT_TRUE(cbor_encode_str(&codec, s) >= CBOR_OK);
    const uint32_t len = cbor_encoder_len(&codec);
    gpio_pins_t pin = PIN_A1;
    cbor_decoder_init(&codec, buf, len);
    TEST_ASSERT_EQUAL(CBOR_ERR_INVALID_TYPE, cbor_decode_gpio_pins_t(&codec, &pin));
    TEST_ASSERT_EQUAL(PIN_A1, pin);
  }

  cbor_encoder_init(&codec, buf, sizeof(buf));
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "PA9") >= CBOR_OK);
  gpio_pins_t valid_pin = PIN_NONE;
  cbor_decoder_init(&codec, buf, cbor_encoder_len(&codec));
  TEST_ASSERT_TRUE(cbor_decode_gpio_pins_t(&codec, &valid_pin) >= CBOR_OK);
  TEST_ASSERT_EQUAL(PIN_A9, valid_pin);

  // Oversized TSTR_ARRAY_MEMBER skips excess elements and still decodes following fields.
  cbor_encoder_init(&codec, buf, sizeof(buf));
  TEST_ASSERT_TRUE(cbor_encode_map_indefinite(&codec) >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "labels") >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_array(&codec, 4) >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "ONE") >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "TWO") >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "SKIP1") >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "SKIP2") >= CBOR_OK);
  const uint8_t marker_in = 0x42;
  TEST_ASSERT_TRUE(cbor_encode_str(&codec, "marker") >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_uint8_t(&codec, &marker_in) >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_end_indefinite(&codec) >= CBOR_OK);

  cbor_tstr_array_test_t parsed = {};
  cbor_decoder_init(&codec, buf, cbor_encoder_len(&codec));
  TEST_ASSERT_TRUE(cbor_decode_cbor_tstr_array_test_t(&codec, &parsed) >= CBOR_OK);
  TEST_ASSERT_EQUAL_MEMORY("ONE", parsed.labels[0], 3);
  TEST_ASSERT_EQUAL_MEMORY("TWO", parsed.labels[1], 3);
  TEST_ASSERT_EQUAL_HEX8(0x42, parsed.marker);

  // Short float array leaves trailing destination slots untouched instead of failing EOF.
  const float f_in[2] = {1.25f, -2.5f};
  cbor_encoder_init(&codec, buf, sizeof(buf));
  TEST_ASSERT_TRUE(cbor_encode_float_array(&codec, f_in, 2) >= CBOR_OK);
  float f_out[4] = {0.0f, 0.0f, 9.0f, 10.0f};
  cbor_decoder_init(&codec, buf, cbor_encoder_len(&codec));
  TEST_ASSERT_TRUE(cbor_decode_float_array(&codec, f_out, 4) >= CBOR_OK);
  TEST_ASSERT_EQUAL_FLOAT(1.25f, f_out[0]);
  TEST_ASSERT_EQUAL_FLOAT(-2.5f, f_out[1]);
  TEST_ASSERT_EQUAL_FLOAT(9.0f, f_out[2]);
  TEST_ASSERT_EQUAL_FLOAT(10.0f, f_out[3]);

  // An indefinite-length array ends at its break, decoded or skipped.
  cbor_encoder_init(&codec, buf, sizeof(buf));
  TEST_ASSERT_TRUE(cbor_encode_array_indefinite(&codec) >= CBOR_OK);
  const float streamed[3] = {3.5f, 4.5f, 5.5f};
  for (const float &value : streamed)
    TEST_ASSERT_TRUE(cbor_encode_float(&codec, &value) >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_end_indefinite(&codec) >= CBOR_OK);
  TEST_ASSERT_TRUE(cbor_encode_uint8_t(&codec, &marker_in) >= CBOR_OK);
  cbor_decoder_init(&codec, buf, cbor_encoder_len(&codec));
  TEST_ASSERT_TRUE(cbor_decode_float_array(&codec, f_out, 2) >= CBOR_OK);
  TEST_ASSERT_EQUAL_FLOAT(3.5f, f_out[0]);
  TEST_ASSERT_EQUAL_FLOAT(4.5f, f_out[1]);
  uint8_t marker_out = 0;
  TEST_ASSERT_TRUE(cbor_decode_uint8_t(&codec, &marker_out) >= CBOR_OK);
  TEST_ASSERT_EQUAL_HEX8(0x42, marker_out);
}
