#include <stdint.h>
#include <string.h>
#include <unity.h>

#include "control/control.h"
#include "core/profile.h"
#include "driver/motor_dshot.h"

static constexpr uint8_t GCR_ENCODE[16] = {
    0x19, 0x1b, 0x12, 0x13, 0x1d, 0x15, 0x16, 0x17,
    0x1a, 0x09, 0x0a, 0x0b, 0x1e, 0x0d, 0x0e, 0x0f,
};

// Encodes a 12-bit eRPM telemetry payload into a 3x-oversampled GCR line buffer.
static void encode_gcr_reply(uint16_t *buf, uint32_t buf_len, uint32_t pin_mask, uint16_t telemetry_12bit,
                             uint32_t idle_samples, int8_t jitter, bool corrupt_crc = false) {
  for (uint32_t i = 0; i < buf_len; i++) {
    buf[i] = (uint16_t)pin_mask; // idle high
  }

  uint16_t csum = telemetry_12bit ^ (telemetry_12bit >> 4) ^ (telemetry_12bit >> 8);
  csum = (~csum) & 0x0f;
  if (corrupt_crc) {
    csum ^= 0x01;
  }
  const uint16_t frame16 = (uint16_t)((telemetry_12bit << 4) | csum);

  const uint32_t gcr20 =
      ((uint32_t)GCR_ENCODE[(frame16 >> 0) & 0x0f] << 0) |
      ((uint32_t)GCR_ENCODE[(frame16 >> 4) & 0x0f] << 5) |
      ((uint32_t)GCR_ENCODE[(frame16 >> 8) & 0x0f] << 10) |
      ((uint32_t)GCR_ENCODE[(frame16 >> 12) & 0x0f] << 15);

  uint32_t pos = idle_samples;
  // Leading 0 start bit (transition from idle high to low), followed by the
  // 20 GCR bits encoded as transitions (1 = toggle, 0 = hold).
  bool line = false;
  bool first_run = true;
  for (int i = 20; i >= 0; i--) {
    if (i < 20 && ((gcr20 >> i) & 1U) != 0) {
      line = !line;
    }
    int count = 3;
    if (jitter != 0 && first_run && !line) {
      count += jitter;
      first_run = false;
    }
    for (int s = 0; s < count && pos < buf_len; s++) {
      buf[pos++] = line ? (uint16_t)pin_mask : 0U;
    }
  }
}

static uint16_t erpm_to_telemetry(uint32_t erpm_hundreds, uint32_t &expected_erpm_hundreds) {
  // period_us = 600000 / erpm_hundreds
  const uint32_t target_period = (600000U + erpm_hundreds / 2U) / erpm_hundreds;
  uint32_t exp = 0;
  uint32_t mant = target_period;
  while (mant > 0x01ffU && exp < 7U) {
    mant >>= 1;
    exp++;
  }
  const uint32_t actual_period = mant << exp;
  expected_erpm_hundreds = (600000U + actual_period / 2U) / actual_period;
  return (uint16_t)((exp << 9) | (mant & 0x01ffU));
}

void test_dshot_gcr_decodes_speeds_and_pin_masks() {
  uint16_t buf[GCR_DMA_BUFFER_SIZE];
  const uint32_t targets[] = {500, 1500, 3000};
  const uint32_t masks[] = {1U << 0, 1U << 7, 1U << 15};

  for (uint32_t i = 0; i < 3; i++) {
    uint32_t expected = 0;
    const uint16_t tel = erpm_to_telemetry(targets[i], expected);
    // DSHOT300 uses a 102-sample capture buffer.
    encode_gcr_reply(buf, 102, masks[i], tel, 20, 0);
    // Mix unrelated pin noise on other bits.
    for (uint32_t s = 0; s < 102; s++) {
      buf[s] |= (uint16_t)(~masks[i] & 0x5a5aU);
    }
    TEST_ASSERT_EQUAL_UINT32(expected, dshot_decode_gcr(buf, masks[i], 102));
  }
}

void test_dshot_gcr_tolerates_edge_jitter() {
  uint16_t buf[GCR_DMA_BUFFER_SIZE];
  uint32_t expected = 0;
  const uint16_t tel = erpm_to_telemetry(1800, expected);

  encode_gcr_reply(buf, GCR_DMA_BUFFER_SIZE, 1U << 3, tel, 30, -1);
  TEST_ASSERT_EQUAL_UINT32(expected, dshot_decode_gcr(buf, 1U << 3, GCR_DMA_BUFFER_SIZE));

  encode_gcr_reply(buf, GCR_DMA_BUFFER_SIZE, 1U << 3, tel, 30, +1);
  TEST_ASSERT_EQUAL_UINT32(expected, dshot_decode_gcr(buf, 1U << 3, GCR_DMA_BUFFER_SIZE));
}

void test_dshot_gcr_rejects_stopped_bad_crc_and_truncated() {
  uint16_t buf[GCR_DMA_BUFFER_SIZE];

  // Stopped motor sentinel (0x0fff).
  encode_gcr_reply(buf, GCR_DMA_BUFFER_SIZE, 1U, 0x0fff, 25, 0);
  TEST_ASSERT_EQUAL_UINT32(0, dshot_decode_gcr(buf, 1U, GCR_DMA_BUFFER_SIZE));

  // Corrupted CRC.
  uint32_t expected = 0;
  const uint16_t tel = erpm_to_telemetry(1500, expected);
  encode_gcr_reply(buf, GCR_DMA_BUFFER_SIZE, 1U, tel, 25, 0, true);
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_INVALID, dshot_decode_gcr(buf, 1U, GCR_DMA_BUFFER_SIZE));

  // All-high idle line.
  for (uint32_t i = 0; i < GCR_DMA_BUFFER_SIZE; i++) {
    buf[i] = 1U;
  }
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_NONE, dshot_decode_gcr(buf, 1U, GCR_DMA_BUFFER_SIZE));

  // All-low line.
  for (uint32_t i = 0; i < GCR_DMA_BUFFER_SIZE; i++) {
    buf[i] = 0U;
  }
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_INVALID, dshot_decode_gcr(buf, 1U, GCR_DMA_BUFFER_SIZE));

  // Valid frame starting at an odd halfword offset (2-byte aligned).
  encode_gcr_reply(buf + 1, GCR_DMA_BUFFER_SIZE - 1, 1U << 5, tel, 25, 0);
  TEST_ASSERT_EQUAL_UINT32(expected, dshot_decode_gcr(buf + 1, 1U << 5, GCR_DMA_BUFFER_SIZE - 1));

  // Verify every phase alignment within a 4-sample scan chunk.
  for (uint32_t idle = 20; idle <= 23; idle++) {
    encode_gcr_reply(buf, GCR_DMA_BUFFER_SIZE, 1U << 4, tel, idle, 0);
    TEST_ASSERT_EQUAL_UINT32(expected, dshot_decode_gcr(buf, 1U << 4, GCR_DMA_BUFFER_SIZE));
  }

  // Truncated capture length below minimum valid reply.
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_INVALID, dshot_decode_gcr(buf, 1U, 40));
}

void test_dshot_gcr_shares_the_idle_search_of_a_port() {
  // Replies starting at different samples, one pin that never replies and one
  // that is stuck low decode the same with and without the shared search.
  const uint32_t starts[] = {20, 21, 27, 36};
  uint16_t buf[GCR_DMA_BUFFER_SIZE];
  uint32_t expected[4];
  for (uint32_t i = 0; i < GCR_DMA_BUFFER_SIZE; i++) buf[i] = 1U << 9;
  for (uint32_t m = 0; m < 4; m++) {
    uint16_t pin[GCR_DMA_BUFFER_SIZE];
    encode_gcr_reply(pin, GCR_DMA_BUFFER_SIZE, 1U << m, erpm_to_telemetry(700 * (m + 1), expected[m]), starts[m], 0);
    for (uint32_t i = 0; i < GCR_DMA_BUFFER_SIZE; i++) buf[i] |= pin[i] & (1U << m);
  }
  const uint32_t idle = dshot_gcr_idle_samples(buf, 0xfU | 1U << 9, GCR_DMA_BUFFER_SIZE);
  TEST_ASSERT_EQUAL_UINT32(20, idle);
  for (uint32_t m = 0; m < 4; m++)
    TEST_ASSERT_EQUAL_UINT32(expected[m], dshot_decode_gcr(buf, 1U << m, GCR_DMA_BUFFER_SIZE, idle));
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_NONE, dshot_decode_gcr(buf, 1U << 9, GCR_DMA_BUFFER_SIZE, idle));

  const uint32_t stuck = dshot_gcr_idle_samples(buf, 0xfU | 1U << 12, GCR_DMA_BUFFER_SIZE);
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_INVALID, dshot_decode_gcr(buf, 1U << 12, GCR_DMA_BUFFER_SIZE, stuck));
  TEST_ASSERT_EQUAL_UINT32(expected[3], dshot_decode_gcr(buf, 1U << 3, GCR_DMA_BUFFER_SIZE, stuck));

  // Nobody replied.
  const uint32_t none = dshot_gcr_idle_samples(buf, 1U << 9, GCR_DMA_BUFFER_SIZE);
  TEST_ASSERT_EQUAL_UINT32(GCR_DMA_BUFFER_SIZE, none);
  TEST_ASSERT_EQUAL_UINT32(DSHOT_REPLY_NONE, dshot_decode_gcr(buf, 1U << 9, GCR_DMA_BUFFER_SIZE, none));
}

void test_dshot_rpm_holds_through_lost_replies() {
  state.dshot_rpm[2] = 0;
  dshot_update_rpm(2, 405);
  for (uint32_t i = 0; i < 100; i++) dshot_update_rpm(2, DSHOT_REPLY_INVALID);
  TEST_ASSERT_EQUAL_UINT32(405, state.dshot_rpm[2]);
  dshot_update_rpm(2, DSHOT_REPLY_INVALID);
  TEST_ASSERT_EQUAL_UINT32(0, state.dshot_rpm[2]);

  // A stopped motor reads zero at once.
  dshot_update_rpm(2, 405);
  dshot_update_rpm(2, 0);
  TEST_ASSERT_EQUAL_UINT32(0, state.dshot_rpm[2]);

  // Two windows, as the first one starts with the replies above. Skipped
  // replies are no errors: a quarter of the received ones is corrupt here.
  for (uint32_t i = 0; i < 2000; i++) {
    const uint32_t replies[] = {405, DSHOT_REPLY_NONE, 405, DSHOT_REPLY_INVALID, 405};
    dshot_update_rpm(2, replies[i % 5]);
  }
  TEST_ASSERT_EQUAL_UINT8(25, state.dshot_errors[2]);
  TEST_ASSERT_EQUAL_UINT32(405, state.dshot_rpm[2]);

  // An ESC that stops answering reads zero, without errors.
  for (uint32_t i = 0; i < 2000; i++) dshot_update_rpm(2, DSHOT_REPLY_NONE);
  TEST_ASSERT_EQUAL_UINT8(0, state.dshot_errors[2]);
  TEST_ASSERT_EQUAL_UINT32(0, state.dshot_rpm[2]);
}

void test_dshot_gcr_buffer_size_matches_rate() {
  const dshot_time_t saved = profile.motor.dshot_time;

  profile.motor.dshot_time = DSHOT_TIME_600;
  TEST_ASSERT_EQUAL_UINT32(141, dshot_gcr_buffer_size());

  profile.motor.dshot_time = DSHOT_TIME_300;
  TEST_ASSERT_EQUAL_UINT32(102, dshot_gcr_buffer_size());

  profile.motor.dshot_time = DSHOT_TIME_150;
  TEST_ASSERT_EQUAL_UINT32(82, dshot_gcr_buffer_size());

  profile.motor.dshot_time = saved;
}
