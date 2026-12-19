#include "motor_dshot.h"

#include <stdint.h>
#include <string.h>

#include "control/control.h"

#define GCR_INVALID 0xffffffff
#define GCR_MIN_VALID_COUNT ((21 - 2) * 3) // 57
#define GCR_MAX_VALID_COUNT ((21 + 2) * 3) // 69

// A motor keeps its last eRPM through this many frames without a valid reply.
static constexpr uint16_t DSHOT_REPLY_MISSED_MAX = 100;
// Frames per update of state.dshot_errors.
static constexpr uint16_t DSHOT_REPLY_WINDOW = 1000;

typedef struct {
  uint16_t missed; // frames since the last valid reply
  uint16_t frames;
  uint16_t replies;
  uint16_t corrupt;
} dshot_reply_stats_t;

static dshot_reply_stats_t dshot_reply_stats[DSHOT_OUTPUT_MAX];

static const uint32_t gcr_dict[32] = {
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    GCR_INVALID,
    9,
    10,
    11,
    GCR_INVALID,
    13,
    14,
    15,
    GCR_INVALID,
    GCR_INVALID,
    2,
    3,
    GCR_INVALID,
    5,
    6,
    7,
    GCR_INVALID,
    0,
    8,
    1,
    GCR_INVALID,
    4,
    12,
    GCR_INVALID,
};

#define GCR_START_OFFSET 10U

static inline uint32_t gcr_ror(uint32_t x, uint32_t n) {
  return (x >> n) | (x << ((32U - n) & 31U));
}

static inline uint32_t gcr_load_pair(const uint16_t *ptr) {
  uint32_t pair;
  memcpy(&pair, ptr, sizeof(pair));
  return pair;
}

// First sample in ptr..end with any pin of the mask low, or end. One copy:
// fast code RAM is short.
HOT_CODE __attribute__((noinline)) static const uint16_t *gcr_skip_high(const uint16_t *ptr, const uint16_t *end, uint32_t pin_mask, uint32_t mask32) {
  if (ptr < end && ((uintptr_t)ptr & 2U)) {
    if ((*ptr & pin_mask) != pin_mask) {
      return ptr;
    }
    ptr++;
  }
  // The line idles high for about 30 us first: step over it 8 samples at a time.
  while (end - ptr >= 8) {
    const uint32_t all = gcr_load_pair(ptr) & gcr_load_pair(ptr + 2) & gcr_load_pair(ptr + 4) & gcr_load_pair(ptr + 6);
    if ((all & mask32) != mask32) {
      break;
    }
    ptr += 8;
  }
  while (ptr < end && (*ptr & pin_mask) == pin_mask) {
    ptr++;
  }
  return ptr;
}

// Packs one pin of up to 32 samples into a word, first sample in the top bit;
// the bits after the last sample are zero.
static inline uint32_t gcr_pack(const uint16_t *ptr, uint32_t count, uint32_t pin, uint32_t mask32) {
  // A word holds two samples. Rotating by one per word collects the first of
  // each pair in one half of the result and the second in the other.
  uint32_t bits = 0;
  uint32_t left = count;
  while (left >= 8U) {
    bits = gcr_ror(bits, 31) | (gcr_load_pair(ptr) & mask32);
    bits = gcr_ror(bits, 31) | (gcr_load_pair(ptr + 2) & mask32);
    bits = gcr_ror(bits, 31) | (gcr_load_pair(ptr + 4) & mask32);
    bits = gcr_ror(bits, 31) | (gcr_load_pair(ptr + 6) & mask32);
    ptr += 8;
    left -= 8U;
  }
  while (left >= 2U) {
    bits = gcr_ror(bits, 31) | (gcr_load_pair(ptr) & mask32);
    ptr += 2;
    left -= 2U;
  }
  if (left) {
    bits = gcr_ror(bits, 31) | (*ptr & mask32 & 0xffffU);
  }
  // First samples to the top half, then interleave the halves.
  bits = gcr_ror(bits, (pin + 16U) & 31U);
  uint32_t swap = (bits ^ (bits >> 8)) & 0x0000ff00U;
  bits ^= swap ^ (swap << 8);
  swap = (bits ^ (bits >> 4)) & 0x00f000f0U;
  bits ^= swap ^ (swap << 4);
  swap = (bits ^ (bits >> 2)) & 0x0c0c0c0cU;
  bits ^= swap ^ (swap << 2);
  swap = (bits ^ (bits >> 1)) & 0x22222222U;
  bits ^= swap ^ (swap << 1);
  return bits << (32U - ((count + 1U) & ~1U));
}

// MAX((samples + 1) / 3, 1) - 1 for samples in 1..GCR_MAX_VALID_COUNT. The slope
// just below 1/3 makes the line meet every step exactly, without the MAX.
static inline uint32_t gcr_run_bits_less_one(uint32_t samples) {
  return (samples * 21714U - 21583U) >> 16;
}

// Replies of one port arrive together: the idle line before the first of them
// is skipped once for all of its pins.
HOT_CODE uint32_t dshot_gcr_idle_samples(const uint16_t *dma_buffer, uint32_t port_mask, uint32_t sample_count) {
  sample_count = MIN(sample_count, GCR_DMA_BUFFER_SIZE);
  if (sample_count <= GCR_START_OFFSET)
    return GCR_START_OFFSET;
  return gcr_skip_high(dma_buffer + GCR_START_OFFSET, dma_buffer + sample_count, port_mask, port_mask | (port_mask << 16)) - dma_buffer;
}

// Decodes one pin's bidirectional DShot reply to eRPM / 100, 0 for a
// stopped motor or DSHOT_REPLY_INVALID/NONE. Out of line: it needs every register.
HOT_CODE __attribute__((noinline)) uint32_t dshot_decode_gcr(uint16_t *dma_buffer, uint32_t pin_mask, uint32_t sample_count, uint32_t idle_samples) {
  if (sample_count <= GCR_START_OFFSET + GCR_MIN_VALID_COUNT) {
    return DSHOT_REPLY_INVALID;
  }
  if (sample_count > GCR_DMA_BUFFER_SIZE) {
    sample_count = GCR_DMA_BUFFER_SIZE;
  }

  const uint32_t mask32 = pin_mask | (pin_mask << 16);
  const uint16_t *const buf = dma_buffer;
  const uint16_t *ptr = buf + GCR_START_OFFSET;
  // Valid replies sit idle-high for ~30 us before the falling start bit.
  if ((*ptr & pin_mask) == 0) {
    return DSHOT_REPLY_INVALID;
  }
  const uint16_t *const search_end = buf + (sample_count - GCR_MIN_VALID_COUNT);

  // find falling edge
  ptr = gcr_skip_high(buf + MAX(idle_samples, GCR_START_OFFSET), search_end, pin_mask, mask32);
  if (ptr >= search_end) {
    return DSHOT_REPLY_NONE;
  }

  const uint16_t *const frame_end = MIN(ptr + GCR_MAX_VALID_COUNT, buf + sample_count);

  // The reply encodes a one as a level change. Each change therefore sets the
  // first bit of the run it starts, and the run lengths give the distances. The
  // start bit is no change, but its one ends up in bit 20, above the data.
  const uint32_t pin = __builtin_ctz(pin_mask);
  uint32_t left = frame_end - ptr;
  uint32_t value = 0;
  uint32_t bit_len = 0;
  uint32_t level = 0;    // of the last sample
  int32_t last_edge = 0; // relative to the current word
  while (left) {
    const uint32_t samples = MIN(left, 32U);
    const uint32_t bits = gcr_pack(ptr, samples, pin, mask32);
    uint32_t edges = (bits ^ ((bits >> 1) | (level << 31))) & (0xffffffffU << (32U - samples));
    while (edges) {
      const int32_t offset = __builtin_clz(edges);
      edges &= 0x7fffffffU >> offset;
      const uint32_t extra = gcr_run_bits_less_one(offset - last_edge);
      last_edge = offset;
      value = (value * 2U + 1U) << extra;
      bit_len += extra + 1U;
    }
    level = (bits >> (32U - samples)) & 1U;
    last_edge -= 32;
    ptr += samples;
    left -= samples;
  }

  if (bit_len < 18 || bit_len > 21) {
    return DSHOT_REPLY_INVALID;
  }

  // The last run ends in the idle-high line, without an edge to measure.
  const uint32_t fill_len = 21 - bit_len;
  value <<= fill_len;
  if (level && fill_len) {
    value |= 1U << (fill_len - 1U);
  }

  const uint32_t decoded =
      gcr_dict[(value >> 0) & 0x1f] |
      gcr_dict[(value >> 5) & 0x1f] << 4 |
      gcr_dict[(value >> 10) & 0x1f] << 8 |
      gcr_dict[(value >> 15) & 0x1f] << 12;

  uint32_t csum = decoded;
  csum = csum ^ (csum >> 8);
  csum = csum ^ (csum >> 4);

  if ((csum & 0xf) != 0xf || decoded > 0xffff) {
    return DSHOT_REPLY_INVALID;
  }

  // eRPM period in microseconds as eeem mmmm mmmm; all ones means stopped.
  const uint32_t telemetry = decoded >> 4;
  if (telemetry == 0x0fff) {
    return 0;
  }
  const uint32_t period_us = (telemetry & 0x01ff) << (telemetry >> 9);
  if (!period_us) {
    return DSHOT_REPLY_INVALID;
  }
  return (1000000 * 60 / 100 + period_us / 2) / period_us;
}

__attribute__((noinline)) void dshot_update_rpm(uint32_t slot, uint32_t reply) {
  dshot_reply_stats_t &stats = dshot_reply_stats[slot];
  const bool corrupt = reply == DSHOT_REPLY_INVALID;
  if (!corrupt && reply != DSHOT_REPLY_NONE) {
    state.dshot_rpm[slot] = reply;
    stats.missed = 0;
  } else if (stats.missed < DSHOT_REPLY_MISSED_MAX) {
    stats.missed++;
  } else {
    state.dshot_rpm[slot] = 0;
  }
  stats.replies += reply != DSHOT_REPLY_NONE;
  stats.corrupt += corrupt;
  if (++stats.frames == DSHOT_REPLY_WINDOW) {
    state.dshot_errors[slot] = stats.replies ? stats.corrupt * 100U / stats.replies : 0;
    stats.frames = 0;
    stats.replies = 0;
    stats.corrupt = 0;
  }
}
