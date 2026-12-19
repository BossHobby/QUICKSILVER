#include "driver/time.h"

#include <time.h>

#include <atomic>

#include "core/project.h"
#include "util/util.h"

// Run-time stats clock for the FreeRTOS kernel (FreeRTOSConfig.h). Uses the
// real monotonic clock even under PIO_UNIT_TESTING, where time_cycles() may
// be a frozen mock: scheduler tests need a live clock for idle-share deltas.
// Scaled to the time_cycles() domain so window math (US_TO_CYCLES) matches
// the MCU DWT clock; at the native 500 MHz scale this wraps in ~8.6 s, so a
// multi-second stall can produce one bogus sample before the window recovers.
static uint32_t rtos_monotonic_clock(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return US_TO_CYCLES(1000000UL * (uint64_t)(ts.tv_sec) + (uint64_t)(ts.tv_nsec) / 1000UL);
}

extern "C" uint32_t rtos_runtime_clock(void) {
  return rtos_monotonic_clock();
}

// Tests and scenarios set the time. After time_init(), every tick adds what has passed on
// the computer since the last, up to a limit: when the process stalls, the
// simulated world stalls with it instead of tripping the loop time fault.
static constexpr uint32_t LIVE_TICK_MAX_US = 5000;

static std::atomic<uint32_t> current_us;
static std::atomic<bool> live;
static bool polling;

static uint32_t host_micros() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return 1000000UL * (uint64_t)(ts.tv_sec) + (uint64_t)(ts.tv_nsec) / 1000UL;
}

void time_test_reset(void) {
  current_us = 0;
}

void time_test_set_us(uint32_t time_us) {
  current_us = time_us;
}

void time_test_advance_us(uint32_t delta_us) {
  current_us += delta_us;
}

void time_sitl_polling(bool enabled) {
  polling = enabled;
}

void time_init() {
  live = true;
}

void time_native_tick() {
  static uint32_t last = host_micros();
  if (!live)
    return;
  const uint32_t now = host_micros();
  current_us += MIN(now - last, LIVE_TICK_MAX_US);
  last = now;
}

uint32_t time_cycles() {
  return US_TO_CYCLES(time_micros());
}

uint32_t time_micros() {
  if (polling)
    current_us++;
  return current_us;
}

uint32_t time_millis() {
  return current_us / 1000U;
}

void time_delay_us(uint32_t us) {
  if (!live) {
    time_test_advance_us(us);
    return;
  }
  const uint32_t start = current_us;
  while (current_us - start < us)
    __NOP();
}

void time_delay_ms(uint32_t ms) {
  while (ms--)
    time_delay_us(1000);
}
