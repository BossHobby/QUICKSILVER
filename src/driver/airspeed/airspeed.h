#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <FreeRTOS.h>

// Freshness limit for flight's measured airspeed.
static constexpr uint32_t AIRSPEED_STALE_MS = 500;

// What the latest still window made of the zero offset.
typedef enum {
  AIRSPEED_ZERO_STORED,   // the profile's zero, or a window near it
  AIRSPEED_ZERO_MEASURED, // a window, with no zero stored for this sensor: the one to store
  AIRSPEED_ZERO_MISMATCH, // the profile's zero or a window near it; the latest window read away from it
} airspeed_zero_t;

struct airspeed_sample_t {
  float pressure;              // Differential pressure in pascals less the zero offset; sign follows tube order.
  float zero;                  // The zero offset subtracted, pascals.
  airspeed_zero_t zero_status;
  uint8_t sensor;              // airspeed_sensor_t that measured it.
  uint32_t timestamp_ms;
};

// Detects profile.wing.airspeed_sensor at boot and again when a disarmed
// profile write changes it, probing the barometer's I2C port first, then the
// target's other I2C ports that share no pins with a serial port; publishes
// the result in target_info.airspeed_id. Then samples on a fixed cadence.
// Reports the next service deadline in ticks.
// While a transfer is in flight it reports I2C_TXN_TIMEOUT_MS; completion
// wakes the worker earlier through i2c_notify_from_isr, which a transfer of
// the barometer on a shared port also does.
// Samples are published from the stored zero offset, or without one once a
// still window has measured it. Until the first arming the offset follows
// still windows that read near the stored zero. QUIC_AIRSPEED_ZERO_MEASURE clears
// the stored zero, which measures it again, disarmed.
// Without a sensor it checks the selection every AIRSPEED_SELECTION_POLL_MS.
TickType_t airspeed_update(void);
// Flight consumes the latest complete IO sample, coalescing unread samples.
bool airspeed_take_sample(airspeed_sample_t &sample);
