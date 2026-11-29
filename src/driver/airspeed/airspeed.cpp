#include "driver/airspeed/airspeed.h"

#include <math.h>
#include <string.h>

#include "control/control.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/target.h"
#include "core/tasks.h"
#include "driver/i2c.h"
#include "driver/time.h"

static airspeed_sample_t latest_sample;
static bool sample_pending;

#ifdef USE_AIRSPEED

static constexpr uint8_t AIRSPEED_I2C_ADDR = 0x28;
static constexpr uint32_t AIRSPEED_UPDATE_PERIOD_US = 20000;
// Without a sensor the profile's selection is checked this often.
static constexpr uint32_t AIRSPEED_SELECTION_POLL_MS = 500;
// The zero offset is the mean of a window of samples that stay within the
// spread. Gusts into the pitot and a carried wing restart the window. A steady
// wind into it reads as still, so the window is checked against the zero the
// board stores for this sensor: the sensor's own offset moves by a few
// pascals as it warms up, wind into the tube by tens. A window near the
// stored zero sets the offset for this boot and leaves the stored one.
static constexpr uint32_t AIRSPEED_ZERO_SAMPLES = 100;   // 2 s
static constexpr float AIRSPEED_ZERO_MAX_SPREAD = 10.0f; // Pa peak to peak, 4 m/s from rest
static constexpr float AIRSPEED_ZERO_MAX_CHANGE = 5.0f;  // Pa from the stored zero, 3 m/s from rest
static constexpr uint8_t AIRSPEED_STATUS_FAULT = 3;
static constexpr uint16_t AIRSPEED_RAW_MAX = 0x3FFF;
static constexpr float PSI_TO_PA = 6894.757f;
static constexpr float INH2O_TO_PA = 248.84f;

typedef enum {
  AIRSPEED_PHASE_IDLE,
  AIRSPEED_PHASE_PROBE,   // Detection read in flight.
  AIRSPEED_PHASE_FETCH,   // Data read in flight.
  AIRSPEED_PHASE_REQUEST, // MS4525 measurement request in flight.
} airspeed_phase_t;

static i2c_bus_device_t airspeed_bus;
static airspeed_sensor_t sensor_type = AIRSPEED_SENSOR_NONE; // detected
static airspeed_sensor_t selected = AIRSPEED_SENSOR_NONE;    // the profile's selection detection ran for

// Detection reads each candidate port in turn, from IO passes like a sample.
static i2c_ports_t probe_ports[I2C_PORT_MAX];
static uint8_t probe_count;
static uint8_t probe_index;
static uint8_t probe_reads; // of the current port

// IO owns the read cycle; the I2C ISR fills these buffers.
static airspeed_phase_t phase;
static uint32_t next_read_us;
static uint8_t frame[4];
static uint8_t request;
static struct {
  uint32_t samples; // in the current window
  float sum;
  float min;
  float max;
  float offset; // Pa, subtracted from every published sample
  bool valid;             // the stored zero or a window has set the offset
  airspeed_zero_t status; // of the latest still window
  bool locked;            // armed since boot
} zero;

// Both sensors send two status bits and 14 pressure bits, then 11 temperature
// bits. Status 0 is a new sample, 2 one already read and 3 a fault.
static uint8_t airspeed_frame_status(const uint8_t data[4]) {
  return data[0] >> 6;
}

static uint16_t airspeed_frame_pressure(const uint8_t data[4]) {
  return ((data[0] & 0x3F) << 8) | data[1];
}

static float airspeed_raw_to_pressure(uint16_t raw) {
  if (sensor_type == AIRSPEED_SENSOR_MS4525) {
    // 10% to 90% of the 14-bit range spans -1 to +1 psi.
    return (((float)raw - 0.1f * AIRSPEED_RAW_MAX) * 2.0f / (0.8f * AIRSPEED_RAW_MAX) - 1.0f) * PSI_TO_PA;
  }
  // 1.25 times the 20 inH2O span per 2^14 counts around the midpoint.
  return 1.25f * 20.0f * ((float)raw - 8192.0f) / 16384.0f * INH2O_TO_PA;
}

// Wing control stores the first zero a sensor measures; a zero of another
// sensor type does not count.
static bool airspeed_zero_stored() {
  return sensor_type != AIRSPEED_SENSOR_NONE && flash_storage.airspeed_zero_sensor == sensor_type;
}

static bool airspeed_port_on_pins(const target_serial_port_t *ports, uint32_t count, const target_i2c_port_t *port) {
  for (uint32_t i = 0; i < count; i++) {
    if (ports[i].rx == port->sda || ports[i].rx == port->scl ||
        ports[i].tx == port->sda || ports[i].tx == port->scl)
      return true;
  }
  return false;
}

// Some targets define an I2C port on a UART's pins; probing would take them.
static bool airspeed_port_on_serial(const target_i2c_port_t *port) {
  return airspeed_port_on_pins(target.serial_ports, SERIAL_PORT_MAX, port) ||
         airspeed_port_on_pins(target.serial_soft_ports, SERIAL_SOFT_COUNT, port);
}

static bool airspeed_port_usable(i2c_ports_t port) {
  if (port == I2C_PORT_INVALID || port >= I2C_PORT_MAX)
    return false;
  const target_i2c_port_t *dev = &target.i2c_ports[port];
  return target_i2c_port_valid(dev) && !airspeed_port_on_serial(dev);
}

// Runs at boot and whenever a ground profile write changes the selection.
// External sensors usually share the barometer's bus, so it is probed first.
static void airspeed_detect_start(airspeed_sensor_t type) {
  selected = type;
  sensor_type = AIRSPEED_SENSOR_NONE;
  target_info.airspeed_id = AIRSPEED_SENSOR_NONE;
  zero = {};
  probe_count = 0;
  probe_index = 0;
  probe_reads = 0;
  if (type == AIRSPEED_SENSOR_NONE)
    return;
  if (airspeed_port_usable(target.baro.port))
    probe_ports[probe_count++] = target.baro.port;
  for (uint32_t i = I2C_PORT1; i < I2C_PORT_MAX; i++) {
    if (i != target.baro.port && airspeed_port_usable((i2c_ports_t)i))
      probe_ports[probe_count++] = (i2c_ports_t)i;
  }
}

static TickType_t airspeed_probe_read() {
  airspeed_bus.port = probe_ports[probe_index];
  airspeed_bus.address = AIRSPEED_I2C_ADDR;
  // The first use of a port initializes it, which waits 10 ms once per boot.
  i2c_bus_device_init(&airspeed_bus);
  // A barometer transfer on a shared port finishes, or its driver collects
  // the failure, before this one starts.
  if (!i2c_is_idle(&airspeed_bus))
    return pdMS_TO_TICKS(I2C_TXN_TIMEOUT_MS);
  // A NACK leaves the buffer untouched, which reads as the fault status.
  memset(frame, 0xFF, sizeof(frame));
  i2c_read_bytes(&airspeed_bus, frame, sizeof(frame));
  phase = AIRSPEED_PHASE_PROBE;
  return pdMS_TO_TICKS(I2C_TXN_TIMEOUT_MS);
}

static void airspeed_detected() {
  sensor_type = selected;
  target_info.airspeed_id = selected;
  if (airspeed_zero_stored()) {
    zero.offset = flash_storage.airspeed_zero / AIRSPEED_ZERO_SCALE;
    zero.valid = true;
  }
  next_read_us = time_micros(); // first sample runs immediately
}
#endif

#if defined(USE_AIRSPEED) || defined(PIO_UNIT_TESTING)
static void airspeed_publish_sample(const airspeed_sample_t &sample) {
  taskENTER_CRITICAL();
  latest_sample = sample;
  sample_pending = true;
  taskEXIT_CRITICAL();
}
#endif

bool airspeed_take_sample(airspeed_sample_t &sample) {
  taskENTER_CRITICAL();
  const bool pending = sample_pending;
  if (pending)
    sample = latest_sample;
  sample_pending = false;
  taskEXIT_CRITICAL();
  return pending;
}

#ifdef USE_AIRSPEED
static void airspeed_track_zero(float pressure) {
  if (zero.samples == 0)
    zero.min = zero.max = pressure;
  zero.min = MIN(zero.min, pressure);
  zero.max = MAX(zero.max, pressure);
  zero.sum += pressure;
  if (++zero.samples < AIRSPEED_ZERO_SAMPLES)
    return;

  if (zero.max - zero.min <= AIRSPEED_ZERO_MAX_SPREAD) {
    // Away from the stored zero the offset stays as it is, so the reading
    // shows the wind instead of hiding it.
    const float mean = zero.sum / AIRSPEED_ZERO_SAMPLES;
    if (!airspeed_zero_stored())
      zero.status = AIRSPEED_ZERO_MEASURED;
    else if (fabsf(mean - flash_storage.airspeed_zero / AIRSPEED_ZERO_SCALE) > AIRSPEED_ZERO_MAX_CHANGE)
      zero.status = AIRSPEED_ZERO_MISMATCH;
    else
      zero.status = AIRSPEED_ZERO_STORED;
    if (zero.status != AIRSPEED_ZERO_MISMATCH) {
      zero.offset = mean;
      zero.valid = true;
    }
  }
  zero.samples = 0;
  zero.sum = 0.0f;
}

static void airspeed_process_frame() {
  const uint16_t raw = airspeed_frame_pressure(frame);
  // The range limits are what a loose wire or bus error reads.
  if (airspeed_frame_status(frame) != 0 || raw == 0 || raw == AIRSPEED_RAW_MAX)
    return;

  const float pressure = airspeed_raw_to_pressure(raw);
  // The zero follows the sensor as it warms up until the first arming. A
  // disarmed wing can glide, so it does not resume after a flight, except to
  // measure a zero the calibration command cleared.
  if (flags.arm_state) {
    zero.locked = true;
    zero.status = AIRSPEED_ZERO_STORED;
  }
  if (!zero.locked || (!flags.arm_state && !airspeed_zero_stored()))
    airspeed_track_zero(pressure);
  if (zero.valid)
    airspeed_publish_sample({pressure - zero.offset, zero.offset, zero.status, sensor_type, time_millis()});
}
#endif

TickType_t airspeed_update() {
#ifdef USE_AIRSPEED
  // The completion interrupt of this or a barometer transfer on a shared
  // port wakes the worker to continue; the timeout covers one that stalled
  // without it. A failed transfer is dropped; probing, it reads as no sensor.
  if (!i2c_is_idle(&airspeed_bus)) {
    if (!i2c_txn_failed(&airspeed_bus))
      return pdMS_TO_TICKS(I2C_TXN_TIMEOUT_MS);
    if (phase != AIRSPEED_PHASE_PROBE)
      phase = AIRSPEED_PHASE_IDLE;
  }

  if (phase == AIRSPEED_PHASE_PROBE) {
    phase = AIRSPEED_PHASE_IDLE;
    // As in INAV, read twice: the MS4525 fails the transfer after a start and
    // stop without clock pulses, which bus initialization can produce.
    if (++probe_reads < 2)
      return airspeed_probe_read();
    if (airspeed_frame_status(frame) != AIRSPEED_STATUS_FAULT) {
      airspeed_detected();
    } else {
      probe_index++;
      probe_reads = 0;
    }
  }

  // USB and other ground maintenance change the selection with a profile
  // write; detection runs again for it, between samples and only disarmed.
  airspeed_sensor_t wanted = (airspeed_sensor_t)profile.wing.airspeed_sensor;
  if (wanted >= AIRSPEED_SENSOR_MAX)
    wanted = AIRSPEED_SENSOR_NONE;
  if (wanted != selected && !flags.arm_state && phase == AIRSPEED_PHASE_IDLE)
    airspeed_detect_start(wanted);
  if (sensor_type == AIRSPEED_SENSOR_NONE) {
    if (probe_index < probe_count)
      return airspeed_probe_read();
    return pdMS_TO_TICKS(AIRSPEED_SELECTION_POLL_MS);
  }

  const uint32_t now = time_micros();
  switch (phase) {
  case AIRSPEED_PHASE_FETCH:
    airspeed_process_frame();
    if (sensor_type == AIRSPEED_SENSOR_MS4525) {
      // Sleep-mode parts convert on a measurement request, which a one-byte
      // read issues; the next fetch reads that conversion.
      i2c_read_bytes(&airspeed_bus, &request, 1);
      phase = AIRSPEED_PHASE_REQUEST;
      return pdMS_TO_TICKS(I2C_TXN_TIMEOUT_MS);
    }
    break;

  case AIRSPEED_PHASE_REQUEST:
  case AIRSPEED_PHASE_PROBE:
  case AIRSPEED_PHASE_IDLE:
    break;
  }
  phase = AIRSPEED_PHASE_IDLE;

  const int32_t wait_us = (int32_t)(next_read_us - now);
  if (wait_us > 0)
    return pdMS_TO_TICKS((wait_us + 999) / 1000);

  next_read_us = now + AIRSPEED_UPDATE_PERIOD_US;
  i2c_read_bytes(&airspeed_bus, frame, sizeof(frame));
  phase = AIRSPEED_PHASE_FETCH;
  return pdMS_TO_TICKS(I2C_TXN_TIMEOUT_MS);
#else
  return portMAX_DELAY;
#endif
}

#ifdef PIO_UNIT_TESTING
void airspeed_test_sample(float pressure, uint32_t timestamp_ms, float zero, airspeed_zero_t zero_status) {
  airspeed_publish_sample({pressure, zero, zero_status, target_info.airspeed_id, timestamp_ms});
}
#endif
