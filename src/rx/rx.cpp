#include "rx/rx.h"

#include <atomic>
#include <math.h>
#include <string.h>

#include "control/control.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "io/simulator.h"
#include "rx/rx_serial.h"
#include "util/filter.h"
#include "util/util.h"

#define RX_FITER_SAMPLE_TIME (5000)

extern profile_t profile;

static uint32_t frames_per_second = 0;
static uint32_t frames_missed = 0;
static uint32_t frames_received = 0;

uint16_t rx_channels[RX_CHANNEL_MAX];

// Complete frames are copied under a short task critical section. Neither
// decoder work nor Flight-side conditioning runs with interrupts masked.
static struct {
  uint16_t channels[RX_CHANNEL_MAX];
  bool pending;
} rx_mailbox;
static uint32_t rx_filter_start;
static std::atomic<uint32_t> rx_filter_counter;
static_assert(std::atomic<uint32_t>::is_always_lock_free);

static filter_t<vec4_t> rx_filter;

void rx_lqi_lost_packet() {
  frames_missed++;
}

void rx_lqi_got_packet() {
  const uint32_t now_us = time_micros();
  frames_received++;
  state.rx_frame_time_us = now_us;
  flags.failsafe_signal_lost = 0;
}

static void rx_lqi_update_from_fps(float expected_fps) {
  if (flags.failsafe_signal_lost) {
    state.rx_rssi = 0.0f;
    return;
  }

  state.rx_rssi = frames_per_second / expected_fps;
  state.rx_rssi = state.rx_rssi * state.rx_rssi * state.rx_rssi * LQ_EXPO + state.rx_rssi * (1 - LQ_EXPO);
  state.rx_rssi *= 100.0f;

  state.rx_rssi = constrain(state.rx_rssi, 0.f, 100.f);
}

void rx_lqi_update(float expected_fps) {
  const uint32_t time = time_micros();

  if (flags.rx_ready && time - state.rx_frame_time_us > FAILSAFE_DETECT_TIME_US)
    flags.failsafe_signal_lost = 1;

  if (flags.failsafe_signal_lost)
    state.rx_rssi = 0.0f;

  // link quality & rssi
  static uint32_t last_time = 0;
  if (time - last_time >= 1000000) {
    frames_per_second = frames_received;

    frames_received = 0;
    frames_missed = 0;

    last_time = time;
  }

  if (profile.receiver.lqi_source == RX_LQI_SOURCE_PACKET_RATE && expected_fps > 0.0f)
    rx_lqi_update_from_fps(expected_fps);
}

void rx_lqi_update_direct(float rssi) {
  if (flags.failsafe_signal_lost) {
    state.rx_rssi = 0.0f;
    return;
  }

  state.rx_rssi = constrain(rssi, 0.f, 100.f);
}

static void rx_apply_smoothing() {
  if (state.rx_filter_hz <= 0.1f) {
    state.rx_filtered.roll = state.rx.roll = constrain(state.rx.roll, -1.0, 1.0);
    state.rx_filtered.pitch = state.rx.pitch = constrain(state.rx.pitch, -1.0, 1.0);
    state.rx_filtered.yaw = state.rx.yaw = constrain(state.rx.yaw, -1.0, 1.0);
    state.rx_filtered.throttle = state.rx.throttle = constrain(state.rx.throttle, 0.0, 1.0);
    return;
  }

  rx_filter.coeff(FILTER_LP_PT2, state.rx_filter_hz, state.looptime_autodetect);

  state.rx.roll = constrain(state.rx.roll, -1.0, 1.0);
  state.rx.pitch = constrain(state.rx.pitch, -1.0, 1.0);
  state.rx.yaw = constrain(state.rx.yaw, -1.0, 1.0);
  state.rx.throttle = constrain(state.rx.throttle, 0.0, 1.0);

  const vec4_t filtered = rx_filter.step(state.rx);
  state.rx_filtered.roll = constrain(filtered.roll, -1.0, 1.0);
  state.rx_filtered.pitch = constrain(filtered.pitch, -1.0, 1.0);
  state.rx_filtered.yaw = constrain(filtered.yaw, -1.0, 1.0);
  state.rx_filtered.throttle = constrain(filtered.throttle, 0.0, 1.0);
}

static float rx_apply_deadband(float val) {
#ifdef VEHICLE_ROVER
  return val;
#else
  if (profile.rate.sticks_deadband <= 0.0f) {
    return val;
  }

  if (fabsf(val) <= profile.rate.sticks_deadband) {
    return 0.0f;
  }

  if (val >= 0) {
    return mapf(val, profile.rate.sticks_deadband, 1, 0, 1);
  } else {
    return mapf(val, -profile.rate.sticks_deadband, -1, 0, -1);
  }
#endif
}

HOT_CODE static void rx_update_aux_active(bool update_channels) {
  uint32_t active = state.aux_active;

  for (uint32_t i = 0; i < AUX_FUNCTION_MAX; i++) {
    const aux_function_map_t *map = &profile.receiver.aux[i];

    // Hold receiver-controlled functions between frames; constants remain live.
    if (!update_channels && map->channel < RX_CHANNEL_MAX)
      continue;

    active &= ~(1U << i);
    if (map->channel == RX_CHANNEL_ON) {
      active |= 1U << i;
      continue;
    }

    if (map->channel != RX_CHANNEL_OFF && map->channel < RX_CHANNEL_MAX &&
        (map->range_min != 0 || map->range_max != 0) &&
        state.rx_channels[map->channel] >= map->range_min &&
        state.rx_channels[map->channel] <= map->range_max) {
      active |= 1U << i;
    }
  }

  state.aux_active = active;
}

static void rx_init_state() {
  rx_mailbox = {};
  memset(rx_channels, 0, sizeof(rx_channels));
  rx_filter_start = time_millis();
  rx_filter_counter = 0;
  for (uint32_t i = 0; i < RX_CHANNEL_MAX; i++) {
    state.rx_channels[i] = 0;
  }
  state.aux_active = 0;
  rx_update_aux_active(true);

  rx_filter.init(FILTER_LP_PT2, state.rx_filter_hz, state.looptime_autodetect);
}

void rx_init() {
  rx_init_state();
  rx_spi_detect();

  if (!target_has_rx_protocol(profile.receiver.protocol)) {
    profile.receiver.protocol = RX_PROTOCOL_INVALID;
  }
  state.rx_protocol = profile.receiver.protocol;

  switch (state.rx_protocol) {
  case RX_PROTOCOL_SERIAL_AUTO:
  case RX_PROTOCOL_SBUS:
  case RX_PROTOCOL_CRSF:
  case RX_PROTOCOL_IBUS:
  case RX_PROTOCOL_FPORT:
  case RX_PROTOCOL_DSM:
  case RX_PROTOCOL_REDPINE_SERIAL:
  case RX_PROTOCOL_MAVLINK:
#ifdef USE_RX_SERIAL
    rx_serial_init();
#endif
    break;

#ifdef USE_RX_SPI_FRSKY
  case RX_PROTOCOL_FRSKY_D8:
    rx_frsky_d8_init();
    break;
  case RX_PROTOCOL_FRSKY_D16_FCC:
  case RX_PROTOCOL_FRSKY_D16_LBT:
    rx_frsky_d16_init();
    break;
  case RX_PROTOCOL_REDPINE:
    rx_redpine_init();
    break;
#endif

#ifdef USE_RX_SPI_EXPRESS_LRS
  case RX_PROTOCOL_EXPRESS_LRS:
    rx_expresslrs_init();
    break;
#endif

#ifdef USE_RX_SPI_FLYSKY
  case RX_PROTOCOL_FLYSKY_AFHDS:
    rx_flysky_afhds_init();
    break;
  case RX_PROTOCOL_FLYSKY_AFHDS2A:
    rx_flysky_afhds2a_init();
    break;
#endif

  default:
    break;
  }
}

static void rx_update_roles() {
  float roles[RX_ROLE_MAX] = {0};
  for (uint32_t i = 0; i < RX_ROLE_MAX; i++) {
    const rx_role_map_t *map = &profile.receiver.role_map[i];
    if (map->channel >= RX_CHANNEL_MAX) {
      continue;
    }
    float value = (float)state.rx_channels[map->channel] / (float)AUX_VALUE_MAX * 2.0f - 1.0f;
    if (value < map->center) {
      value = map->center > map->min ? mapf(value, map->min, map->center, -1.0f, 0.0f) : 0.0f;
    } else {
      value = map->max > map->center ? mapf(value, map->center, map->max, 0.0f, 1.0f) : 0.0f;
    }
    roles[i] = constrain(value, -1.0f, 1.0f);
  }

#ifdef VEHICLE_ROVER
  state.rx.throttle = (roles[RX_ROLE_THROTTLE] + 1.0f) * 0.5f;
  state.rx.yaw = roles[RX_ROLE_STEERING];
#else
  state.rx.roll = roles[RX_ROLE_ROLL];
  state.rx.pitch = roles[RX_ROLE_PITCH];
  state.rx.yaw = roles[RX_ROLE_YAW];
  state.rx.throttle = (roles[RX_ROLE_THROTTLE] + 1.0f) * 0.5f;
#endif
}

static bool rx_check() {
#ifdef SIMULATOR
  return simulator_rx_check();
#else
  switch (state.rx_protocol) {
#ifdef USE_RX_SERIAL
  case RX_PROTOCOL_SERIAL_AUTO:
  case RX_PROTOCOL_SBUS:
  case RX_PROTOCOL_CRSF:
  case RX_PROTOCOL_IBUS:
  case RX_PROTOCOL_FPORT:
  case RX_PROTOCOL_DSM:
  case RX_PROTOCOL_REDPINE_SERIAL:
  case RX_PROTOCOL_MAVLINK:
    return rx_serial_check();
#endif

#ifdef USE_RX_SPI_FRSKY
  case RX_PROTOCOL_FRSKY_D8:
    return rx_frsky_d8_check();
  case RX_PROTOCOL_FRSKY_D16_FCC:
  case RX_PROTOCOL_FRSKY_D16_LBT:
    return rx_frsky_d16_check();
  case RX_PROTOCOL_REDPINE:
    return rx_redpine_check();
#endif

#ifdef USE_RX_SPI_EXPRESS_LRS
  case RX_PROTOCOL_EXPRESS_LRS:
    return rx_expresslrs_check();
#endif

#ifdef USE_RX_SPI_FLYSKY
  case RX_PROTOCOL_FLYSKY_AFHDS:
    return rx_flysky_afhds_check();
  case RX_PROTOCOL_FLYSKY_AFHDS2A:
    return rx_flysky_afhds2a_check();
#endif

  default:
    return false;
  }
#endif
}

static TickType_t rx_service_deadline() {
#ifdef SIMULATOR
  // Simulator frames arrive via simulator_update, which notifies the IO worker.
  return portMAX_DELAY;
#else
  const rx_protocol_t protocol = state.rx_protocol;
  switch (protocol) {
  case RX_PROTOCOL_SERIAL_AUTO:
  case RX_PROTOCOL_SBUS:
  case RX_PROTOCOL_CRSF:
  case RX_PROTOCOL_IBUS:
  case RX_PROTOCOL_FPORT:
  case RX_PROTOCOL_DSM:
  case RX_PROTOCOL_REDPINE_SERIAL:
  case RX_PROTOCOL_MAVLINK:
    break;

    // SPI radio state machines are time-compared inside their check and have
    // no EXTI to wake the worker; keep the fast poll.
#ifdef USE_RX_SPI_FRSKY
  case RX_PROTOCOL_FRSKY_D8:
  case RX_PROTOCOL_FRSKY_D16_FCC:
  case RX_PROTOCOL_FRSKY_D16_LBT:
  case RX_PROTOCOL_REDPINE:
    return 1;
#endif
#ifdef USE_RX_SPI_EXPRESS_LRS
  case RX_PROTOCOL_EXPRESS_LRS:
    return 1;
#endif
#ifdef USE_RX_SPI_FLYSKY
  case RX_PROTOCOL_FLYSKY_AFHDS:
  case RX_PROTOCOL_FLYSKY_AFHDS2A:
    return 1;
#endif

  default:
    return portMAX_DELAY;
  }

  // Retry any input left by a bounded drain even without another interrupt.
  if (serial_bytes_available(&serial_rx) != 0)
    return 1;

  // Serial transport wakes the worker via serial_rx_notify_from_isr. While
  // autodetect is cycling, its candidate-switch timer needs a periodic wake.
  if (protocol == RX_PROTOCOL_SERIAL_AUTO)
    return pdMS_TO_TICKS(1000);
  // CRSF also advances delayed baud changes and telemetry without RX bytes.
  if (protocol == RX_PROTOCOL_CRSF)
    return 1;
  if (protocol == RX_PROTOCOL_MAVLINK)
    return pdMS_TO_TICKS(200);
  return portMAX_DELAY;
#endif
}

TickType_t rx_update() {
  if (rx_check() && !flags.failsafe_signal_lost) {
    taskENTER_CRITICAL();
    memcpy(rx_mailbox.channels, rx_channels, sizeof(rx_channels));
    rx_mailbox.pending = true;
    taskEXIT_CRITICAL();
    rx_filter_counter++;
  }
  return rx_service_deadline();
}

// Runs once per received frame, not every pass: kept out of the loop and its fast RAM.
__attribute__((noinline)) static void rx_apply_frame() {
  flags.rx_ready = 1;
  rx_apply_stick_scale();
  rx_update_roles();

  state.rx.roll = rx_apply_deadband(state.rx.roll);
  state.rx.pitch = rx_apply_deadband(state.rx.pitch);
  state.rx.yaw = rx_apply_deadband(state.rx.yaw);
}

// Once per sample window, not every pass.
__attribute__((noinline)) static void rx_update_filter_rate(uint32_t rx_filter_delta) {
  const float sample_hz = (float)rx_filter_counter.exchange(0) / ((float)rx_filter_delta / 1000.0f);

  state.rx_filter_hz = rintf(sample_hz * 0.45f);
  rx_filter_start = time_millis();
}

HOT_CODE void rx_process() {
#ifndef SIMULATOR
  // Signal-loss detection stays in Flight even when the IO worker is delayed.
  if (flags.rx_ready && time_micros() - state.rx_frame_time_us > FAILSAFE_DETECT_TIME_US) {
    flags.failsafe_signal_lost = 1;
    state.rx_rssi = 0.0f;
  }
#endif

  taskENTER_CRITICAL();
  const bool have_frame = rx_mailbox.pending;
  if (have_frame)
    memcpy(state.rx_channels, rx_mailbox.channels, sizeof(state.rx_channels));
  rx_mailbox.pending = false;
  taskEXIT_CRITICAL();

  const bool valid_frame = have_frame && !flags.failsafe_signal_lost;
  if (valid_frame)
    rx_apply_frame();

  // Aux mappings only change while disarmed; armed, only a new frame can change the result.
  if (valid_frame || !flags.arm_state)
    rx_update_aux_active(valid_frame);

  const uint32_t rx_filter_delta = (time_millis() - rx_filter_start);
  if (rx_filter_delta > RX_FITER_SAMPLE_TIME)
    rx_update_filter_rate(rx_filter_delta);

  rx_apply_smoothing();
}

void rx_stop() {
  switch (state.rx_protocol) {
#ifdef USE_RX_SPI_EXPRESS_LRS
  case RX_PROTOCOL_EXPRESS_LRS:
    rx_expresslrs_stop();
    break;
#endif

  default:
    break;
  }
}

// Caller holds profile_mutex on the ground. SPI receivers treat cleared bind
// data as unbound; Spektrum receivers bind at the next power-up.
void rx_reset_bind() {
  memset(profile.receiver.bind.raw, 0, BIND_RAW_STORAGE_SIZE);
  if (profile.receiver.protocol == RX_PROTOCOL_DSM)
    profile.receiver.bind.dsm.bind_request = 1;
}
