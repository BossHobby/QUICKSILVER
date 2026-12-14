#include "io/blackbox.h"

#include <atomic>
#include <string.h>

#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>

#include "control/control.h"
#include "control/mission.h"
#include "core/tasks.h"
#include "driver/time.h"
#include "io/blackbox_device.h"
#include "io/gps.h"
#include "io/usb_configurator.h"
#include "rx/crsf.h"
#include "util/cbor_helper.h"
#include "util/util.h"

#ifdef USE_BLACKBOX

#define BLACKBOX_I_FRAME_INTERVAL 32  // Every 32nd frame is an I-frame
#define BLACKBOX_FIELD_ENABLED(flags, field) ((flags) & (1 << (field)))

// Samples Flight can capture ahead of the worker: 8 ms at 1 kHz.
static constexpr uint32_t BLACKBOX_QUEUE_SIZE = 8;

struct blackbox_settings_t {
  uint32_t field_flags;
  uint32_t rate; // Flight loops per sample.
  float looptime; // Microseconds per flight loop.
};

// Flight owns capture timing and fixed recording settings. Debug producers still run
// in the same cooperative loop as Flight.
static struct {
  uint32_t session_id;
  blackbox_settings_t settings;
  uint32_t sequence;
  uint32_t last_loop;
  int16_t debug[BLACKBOX_DEBUG_SIZE];
} capture;

// Flight publishes complete samples at head; Blackbox releases them at tail
// after encoding into the existing writer FIFO. Both count up and wrap. All
// queued samples belong to session_id: Flight changes the session only while
// the queue is empty. Recording == 0 means capture has stopped.
static_assert((BLACKBOX_QUEUE_SIZE & (BLACKBOX_QUEUE_SIZE - 1)) == 0, "head and tail wrap at 2^32");
static_assert(std::atomic<uint32_t>::is_always_lock_free);
static struct {
  blackbox_t frames[BLACKBOX_QUEUE_SIZE];
  profile_t profile; // Copied once per recording, before publishing its first sample.
  uint32_t session_id;
  blackbox_settings_t settings;
  std::atomic<uint32_t> head;
  std::atomic<uint32_t> tail;
  std::atomic<uint32_t> recording;
} queue;

// Blackbox owns the open log and its last successfully encoded frame.
static struct {
  uint32_t session_id;
  blackbox_t previous;
} writer;

SemaphoreHandle_t blackbox_storage_mutex;

static int16_t blackbox_compress_float(float value) {
  const float scaled = value * BLACKBOX_SCALE;
  if (scaled > 32767.0f) {
    return 32767;
  }
  if (scaled < -32768.0f) {
    return -32768;
  }
  return scaled;
}

// Radians to 0.1 degrees: finer than the BLACKBOX_SCALE vec3 resolution of 0.57 degrees.
static void blackbox_compress_angles(compact_vec3_t *out, const vec3_t *in) {
  for (uint32_t i = 0; i < 3; i++)
    out->axis[i] = (int16_t)constrain(in->axis[i] * RADTODEG * 10.0f, -32768.0f, 32767.0f);
}

static void blackbox_compress_vec3(compact_vec3_t *out, const vec3_t *in) {
  out->axis[0] = blackbox_compress_float(in->axis[0]);
  out->axis[1] = blackbox_compress_float(in->axis[1]);
  out->axis[2] = blackbox_compress_float(in->axis[2]);
}

static void blackbox_compress_vec4(compact_vec4_t *out, const vec4_t *in) {
  out->axis[0] = blackbox_compress_float(in->axis[0]);
  out->axis[1] = blackbox_compress_float(in->axis[1]);
  out->axis[2] = blackbox_compress_float(in->axis[2]);
  out->axis[3] = blackbox_compress_float(in->axis[3]);
}

static void blackbox_compress_output(compact_output_t *out, const float in[MOTOR_PIN_MAX]) {
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    out->axis[i] = blackbox_compress_float(in[i]);
  }
}

static cbor_result_t cbor_encode_int16_values(cbor_value_t *enc, const int16_t *values, uint32_t size) {
  cbor_result_t res = CBOR_OK;

  CBOR_CHECK_ERROR(res = cbor_encode_array(enc, size));
  for (uint32_t i = 0; i < size; i++) {
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &values[i]));
  }

  return res;
}

// Helper functions for delta encoding
static inline int16_t delta_int16(int16_t current, int16_t previous) {
  return current - previous;
}

static void compact_vec3_delta(compact_vec3_t *delta, const compact_vec3_t *current, const compact_vec3_t *previous) {
  for (int i = 0; i < 3; i++) {
    delta->axis[i] = delta_int16(current->axis[i], previous->axis[i]);
  }
}

static void compact_vec4_delta(compact_vec4_t *delta, const compact_vec4_t *current, const compact_vec4_t *previous) {
  for (int i = 0; i < 4; i++) {
    delta->axis[i] = delta_int16(current->axis[i], previous->axis[i]);
  }
}

static void compact_output_delta(compact_output_t *delta, const compact_output_t *current, const compact_output_t *previous) {
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    delta->axis[i] = delta_int16(current->axis[i], previous->axis[i]);
  }
}

// Check if vec3 is zero
static bool compact_vec3_is_zero(const compact_vec3_t *vec) {
  return vec->axis[0] == 0 && vec->axis[1] == 0 && vec->axis[2] == 0;
}

// Check if vec4 is zero
static bool compact_vec4_is_zero(const compact_vec4_t *vec) {
  return vec->axis[0] == 0 && vec->axis[1] == 0 && vec->axis[2] == 0 && vec->axis[3] == 0;
}

// Number of values up to the last nonzero one.
static uint32_t delta_length(const int16_t *delta, uint32_t size) {
  while (size > 0 && delta[size - 1] == 0)
    size--;
  return size;
}

static bool compact_output_is_zero(const compact_output_t *output) {
  return delta_length(output->axis, MOTOR_PIN_MAX) == 0;
}

// Check if debug array has changed
static bool compute_and_check_gps_fix_delta(blackbox_gps_fix_t *delta, const blackbox_gps_fix_t *current, const blackbox_gps_fix_t *previous) {
  delta->status = delta_int16(current->status, previous->status);
  delta->satellites = delta_int16(current->satellites, previous->satellites);
  delta->h_acc = delta_int16(current->h_acc, previous->h_acc);
  delta->s_acc = delta_int16(current->s_acc, previous->s_acc);
  delta->rf_noise = delta_int16(current->rf_noise, previous->rf_noise);
  delta->rf_agc = delta_int16(current->rf_agc, previous->rf_agc);
  delta->rf_cw = delta_int16(current->rf_cw, previous->rf_cw);
  delta->trust = delta_int16(current->trust, previous->trust);
  delta->error = delta_int16(current->error, previous->error);
  return delta->status || delta->satellites || delta->h_acc || delta->s_acc || delta->rf_noise || delta->rf_agc || delta->rf_cw ||
         delta->trust || delta->error;
}

static bool compute_and_check_rx_link_delta(blackbox_rx_link_t *delta, const blackbox_rx_link_t *current, const blackbox_rx_link_t *previous) {
  delta->lq = delta_int16(current->lq, previous->lq);
  delta->rssi = delta_int16(current->rssi, previous->rssi);
  delta->snr = delta_int16(current->snr, previous->snr);
  delta->rssi_1 = delta_int16(current->rssi_1, previous->rssi_1);
  delta->rssi_2 = delta_int16(current->rssi_2, previous->rssi_2);
  delta->antenna = delta_int16(current->antenna, previous->antenna);
  delta->rf_mode = delta_int16(current->rf_mode, previous->rf_mode);
  delta->tx_power = delta_int16(current->tx_power, previous->tx_power);
  delta->downlink_rssi = delta_int16(current->downlink_rssi, previous->downlink_rssi);
  delta->downlink_lq = delta_int16(current->downlink_lq, previous->downlink_lq);
  delta->downlink_snr = delta_int16(current->downlink_snr, previous->downlink_snr);
  return delta->lq || delta->rssi || delta->snr || delta->rssi_1 || delta->rssi_2 || delta->antenna || delta->rf_mode ||
         delta->tx_power || delta->downlink_rssi || delta->downlink_lq || delta->downlink_snr;
}

static bool compute_and_check_battery_delta(blackbox_battery_t *delta, const blackbox_battery_t *current, const blackbox_battery_t *previous) {
  delta->voltage = delta_int16(current->voltage, previous->voltage);
  delta->current = delta_int16(current->current, previous->current);
  delta->drawn = delta_int16(current->drawn, previous->drawn);
  return delta->voltage || delta->current || delta->drawn;
}

static bool debug_has_changed(const int16_t *current, const int16_t *previous, uint32_t size) {
  for (uint32_t i = 0; i < size; i++) {
    if (current[i] != previous[i]) {
      return true;
    }
  }
  return false;
}

// Helper function to compute and check if delta should be encoded
static inline bool compute_and_check_vec3_delta(compact_vec3_t *delta, const compact_vec3_t *current, const compact_vec3_t *previous) {
  compact_vec3_delta(delta, current, previous);
  return !compact_vec3_is_zero(delta);
}

static inline bool compute_and_check_vec4_delta(compact_vec4_t *delta, const compact_vec4_t *current, const compact_vec4_t *previous) {
  compact_vec4_delta(delta, current, previous);
  return !compact_vec4_is_zero(delta);
}

static inline bool compute_and_check_output_delta(compact_output_t *delta, const compact_output_t *current, const compact_output_t *previous) {
  compact_output_delta(delta, current, previous);
  return !compact_output_is_zero(delta);
}

// Helper function to encode vec3 field if present in flags
static inline cbor_result_t encode_vec3_field_if_present(cbor_value_t *enc, uint32_t flags, blackbox_field_t field_id, const compact_vec3_t *data) {
  if (flags & (1 << field_id)) {
    return cbor_encode_compact_vec3_t(enc, data);
  }
  return CBOR_OK;
}

// Helper function to encode vec4 field if present in flags
static inline cbor_result_t encode_vec4_field_if_present(cbor_value_t *enc, uint32_t flags, blackbox_field_t field_id, const compact_vec4_t *data) {
  if (flags & (1 << field_id)) {
    return cbor_encode_compact_vec4_t(enc, data);
  }
  return CBOR_OK;
}

// Encode a frame with I-frame/P-frame compression
static bool delta_fits_int32(int32_t current, int32_t previous) {
  const int64_t delta = (int64_t)current - previous;
  return delta >= INT32_MIN && delta <= INT32_MAX;
}

cbor_result_t cbor_encode_blackbox_frame(cbor_value_t *enc, const blackbox_t *current, const blackbox_t *previous, blackbox_frame_type_t frame_type, const uint32_t field_flags) {
  // A dateline crossing or home reset can exceed a signed 32-bit delta.
  if (frame_type == BLACKBOX_FRAME_P) {
    for (unsigned i = 0; i < 2; i++) {
      if (((field_flags & (1 << BBOX_FIELD_POSITION)) && !delta_fits_int32(current->position[i], previous->position[i])) ||
          ((field_flags & (1 << BBOX_FIELD_GPS_HOME)) && !delta_fits_int32(current->gps_home[i], previous->gps_home[i])))
        frame_type = BLACKBOX_FRAME_I;
    }
  }
  CBOR_CHECK_ERROR(cbor_result_t res = cbor_encode_array_indefinite(enc));

  blackbox_t deltas = {0};
  uint32_t encoded_field_flags = field_flags;
  
  // For P-frames, compute deltas and determine which fields to include
  if (frame_type == BLACKBOX_FRAME_P) {
    uint32_t active_fields = 0;
    
    // Check each field and compute deltas only for non-zero changes
    if ((field_flags & (1 << BBOX_FIELD_PID_P_TERM)) && compute_and_check_vec3_delta(&deltas.pid_p_term, &current->pid_p_term, &previous->pid_p_term)) {
      active_fields |= (1 << BBOX_FIELD_PID_P_TERM);
    }
    if ((field_flags & (1 << BBOX_FIELD_PID_I_TERM)) && compute_and_check_vec3_delta(&deltas.pid_i_term, &current->pid_i_term, &previous->pid_i_term)) {
      active_fields |= (1 << BBOX_FIELD_PID_I_TERM);
    }
    if ((field_flags & (1 << BBOX_FIELD_PID_D_TERM)) && compute_and_check_vec3_delta(&deltas.pid_d_term, &current->pid_d_term, &previous->pid_d_term)) {
      active_fields |= (1 << BBOX_FIELD_PID_D_TERM);
    }
    if ((field_flags & (1 << BBOX_FIELD_RX)) && compute_and_check_vec4_delta(&deltas.rx, &current->rx, &previous->rx)) {
      active_fields |= (1 << BBOX_FIELD_RX);
    }
    if ((field_flags & (1 << BBOX_FIELD_SETPOINT)) && compute_and_check_vec4_delta(&deltas.setpoint, &current->setpoint, &previous->setpoint)) {
      active_fields |= (1 << BBOX_FIELD_SETPOINT);
    }
    if ((field_flags & (1 << BBOX_FIELD_ATTITUDE)) && compute_and_check_vec3_delta(&deltas.attitude, &current->attitude, &previous->attitude)) {
      active_fields |= (1 << BBOX_FIELD_ATTITUDE);
    }
    if ((field_flags & (1 << BBOX_FIELD_ACCEL_RAW)) && compute_and_check_vec3_delta(&deltas.accel_raw, &current->accel_raw, &previous->accel_raw)) {
      active_fields |= (1 << BBOX_FIELD_ACCEL_RAW);
    }
    if ((field_flags & (1 << BBOX_FIELD_ACCEL_FILTER)) && compute_and_check_vec3_delta(&deltas.accel_filter, &current->accel_filter, &previous->accel_filter)) {
      active_fields |= (1 << BBOX_FIELD_ACCEL_FILTER);
    }
    if ((field_flags & (1 << BBOX_FIELD_GYRO_RAW)) && compute_and_check_vec3_delta(&deltas.gyro_raw, &current->gyro_raw, &previous->gyro_raw)) {
      active_fields |= (1 << BBOX_FIELD_GYRO_RAW);
    }
    if ((field_flags & (1 << BBOX_FIELD_GYRO_FILTER)) && compute_and_check_vec3_delta(&deltas.gyro_filter, &current->gyro_filter, &previous->gyro_filter)) {
      active_fields |= (1 << BBOX_FIELD_GYRO_FILTER);
    }
    if ((field_flags & (1 << BBOX_FIELD_OUTPUT)) && compute_and_check_output_delta(&deltas.output, &current->output, &previous->output)) {
      active_fields |= (1 << BBOX_FIELD_OUTPUT);
    }
    
    // Check CPU load
    if (field_flags & (1 << BBOX_FIELD_CPU_LOAD)) {
      deltas.cpu_load = current->cpu_load - previous->cpu_load;
      if (deltas.cpu_load != 0) {
        active_fields |= (1 << BBOX_FIELD_CPU_LOAD);
      }
    }
    
    // Check debug array
    if (field_flags & (1 << BBOX_FIELD_DEBUG)) {
      for (uint32_t i = 0; i < BLACKBOX_DEBUG_SIZE; i++) {
        deltas.debug[i] = current->debug[i] - previous->debug[i];
      }
      if (debug_has_changed(current->debug, previous->debug, BLACKBOX_DEBUG_SIZE)) {
        active_fields |= (1 << BBOX_FIELD_DEBUG);
      }
    }

    for (unsigned i = 0; i < 2; i++) {
      if (field_flags & (1 << BBOX_FIELD_POSITION)) {
        deltas.position[i] = current->position[i] - previous->position[i];
        if (deltas.position[i])
          active_fields |= 1 << BBOX_FIELD_POSITION;
      }
      if (field_flags & (1 << BBOX_FIELD_GPS_HOME)) {
        deltas.gps_home[i] = current->gps_home[i] - previous->gps_home[i];
        if (deltas.gps_home[i])
          active_fields |= 1 << BBOX_FIELD_GPS_HOME;
      }
    }
    if (field_flags & (1 << BBOX_FIELD_ALTITUDE)) {
      if (current->altitude != previous->altitude)
        active_fields |= 1 << BBOX_FIELD_ALTITUDE;
    }
    if (field_flags & (1 << BBOX_FIELD_STATE)) {
      deltas.state = current->state - previous->state;
      deltas.aux = current->aux - previous->aux;
      if (deltas.state || deltas.aux)
        active_fields |= 1 << BBOX_FIELD_STATE;
    }
    if ((field_flags & (1 << BBOX_FIELD_GPS_VEL)) && compute_and_check_vec3_delta(&deltas.gps_vel, &current->gps_vel, &previous->gps_vel)) {
      active_fields |= 1 << BBOX_FIELD_GPS_VEL;
    }
    if ((field_flags & (1 << BBOX_FIELD_GPS_FIX)) && compute_and_check_gps_fix_delta(&deltas.gps_fix, &current->gps_fix, &previous->gps_fix)) {
      active_fields |= 1 << BBOX_FIELD_GPS_FIX;
    }
    if ((field_flags & (1 << BBOX_FIELD_RX_LINK)) && compute_and_check_rx_link_delta(&deltas.rx_link, &current->rx_link, &previous->rx_link)) {
      active_fields |= 1 << BBOX_FIELD_RX_LINK;
    }
    if ((field_flags & (1 << BBOX_FIELD_BATTERY)) && compute_and_check_battery_delta(&deltas.battery, &current->battery, &previous->battery)) {
      active_fields |= 1 << BBOX_FIELD_BATTERY;
    }
    if ((field_flags & (1 << BBOX_FIELD_VELOCITY)) && compute_and_check_vec3_delta(&deltas.velocity, &current->velocity, &previous->velocity)) {
      active_fields |= 1 << BBOX_FIELD_VELOCITY;
    }
    encoded_field_flags = active_fields | BLACKBOX_FRAME_TYPE_BIT;
  }
  
  // Encode field flags
  CBOR_CHECK_ERROR(res = cbor_encode_uint32_t(enc, &encoded_field_flags));
  
  // Encode loop and time
  if (frame_type == BLACKBOX_FRAME_I) {
    CBOR_CHECK_ERROR(res = cbor_encode_uint32_t(enc, &current->loop));
    CBOR_CHECK_ERROR(res = cbor_encode_uint32_t(enc, &current->time));
  } else {
    uint32_t loop_delta = current->loop - previous->loop;
    int32_t time_delta = (int32_t)(current->time - previous->time);
    CBOR_CHECK_ERROR(res = cbor_encode_uint32_t(enc, &loop_delta));
    CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &time_delta));
  }

  // Encode all active fields
  const uint32_t active_flags = encoded_field_flags & ~BLACKBOX_FRAME_TYPE_BIT;
  const blackbox_t *source = (frame_type == BLACKBOX_FRAME_I) ? current : &deltas;
  
  // Encode fields if present in active flags
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_PID_P_TERM, &source->pid_p_term));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_PID_I_TERM, &source->pid_i_term));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_PID_D_TERM, &source->pid_d_term));
  CBOR_CHECK_ERROR(res = encode_vec4_field_if_present(enc, active_flags, BBOX_FIELD_RX, &source->rx));
  CBOR_CHECK_ERROR(res = encode_vec4_field_if_present(enc, active_flags, BBOX_FIELD_SETPOINT, &source->setpoint));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_ATTITUDE, &source->attitude));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_ACCEL_RAW, &source->accel_raw));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_ACCEL_FILTER, &source->accel_filter));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_GYRO_RAW, &source->gyro_raw));
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_GYRO_FILTER, &source->gyro_filter));
  // P-frames end both long arrays at their last change: most crafts leave the
  // rest of the output and debug slots unused, and decoders read missing
  // deltas as zero.
  const bool trim = frame_type == BLACKBOX_FRAME_P;
  if (active_flags & (1 << BBOX_FIELD_OUTPUT)) {
    const uint32_t size = trim ? delta_length(source->output.axis, MOTOR_PIN_MAX) : MOTOR_PIN_MAX;
    CBOR_CHECK_ERROR(res = cbor_encode_int16_values(enc, source->output.axis, size));
  }
  
  // CPU load needs special handling for type differences
  if (active_flags & (1 << BBOX_FIELD_CPU_LOAD)) {
    if (frame_type == BLACKBOX_FRAME_I) {
      CBOR_CHECK_ERROR(res = cbor_encode_uint16_t(enc, &current->cpu_load));
    } else {
      int16_t cpu_delta = (int16_t)deltas.cpu_load;
      CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &cpu_delta));
    }
  }

  if (active_flags & (1 << BBOX_FIELD_POSITION)) {
    CBOR_CHECK_ERROR(res = cbor_encode_array(enc, 2));
    for (const int32_t value : source->position) {
      CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &value));
    }
  }
  if (active_flags & (1 << BBOX_FIELD_GPS_HOME)) {
    CBOR_CHECK_ERROR(res = cbor_encode_array(enc, 2));
    for (const int32_t value : source->gps_home) {
      CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &value));
    }
  }
  if (active_flags & (1 << BBOX_FIELD_ALTITUDE)) {
    const int32_t altitude = frame_type == BLACKBOX_FRAME_I
                                 ? current->altitude
                                 : (int32_t)current->altitude - previous->altitude;
    CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &altitude));
  }
  // Fields follow enum order, so state comes after debug.
  if (active_flags & (1 << BBOX_FIELD_DEBUG)) {
    const uint32_t size = trim ? delta_length(source->debug, BLACKBOX_DEBUG_SIZE) : BLACKBOX_DEBUG_SIZE;
    CBOR_CHECK_ERROR(res = cbor_encode_int16_values(enc, source->debug, size));
  }
  if (active_flags & (1 << BBOX_FIELD_STATE)) {
    const int32_t state_word = source->state;
    const int32_t aux = source->aux;
    CBOR_CHECK_ERROR(res = cbor_encode_array(enc, 2));
    CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &state_word));
    CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &aux));
  }
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_GPS_VEL, &source->gps_vel));
  if (active_flags & (1 << BBOX_FIELD_GPS_FIX)) {
    const blackbox_gps_fix_t &fix = source->gps_fix;
    CBOR_CHECK_ERROR(res = cbor_encode_array(enc, 9));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.status));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.satellites));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.h_acc));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.s_acc));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.rf_noise));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.rf_agc));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.rf_cw));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.trust));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &fix.error));
  }
  if (active_flags & (1 << BBOX_FIELD_RX_LINK)) {
    const blackbox_rx_link_t &link = source->rx_link;
    CBOR_CHECK_ERROR(res = cbor_encode_array(enc, 11));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.lq));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.rssi));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.snr));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.rssi_1));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.rssi_2));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.antenna));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.rf_mode));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.tx_power));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.downlink_rssi));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.downlink_lq));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &link.downlink_snr));
  }
  if (active_flags & (1 << BBOX_FIELD_BATTERY)) {
    const blackbox_battery_t &battery = source->battery;
    CBOR_CHECK_ERROR(res = cbor_encode_array(enc, 3));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &battery.voltage));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &battery.current));
    CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &battery.drawn));
  }
  CBOR_CHECK_ERROR(res = encode_vec3_field_if_present(enc, active_flags, BBOX_FIELD_VELOCITY, &source->velocity));
  CBOR_CHECK_ERROR(res = cbor_encode_end_indefinite(enc));
  return res;
}

void blackbox_reset() {
  // Runs before task startup, or during ground-only erase with storage locked.
  queue.session_id = 0;
  queue.settings = {};
  queue.head = 0;
  queue.tail = 0;
  queue.recording = 0;
  capture = {};
  writer = {};
}

void blackbox_init() {
  blackbox_reset();
  blackbox_device_init();

  static StaticSemaphore_t mutex;
  blackbox_storage_mutex = xSemaphoreCreateMutexStatic(&mutex);
  configASSERT(blackbox_storage_mutex);
  thread_start(THREAD_BLACKBOX);
}

void blackbox_set_debug(blackbox_debug_flag_t flag, uint8_t index, int16_t data) {
  if (index >= BLACKBOX_DEBUG_SIZE) {
    return;
  }
  if ((profile.blackbox.debug_flags & flag) != flag) {
    return;
  }

  capture.debug[index] = data;
}

static uint32_t blackbox_rate_div() {
  if (state.looptime_autodetect <= 0.0f || profile.blackbox.sample_rate_hz == 0) {
    return 1;
  }

  const uint32_t loop_hz = 1000000.0f / state.looptime_autodetect;
  const uint32_t rate = loop_hz / profile.blackbox.sample_rate_hz;
  return MAX(1U, rate);
}

static_assert(AUX_FUNCTION_MAX < 32, "aux bits must stay below 2^31 for int32 state deltas");
static_assert(FAILSAFE_PHASE_RECOVERY < 1 << 3);
#if defined(VEHICLE_WING)
static_assert(WING_NAV_MISSION_TAKEOFF < 1 << 4);
static_assert(WING_LAUNCH_ABORTED < 1 << 4);
static_assert(WING_AUTOTRIM_SAVED < 1 << 3);
#elif defined(VEHICLE_MULTI)
static_assert(NAV_STATE_POSHOLD < 1 << 4);
#endif
#ifndef VEHICLE_ROVER
static_assert(MISSION_WAYPOINT_MAX <= 1 << 5);
#endif

static uint32_t blackbox_state_word() {
  uint32_t result = (uint32_t)state.failsafe_phase << BBOX_STATE_FAILSAFE_PHASE_SHIFT;
  if (flags.in_air)
    result |= BBOX_STATE_IN_AIR;
  if (flags.on_ground)
    result |= BBOX_STATE_ON_GROUND;
  if (flags.failsafe)
    result |= BBOX_STATE_FAILSAFE;
  if (flags.failsafe_signal_lost)
    result |= BBOX_STATE_RX_LOST;
  if (flags.lowbatt)
    result |= BBOX_STATE_LOWBATT;
#if defined(VEHICLE_WING)
  if (state.failsafe_owner == FAILSAFE_OWNER_RTH)
    result |= BBOX_STATE_WING_NAV_FAILSAFE;
  result |= (uint32_t)state.wing_nav_state << BBOX_STATE_WING_NAV_SHIFT;
  result |= (uint32_t)state.wing_launch_state << BBOX_STATE_WING_LAUNCH_SHIFT;
  result |= (uint32_t)state.wing_autotrim_state << BBOX_STATE_WING_AUTOTRIM_SHIFT;
#elif defined(VEHICLE_MULTI)
  if (state.nav_state >= NAV_STATE_CLIMB)
    result |= BBOX_STATE_RTH_ACTIVE;
  if (state.failsafe_owner == FAILSAFE_OWNER_RTH)
    result |= BBOX_STATE_RTH_FAILSAFE;
  if (flags.failsafe_hold)
    result |= BBOX_STATE_FAILSAFE_HOLD;
  result |= (uint32_t)state.nav_state << BBOX_STATE_NAV_SHIFT;
#endif
#ifndef VEHICLE_ROVER
  result |= (uint32_t)state.nav_target << BBOX_STATE_NAV_TARGET_SHIFT;
  result |= (uint32_t)state.mission_index << BBOX_STATE_MISSION_INDEX_SHIFT;
#endif
  return result;
}

// Fills a queue slot on logged passes; kept out of line so the per-pass gate
// stays small.
__attribute__((noinline)) static void blackbox_capture_frame() {
  const uint32_t field_flags = capture.settings.field_flags;
  if (queue.session_id != capture.session_id) queue.profile = profile;
  queue.session_id = capture.session_id;
  queue.settings = capture.settings;
  const uint32_t head = queue.head.load(std::memory_order_relaxed);
  blackbox_t &blackbox = queue.frames[head % BLACKBOX_QUEUE_SIZE];
  blackbox.loop = capture.sequence;
  blackbox.time = time_micros();
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_POSITION)) {
    blackbox.position[0] = state.position.lat;
    blackbox.position[1] = state.position.lon;
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_GPS_HOME)) {
    blackbox.gps_home[0] = state.home.lat;
    blackbox.gps_home[1] = state.home.lon;
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_ALTITUDE)) {
    blackbox.altitude = (int16_t)constrain(state.altitude * 10.0f, -32768.0f, 32767.0f);
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_PID_P_TERM)) {
    blackbox_compress_vec3(&blackbox.pid_p_term, &state.pid_p_term);
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_PID_I_TERM)) {
    blackbox_compress_vec3(&blackbox.pid_i_term, &state.pid_i_term);
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_PID_D_TERM)) {
    blackbox_compress_vec3(&blackbox.pid_d_term, &state.pid_d_term);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_RX)) {
    blackbox_compress_vec4(&blackbox.rx, &state.rx);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_SETPOINT)) {
    blackbox.setpoint.roll = blackbox_compress_float(state.setpoint.roll);
    blackbox.setpoint.pitch = blackbox_compress_float(state.setpoint.pitch);
    blackbox.setpoint.yaw = blackbox_compress_float(state.setpoint.yaw);
    blackbox.setpoint.throttle = blackbox_compress_float(state.throttle);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_ATTITUDE)) {
    blackbox_compress_angles(&blackbox.attitude, &state.attitude);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_GYRO_FILTER)) {
    blackbox_compress_vec3(&blackbox.gyro_filter, &state.gyro);
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_GYRO_RAW)) {
    blackbox_compress_vec3(&blackbox.gyro_raw, &state.gyro_raw);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_ACCEL_FILTER)) {
    blackbox_compress_vec3(&blackbox.accel_filter, &state.accel);
  }
  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_ACCEL_RAW)) {
    blackbox_compress_vec3(&blackbox.accel_raw, &state.accel_raw);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_OUTPUT)) {
    blackbox_compress_output(&blackbox.output, state.output);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_CPU_LOAD)) {
    blackbox.cpu_load = state.cpu_load;
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_DEBUG)) {
    memcpy(blackbox.debug, capture.debug, sizeof(blackbox.debug));
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_STATE)) {
    blackbox.state = blackbox_state_word();
    blackbox.aux = state.aux_active;
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_GPS_VEL)) {
    // Logged north, east, down as the receiver reports it.
    const vec3_t gps_vel = {{state.gps_velocity.north, state.gps_velocity.east, -state.gps_velocity.up}};
    blackbox_compress_vec3(&blackbox.gps_vel, &gps_vel);
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_GPS_FIX)) {
    blackbox.gps_fix = {
        .status = (int16_t)((state.gps_health.lock ? BBOX_GPS_LOCK : 0) |
                            (flags.gps_valid ? BBOX_GPS_VALID : 0) |
                            (flags.home_valid ? BBOX_GPS_HOME_VALID : 0) |
                            (flags.gps_glitch ? BBOX_GPS_GLITCH : 0) |
                            (flags.gps_usable ? BBOX_GPS_USABLE : 0) |
                            state.gps_health.jamming << BBOX_GPS_JAMMING_SHIFT |
                            state.gps_health.spoofing << BBOX_GPS_SPOOFING_SHIFT),
        .satellites = state.gps_sats,
        .h_acc = (int16_t)constrain(state.gps_horizontal_accuracy * 100.0f, 0.0f, 32767.0f),
        .s_acc = (int16_t)constrain(state.gps_speed_accuracy * 100.0f, 0.0f, 32767.0f),
        .rf_noise = (int16_t)MIN(gps_status.noise_per_ms, (uint16_t)32767),
        .rf_agc = (int16_t)gps_status.agc_count,
        .rf_cw = gps_status.cw_jamming,
        .trust = (int16_t)(constrain(state.gps_trust, 0.0f, 1.0f) * 100.0f + 0.5f),
        .error = (int16_t)constrain(state.gps_position_error * 100.0f, 0.0f, 32767.0f),
    };
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_RX_LINK)) {
    // IO writes these bytes as frames arrive; a sample may mix two link statistics frames.
    const bool crsf = state.rx_protocol == RX_PROTOCOL_CRSF;
    const uint8_t tx_power = crsf_stats.uplink_tx_power;
    blackbox.rx_link = {
        .lq = (int16_t)(state.rx_rssi + 0.5f),
        .rssi = state.rx_rssi_dbm,
        .snr = state.rx_snr,
        .rssi_1 = (int16_t)(crsf ? -crsf_stats.uplink_rssi_1 : 0),
        .rssi_2 = (int16_t)(crsf ? -crsf_stats.uplink_rssi_2 : 0),
        .antenna = (int16_t)(crsf ? crsf_stats.active_antenna : 0),
        .rf_mode = (int16_t)(crsf ? crsf_stats.rf_mode : 0),
        .tx_power = (int16_t)(crsf && tx_power < CRSF_TX_POWER_MAX ? crsf_tx_power_mw[tx_power] : -1),
        .downlink_rssi = (int16_t)(crsf ? -crsf_stats.downlink_rssi : 0),
        .downlink_lq = (int16_t)(crsf ? crsf_stats.downlink_link_quality : 0),
        .downlink_snr = (int16_t)(crsf ? crsf_stats.downlink_snr : 0),
    };
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_BATTERY)) {
    // IO writes these; a sample may mix two battery passes.
    blackbox.battery = {
        .voltage = blackbox_compress_float(state.vbat),
        .current = blackbox_compress_float(state.ibat * 0.001f),
        .drawn = (int16_t)constrain(state.ibat_drawn, 0.0f, 32767.0f),
    };
  }

  if (BLACKBOX_FIELD_ENABLED(field_flags, BBOX_FIELD_VELOCITY)) {
    blackbox_compress_vec3(&blackbox.velocity, &state.velocity);
  }

  queue.head.store(head + 1, std::memory_order_release);
  xTaskNotifyGive(threads[THREAD_BLACKBOX].handle);
}

// Runs once when recording starts; out of line from the per-pass gate.
COLD_CODE static void blackbox_start_session() {
  // Session metadata stays fixed, including when the worker is delayed.
  if (++capture.session_id == 0) {
    ++capture.session_id;
  }
  capture.settings.field_flags = profile.blackbox.field_flags;
  capture.settings.rate = blackbox_rate_div();
  capture.settings.looptime = state.looptime_autodetect;
  capture.sequence = 0;
  capture.last_loop = state.loop_counter;
  queue.recording.store(capture.session_id, std::memory_order_release);
  xTaskNotifyGive(threads[THREAD_BLACKBOX].handle);
}

void blackbox_capture() {
  const bool requested = (target_info.features & FEATURE_BLACKBOX) && flags.arm_state && rx_aux_on(AUX_BLACKBOX);
  if (!requested) {
    if (queue.recording.load(std::memory_order_relaxed) != 0) {
      queue.recording.store(0, std::memory_order_release);
      xTaskNotifyGive(threads[THREAD_BLACKBOX].handle);
    }
    return;
  }
  if (queue.recording.load(std::memory_order_relaxed) == 0) {
    if (!flags.turtle_ready)
      blackbox_start_session();
    return;
  }
  if ((uint32_t)(state.loop_counter - capture.last_loop) < capture.settings.rate) {
    return;
  }
  capture.last_loop = state.loop_counter;
  // Count attempts so a full queue leaves a visible sequence gap.
  capture.sequence++;
  const uint32_t queued = queue.head.load(std::memory_order_relaxed) - queue.tail.load(std::memory_order_acquire);
  // The worker reads the session's settings and profile until it has encoded
  // the last sample, so a new session waits for an empty queue.
  if (queued >= (queue.session_id == capture.session_id ? BLACKBOX_QUEUE_SIZE : 1)) {
    return;
  }
  blackbox_capture_frame();
}

static uint32_t blackbox_queued() {
  return queue.head.load(std::memory_order_acquire) - queue.tail.load(std::memory_order_relaxed);
}

static void blackbox_encode_next() {
  const uint32_t tail = queue.tail.load(std::memory_order_relaxed);
  const blackbox_t &frame = queue.frames[tail % BLACKBOX_QUEUE_SIZE];
  const blackbox_frame_type_t frame_type = (writer.previous.loop == 0 || frame.loop % BLACKBOX_I_FRAME_INTERVAL == 0) ?
                                              BLACKBOX_FRAME_I : BLACKBOX_FRAME_P;
  if (blackbox_device_write_frame(queue.settings.field_flags, &frame, &writer.previous, frame_type)) {
    writer.previous = frame;
  }
  // A rejected write is a dropped frame. Keep the last successful delta base.
  queue.tail.store(tail + 1, std::memory_order_release);
}

void blackbox_update(TickType_t &wait) {
  mutex_guard_t guard(blackbox_storage_mutex);
  // Keep storage progressing even when no new sample is available. Once a log
  // is open, its writer FIFO can accept samples while device I/O is busy.
  const bool storage_ready = blackbox_device_update(wait);
  const uint32_t queued = blackbox_queued();
  if (queued == 0) {
    // Recheck after observing stop, in case the producer just published its
    // final sample. Finalization must follow encoding that sample.
    if (storage_ready && writer.session_id != 0 && queue.recording.load(std::memory_order_acquire) != writer.session_id &&
        blackbox_queued() == 0) {
      blackbox_device_finish();
      writer.session_id = 0;
      wait = 0;
    }
    return;
  }

  if (writer.session_id != queue.session_id) {
    if (!storage_ready) {
      return;
    }
    if (writer.session_id != 0) {
      blackbox_device_finish();
      writer.session_id = 0;
      wait = 0;
      return;
    }
    if (!blackbox_device_restart(queue.settings.field_flags, queue.settings.rate, queue.settings.looptime, &queue.profile)) {
      return;
    }
    writer.session_id = queue.session_id;
    writer.previous = {};
    wait = 0;
  }

  // Catch up with everything captured while other workers ran. Samples that
  // arrive meanwhile have notified the next pass, so the pass stays bounded.
  for (uint32_t i = 0; i < queued; i++)
    blackbox_encode_next();

  // An idle backend can consume the new bytes under this same ownership.
  // Bound the pass to one extra service call; hardware waits and software
  // continuation deadlines retain the normal yield boundary.
  if (wait == portMAX_DELAY)
    blackbox_device_update(wait);
}

void blackbox_thread(void *) {
  TickType_t wait = 0;
  for (;;) {
    // A pending notification can satisfy even a timed wait immediately.
    // Share every pass with ready workers, including those completion bursts.
    taskYIELD();
    ulTaskNotifyTake(pdTRUE, wait);
    blackbox_update(wait);
  }
}

#else
void blackbox_init() { thread_start(THREAD_BLACKBOX); }
void blackbox_reset() {}
void blackbox_set_debug(blackbox_debug_flag_t flag, uint8_t index, int16_t data) {}
void blackbox_capture() {}
void blackbox_thread(void *) {
  for (;;) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
}
#endif
