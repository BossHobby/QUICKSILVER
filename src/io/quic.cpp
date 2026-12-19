#include "quic.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "control/control.h"
#include "control/mission.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/sixaxis.h"
#ifdef VEHICLE_WING
#include "control/wing/airspeed.h"
#include "control/wing/control.h"
#endif
#include "core/debug.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/tasks.h"
#include "driver/motor.h"
#ifdef USE_DSHOT_BITBANG
#include "driver/motor_dshot.h"
#endif
#include "driver/osd/osd.h"
#include "driver/osd/max7456.h"
#include "driver/reset.h"
#include "driver/serial.h"
#include "driver/serial_4way.h"
#include "driver/serial_esc.h"
#include "driver/servo.h"
#include "driver/time.h"
#include "driver/usb.h"
#include "io/blackbox_device.h"
#include "io/gps.h"
#include "io/usb_configurator.h"
#include "io/vtx.h"
#include "osd/render.h"
#include "rx/rx_serial.h"
#include "util/cbor_helper.h"
#include "util/lzss.h"

#define ENCODE_BUFFER_SIZE 8192

// Short replies do not gain enough to be worth compressing.
static constexpr uint32_t QUIC_COMPRESS_MIN = 64;

#define quic_errorf(cmd, args...) quic_send_strf(quic, cmd, QUIC_FLAG_ERROR, args)

// Replies are framed here: the header precedes the encoded payload so each
// frame is sent in one call. quic_process() allocates it for the duration of
// one request, so it costs no RAM between configurator sessions.
static uint8_t *frame_encode_buffer = NULL;
static uint8_t *encode_buffer = NULL;

#define check_cbor_error(cmd)               \
  if (res < CBOR_OK) {                      \
    quic_errorf(cmd, "CBOR ERROR %d", res); \
    return;                                 \
  }

static cbor_result_t cbor_encode_motor_test_t(cbor_value_t *enc, const motor_test_t *b) {
  CBOR_CHECK_ERROR(cbor_result_t res = cbor_encode_map_indefinite(enc));

  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "active"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &b->active));

  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "value"));
  CBOR_CHECK_ERROR(res = cbor_encode_float_array(enc, b->value, MOTOR_PIN_MAX));

  CBOR_CHECK_ERROR(res = cbor_encode_end_indefinite(enc));

  return res;
}

static void quic_write_header(uint8_t *frame, quic_command cmd, quic_flag flag, uint32_t len, bool compressed = false) {
  frame[0] = QUIC_MAGIC;
  frame[1] = (cmd & QUIC_HEADER_CMD_MASK) |
             ((flag << QUIC_HEADER_FLAG_SHIFT) & QUIC_HEADER_FLAG_MASK) |
             (compressed ? QUIC_HEADER_COMPRESSED : 0);
  frame[2] = (len >> 8) & 0xFF;
  frame[3] = len & 0xFF;
}

static void quic_send_header(quic_t *quic, quic_command cmd, quic_flag flag, uint32_t len, bool compressed = false) {
  uint8_t header[QUIC_HEADER_LEN];
  quic_write_header(header, cmd, flag, len, compressed);

  if (quic->send) {
    quic->send(header, QUIC_HEADER_LEN, quic->priv_data);
  }
}

// Compressed output is batched before reaching the transport. Only the USB
// thread, or the fault loop in its place, sends QUIC replies.
static struct {
  quic_t *quic;
  uint32_t size;
  uint8_t data[64];
} compress_chunk;

static void quic_compress_flush() {
  if (compress_chunk.size && compress_chunk.quic->send)
    compress_chunk.quic->send(compress_chunk.data, compress_chunk.size, compress_chunk.quic->priv_data);
  compress_chunk.size = 0;
}

static void quic_compress_emit(const uint8_t *data, uint32_t len, void *) {
  if (compress_chunk.size + len > sizeof(compress_chunk.data))
    quic_compress_flush();
  memcpy(compress_chunk.data + compress_chunk.size, data, len);
  compress_chunk.size += len;
}

// Sends the reply compressed when the requester accepts it and compression
// saves space. The first pass sizes the stream for the header, the second
// streams it, so no output buffer is needed.
static bool quic_send_compressed(quic_t *quic, quic_command cmd, quic_flag flag, const uint8_t *data, uint32_t len) {
  if (!quic->compress || flag != QUIC_FLAG_NONE || len <= QUIC_COMPRESS_MIN)
    return false;

  uint16_t *table = (uint16_t *)malloc(LZSS_HASH_SIZE * sizeof(uint16_t));
  if (table == NULL)
    return false;

  const uint32_t size = lzss_encode(data, len, table, NULL, NULL);
  if (size < len) {
    quic_send_header(quic, cmd, flag, size, true);
    compress_chunk.quic = quic;
    lzss_encode(data, len, table, quic_compress_emit, NULL);
    quic_compress_flush();
  }
  free(table);
  return size < len;
}

// A payload must be preceded by QUIC_HEADER_LEN writable bytes, as
// encode_buffer and quic_send_str() provide.
static void quic_send(quic_t *quic, quic_command cmd, quic_flag flag, uint8_t *data, uint32_t len) {
  if (len == 0) {
    quic_send_header(quic, cmd, flag, 0);
    return;
  }
  if (quic_send_compressed(quic, cmd, flag, data, len))
    return;

  uint8_t *frame = data - QUIC_HEADER_LEN;
  quic_write_header(frame, cmd, flag, len);

  if (quic->send) {
    quic->send(frame, QUIC_HEADER_LEN + len, quic->priv_data);
  }
}

static constexpr uint32_t QUIC_STR_BUF_SIZE = 256;

cbor_result_t quic_send_str(quic_t *quic, quic_command cmd, quic_flag flag, const char *str) {
  uint8_t frame[QUIC_HEADER_LEN + QUIC_STR_BUF_SIZE];
  uint8_t *buffer = frame + QUIC_HEADER_LEN;

  cbor_value_t enc;
  cbor_encoder_init(&enc, buffer, QUIC_STR_BUF_SIZE);

  cbor_result_t res = cbor_encode_str(&enc, str);
  if (res < CBOR_OK) {
    return res;
  }
  quic_send(quic, cmd, flag, buffer, cbor_encoder_len(&enc));
  return res;
}

static cbor_result_t quic_send_strf(quic_t *quic, quic_command cmd, quic_flag flag, const char *fmt, ...) {
  char str[QUIC_STR_BUF_SIZE - 8];

  va_list args;
  va_start(args, fmt);
  vsnprintf(str, sizeof(str), fmt, args);
  va_end(args);
  return quic_send_str(quic, cmd, flag, str);
}

COLD_CODE static void get_quic(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_values value = QUIC_VAL_INVALID;
  res = cbor_decode_member(dec, &value, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_GET);

  res = cbor_encode_member(&enc, &value, cbor_encode_uint8_t);
  check_cbor_error(QUIC_CMD_GET);

  switch (value) {
  case QUIC_VAL_PROFILE: {
    res = cbor_encode_profile_t(&enc, &profile);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
  case QUIC_VAL_DEFAULT_PROFILE: {
    // Resolve the defaults into a temporary profile with an explicit heap
    // lifetime, mirroring the allocation pattern of the surrounding USB
    // handler; the live global profile is never modified.
    profile_t *resolved_defaults = (profile_t *)malloc(sizeof(profile_t));
    if (resolved_defaults == NULL) {
      quic_errorf(QUIC_CMD_GET, "DEFAULT PROFILE ALLOC FAILED");
      break;
    }
    profile_set_defaults(resolved_defaults);
    target_defaults_apply(resolved_defaults);

    res = cbor_encode_profile_t(&enc, resolved_defaults);
    free(resolved_defaults);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
  case QUIC_VAL_INFO:
    res = cbor_encode_target_info_t(&enc, &target_info);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  case QUIC_VAL_STATE:
    res = cbor_encode_control_state_t(&enc, &state);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  case QUIC_VAL_PID_RATE_PRESETS:
    res = cbor_encode_array(&enc, pid_rate_presets_count);
    check_cbor_error(QUIC_CMD_GET);
    for (uint32_t i = 0; i < pid_rate_presets_count; i++) {
      res = cbor_encode_pid_rate_preset_t(&enc, &pid_rate_presets[i]);
      check_cbor_error(QUIC_CMD_GET);
    }

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
#ifdef USE_VTX
  case QUIC_VAL_VTX_SETTINGS:
    res = cbor_encode_vtx_status_t(&enc, &vtx_actual);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
#endif
#ifdef DEBUG
  case QUIC_VAL_PERF_COUNTERS: {
    // Cooperative task counters are retired; preserve the array response.
    res = cbor_encode_array(&enc, 0);
    check_cbor_error(QUIC_CMD_GET);
    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
#endif
  case QUIC_VAL_BLACKBOX_PRESETS: {
    res = cbor_encode_array(&enc, blackbox_presets_count);
    check_cbor_error(QUIC_CMD_GET);
    for (uint32_t i = 0; i < blackbox_presets_count; i++) {
      res = cbor_encode_blackbox_preset_t(&enc, &blackbox_presets[i]);
      check_cbor_error(QUIC_CMD_GET);
    }

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
  case QUIC_VAL_TARGET: {
    res = cbor_encode_target_t(&enc, &target);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
#ifdef USE_GPS
  case QUIC_VAL_GPS_STATUS: {
    res = cbor_encode_gps_status_t(&enc, &gps_status);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
#endif
  case QUIC_VAL_OSD_SCREEN: {
    res = cbor_encode_osd_screen_t(&enc, &osd_screen);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_GET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
  default:
    quic_errorf(QUIC_CMD_GET, "INVALID VALUE %d", value);
    break;
  }
}

COLD_CODE static void set_quic(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_values value = QUIC_VAL_INVALID;
  res = cbor_decode_member(dec, &value, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_SET);

  res = cbor_encode_member(&enc, &value, cbor_encode_uint8_t);
  check_cbor_error(QUIC_CMD_SET);

  switch (value) {
  case QUIC_VAL_PROFILE: {
    res = cbor_decode_profile_t(dec, &profile);
    // Decoding can update fields before reporting a malformed profile.
    output_masks_update();
    pid_rates_update();
    sixaxis_orientation_update();
    control_filter_update(true);
#ifdef USE_DSHOT_BITBANG
    dshot_refresh_timing();
#endif
    check_cbor_error(QUIC_CMD_SET);

    flash_save();
#ifdef VEHICLE_WING
    wing_save_cancel(WING_SAVE_CRUISE_SPEED | WING_SAVE_PITOT_SCALE | WING_SAVE_PITOT_ZERO);
    wing_airspeed_mark_saved();
#endif

    servo_stop();
    servo_init();

    osd_exit();

    res = cbor_encode_profile_t(&enc, &profile);
    check_cbor_error(QUIC_CMD_SET);

    quic_send(quic, QUIC_CMD_SET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
  case QUIC_VAL_TARGET: {
    // Drivers, DMA ISRs and workers keep reading the target they were
    // initialized from, so persist the new one from a copy and boot into it.
    target_t *pending = (target_t *)calloc(1, sizeof(target_t));
    if (pending == NULL) {
      quic_errorf(QUIC_CMD_SET, "TARGET ALLOC FAILED");
      break;
    }
    res = cbor_decode_target_t(dec, pending);
    if (res >= CBOR_OK)
      res = cbor_encode_target_t(&enc, pending);
    if (res >= CBOR_OK)
      flash_save(pending);
    free(pending);
    check_cbor_error(QUIC_CMD_SET);

    quic_send(quic, QUIC_CMD_SET, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    time_delay_ms(100);
    system_reset();
    break;
  }
  default:
    quic_errorf(QUIC_CMD_SET, "INVALID VALUE %d", value);
    break;
  }
}

COLD_CODE static void process_blackbox(quic_t *quic, cbor_value_t *dec, bool fault_mode) {
  if (!fault_mode && (flags.arm_state || flags.in_air)) {
    quic_errorf(QUIC_CMD_BLACKBOX, "DISARM BEFORE ACCESSING LOGS");
    return;
  }
#ifdef USE_BLACKBOX
  mutex_guard_t guard(blackbox_storage_mutex, !fault_mode);
#endif
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_blackbox_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_BLACKBOX);

  switch (cmd) {
#ifdef USE_BLACKBOX
  case QUIC_BLACKBOX_RESET:
    // Disarming enables USB before the storage worker necessarily finishes.
    // Let it finish the active transaction before replacing its directory.
    if (!blackbox_device_ready() || ring_buffer_available(&blackbox_encode_buffer) != 0) {
      quic_errorf(QUIC_CMD_BLACKBOX, "BLACKBOX BUSY");
      break;
    }
    blackbox_device_reset();
    quic_send(quic, QUIC_CMD_BLACKBOX, QUIC_FLAG_NONE, NULL, 0);
    break;
  case QUIC_BLACKBOX_LIST: {
    res = cbor_encode_map_indefinite(&enc);
    check_cbor_error(QUIC_CMD_BLACKBOX);

    res = cbor_encode_str(&enc, "flash_size");
    check_cbor_error(QUIC_CMD_BLACKBOX);
    const uint32_t size_in_kb = blackbox_bounds.total_size / 1024;
    res = cbor_encode_uint32_t(&enc, &size_in_kb);
    check_cbor_error(QUIC_CMD_BLACKBOX);

    res = cbor_encode_str(&enc, "file_num");
    check_cbor_error(QUIC_CMD_BLACKBOX);
    res = cbor_encode_uint8_t(&enc, &blackbox_device_header.file_num);
    check_cbor_error(QUIC_CMD_BLACKBOX);

    res = cbor_encode_str(&enc, "files");
    check_cbor_error(QUIC_CMD_BLACKBOX);
    res = cbor_encode_array(&enc, blackbox_device_header.file_num);
    check_cbor_error(QUIC_CMD_BLACKBOX);

    for (uint8_t i = 0; i < blackbox_device_header.file_num; i++) {
      res = cbor_encode_blackbox_device_file_t(&enc, &blackbox_device_header.files[i]);
      check_cbor_error(QUIC_CMD_BLACKBOX);
    }

    res = cbor_encode_end_indefinite(&enc);
    check_cbor_error(QUIC_CMD_BLACKBOX);

    quic_send(quic, QUIC_CMD_BLACKBOX, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
  case QUIC_BLACKBOX_GET: {
    uint8_t file_index;
    res = cbor_decode_uint8_t(dec, &file_index);
    check_cbor_error(QUIC_CMD_BLACKBOX);

    if (!blackbox_device_ready() || ring_buffer_available(&blackbox_encode_buffer) != 0) {
      quic_errorf(QUIC_CMD_BLACKBOX, "BLACKBOX BUSY");
      break;
    }

    if (blackbox_device_header.file_num > file_index) {
      const blackbox_device_file_t *file = &blackbox_device_header.files[file_index];

      uint32_t offset = 0;
      while (offset < file->size) {
        const uint32_t size = MIN(file->size - offset, ENCODE_BUFFER_SIZE);

        blackbox_device_read(file_index, offset, encode_buffer, size);
        quic_send(quic, QUIC_CMD_BLACKBOX, QUIC_FLAG_STREAMING, encode_buffer, size);

        offset += size;
      }
    }

    quic_send_header(quic, QUIC_CMD_BLACKBOX, QUIC_FLAG_STREAMING, 0);
    break;
  }
#endif
  default:
    quic_errorf(QUIC_CMD_BLACKBOX, "INVALID CMD %d", cmd);
    break;
  }
}

COLD_CODE static void process_motor_test(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_motor_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_MOTOR);

  switch (cmd) {
  case QUIC_MOTOR_TEST_STATUS:
    res = cbor_encode_motor_test_t(&enc, &motor_test);
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;

  case QUIC_MOTOR_TEST_ENABLE:
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
#if defined(VEHICLE_ROVER) || defined(VEHICLE_WING)
      motor_test.value[i] = 0.0f;
#else
      motor_test.value[i] = MOTOR_OFF;
#endif
    }
    motor_test.active = 1;

    res = cbor_encode_uint8_t(&enc, &motor_test.active);
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;

  case QUIC_MOTOR_TEST_DISABLE:
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
#if defined(VEHICLE_ROVER) || defined(VEHICLE_WING)
      motor_test.value[i] = 0.0f;
#else
      motor_test.value[i] = MOTOR_OFF;
#endif
    }
    motor_test.active = 0;

    res = cbor_encode_uint8_t(&enc, &motor_test.active);
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;

  case QUIC_MOTOR_TEST_SET_VALUE: {
    float values[MOTOR_PIN_MAX] = {};
    res = cbor_decode_float_array(dec, values, MOTOR_PIN_MAX);
    check_cbor_error(QUIC_CMD_MOTOR);

    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
#if defined(VEHICLE_ROVER) || defined(VEHICLE_WING)
      motor_test.value[i] = values[i];
#else
      if (values[i] == 0.0f) {
        motor_test.value[i] = MOTOR_OFF;
      } else {
        motor_test.value[i] = values[i];
      }
#endif
    }

    res = cbor_encode_float_array(&enc, motor_test.value, MOTOR_PIN_MAX);
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }

  case QUIC_MOTOR_SET_DIRECTION: {
    if (flags.arm_state) {
      quic_errorf(QUIC_CMD_MOTOR, "ARMED");
      break;
    }

    uint8_t index = MOTOR_PIN_MAX;
    res = cbor_decode_uint8_t(dec, &index);
    check_cbor_error(QUIC_CMD_MOTOR);

    uint8_t direction = 0;
    res = cbor_decode_uint8_t(dec, &direction);
    check_cbor_error(QUIC_CMD_MOTOR);

    if (direction != MOTOR_FORWARD && direction != MOTOR_REVERSE) {
      quic_errorf(QUIC_CMD_MOTOR, "INVALID DIRECTION %d", direction);
      break;
    }

    if (!motor_configure_direction(index, static_cast<motor_direction_t>(direction))) {
      quic_errorf(QUIC_CMD_MOTOR, "MOTOR DIRECTION FAILED");
      break;
    }

    res = cbor_encode_str(&enc, "OK");
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
    break;
  }
#ifdef USE_SERIAL_4WAY
  case QUIC_MOTOR_ESC4WAY_IF: {
    uint8_t count = serial_4way_init();

    res = cbor_encode_uint8_t(&enc, &count);
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_EXIT, encode_buffer, cbor_encoder_len(&enc));

    serial_4way_process();
    break;
  }
  case QUIC_MOTOR_SERIAL: {
    uint8_t index = 4;
    res = cbor_decode_uint8_t(dec, &index);
    check_cbor_error(QUIC_CMD_MOTOR);

    if (index >= 4) {
      quic_errorf(QUIC_CMD_MOTOR, "INVALID INDEX %d", index);
      break;
    }

    res = cbor_encode_uint8_t(&enc, &index);
    check_cbor_error(QUIC_CMD_MOTOR);

    uint32_t baud = 0;
    res = cbor_decode_uint32_t(dec, &baud);
    check_cbor_error(QUIC_CMD_MOTOR);

    quic_send(quic, QUIC_CMD_MOTOR, QUIC_FLAG_EXIT, encode_buffer, cbor_encoder_len(&enc));

    serial_esc_process(index, baud);
    break;
  }
#endif
  default:
    quic_errorf(QUIC_CMD_MOTOR, "INVALID CMD %d", cmd);
    break;
  }
}

static void process_osd(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_osd_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_OSD);

  uint16_t index;
  res = cbor_decode_uint16_t(dec, &index);
  check_cbor_error(QUIC_CMD_OSD);

  switch (cmd) {
#if defined(USE_MAX7456) || defined(USE_VIDEO_OSD)
  case QUIC_OSD_READ_CHAR: {
    uint8_t font[54];
    osd_read_character(index, font, 54);
    res = cbor_encode_bstr(&enc, font, 54);
    check_cbor_error(QUIC_CMD_GET);

    quic_send(quic, QUIC_CMD_OSD, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));

    osd_exit();
    break;
  }
  case QUIC_OSD_WRITE_CHAR: {
    uint32_t len = 54;
    const uint8_t *ptr = NULL;

    res = cbor_decode_bstr(dec, &ptr, &len);
    check_cbor_error(QUIC_CMD_OSD);
    if (len < 54) {
      quic_errorf(QUIC_CMD_OSD, "INVALID FONT SIZE %u", len);
      break;
    }
    osd_write_character(index, ptr, 54);

    res = cbor_encode_str(&enc, "OK");
    check_cbor_error(QUIC_CMD_OSD);

    quic_send(quic, QUIC_CMD_OSD, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));

    osd_exit();
    break;
  }
#endif
  default:
    quic_errorf(QUIC_CMD_OSD, "INVALID CMD %d", cmd);
    break;
  };
}

COLD_CODE static void process_serial(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_serial_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_SERIAL);

  switch (cmd) {
  case QUIC_SERIAL_ENABLE: {
    serial_ports_t port = SERIAL_PORT_INVALID;
    res = cbor_decode_member(dec, &port, cbor_decode_uint8_t);
    check_cbor_error(QUIC_CMD_SERIAL);

    uint32_t baudrate = 0;
    res = cbor_decode_uint32_t(dec, &baudrate);
    check_cbor_error(QUIC_CMD_SERIAL);

    uint8_t half_duplex = 0;
    res = cbor_decode_uint8_t(dec, &half_duplex);

    uint8_t stop_bits = 1;
    res = cbor_decode_uint8_t(dec, &stop_bits);

    res = cbor_encode_member(&enc, &port, cbor_encode_uint8_t);
    check_cbor_error(QUIC_CMD_SERIAL);

    quic_send(quic, QUIC_CMD_SERIAL, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));

    usb_serial_passthrough(port, baudrate, stop_bits, half_duplex);
    break;
  }

  default:
    quic_errorf(QUIC_CMD_SERIAL, "INVALID CMD %d", cmd);
    break;
  }
}

COLD_CODE static void process_rx(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  quic_rx_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_RX);

  switch (cmd) {
  case QUIC_RX_BIND:
#ifdef USE_RX_SERIAL
    if (state.rx_protocol == RX_PROTOCOL_CRSF) {
      if (rx_serial_crsf_bind()) {
        quic_send(quic, QUIC_CMD_RX, QUIC_FLAG_NONE, NULL, 0);
      } else {
        quic_errorf(QUIC_CMD_RX, "CRSF RX NOT ACTIVE");
      }
    } else {
      quic_errorf(QUIC_CMD_RX, "CRSF RX NOT SELECTED");
    }
#else
    quic_errorf(QUIC_CMD_RX, "CRSF RX NOT SUPPORTED");
#endif
    break;

  default:
    quic_errorf(QUIC_CMD_RX, "INVALID CMD %d", cmd);
    break;
  }
}

COLD_CODE static void process_mission(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_mission_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_MISSION);

  if (cmd != QUIC_MISSION_GET && (flags.arm_state || flags.in_air)) {
    quic_errorf(QUIC_CMD_MISSION, "ARMED");
    return;
  }

  switch (cmd) {
  case QUIC_MISSION_GET:
    break;
  case QUIC_MISSION_SET: {
    // Decode into a heap copy so a rejected upload leaves the stored mission.
    mission_t *uploaded = (mission_t *)calloc(1, sizeof(mission_t));
    if (uploaded == NULL) {
      quic_errorf(QUIC_CMD_MISSION, "MISSION ALLOC FAILED");
      return;
    }
    res = cbor_decode_mission_t(dec, uploaded);
    const bool valid = res >= CBOR_OK && mission_valid(uploaded);
    if (valid)
      mission = *uploaded;
    free(uploaded);
    check_cbor_error(QUIC_CMD_MISSION);
    if (!valid) {
      quic_errorf(QUIC_CMD_MISSION, "INVALID MISSION");
      return;
    }
    flash_save();
    mission_save_clear();
    break;
  }
  case QUIC_MISSION_CLEAR:
    mission = {};
    flash_save();
    mission_save_clear();
    break;
  default:
    quic_errorf(QUIC_CMD_MISSION, "INVALID CMD %d", cmd);
    return;
  }

  // Every command replies with the stored mission.
  res = cbor_encode_mission_t(&enc, &mission);
  check_cbor_error(QUIC_CMD_MISSION);

  quic_send(quic, QUIC_CMD_MISSION, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
}

COLD_CODE static void process_airspeed(quic_t *quic, cbor_value_t *dec) {
  cbor_result_t res = CBOR_OK;

  cbor_value_t enc;
  cbor_encoder_init(&enc, encode_buffer, ENCODE_BUFFER_SIZE);

  quic_airspeed_command cmd;
  res = cbor_decode_member(dec, &cmd, cbor_decode_uint8_t);
  check_cbor_error(QUIC_CMD_AIRSPEED);

  switch (cmd) {
  case QUIC_AIRSPEED_ZERO_GET:
    break;
  case QUIC_AIRSPEED_ZERO_MEASURE:
    if (flags.arm_state) {
      quic_errorf(QUIC_CMD_AIRSPEED, "ARMED");
      return;
    }
    if (target_info.airspeed_id == AIRSPEED_SENSOR_NONE) {
      quic_errorf(QUIC_CMD_AIRSPEED, "NO AIRSPEED SENSOR");
      return;
    }
    // The driver measures the zero again at the next still window and wing
    // control stores it.
    flash_storage.airspeed_zero_sensor = AIRSPEED_SENSOR_NONE;
    break;
  default:
    quic_errorf(QUIC_CMD_AIRSPEED, "INVALID CMD %d", cmd);
    return;
  }

  // Every command replies with the stored zero; sensor is none until one is measured.
  const float zero = flash_storage.airspeed_zero / AIRSPEED_ZERO_SCALE;
  res = cbor_encode_map_indefinite(&enc);
  check_cbor_error(QUIC_CMD_AIRSPEED);
  res = cbor_encode_str(&enc, "sensor");
  check_cbor_error(QUIC_CMD_AIRSPEED);
  res = cbor_encode_uint8_t(&enc, &flash_storage.airspeed_zero_sensor);
  check_cbor_error(QUIC_CMD_AIRSPEED);
  res = cbor_encode_str(&enc, "zero");
  check_cbor_error(QUIC_CMD_AIRSPEED);
  res = cbor_encode_float(&enc, &zero);
  check_cbor_error(QUIC_CMD_AIRSPEED);
  res = cbor_encode_end_indefinite(&enc);
  check_cbor_error(QUIC_CMD_AIRSPEED);

  quic_send(quic, QUIC_CMD_AIRSPEED, QUIC_FLAG_NONE, encode_buffer, cbor_encoder_len(&enc));
}

COLD_CODE bool quic_process(quic_t *quic, uint8_t *data, uint32_t size, bool fault_mode) {
  if (size < 4) {
    return false;
  }

  if (data[0] != QUIC_MAGIC) {
    quic_errorf(QUIC_CMD_INVALID, "INVALID MAGIC %d", data[0]);
    return true;
  }

  const uint8_t cmd = data[1] & QUIC_HEADER_CMD_MASK;
  if (cmd == QUIC_CMD_INVALID) {
    quic_errorf(QUIC_CMD_INVALID, "INVALID CMD %d", cmd);
    return true;
  }

  const uint16_t payload_size = (uint16_t)data[2] << 8 | data[3];
  if (size < (payload_size + static_cast<uint32_t>(QUIC_HEADER_LEN))) {
    return false;
  }

  // USB and CRSF requests are served by the USB thread. Receive the whole
  // request before excluding ground Flight; the fault loop runs with
  // scheduling suspended. Read-only GET and MISSION_GET remain allowed armed.
  mutex_guard_t configuration(profile_mutex, !fault_mode);
  if (!fault_mode && (flags.arm_state || flags.in_air) &&
      cmd != QUIC_CMD_GET && cmd != QUIC_CMD_MISSION && cmd != QUIC_CMD_BLACKBOX) {
    quic_errorf((quic_command)cmd, "ARMED");
    return true;
  }
  flight_reset_runtime();

  frame_encode_buffer = (uint8_t *)malloc(QUIC_HEADER_LEN + ENCODE_BUFFER_SIZE);
  if (frame_encode_buffer == NULL) {
    quic_errorf((quic_command)cmd, "ENCODE BUFFER ALLOC FAILED");
    return true;
  }
  encode_buffer = frame_encode_buffer + QUIC_HEADER_LEN;

  cbor_value_t dec;
  cbor_decoder_init(&dec, data + QUIC_HEADER_LEN, payload_size);

  // Only replies to this request may be compressed, not later log messages.
  quic->compress = data[1] & QUIC_HEADER_COMPRESSED;

  switch (cmd) {
  case QUIC_CMD_GET:
    get_quic(quic, &dec);
    break;
  case QUIC_CMD_SET:
    set_quic(quic, &dec);
    break;
  case QUIC_CMD_CAL_IMU:
    if (fault_mode) {
      quic_errorf((quic_command)cmd, "FAULT");
      break;
    }
    sixaxis_gyro_cal();
    sixaxis_acc_cal();

    flash_save();

    quic_send(quic, QUIC_CMD_CAL_IMU, QUIC_FLAG_NONE, NULL, 0);
    break;
  case QUIC_CMD_BLACKBOX:
    process_blackbox(quic, &dec, fault_mode);
    break;
  case QUIC_CMD_OSD:
    if (fault_mode) {
      quic_errorf((quic_command)cmd, "FAULT");
      break;
    }
    process_osd(quic, &dec);
    break;
  case QUIC_CMD_MOTOR:
    if (fault_mode) {
      quic_errorf((quic_command)cmd, "FAULT");
      break;
    }
    process_motor_test(quic, &dec);
    break;
  case QUIC_CMD_CAL_STICKS:
    if (fault_mode) {
      quic_errorf((quic_command)cmd, "FAULT");
      break;
    }
    stick_wizard_start(true);
    quic_send(quic, QUIC_CMD_CAL_STICKS, QUIC_FLAG_NONE, NULL, 0);
    break;
  case QUIC_CMD_AIRSPEED:
    process_airspeed(quic, &dec);
    break;
  case QUIC_CMD_SERIAL:
    if (fault_mode) {
      quic_errorf((quic_command)cmd, "FAULT");
      break;
    }
    process_serial(quic, &dec);
    break;
  case QUIC_CMD_RX:
    if (fault_mode) {
      quic_errorf((quic_command)cmd, "FAULT");
      break;
    }
    process_rx(quic, &dec);
    break;
  case QUIC_CMD_MISSION:
    process_mission(quic, &dec);
    break;
  default:
    quic_errorf(QUIC_CMD_INVALID, "INVALID CMD %d", cmd);
    break;
  }

  free(frame_encode_buffer);
  frame_encode_buffer = NULL;
  encode_buffer = NULL;

  quic->compress = false;
  return true;
}
