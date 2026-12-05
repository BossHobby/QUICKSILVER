#include "rx/rx_serial.h"

#include <stdbool.h>
#include <stdlib.h>

#include "control/control.h"
#include "core/profile.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "util/util.h"

#ifdef USE_RX_SERIAL

#define SBUS_PACKET_SIZE 25
#define FPORT_TELEMETRY_PACKET_SIZE 10

typedef enum {
  FPORT_CHECK_MAGIC,
  FPORT_FRAME_LENGTH,
  FPORT_PAYLOAD,
  FPORT_PAYLOAD_ESCAPE,
  FPORT_CHECK_CRC,
  FPORT_CHECK_END,
} fport_parser_state_t;

typedef enum {
  SBUS_CHECK_MAGIC,
  SBUS_PAYLOAD,
  SBUS_CHECK_END,
} sbus_parser_state_t;

extern int32_t channels[16];

extern uint8_t rx_data[RX_BUFF_SIZE];

static bool fport_telemetry_allowed = false;

static packet_status_t decode_sbus_channels(uint8_t *data) {
  channels[0] = ((data[0] | data[1] << 8) & 0x07FF);
  channels[1] = ((data[1] >> 3 | data[2] << 5) & 0x07FF);
  channels[2] = ((data[2] >> 6 | data[3] << 2 | data[4] << 10) & 0x07FF);
  channels[3] = ((data[4] >> 1 | data[5] << 7) & 0x07FF);
  channels[4] = ((data[5] >> 4 | data[6] << 4) & 0x07FF);
  channels[5] = ((data[6] >> 7 | data[7] << 1 | data[8] << 9) & 0x07FF);
  channels[6] = ((data[8] >> 2 | data[9] << 6) & 0x07FF);
  channels[7] = ((data[9] >> 5 | data[10] << 3) & 0x07FF);
  channels[8] = ((data[11] | data[12] << 8) & 0x07FF);
  channels[9] = ((data[12] >> 3 | data[13] << 5) & 0x07FF); // This is the last channel Silverware previously supported.
  channels[10] = ((data[13] >> 6 | data[14] << 2 | data[15] << 10) & 0x07FF);
  channels[11] = ((data[15] >> 1 | data[16] << 7) & 0x07FF);
  channels[12] = ((data[16] >> 4 | data[17] << 4) & 0x07FF);
  channels[13] = ((data[17] >> 7 | data[18] << 1 | data[19] << 9) & 0x07FF);
  channels[14] = ((data[19] >> 2 | data[20] << 6) & 0x07FF);
  channels[15] = ((data[20] >> 5 | data[21] << 3) & 0x07FF);

  for (uint32_t channel = 0; channel < RX_CHANNEL_MAX; channel++) {
    const int32_t raw = constrain(channels[channel], 172, 1811);
    rx_channels[channel] = (uint16_t)(((uint32_t)(raw - 172) * 65535) / (1811 - 172));
  }

  const bool sbus_frame_lost = data[22] & (1 << 2);
  const bool sbus_failsafe = data[22] & (1 << 3);
  packet_status_t status = PACKET_CHANNELS_RECEIVED;

  if (sbus_frame_lost || sbus_failsafe) {
    // RX sets this bit when it knows it missed a frame. Presumably this is a timer in the RX.
    rx_lqi_lost_packet();
    status = PACKET_DATA_RECEIVED;
  }

  if (sbus_failsafe) {
    // SBUS failsafe frames are not valid control input even though bytes are still arriving.
    flags.failsafe_signal_lost = 1;
  }

  const auto rssi_channel = profile.receiver.aux[AUX_RSSI].channel;
  if (profile.receiver.lqi_source == RX_LQI_SOURCE_CHANNEL && rssi_channel < RX_CHANNEL_MAX) {
    rx_lqi_update_direct(0.0610128f * (channels[rssi_channel] - 173));
  }

  if (profile.receiver.lqi_source == RX_LQI_SOURCE_DIRECT) {
    rx_lqi_update_direct(data[23]); // no internal rssi data
  }

  return status;
}

packet_status_t rx_serial_process_sbus() {
  static sbus_parser_state_t parser_state = SBUS_CHECK_MAGIC;

sbus_do_more:
  switch (parser_state) {
  case SBUS_CHECK_MAGIC: {
    if (!serial_read_bytes(&serial_rx, &rx_data[0], 1)) {
      return PACKET_NEEDS_MORE;
    }
    if (rx_data[0] == 0x0F) {
      parser_state = SBUS_PAYLOAD;
    }
    goto sbus_do_more;
  }
  case SBUS_PAYLOAD: {
    if (serial_bytes_available(&serial_rx) < SBUS_PACKET_SIZE - 1) {
      return PACKET_NEEDS_MORE;
    }
    if (serial_read_bytes(&serial_rx, rx_data + 1, SBUS_PACKET_SIZE - 1) != SBUS_PACKET_SIZE - 1) {
      return PACKET_ERROR;
    }
    parser_state = SBUS_CHECK_END;
    goto sbus_do_more;
  }
  case SBUS_CHECK_END: {
    parser_state = SBUS_CHECK_MAGIC;
    if (rx_data[24] != 0x0) {
      return PACKET_ERROR;
    }
    return decode_sbus_channels(rx_data + 1);
  }
  };

  return PACKET_ERROR;
}

static packet_status_t fport_handle_packet(uint8_t *packet, uint8_t length) {
  switch (packet[2]) {
  case 0x00:
    // Type, 22 channel bytes, flags and RSSI.
    if (length < 25) {
      return PACKET_ERROR;
    }
    return decode_sbus_channels(packet + 3);

  case 0x1:
    fport_telemetry_allowed = true;
    return PACKET_DATA_RECEIVED;

  default:
    return PACKET_DATA_RECEIVED;
  }
}

static packet_status_t rx_serial_process_fport_frame_stream() {
  static fport_parser_state_t parser_state = FPORT_CHECK_MAGIC;

  static uint8_t current_offset = 0;
  static uint8_t frame_length = 0;
  static uint16_t our_crc = 0;

fport_do_more:
  switch (parser_state) {
  case FPORT_CHECK_MAGIC: {
    if (!serial_read_bytes(&serial_rx, &rx_data[0], 1)) {
      return PACKET_NEEDS_MORE;
    }
    if (rx_data[0] == 0x7E) {
      parser_state = FPORT_FRAME_LENGTH;
      current_offset = 1;
    }
    goto fport_do_more;
  }
  case FPORT_FRAME_LENGTH: {
    if (!serial_read_bytes(&serial_rx, &frame_length, 1)) {
      return PACKET_NEEDS_MORE;
    }
    if (frame_length == 0x7E) {
      rx_data[0] = frame_length;
      goto fport_do_more;
    }
    if (frame_length < 2 || (uint32_t)frame_length + 2 > RX_BUFF_SIZE) {
      parser_state = FPORT_CHECK_MAGIC;
      return PACKET_ERROR;
    }
    parser_state = FPORT_PAYLOAD;
    rx_data[current_offset++] = frame_length;
    our_crc = frame_length;
    goto fport_do_more;
  }
  case FPORT_PAYLOAD:
  case FPORT_PAYLOAD_ESCAPE: {
    uint8_t data = 0;
    if (!serial_read_bytes(&serial_rx, &data, 1)) {
      return PACKET_NEEDS_MORE;
    }

    if (parser_state == FPORT_PAYLOAD_ESCAPE) {
      // we are in the escape sequence
      // 0x5E + 0x20 == 0x7E
      // 0x5D + 0x20 == 0x7D
      data += 0x20;
    } else if (data == 0x7D) {
      parser_state = FPORT_PAYLOAD_ESCAPE;
      goto fport_do_more;
    }
    rx_data[current_offset++] = data;
    our_crc += data;

    parser_state = current_offset >= frame_length + 2 ? FPORT_CHECK_CRC : FPORT_PAYLOAD;
    goto fport_do_more;
  }

  case FPORT_CHECK_CRC: {
    uint8_t crc = 0;
    if (!serial_read_bytes(&serial_rx, &crc, 1)) {
      return PACKET_NEEDS_MORE;
    }

    while (our_crc > 0xFF) {
      our_crc = (our_crc & 0xFF) + (our_crc >> 8);
    }
    our_crc = 0xFF - our_crc;

    if (our_crc == crc) {
      parser_state = FPORT_CHECK_END;
      goto fport_do_more;
    }
    parser_state = FPORT_CHECK_MAGIC;
    return PACKET_ERROR;
  }

  case FPORT_CHECK_END: {
    uint8_t magic = 0;
    if (!serial_read_bytes(&serial_rx, &magic, 1)) {
      return PACKET_NEEDS_MORE;
    }
    parser_state = FPORT_CHECK_MAGIC;
    if (magic != 0x7E) {
      return PACKET_ERROR;
    }
    return fport_handle_packet(rx_data, frame_length);
  }
  }

  return PACKET_ERROR;
}

static void rx_serial_send_fport_telemetry() {
  if (!fport_telemetry_allowed)
    return;

  if (serial_bytes_free(&serial_rx) < FPORT_TELEMETRY_PACKET_SIZE)
    return;

  static uint8_t current_id = 0;
  static const uint16_t telemetry_ids[] = {
      0x0210, // VFAS, use for vbat_compensated
      0x0211, // VFAS1, use for vbat_filtered
  };

  const float raw_vbat = current_id == 0 ? state.vbat_compensated : state.vbat_filtered;
  const uint16_t vbat = (uint16_t)constrain(raw_vbat * 100.0f, 0.0f, 65535.0f);

  uint8_t packet[FPORT_TELEMETRY_PACKET_SIZE];
  packet[0] = 0x08;
  packet[1] = 0x81;
  packet[2] = 0x10;
  packet[3] = telemetry_ids[current_id] & 0xFF;
  packet[4] = telemetry_ids[current_id] >> 8;
  packet[5] = vbat & 0xFF;
  packet[6] = vbat >> 8;
  packet[7] = 0x00;
  packet[8] = 0x00;

  uint16_t crc = 0;
  for (uint32_t i = 0; i < FPORT_TELEMETRY_PACKET_SIZE - 1; i++) {
    crc += packet[i];
  }
  while (crc > 0xFF) {
    crc = (crc & 0xFF) + (crc >> 8);
  }
  packet[9] = 0xFF - crc;

  if (!serial_write_bytes(&serial_rx, packet, FPORT_TELEMETRY_PACKET_SIZE))
    return;

  current_id = (current_id + 1) % 2;
  fport_telemetry_allowed = false;
}

packet_status_t rx_serial_process_fport() {
  const packet_status_t status = rx_serial_process_fport_frame_stream();
  if (state.rx_protocol == RX_PROTOCOL_FPORT)
    rx_serial_send_fport_telemetry();
  return status;
}

#endif
