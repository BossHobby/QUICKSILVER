#include "io/usb_configurator.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "control/control.h"
#include "control/mission.h"
#ifdef VEHICLE_WING
#include "control/wing/control.h"
#endif
#include "core/debug.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/reset.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "driver/usb.h"
#include "io/msp.h"
#include "io/quic_crsf.h"
#include "io/quic.h"
#include "rx/stick_wizard.h"
#include "util/crc.h"
#include "util/ring_buffer.h"
#include "util/util.h"

#define BUFFER_SIZE (4 * 1024)
#define MAX_USB_MSP_FRAME_SIZE 1024
#define USB_READ_TIMEOUT_MS 200

void usb_msp_send(msp_magic_t magic, uint8_t direction, uint16_t cmd, const uint8_t *data, uint16_t len) {

  if (magic == MSP2_MAGIC) {
    if (len > MAX_USB_MSP_FRAME_SIZE - MSP2_HEADER_LEN - 1) {
      return;
    }
    const uint16_t size = len + MSP2_HEADER_LEN + 1;

    uint8_t *frame = (uint8_t *)malloc(size);
    if (frame == nullptr) {
      return;
    }
    frame[0] = '$';
    frame[1] = MSP2_MAGIC;
    frame[2] = '>';
    frame[3] = 0; // flag
    frame[4] = (cmd >> 0) & 0xFF;
    frame[5] = (cmd >> 8) & 0xFF;
    frame[6] = (len >> 0) & 0xFF;
    frame[7] = (len >> 8) & 0xFF;

    memcpy(frame + MSP2_HEADER_LEN, data, len);
    frame[len + MSP2_HEADER_LEN] = crc8_dvb_s2_data(0, frame + 3, len + 5);

    usb_serial_write(frame, size);
    free(frame);
  } else {
    if (len > UINT8_MAX) {
      return;
    }
    const uint16_t size = len + MSP_HEADER_LEN + 1;

    uint8_t *frame = (uint8_t *)malloc(size);
    if (frame == nullptr) {
      return;
    }
    frame[0] = '$';
    frame[1] = MSP1_MAGIC;
    frame[2] = '>';
    frame[3] = len;
    frame[4] = cmd;

    memcpy(frame + MSP_HEADER_LEN, data, len);

    uint8_t chksum = len;
    for (uint16_t i = 4; i < (size - 1); i++) {
      chksum ^= frame[i];
    }
    frame[len + MSP_HEADER_LEN] = chksum;

    usb_serial_write(frame, size);
    free(frame);
  }
}

void usb_quic_send(uint8_t *data, uint32_t len, void *priv) {
  usb_serial_write(data, len);
}

static quic_t quic = {
    .send = usb_quic_send,
};

void usb_quic_logf(const char *fmt, ...) {
  char str[128];

  va_list args;
  va_start(args, fmt);
  vsnprintf(str, sizeof(str), fmt, args);
  va_end(args);

  quic_send_str(&quic, QUIC_CMD_LOG, QUIC_FLAG_NONE, str);
}

void usb_serial_passthrough(serial_ports_t port, uint32_t baudrate, uint8_t stop_bits, bool half_duplex) {
#ifdef USE_SERIAL
  // Passthrough runs until reset; the serial driver retains these buffers.
  uint8_t *buffer = (uint8_t *)malloc(3 * 512);
  if (buffer == nullptr) {
    return;
  }

  ring_buffer_t tx_buffer = {
      .buffer = buffer,
      .head = 0,
      .tail = 0,
      .size = 512,
  };

  ring_buffer_t rx_buffer = {
      .buffer = buffer + 512,
      .head = 0,
      .tail = 0,
      .size = 512,
  };

  serial_port_t serial = {
      .rx_buffer = &rx_buffer,
      .tx_buffer = &tx_buffer,

      .tx_done = true,
  };

  serial_port_config_t config = {};
  config.port = port;
  config.baudrate = baudrate;
  config.direction = SERIAL_DIR_TX_RX;
  config.stop_bits = stop_bits == 2 ? SERIAL_STOP_BITS_2 : SERIAL_STOP_BITS_1;
  config.invert = false;
  config.half_duplex = half_duplex;
  config.half_duplex_pp = false;

  // Passthrough runs until reset; suspend other UART-owning workers while
  // holding configuration ownership so neither RX/GPS autodetect nor OSD can
  // reclaim the port.
  if (threads[THREAD_IO].handle != nullptr)
    vTaskSuspend(threads[THREAD_IO].handle);
  if (threads[THREAD_OSD].handle != nullptr)
    vTaskSuspend(threads[THREAD_OSD].handle);
  serial_init(&serial, config);

  uint8_t *data = buffer + 2 * 512;
  while (1) {
    bool idle = true;
    while (1) {
      const uint32_t size = usb_serial_read(data, 512);
      if (size == 0) {
        break;
      }
      serial_write_bytes(&serial, data, size);
      idle = false;
    }
    while (1) {
      const uint32_t size = serial_read_bytes(&serial, data, 512);
      if (size == 0) {
        break;
      }
      usb_serial_write(data, size);
      idle = false;
    }
    // Passthrough runs in the USB task; let other tasks run while idle.
    if (idle)
      vTaskDelay(1);
  }
#endif
}

// Waits for the rest of a command without starving other priority 1 workers.
// The fault loop runs with the scheduler suspended and must not delay.
static bool usb_read_byte(uint8_t *data, bool fault_mode) {
  const uint32_t start = time_millis();
  while (usb_serial_read(data, 1) != 1) {
    if (!flags.usb_active || time_millis() - start > USB_READ_TIMEOUT_MS)
      return false;
    if (!fault_mode)
      vTaskDelay(1);
  }
  return true;
}

// double promition in the following is intended
#pragma GCC diagnostic ignored "-Wdouble-promotion"
// This function will be where all usb send/receive coms live
void usb_configurator(bool fault_mode) {
#ifdef SIMULATOR
  usb_drv_update(); // A websocket has no interrupts to report connections.
#endif
  if (!flags.usb_active) {
    motor_test.active = 0;
    return;
  }

  uint8_t first_byte = 0;
  if (usb_serial_read(&first_byte, 1) != 1) {
    return;
  }

  uint32_t buffer_size = 1;

  uint8_t *buffer = (uint8_t *)malloc(BUFFER_SIZE);
  if (buffer == NULL) {
    return;
  }
  buffer[0] = first_byte;

  switch (buffer[0]) {
  case USB_MAGIC_REBOOT:
    //  The following bits will reboot to DFU upon receiving 'R' (which is sent by BF configurator)
    system_reset_to_bootloader();
    break;

  case USB_MAGIC_SOFT_REBOOT:
    system_reset();
    break;

  case USB_MAGIC_MSP: {
    msp_t msp = {
        .buffer = buffer,
        .buffer_size = BUFFER_SIZE,
        .buffer_offset = 1,
        .send = usb_msp_send,
        .device = MSP_DEVICE_FC,
    };

    uint8_t data = 0;
    while (usb_read_byte(&data, fault_mode)) {
      msp_status_t status = msp_process_serial(&msp, data, fault_mode);
      if (status != MSP_EOF) {
        break;
      }
    }
    break;
  }
  case USB_MAGIC_QUIC: {

    uint32_t buffer_capacity = BUFFER_SIZE;

    uint8_t data = 0;
    while (true) {
      if (quic_process(&quic, buffer, buffer_size, fault_mode)) {
        break;
      }
      if (buffer_size == buffer_capacity) {
        // An incomplete request has a valid header announcing more payload
        // than fits, e.g. a profile; grow to the full request.
        const uint32_t total = QUIC_HEADER_LEN + ((uint32_t)buffer[2] << 8 | buffer[3]);
        uint8_t *grown = (uint8_t *)realloc(buffer, total);
        if (grown == NULL) {
          quic_send_str(&quic, QUIC_CMD_INVALID, QUIC_FLAG_ERROR, "EOF");
          break;
        }
        buffer = grown;
        buffer_capacity = total;
      }
      if (!usb_read_byte(&data, fault_mode)) {
        break;
      }
      buffer[buffer_size++] = data;
    }
    break;
  }
  }

  // Configuration work is excluded from Flight loop-rate decisions.
  flight_reset_runtime();
  free(buffer);
}
#pragma GCC diagnostic pop

// Ground maintenance thread: serves the configurator over USB and CRSF.
void usb_configurator_thread(void *) {
  while (true) {
    usb_configurator();
    quic_crsf_update();
    mission_save_update();
    stick_wizard_save_update();
#ifdef VEHICLE_WING
    wing_save_update();
#endif
    vTaskDelay(1);
  }
}
