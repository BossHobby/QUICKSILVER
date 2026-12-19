#pragma once

#include <stdint.h>

#include "core/project.h"
#include "util/ring_buffer.h"

#define USB_BUFFER_SIZE 4096
#define USB_WRITE_TIMEOUT_MS 100

extern ring_buffer_t usb_tx_buffer;
extern ring_buffer_t usb_rx_buffer;

void usb_init();
#ifdef SIMULATOR
void usb_drv_update();
#endif
uint32_t usb_serial_read(uint8_t *data, uint32_t len);
void usb_serial_write(uint8_t *data, uint32_t len);
void usb_serial_printf(const char *fmt, ...);
void usb_serial_print(char *str);
