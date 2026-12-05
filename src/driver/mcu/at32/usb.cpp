#include "driver/usb.h"

#include <FreeRTOS.h>
#include <task.h>

#include <cdc_class.h>
#include <cdc_desc.h>
#include <usb_conf.h>
#include <usb_core.h>
#include <usbd_int.h>

#undef MIN // usb_std.h macros conflict with the C++ helpers
#undef MAX

#include "control/control.h"

#include "driver/gpio.h"
#include "driver/interrupt.h"
#include "driver/time.h"

typedef enum {
  CDC_TX_IDLE,
  CDC_TX_BUSY,
  CDC_TX_ZLP,
} cdc_tx_state_t;

static otg_core_type otg_core_struct;

static volatile bool rx_stalled = false;
static volatile cdc_tx_state_t tx_state = CDC_TX_IDLE;

static void usb_cdc_reset_transfer_state() {
  rx_stalled = false;
  tx_state = CDC_TX_IDLE;
}

static bool usb_cdc_tx_ready() {
  cdc_struct_type *pcdc = (cdc_struct_type *)otg_core_struct.dev.class_handler->pdata;
  return pcdc && pcdc->g_tx_completed;
}

static void usb_enable_clock() {
  crm_usb_clock_source_select(CRM_USB_CLOCK_SOURCE_HICK);

  crm_periph_clock_enable(CRM_ACC_PERIPH_CLOCK, TRUE);

  acc_write_c1(7980);
  acc_write_c2(8000);
  acc_write_c3(8020);
  acc_sof_select(ACC_SOF_OTG1);

  acc_calibration_mode_enable(ACC_CAL_HICKTRIM, TRUE);
}

extern "C" usbd_desc_t *get_device_product_string(void) {
  static usbd_desc_t vp_desc;
  static uint8_t desc_buffer[64];

  uint16_t str_len = 0, id_pos = 2;
  uint8_t *tmp_str = target.name;

  while (*tmp_str != '\0' && str_len < 32) {
    str_len++;
    desc_buffer[id_pos++] = *tmp_str++;
    desc_buffer[id_pos++] = 0x00;
  }

  str_len = str_len * 2 + 2;
  desc_buffer[0] = (uint8_t)str_len;
  desc_buffer[1] = USB_DESCIPTOR_TYPE_STRING;

  vp_desc.length = str_len;
  vp_desc.descriptor = desc_buffer;
  return &vp_desc;
}

void usb_drv_init() {
  gpio_config_t gpio_init;
  gpio_init.mode = GPIO_ALTERNATE;
  gpio_init.output = GPIO_PUSHPULL;
  gpio_init.drive = GPIO_DRIVE_HIGH;
  gpio_init.pull = GPIO_NO_PULL;
  gpio_pin_init_af(PIN_A11, gpio_init, GPIO_MUX_10);
  gpio_pin_init_af(PIN_A12, gpio_init, GPIO_MUX_10);

  crm_periph_clock_enable(CRM_OTGFS1_PERIPH_CLOCK, TRUE);
  usb_enable_clock();
  interrupt_enable(OTGFS1_IRQn, USB_PRIORITY);

  usbd_init(&otg_core_struct,
            USB_FULL_SPEED_CORE_ID,
            0,
            &cdc_class_handler,
            &cdc_desc_handler);
}

extern "C" void usb_cdc_connect_handler() {
  usb_cdc_reset_transfer_state();
  flags.usb_active = 1;
}

extern "C" void usb_cdc_disconnect_handler() {
  usb_cdc_reset_transfer_state();
  flags.usb_active = 0;
}

extern "C" void usb_cdc_rx_handler() {
  flags.usb_active = 1;

  // Check if we have enough space before reading
  if (ring_buffer_free(&usb_rx_buffer) < USBD_CDC_IN_MAXPACKET_SIZE) {
    // Don't read data, USB will NAK automatically
    rx_stalled = true;
    return;
  }
  rx_stalled = false;

  static uint8_t buf[USBD_CDC_IN_MAXPACKET_SIZE];

  const uint16_t len = usb_vcp_get_rxdata(&otg_core_struct.dev, buf);
  if (len == 0) {
    return;
  }
  ring_buffer_write_multi(&usb_rx_buffer, buf, len);
}

static void usb_cdc_kickoff_rx() {
  ATOMIC_BLOCK(USB_PRIORITY) {
    // A disconnect between the caller's check and here must stay disconnected.
    if (flags.usb_active && rx_stalled) {
      usb_cdc_rx_handler();
    }
  }
}

extern "C" void usb_cdc_tx_handler() {
  flags.usb_active = 1;

  static uint8_t buf[USBD_CDC_OUT_MAXPACKET_SIZE];

  if (!usb_cdc_tx_ready()) {
    return;
  }

  const uint32_t len = ring_buffer_read_multi(&usb_tx_buffer, buf, USBD_CDC_OUT_MAXPACKET_SIZE);

  if (len) {
    usb_vcp_send_data(&otg_core_struct.dev, buf, len);
    // A full packet needs a trailing ZLP if no further data follows; a short packet terminates the transfer.
    tx_state = (len == USBD_CDC_OUT_MAXPACKET_SIZE) ? CDC_TX_BUSY : CDC_TX_ZLP;
  } else if (tx_state == CDC_TX_BUSY) {
    usb_vcp_send_data(&otg_core_struct.dev, 0, 0);
    tx_state = CDC_TX_ZLP;
  } else {
    tx_state = CDC_TX_IDLE;
  }
}

static void usb_cdc_kickoff_tx() {
  ATOMIC_BLOCK(USB_PRIORITY) {
    if (flags.usb_active && tx_state == CDC_TX_IDLE) {
      usb_cdc_tx_handler();
    }
  }
}

uint32_t usb_serial_read(uint8_t *data, uint32_t len) {
  if (data == NULL || len == 0) {
    return 0;
  }
  const uint32_t read = ring_buffer_read_multi(&usb_rx_buffer, data, len);
  usb_cdc_kickoff_rx();
  return read;
}

void usb_serial_write(uint8_t *data, uint32_t len) {
  if (data == NULL || len == 0) {
    return;
  }

  // Drop the rest once the host stops draining TX so callers cannot hang.
  uint32_t written = 0;
  uint32_t last_progress = time_millis();
  while (written < len && flags.usb_active) {
    const uint32_t count = ring_buffer_write_multi(&usb_tx_buffer, data + written, len - written);
    usb_cdc_kickoff_tx();
    if (count) {
      written += count;
      last_progress = time_millis();
    } else if (time_millis() - last_progress > USB_WRITE_TIMEOUT_MS) {
      break;
    } else {
      taskYIELD();
    }
  }
}

void usb_delay_ms(uint32_t ms) {
  time_delay_ms(ms);
}

void usb_delay_us(uint32_t us) {
  time_delay_us(us);
}

extern "C" void OTGFS1_IRQHandler() {
  usbd_irq_handler(&otg_core_struct);
}
