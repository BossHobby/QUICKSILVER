#include "driver/serial.h"

#include "core/tasks.h"
#include "driver/interrupt.h"
#include "driver/osd/osd.h"
#include "driver/serial_soft.h"

#ifdef USE_SERIAL

serial_port_t *serial_ports[SERIAL_PORT_SLOTS];

extern const usart_port_def_t usart_port_defs[SERIAL_PORT_MAX];
extern void serial_hard_init(serial_port_t *serial, serial_port_config_t config, bool swap);
extern bool serial_hard_set_baudrate(serial_port_t *serial, uint32_t baudrate);
extern void serial_hard_sync_rx(serial_port_t *serial);

void serial_rx_notify_from_isr(serial_port_t *serial) {
#ifdef USE_DIGITAL_VTX
  if (serial == &serial_displayport) {
    osd_notify_from_isr(nullptr);
    return;
  }
#endif
  // Serial data can arrive during boot before the IO worker is created.
  if (threads[THREAD_IO].handle == nullptr) {
    return;
  }
  BaseType_t wake = pdFALSE;
  uint32_t work = 0;
  if (serial == &serial_rx)
    work = IO_WORK_RX;
#ifdef USE_VTX
  else if (serial == &serial_vtx)
    work = IO_WORK_VTX;
#endif
#ifdef USE_GPS
  else if (serial->config.port == profile.serial.gps)
    work = IO_WORK_GPS;
#endif
  if (work == 0)
    return;
  xTaskNotifyFromISR(threads[THREAD_IO].handle, work, eSetBits, &wake);
  portYIELD_FROM_ISR(wake);
}

void serial_tx_notify_from_isr(serial_port_t *serial) {
#ifdef USE_DIGITAL_VTX
  if (serial == &serial_displayport)
    osd_notify_from_isr(nullptr);
#endif
}

bool serial_is_soft(serial_ports_t port) {
  return port > SERIAL_SOFT_START && port < SERIAL_SOFT_MAX;
}

const target_serial_port_t *serial_get_dev(const serial_ports_t port) {
  if (serial_is_soft(port)) {
    return &target.serial_soft_ports[port - SERIAL_SOFT_START];
  }
  if (port > SERIAL_PORT_INVALID && port < SERIAL_PORT_MAX) {
    return &target.serial_ports[port];
  }
  return NULL;
}

static const gpio_af_t *serial_hard_find_af(gpio_pins_t pin, serial_ports_t port) {
  for (uint32_t i = 0; i < GPIO_AF_MAX; i++) {
    const gpio_af_t *func = &gpio_pin_afs[i];
    if (func->pin == pin && RESOURCE_TAG_TYPE(func->tag) == RESOURCE_SERIAL && SERIAL_TAG_PORT(func->tag) == port) {
      return func;
    }
  }
  return NULL;
}

static bool serial_hard_pin_init(serial_port_t *serial, serial_port_config_t config) {
  const serial_ports_t port = config.port;
  const target_serial_port_t *dev = &target.serial_ports[port];

  bool swap = false;

  gpio_config_t gpio_init = gpio_config_default();
  gpio_init.mode = GPIO_ALTERNATE;
  gpio_init.drive = GPIO_DRIVE_HIGH;
  if (config.half_duplex) {
    if (config.half_duplex_pp) {
      gpio_init.output = GPIO_PUSHPULL;
      gpio_init.pull = GPIO_NO_PULL;
    } else {
      gpio_init.output = GPIO_OPENDRAIN;
      gpio_init.pull = GPIO_UP_PULL;
    }

    const gpio_pins_t pin = (dev->tx != PIN_NONE) ? dev->tx : dev->rx;
    const gpio_af_t *tx_af = (pin != PIN_NONE) ? serial_hard_find_af(pin, port) : NULL;
    if (tx_af == NULL) {
      return false;
    }

    if (SERIAL_TAG_PIN(tx_af->tag) == RES_SERIAL_RX) {
      swap = true;
    }

    gpio_pin_init_af(pin, gpio_init, tx_af->af);
  } else {
    gpio_init.output = GPIO_PUSHPULL;
    gpio_init.pull = GPIO_NO_PULL;

    const gpio_af_t *rx_af = (dev->rx != PIN_NONE) ? serial_hard_find_af(dev->rx, port) : NULL;
    const gpio_af_t *tx_af = (dev->tx != PIN_NONE) ? serial_hard_find_af(dev->tx, port) : NULL;
    if ((dev->rx != PIN_NONE && rx_af == NULL) || (dev->tx != PIN_NONE && tx_af == NULL) || (rx_af == NULL && tx_af == NULL)) {
      return false;
    }

    if ((rx_af && SERIAL_TAG_PIN(rx_af->tag) == RES_SERIAL_TX) ||
        (tx_af && SERIAL_TAG_PIN(tx_af->tag) == RES_SERIAL_RX)) {
      swap = true;
    }

    if (rx_af) {
      gpio_pin_init_af(dev->rx, gpio_init, rx_af->af);
    }
    if (tx_af) {
      gpio_pin_init_af(dev->tx, gpio_init, tx_af->af);
    }
  }

  return swap;
}

void serial_init(serial_port_t *serial, serial_port_config_t config) {
  const serial_ports_t port = config.port;
  if (port == SERIAL_PORT_INVALID || serial == NULL) {
    return;
  }

  const target_serial_port_t *dev = serial_get_dev(port);
  if (!target_serial_port_valid(dev)) {
    return;
  }
  serial->config = config;

  for (uint32_t i = 0; i < SERIAL_PORT_SLOTS; i++) {
    if (serial_ports[i] == serial) {
      serial_ports[i] = NULL;
    }
  }

  serial_ports[serial_port_slot(port)] = serial;

  serial->rx_error_count = 0;
  serial->tx_done = true;
  ring_buffer_clear(serial->rx_buffer);
  ring_buffer_clear(serial->tx_buffer);

  if (serial_is_soft(config.port)) {
#ifdef USE_SOFT_SERIAL
    soft_serial_init(config);
#endif
  } else {
    const bool swap = serial_hard_pin_init(serial, config);
    serial_hard_init(serial, config, swap);
  }
}

bool serial_set_baudrate(serial_port_t *serial, uint32_t baudrate) {
  if (serial == NULL || baudrate == 0 || serial->config.port == SERIAL_PORT_INVALID) {
    return false;
  }

  const serial_ports_t port = serial->config.port;
  if (serial->config.baudrate == baudrate) {
    return true;
  }

  bool success = false;
  if (serial_is_soft(port)) {
#ifdef USE_SOFT_SERIAL
    serial_port_config_t config = serial->config;
    config.baudrate = baudrate;
    soft_serial_init(config);
    success = true;
#endif
  } else if (port < SERIAL_PORT_MAX) {
    success = serial_hard_set_baudrate(serial, baudrate);
  }

  if (success) {
    serial->config.baudrate = baudrate;
    serial->rx_error_count = 0;
  }
  return success;
}

void serial_enable_rcc(serial_ports_t port) {
  const rcc_reg_t reg = usart_port_defs[port].rcc;
  rcc_enable(reg);
}

void serial_enable_isr(serial_ports_t port) {
  const IRQn_Type irq = usart_port_defs[port].irq;
  interrupt_enable(irq, UART_PRIORITY);
}

void serial_disable_isr(serial_ports_t port) {
  const IRQn_Type irq = usart_port_defs[port].irq;
  interrupt_disable(irq);
}

uint32_t serial_bytes_available(serial_port_t *serial) {
  if (serial && !serial_is_soft(serial->config.port)) {
    serial_hard_sync_rx(serial);
  }
  return ring_buffer_available(serial->rx_buffer);
}

uint32_t serial_bytes_free(serial_port_t *serial) {
  return ring_buffer_free(serial->tx_buffer);
}

bool serial_read_byte(serial_port_t *serial, uint8_t *data) {
  if (serial && !serial_is_soft(serial->config.port)) {
    serial_hard_sync_rx(serial);
  }
  return ring_buffer_read(serial->rx_buffer, data);
}

uint32_t serial_read_bytes(serial_port_t *serial, uint8_t *data, const uint32_t size) {
  if (serial && !serial_is_soft(serial->config.port)) {
    serial_hard_sync_rx(serial);
  }
  return ring_buffer_read_multi(serial->rx_buffer, data, size);
}

#ifdef USE_SOFT_SERIAL_BITBANG
void soft_serial_tx_isr(serial_ports_t port) {
  serial_port_t *serial = serial_ports[serial_port_slot(port)];

  uint8_t data = 0;
  if (ring_buffer_read(serial->tx_buffer, &data)) {
    soft_serial_write_byte(port, data);
  } else {
    serial->tx_done = true;
    soft_serial_enable_read(port);
  }
}

void soft_serial_rx_isr(serial_ports_t port) {
  serial_port_t *serial = serial_ports[serial_port_slot(port)];

  const uint8_t data = soft_serial_read_byte(port);
  ring_buffer_write(serial->rx_buffer, data);
  serial_rx_notify_from_isr(serial);
}
#endif

#endif
