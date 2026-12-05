#include "driver/gpio.h"

#include "core/project.h"
#include "driver/adc.h"
#include "driver/interrupt.h"
#include "driver/rcc.h"
#include "driver/timer.h"

static const gpio_mode_type mode_map[] = {
    GPIO_MODE_OUTPUT, // GPIO_OUTPUT
    GPIO_MODE_INPUT,  // GPIO_INPUT
    GPIO_MODE_ANALOG, // GPIO_ANALOG
    GPIO_MODE_MUX,    // GPIO_ALTERNATE
};

static const gpio_output_type output_map[] = {
    GPIO_OUTPUT_PUSH_PULL,  // GPIO_PUSHPULL
    GPIO_OUTPUT_OPEN_DRAIN, // GPIO_OPENDRAIN
};

static const gpio_drive_type speed_map[] = {
    GPIO_DRIVE_STRENGTH_MODERATE, // GPIO_DRIVE_NORMAL
    GPIO_DRIVE_STRENGTH_STRONGER, // GPIO_DRIVE_HIGH
};

static const gpio_pull_type pull_map[] = {
    GPIO_PULL_NONE, // GPIO_NO_PULL
    GPIO_PULL_UP,   // GPIO_UP_PULL
    GPIO_PULL_DOWN, // GPIO_DOWN_PULL
};

void gpio_ports_init() {
  crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOD_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOE_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOF_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOG_PERIPH_CLOCK, TRUE);
  crm_periph_clock_enable(CRM_GPIOH_PERIPH_CLOCK, TRUE);
}

void gpio_pin_init(gpio_pins_t pin, gpio_config_t config) {
  if (pin == PIN_NONE || pin >= PINS_MAX) {
    return;
  }

  const uint32_t pin_index = gpio_pin_defs[pin].pin_index;
  volatile gpio_type *port = gpio_pin_defs[pin].port;
  const uint32_t shift2 = pin_index * 2;

  ATOMIC_BLOCK_ALL {
    port->omode = (port->omode & ~(1U << pin_index)) | ((uint32_t)output_map[config.output] << pin_index);
    port->odrvr = (port->odrvr & ~(3U << shift2)) | ((uint32_t)speed_map[config.drive] << shift2);
    port->pull = (port->pull & ~(3U << shift2)) | ((uint32_t)pull_map[config.pull] << shift2);
    port->cfgr = (port->cfgr & ~(3U << shift2)) | ((uint32_t)mode_map[config.mode] << shift2);
  }
}

void gpio_pin_init_af(gpio_pins_t pin, gpio_config_t config, uint8_t af) {
  if (pin == PIN_NONE || pin >= PINS_MAX) {
    return;
  }

  ATOMIC_BLOCK_ALL {
    if (config.mode == GPIO_ALTERNATE) {
      gpio_pin_mux_config(gpio_pin_defs[pin].port, (gpio_pins_source_type)gpio_pin_defs[pin].pin_index, (gpio_mux_sel_type)af);
    }
    gpio_pin_init(pin, config);
  }
}

#define GPIO_AF(pin, af, tag)
#define GPIO_PIN(port_num, num) \
  {                             \
      .port = GPIO##port_num,   \
      .pin_index = num,         \
      .pin = GPIO_PINS_##num,   \
  },

const gpio_pin_def_t gpio_pin_defs[PINS_MAX] = {
    {},
#include "gpio_pins.in"
};

#undef GPIO_PIN
#undef GPIO_AF

#define GPIO_AF(_pin, _af, _tag) \
  {                              \
      .pin = _pin,               \
      .tag = _tag,               \
      .af = _af,                 \
  },
#define GPIO_PIN(port_num, num)

const gpio_af_t gpio_pin_afs[] = {
#include "gpio_pins.in"
};

#undef GPIO_PIN
#undef GPIO_AF

const uint32_t GPIO_AF_MAX = (sizeof(gpio_pin_afs) / sizeof(gpio_af_t));
