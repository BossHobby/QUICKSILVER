#include "driver/motor_dshot.h"

#include "control/control.h"
#include "core/failloop.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/dma.h"
#include "driver/gpio.h"
#include "driver/interrupt.h"

#ifdef USE_DSHOT_BITBANG

// Bit-bangs every DShot pin of a GPIO port at once: a timer paces DMA writes
// of set/reset masks to the port, three per bit, and with bidirectional
// DShot samples the port the same way for the replies.

volatile uint32_t dshot_phase = 0;

uint32_t dshot_symbol_time = 0;
uint32_t gcr_symbol_time = 0;
uint32_t gcr_sample_count = 0;

uint8_t dshot_gpio_port_count = 0;
dshot_gpio_port_t dshot_gpio_ports[DSHOT_MAX_PORT_COUNT] = {
    {.dma_device = DMA_DEVICE_DSHOT_CH1},
    {.dma_device = DMA_DEVICE_DSHOT_CH2},
    {.dma_device = DMA_DEVICE_DSHOT_CH3},
};

volatile uint32_t dshot_input_index = 0;
DMA_RAM uint16_t dshot_input_buffer[2][DSHOT_MAX_PORT_COUNT][GCR_DMA_BUFFER_STRIDE];
DMA_RAM uint32_t dshot_output_buffer[DSHOT_MAX_PORT_COUNT][DSHOT_DMA_BUFFER_SIZE];

static dshot_pin_t dshot_pins[DSHOT_OUTPUT_MAX];

const dshot_gpio_port_t *dshot_gpio_for_device(const dma_device_t dev) {
  return &dshot_gpio_ports[dev - DMA_DEVICE_DSHOT_CH1];
}

void dshot_gpio_init_output(gpio_pins_t pin) {
  gpio_config_t config;
  config.mode = GPIO_OUTPUT;
  config.output = GPIO_PUSHPULL;
  config.drive = GPIO_DRIVE_HIGH;
  config.pull = GPIO_NO_PULL;
  gpio_pin_init(pin, config);
}

void dshot_gpio_init_input(gpio_pins_t pin) {
  gpio_config_t config;
  config.mode = GPIO_INPUT;
  config.output = GPIO_OPENDRAIN;
  config.drive = GPIO_DRIVE_HIGH;
  config.pull = GPIO_UP_PULL;
  gpio_pin_init(pin, config);
}

static void dshot_init_motor_pin(uint32_t index) {
  const gpio_pins_t pin = target.outputs[index].pin;
  if (pin == PIN_NONE) {
    return;
  }

  if (profile.motor.dshot_telemetry) {
    // Keep pull-up permanently enabled so the port direction switch only toggles
    // the mode register between push-pull output and pulled-up input.
    gpio_config_t config;
    config.mode = GPIO_OUTPUT;
    config.output = GPIO_PUSHPULL;
    config.drive = GPIO_DRIVE_HIGH;
    config.pull = GPIO_UP_PULL;
    gpio_pin_init(pin, config);
    gpio_pin_set(pin);
  } else {
    dshot_gpio_init_output(pin);
    gpio_pin_reset(pin);
  }

  const gpio_pin_def_t *def = &gpio_pin_defs[pin];
  const uint32_t pin_mask = dshot_pins[index].pin_mask = 0x1 << def->pin_index;
  dshot_pins[index].dshot_port = 0;
  dshot_pins[index].set_mask = profile.motor.dshot_telemetry ? (pin_mask << 16) : pin_mask;
  dshot_pins[index].reset_mask = profile.motor.dshot_telemetry ? pin_mask : (pin_mask << 16);

  uint8_t port_index = 0;
  for (; port_index < dshot_gpio_port_count; port_index++) {
    if (dshot_gpio_ports[port_index].gpio == def->port)
      break;
  }
  if (port_index == dshot_gpio_port_count) {
    if (dshot_gpio_port_count >= DSHOT_MAX_PORT_COUNT)
      failloop(FAILLOOP_DMA);
    dshot_gpio_ports[port_index].gpio = def->port;
    dshot_gpio_port_count++;
  }
  dshot_gpio_ports[port_index].set_mask |= dshot_pins[index].set_mask;
  dshot_gpio_ports[port_index].reset_mask |= dshot_pins[index].reset_mask;
  dshot_gpio_ports[port_index].moder_mask |= 3U << (def->pin_index * 2U);
  dshot_gpio_ports[port_index].moder_output |= 1U << (def->pin_index * 2U);
  dshot_pins[index].dshot_port = port_index;
}

// Recompute timer reloads and GCR sample length from profile.motor.dshot_time.
void dshot_refresh_timing() {
  while (dshot_phase != 0)
    __NOP();
  dshot_symbol_time = DSHOT_SYMBOL_TIME;
  gcr_symbol_time = GCR_SYMBOL_TIME;
  gcr_sample_count = dshot_gcr_buffer_size();
}

HOT_CODE static void dshot_decode_replies(uint32_t buffer, uint32_t active) {
  const uint32_t sample_count = gcr_sample_count;
  uint32_t idle_samples[DSHOT_MAX_PORT_COUNT];
  // With telemetry, the low half of reset_mask has the port's pins.
#pragma GCC unroll 1
  for (uint32_t j = 0; j < dshot_gpio_port_count; j++)
    idle_samples[j] = dshot_gcr_idle_samples(dshot_input_buffer[buffer][j], dshot_gpio_ports[j].reset_mask & 0xffffU, sample_count);

#pragma GCC unroll 1
  for (uint32_t i = 0; i < DSHOT_OUTPUT_MAX; i++) {
    if (!(active & (1U << i)))
      continue;
    const uint32_t port = dshot_pins[i].dshot_port;
    dshot_update_rpm(i, dshot_decode_gcr((uint16_t *)dshot_input_buffer[buffer][port], dshot_pins[i].pin_mask, sample_count, idle_samples[port]));
  }
}

// Writes the middle third of each bit, which decides its value: still set for
// a one, already reset for a zero. shared merges with another pin of the port.
template <bool shared>
static inline void dshot_write_symbols(uint32_t *symbol, uint32_t packet, const dshot_pin_t &pin) {
  const uint32_t reset_mask = pin.reset_mask;
  const uint32_t toggle_mask = pin.set_mask ^ reset_mask;
  const auto write = [&](uint32_t offset, uint32_t bit) {
    const uint32_t mask = reset_mask ^ (toggle_mask & (uint32_t)((int32_t)(packet << bit) >> 31));
    symbol[offset] = shared ? symbol[offset] | mask : mask;
  };
  packet <<= 16;
  // Rolled: unrolling made it slower and larger on G4.
#pragma GCC unroll 1
  for (uint32_t i = 0; i < DSHOT_DMA_SYMBOLS; i += 4) {
    write(0, 0);
    write(3, 1);
    write(6, 2);
    write(9, 3);
    symbol += 12;
    packet <<= 4;
  }
}

// The previous frame has ended. Start the next one before decoding the
// replies to it: a frame and its replies take most of a Flight pass, so the
// decoding has to overlap them.
HOT_DRIVER_CODE void dshot_send_frame(const uint16_t *packets, uint32_t active) {
  // The first output on a port overwrites the last frame, the others merge.
  uint32_t written = 0;
#pragma GCC unroll 1
  for (uint32_t motor = 0; motor < DSHOT_OUTPUT_MAX; motor++) {
    if (!(active & (1U << motor)))
      continue;
    const dshot_pin_t &pin = dshot_pins[motor];
    uint32_t *symbol = &dshot_output_buffer[pin.dshot_port][1];
    if (written & (1U << pin.dshot_port)) {
      dshot_write_symbols<true>(symbol, packets[motor], pin);
    } else {
      dshot_write_symbols<false>(symbol, packets[motor], pin);
    }
    written |= 1U << pin.dshot_port;
  }
  for (uint32_t j = 0; j < dshot_gpio_port_count; j++) {
    if (written & (1U << j))
      continue;
    for (uint32_t i = 0; i < DSHOT_DMA_SYMBOLS; i++) {
      dshot_output_buffer[j][i * 3 + 1] = 0;
    }
  }

  const bool telemetry = profile.motor.dshot_telemetry;
  const uint32_t replies = dshot_input_index;
  dma_prepare_tx_memory((void *)dshot_output_buffer, dshot_gpio_port_count * sizeof(dshot_output_buffer[0]));
  if (telemetry) {
    dshot_input_index = replies ^ 1U;
    dma_prepare_rx_memory((void *)dshot_input_buffer[replies ^ 1U], dshot_gpio_port_count * sizeof(dshot_input_buffer[0][0]));
    for (uint32_t j = 0; j < dshot_gpio_port_count; j++) {
      dshot_port_set_output(j);
    }
  }

#ifdef STM32F4
  while (!dma_can_use_dma2(DMA_DEVICE_INVALID))
    __NOP();
#endif

  MEMORY_BARRIER();
  dshot_phase = dshot_gpio_port_count * (telemetry ? 2 : 1);
  for (uint32_t j = 0; j < dshot_gpio_port_count; j++) {
    dshot_dma_setup_output(j);
  }

  if (telemetry) {
    dshot_decode_replies(replies, active);
  }
}

bool dshot_frame_done() {
  return dshot_phase == 0;
}

void dshot_init_outputs(uint32_t mask) {
  dshot_refresh_timing();
  dshot_gpio_port_count = 0;
  for (uint32_t j = 0; j < DSHOT_MAX_PORT_COUNT; j++) {
    dshot_gpio_ports[j].gpio = nullptr;
    dshot_gpio_ports[j].set_mask = 0;
    dshot_gpio_ports[j].reset_mask = 0;
    dshot_gpio_ports[j].moder_mask = 0;
    dshot_gpio_ports[j].moder_output = 0;
    dshot_gpio_ports[j].tim = nullptr;
    dshot_gpio_ports[j].tim_dier_mask = 0;
    dshot_gpio_ports[j].dma = nullptr;
    dshot_gpio_ports[j].dma_cr_output = 0;
    dshot_gpio_ports[j].dma_cr_input = 0;
  }
  for (uint32_t i = 0; i < DSHOT_OUTPUT_MAX; i++) {
    if (mask & (1U << i))
      dshot_init_motor_pin(i);
  }

  for (uint32_t j = 0; j < dshot_gpio_port_count; j++) {
    dshot_gpio_port_t *port = &dshot_gpio_ports[j];

    port->timer_tag = target.dma[port->dma_device].tag;
    if (port->timer_tag == 0 || target.dma[port->dma_device].dma == DMA_STREAM_INVALID) {
      failloop(FAILLOOP_DMA);
    }

    dshot_init_gpio_port(port);

    for (uint8_t i = 0; i < DSHOT_DMA_SYMBOLS; i++) {
      dshot_output_buffer[j][i * 3 + 0] = port->set_mask;   // start bit
      dshot_output_buffer[j][i * 3 + 1] = 0;                // actual bit, set below
      dshot_output_buffer[j][i * 3 + 2] = port->reset_mask; // return line to low
    }
    dshot_output_buffer[j][DSHOT_DMA_SYMBOLS * 3 + 0] = port->reset_mask; // hold
    dshot_output_buffer[j][DSHOT_DMA_SYMBOLS * 3 + 1] = 0;
    dshot_output_buffer[j][DSHOT_DMA_SYMBOLS * 3 + 2] = 0;
  }
}

#endif
