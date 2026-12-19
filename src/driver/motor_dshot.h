#pragma once

#include "core/profile.h"
#include "core/project.h"
#include "driver/dma.h"
#include "driver/gpio.h"
#include "driver/motor.h"

#define DSHOT_CMD_BEEP1 1
#define DSHOT_CMD_BEEP2 2
#define DSHOT_CMD_BEEP3 3
#define DSHOT_CMD_BEEP4 4
#define DSHOT_CMD_BEEP5 5 // 5 currently uses the same tone as 4 in BLHeli_S.

#define DSHOT_CMD_SPIN_DIRECTION_1 7
#define DSHOT_CMD_SPIN_DIRECTION_2 8
#define DSHOT_CMD_SAVE_SETTINGS 12

#define DSHOT_CMD_SPIN_DIRECTION_NORMAL 20
#define DSHOT_CMD_SPIN_DIRECTION_REVERSED 21

#define DSHOT_CMD_MOTOR_STOP 0

#define DSHOT_THROTTLE_MIN 48
#define DSHOT_THROTTLE_MAX 2047

#define DSHOT_3D_REVERSE_MIN 48
#define DSHOT_3D_REVERSE_MAX 1047
#define DSHOT_3D_FORWARD_MIN 1048
#define DSHOT_3D_FORWARD_MAX 2047

#define DSHOT_DIR_CHANGE_IDLE_TIME_US 10000
#define DSHOT_DIR_CHANGE_CMD_TIME_US 1000

#define DSHOT_TIME profile.motor.dshot_time

#define GCR_TIME ((DSHOT_TIME * 5) / 4)

// 30us delay, 5us buffer, 21 bits for worst case, sampled three times per bit
#define GCR_SYMBOL_TIME_MAX (((DSHOT_TIME_MAX * 5) / 4) * 3)
#define GCR_DMA_BUFFER_SIZE (((30 + 5) * GCR_SYMBOL_TIME_MAX) / 1000 + 21 * 3)
// Round up to an even halfword count so every port's buffer starts 4-byte aligned.
#define GCR_DMA_BUFFER_STRIDE ((GCR_DMA_BUFFER_SIZE + 1) & ~1)

// Transport, one per MCU family; outputs are target output slots.
// Prepares the pins of the outputs in mask, from motor_dshot_init().
void dshot_init_outputs(uint32_t mask);
// Sends packets[i] to every output in mask. With bidirectional DShot, also
// passes the replies to the previous frame to dshot_update_rpm().
void dshot_send_frame(const uint16_t *packets, uint32_t mask);
// True once the frame, and with bidirectional DShot the reply capture, ended.
bool dshot_frame_done();

// eRPM / 100 from a reply sampled three times per GCR bit, one sample per
// element masked by pin_mask; 0 when stopped, DSHOT_REPLY_INVALID when the
// reply is corrupt, DSHOT_REPLY_NONE without one. ESCs skip replies while busy:
// Bluejay only prepares the next one between commutation steps.
static constexpr uint32_t DSHOT_REPLY_INVALID = 0xffffffff;
static constexpr uint32_t DSHOT_REPLY_NONE = 0xfffffffe;
// idle_samples: leading samples known to be high on the pin, from dshot_gcr_idle_samples().
uint32_t dshot_decode_gcr(uint16_t *dma_buffer, uint32_t pin_mask, uint32_t sample_count = GCR_DMA_BUFFER_SIZE, uint32_t idle_samples = 0);
uint32_t dshot_gcr_idle_samples(const uint16_t *dma_buffer, uint32_t port_mask, uint32_t sample_count);

// Publishes a decoded reply to state.dshot_rpm and state.dshot_errors.
void dshot_update_rpm(uint32_t slot, uint32_t reply);

// Runtime GCR reply sample count for the configured DShot rate, capped at
// GCR_DMA_BUFFER_SIZE so slower DShot rates avoid over-capturing idle line.
static inline uint32_t dshot_gcr_buffer_size() {
  const uint32_t gcr_khz = (DSHOT_TIME * 5U) / 4U;
  const uint32_t samples = ((30U + 5U) * gcr_khz * 3U) / 1000U + 21U * 3U;
  return samples < GCR_DMA_BUFFER_SIZE ? samples : GCR_DMA_BUFFER_SIZE;
}

#ifdef USE_DSHOT_BITBANG
typedef struct {
  uint32_t pin_mask;
  uint32_t dshot_port;

  uint32_t set_mask;
  uint32_t reset_mask;
} dshot_pin_t;

typedef struct {
  gpio_port_t *gpio;

  uint32_t set_mask;
  uint32_t reset_mask;
  uint32_t moder_mask;
  uint32_t moder_output;

  timer_dev_t *tim;
  uint32_t tim_dier_mask;
  const dma_stream_def_t *dma;
  uint32_t dma_cr_output;
  uint32_t dma_cr_input;

  resource_tag_t timer_tag;

  dma_device_t dma_device;
} dshot_gpio_port_t;

#define DSHOT_SYMBOL_TIME (PWM_CLOCK_FREQ_HZ / (3 * DSHOT_TIME * 1000) - 1)
#define GCR_SYMBOL_TIME (PWM_CLOCK_FREQ_HZ / (3 * GCR_TIME * 1000) - 1)

#define DSHOT_MAX_PORT_COUNT 3

#define DSHOT_DMA_SYMBOLS (16)
// One more symbol holds the line idle, so the ESC has sampled the last bit
// before a bidirectional pin turns to input.
#define DSHOT_DMA_BUFFER_SIZE (3 * (DSHOT_DMA_SYMBOLS + 1))

extern volatile uint32_t dshot_phase;

extern uint32_t dshot_symbol_time;
extern uint32_t gcr_symbol_time;
extern uint32_t gcr_sample_count;

extern uint8_t dshot_gpio_port_count;
extern dshot_gpio_port_t dshot_gpio_ports[DSHOT_MAX_PORT_COUNT];

// Replies to the frame in flight land in dshot_input_buffer[dshot_input_index];
// the other one holds the previous replies while Flight decodes them.
extern volatile uint32_t dshot_input_index;
extern DMA_RAM uint16_t dshot_input_buffer[2][DSHOT_MAX_PORT_COUNT][GCR_DMA_BUFFER_STRIDE];
extern DMA_RAM uint32_t dshot_output_buffer[DSHOT_MAX_PORT_COUNT][DSHOT_DMA_BUFFER_SIZE];

const dshot_gpio_port_t *dshot_gpio_for_device(const dma_device_t dev);

void dshot_refresh_timing();
void dshot_init_gpio_port(dshot_gpio_port_t *port);

void dshot_gpio_init_output(gpio_pins_t pin);
void dshot_dma_setup_output(uint32_t index);

void dshot_gpio_init_input(gpio_pins_t pin);
void dshot_dma_setup_input(uint32_t index);

void dshot_port_set_output(uint32_t index);
void dshot_port_set_input(uint32_t index);
#endif
