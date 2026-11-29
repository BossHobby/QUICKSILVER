#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <atomic>

#include "core/project.h"
#include "driver/dma.h"
#include "driver/gpio.h"
#include "driver/rcc.h"

// A transaction still in flight after this has stalled: lost arbitration, a
// line held low or a slave stretching the clock raise no completion interrupt.
static constexpr uint32_t I2C_TXN_TIMEOUT_MS = 10;

typedef struct {
  uint8_t channel_index;
  i2c_port_t *channel;
  rcc_reg_t rcc;
  IRQn_Type event_irq;
  IRQn_Type err_irq;
} i2c_port_def_t;

typedef struct {
  i2c_ports_t port;
  uint8_t address;
} i2c_bus_device_t;

typedef enum {
  MODE_INVALID,
  MODE_READ,
  MODE_WRITE,
} i2c_txn_mode_t;

typedef enum {
  TXN_IDLE,
  TXN_REG,
  TXN_DATA,
  // Ended without an acknowledge or on a bus error. The port stays claimed
  // until its device collects the failure with i2c_txn_failed().
  TXN_FAILED,
} i2c_txn_status_t;

typedef struct {
  i2c_txn_mode_t mode;
  uint8_t address;
  // The ISR fills read buffers before releasing TXN_IDLE.
  std::atomic<i2c_txn_status_t> status;
  uint8_t reg;
  uint8_t *data;
  uint8_t size;
  uint8_t offset;
  uint32_t start_us; // time_micros() when the transaction started
} i2c_txn_t;

typedef struct {
  bool is_init;
  i2c_txn_t txn;
} i2c_device_t;

extern i2c_device_t i2c_dev[I2C_PORT_MAX];
extern const i2c_port_def_t i2c_port_defs[I2C_PORT_MAX];

bool i2c_bus_device_init(const i2c_bus_device_t *bus);

// Wakes the IO worker's I2C devices when a transaction completes in the I2C
// ISR. Coalesced: a device reports I2C_TXN_TIMEOUT_MS while its own transfer,
// or another device's transfer on a shared port, is in flight; everything
// else keeps its own deadline.
void i2c_notify_from_isr();

static inline bool i2c_is_idle(const i2c_bus_device_t *bus) {
  return i2c_dev[bus->port].txn.status.load(std::memory_order_acquire) == TXN_IDLE;
}
// Collects a failure of this device's transaction and frees the port: true
// after TXN_FAILED, or once the transaction stalled past I2C_TXN_TIMEOUT_MS,
// which also resets the port. The read buffer is then invalid. Another
// device's transaction is left to its owner, which has to learn of the failure.
bool i2c_txn_failed(const i2c_bus_device_t *bus);
// Returns once the port is idle, collecting a failed transaction.
void i2c_wait_idle(const i2c_bus_device_t *bus);

void i2c_write_reg(const i2c_bus_device_t *bus, const uint8_t reg, const uint8_t data);
void i2c_write_reg_bytes(const i2c_bus_device_t *bus, const uint8_t reg, const uint8_t *data, const uint32_t size);

uint8_t i2c_read_reg(const i2c_bus_device_t *bus, const uint8_t reg);
void i2c_read_reg_bytes(const i2c_bus_device_t *bus, const uint8_t reg, uint8_t *data, const uint32_t size);
// Reads without a register phase, for devices that only stream a data frame.
void i2c_read_bytes(const i2c_bus_device_t *bus, uint8_t *data, const uint32_t size);

uint32_t i2c_calc_clkctrl(uint32_t pclk_freq, uint32_t i2c_freq_khz, uint32_t dfcoeff);
