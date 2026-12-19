#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "core/project.h"
#include "driver/dma.h"
#include "driver/gpio.h"
#include "driver/rcc.h"

typedef enum {
  SPI_MODE_INVALID,
  SPI_MODE_LEADING_EDGE,
  SPI_MODE_TRAILING_EDGE,
} spi_mode_t;

typedef struct {
  uint8_t channel_index;
  spi_port_t *channel;
  rcc_reg_t rcc;
  dma_device_t dma_rx;
  dma_device_t dma_tx;
  uint32_t irq;
} spi_port_def_t;

#define SPI_TXN_MAX 16
// Keep an empty ring slot even when every transaction is on one port.
#define SPI_TXN_QUEUE_SIZE (SPI_TXN_MAX + 1)
#define SPI_TXN_SEG_MAX 8
// SD writes include a token, a 512-byte block, CRC and a response byte.
#define SPI_TXN_BUFFER_SIZE DMA_ALIGN(512 + 4)

typedef enum {
  TXN_CONST,
  TXN_BUFFER,
} spi_txn_segment_type_t;

typedef struct {
  spi_txn_segment_type_t type;
  union {
    struct {
      uint8_t bytes[8];
    };
    struct {
      const uint8_t *tx_data;
      uint8_t *rx_data;
    };
  };
  uint32_t size;
} spi_txn_segment_t;

template <typename... Bytes>
constexpr spi_txn_segment_t spi_make_seg_const(Bytes... bytes) {
  return spi_txn_segment_t{.type = TXN_CONST, .bytes = {static_cast<uint8_t>(bytes)...}, .size = sizeof...(bytes)};
}

constexpr spi_txn_segment_t spi_make_seg_buffer(uint8_t *rx_data, const uint8_t *tx_data, uint32_t size) {
  return spi_txn_segment_t{.type = TXN_BUFFER, .tx_data = tx_data, .rx_data = rx_data, .size = size};
}

struct spi_bus_device;

typedef enum {
  TXN_IDLE,
  TXN_WAITING,
  TXN_READY,
  TXN_IN_PROGRESS,
} spi_txn_status_t;

typedef enum {
  TXN_DELAYED_RX = (1 << 1),
} spi_txn_flags_t;

typedef void (*spi_txn_done_fn_t)(void *arg);

// TX data is copied into the transaction buffer on submit; only the
// destination of received bytes has to outlive it.
typedef struct {
  uint8_t *rx_data;
  uint32_t size;
} spi_txn_rx_segment_t;

typedef struct {
  struct spi_bus_device *bus;

  volatile spi_txn_status_t status;

  uint8_t flags;
  spi_txn_rx_segment_t segments[SPI_TXN_SEG_MAX];
  uint8_t segment_count;

  uint8_t *buffer;
  uint32_t size;

  spi_txn_done_fn_t done_fn;
  void *done_fn_arg;
} spi_txn_t;

typedef struct {
  const spi_txn_segment_t *segs;
  uint32_t seg_count;

  spi_txn_done_fn_t done_fn;
  void *done_fn_arg;
} spi_txn_opts_t;

typedef struct spi_bus_device {
  spi_ports_t port;
  gpio_pins_t nss;

  bool (*poll_fn)();

  spi_mode_t mode;
  uint32_t hz;
} spi_bus_device_t;

typedef struct spi_bus {
  bool is_init;

  volatile bool dma_done = true;
  volatile bool dma_rx_done = true;
  volatile bool dma_tx_done = true;

  // only modified by the main loop
  volatile uint8_t txn_head;
  // only modified by the intterupt or protected code
  volatile uint8_t txn_tail;

  spi_txn_t *txns[SPI_TXN_QUEUE_SIZE];

  spi_mode_t mode;
  uint32_t hz;
} spi_device_t;

extern spi_device_t spi_dev[SPI_PORT_MAX];
extern const spi_port_def_t spi_port_defs[SPI_PORT_MAX];

void spi_bus_device_init(const spi_bus_device_t *bus);

void spi_txn_wait(spi_bus_device_t *bus);
bool spi_txn_continue_port(spi_ports_t port);

void spi_seg_submit_ex(spi_bus_device_t *bus, const spi_txn_opts_t opts);
void spi_seg_submit_dma_wait_ex(spi_bus_device_t *bus, const spi_txn_segment_t *segs, uint32_t count);
void spi_seg_submit_wait_ex(spi_bus_device_t *bus, const spi_txn_segment_t *segs, const uint32_t count);

static inline void spi_csn_enable(spi_bus_device_t *bus) { gpio_pin_reset(bus->nss); }
static inline void spi_csn_disable(spi_bus_device_t *bus) { gpio_pin_set(bus->nss); }

static inline bool spi_txn_continue(spi_bus_device_t *bus) { return spi_txn_continue_port(bus->port); }

static inline void spi_bus_device_reconfigure(spi_bus_device_t *bus, spi_mode_t mode, uint32_t hz) {
  bus->mode = mode;
  bus->hz = hz;
}

// Targets omit SPI streams for ports whose devices only use polled transfers.
static inline bool spi_port_has_dma(spi_ports_t port) {
  return target.dma[spi_port_defs[port].dma_tx].dma != DMA_STREAM_INVALID;
}

static inline bool spi_dma_is_ready(spi_ports_t port) {
  const spi_device_t *dev = &spi_dev[port];
  return dev->dma_done;
}

static inline bool spi_txn_ready(spi_bus_device_t *bus) {
  const spi_device_t *dev = &spi_dev[bus->port];
  return dev->txn_head == dev->txn_tail;
}

bool spi_txn_has_free(void);
uint8_t spi_txn_free_count(void);

// Background workers use DMA even for short commands, so preemption never
// leaves a higher-priority task waiting on a suspended byte-polling writer.
template <size_t N>
inline void spi_seg_submit_dma_wait(spi_bus_device_t *bus, const spi_txn_segment_t (&segs)[N]) {
  spi_seg_submit_dma_wait_ex(bus, segs, N);
}

template <size_t N>
  requires(N < SPI_TXN_SEG_MAX)
inline void spi_seg_submit_wait(spi_bus_device_t *bus, const spi_txn_segment_t (&segs)[N]) {
  spi_seg_submit_wait_ex(bus, segs, N);
}

template <size_t N>
  requires(N < SPI_TXN_SEG_MAX)
inline void spi_seg_submit_array(spi_bus_device_t *bus, const spi_txn_segment_t (&segs)[N], spi_txn_opts_t opts = {}) {
  opts.segs = segs;
  opts.seg_count = N;
  spi_seg_submit_ex(bus, opts);
}

#define spi_seg_submit(_bus, _segs, ...) \
  spi_seg_submit_array(_bus, _segs, spi_txn_opts_t{__VA_ARGS__})
#define spi_seg_submit_continue(_bus, _segs, ...) ({ \
  spi_seg_submit(_bus, _segs, __VA_ARGS__);          \
  spi_txn_continue(_bus);                            \
})

static inline void spi_txn_set_done(void *arg) { *((bool *)arg) = true; }
#define spi_seg_submit_check(_bus, _segs, ...)                      \
  ({                                                                \
    static volatile bool __did_submit__ = false;                    \
    static volatile bool __is_done__ = false;                       \
    if (!__did_submit__) {                                          \
      __VA_ARGS__;                                                  \
      spi_seg_submit_continue(_bus, _segs,                          \
                              .done_fn = spi_txn_set_done,          \
                              .done_fn_arg = (void *)&__is_done__); \
      __did_submit__ = true;                                        \
    }                                                               \
    const bool temp = __is_done__;                                  \
    if (__is_done__) {                                              \
      __did_submit__ = false;                                       \
      __is_done__ = false;                                          \
    }                                                               \
    temp;                                                           \
  })
