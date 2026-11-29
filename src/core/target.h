#pragma once

#include <cbor.h>
#include <stdbool.h>

#include "driver/dma.h"
#include "rx/rx.h"

#define LED_MAX 4
static constexpr uint8_t PINIO_MAX = 4;
static constexpr uint8_t PINIO_LABEL_LEN = 32;
static constexpr uint8_t PINIO_DESCRIPTION_LEN = 96;
#define SDIO_PORT_MAX 3 // Index zero is unused; H743 supports SDMMC1 and SDMMC2.

#define GPIO_AF(pin, af, tag)
#define GPIO_PIN(port, num) PIN_##port##num,
typedef enum {
  PIN_NONE,
#include "gpio_pins.in"
  PINS_MAX,
} __attribute__((__packed__)) gpio_pins_t;
#undef GPIO_PIN
#undef GPIO_AF

typedef enum {
  MOTOR_PIN0,
  MOTOR_PIN1,
  MOTOR_PIN2,
  MOTOR_PIN3,
  MOTOR_PIN4,
  MOTOR_PIN5,
  MOTOR_PIN6,
  MOTOR_PIN7,
  MOTOR_PIN8,
  MOTOR_PIN9,
  MOTOR_PIN10,
  MOTOR_PIN11,
  MOTOR_PIN12,
  MOTOR_PIN13,
  MOTOR_PIN14,
  MOTOR_PIN15,
  MOTOR_PIN_MAX
} __attribute__((__packed__)) motor_pin_t;

// DShot is served on the first output slots only; the later ones carry PWM
// or brushed outputs.
static constexpr uint32_t DSHOT_OUTPUT_MAX = 8;

typedef enum {
  VEHICLE_TYPE_MULTI = (1 << 0),
  VEHICLE_TYPE_ROVER = (1 << 1),
  VEHICLE_TYPE_WING = (1 << 2),
} vehicle_type_t;

typedef uint8_t vehicle_flags_t;

typedef enum {
  OUTPUT_CAP_PWM = (1 << 0),
  OUTPUT_CAP_DSHOT = (1 << 1),
  OUTPUT_CAP_BRUSHED = (1 << 2),
} output_cap_t;

typedef uint8_t output_caps_t;

// Shared with profile.h via project.h; the defaults structs below and the
// profile vtx config both store this.
typedef enum {
  VTX_PROTOCOL_INVALID,
  VTX_PROTOCOL_TRAMP,
  VTX_PROTOCOL_SMART_AUDIO,
  VTX_PROTOCOL_MSP_VTX,

  VTX_PROTOCOL_MAX,
} __attribute__((__packed__)) vtx_protocol_t;

typedef struct {
  gpio_pins_t pin;
  output_caps_t caps;
} target_output_t;

typedef target_output_t target_output_array[MOTOR_PIN_MAX];

#define TARGET_OUTPUT_MEMBERS   \
  START_STRUCT(target_output_t) \
  MEMBER(pin, gpio_pins_t)      \
  MEMBER(caps, output_caps_t)   \
  END_STRUCT()

typedef enum {
  SPI_PORT_INVALID,
  SPI_PORT1,
  SPI_PORT2,
  SPI_PORT3,
  SPI_PORT4,
  SPI_PORT5,
  SPI_PORT6,
  SPI_PORT_MAX,
} __attribute__((__packed__)) spi_ports_t;

typedef enum {
  I2C_PORT_INVALID,
  I2C_PORT1,
  I2C_PORT2,
  I2C_PORT3,
  I2C_PORT4,
  I2C_PORT_MAX,
} __attribute__((__packed__)) i2c_ports_t;

typedef enum {
  SERIAL_PORT_INVALID,
  SERIAL_PORT1,
  SERIAL_PORT2,
#if !defined(STM32F411) && !defined(RP2350)
  SERIAL_PORT3,
  SERIAL_PORT4,
  SERIAL_PORT5,
#endif
#if !defined(STM32G4) && !defined(RP2350)
  SERIAL_PORT6,
#endif
#if defined(STM32F7) || defined(STM32H7) || defined(AT32F4)
  SERIAL_PORT7,
  SERIAL_PORT8,
#endif
  SERIAL_PORT_MAX,

  SERIAL_SOFT_INVALID = 100,
  SERIAL_SOFT_PORT1,
  SERIAL_SOFT_PORT2,
  SERIAL_SOFT_PORT3,
  SERIAL_SOFT_MAX,

  SERIAL_SOFT_START = SERIAL_SOFT_INVALID,
  SERIAL_SOFT_COUNT = SERIAL_SOFT_MAX - SERIAL_SOFT_START,
} __attribute__((__packed__)) serial_ports_t;

typedef struct {
#if defined(STM32H7) || defined(STM32G4) || defined(AT32)
  uint32_t request;
#else
  uint32_t channel;
#endif
  resource_tag_t tag;
  dma_stream_t dma;
} target_dma_t;

typedef target_dma_t target_dma_array_t[DMA_DEVICE_MAX];

#if defined(STM32H7) || defined(STM32G4) || defined(AT32)
#define TARGET_DMA_MEMBERS    \
  START_STRUCT(target_dma_t)  \
  MEMBER(request, uint32_t)   \
  MEMBER(tag, resource_tag_t) \
  MEMBER(dma, dma_stream_t)   \
  END_STRUCT()
#else
#define TARGET_DMA_MEMBERS    \
  START_STRUCT(target_dma_t)  \
  MEMBER(channel, uint32_t)   \
  MEMBER(tag, resource_tag_t) \
  MEMBER(dma, dma_stream_t)   \
  END_STRUCT()
#endif

typedef struct {
  gpio_pins_t pin;
  bool invert;
} target_led_t;

#define TARGET_LED_MEMBERS   \
  START_STRUCT(target_led_t) \
  MEMBER(pin, gpio_pins_t)   \
  MEMBER(invert, bool)       \
  END_STRUCT()

typedef struct {
  gpio_pins_t pin;
  bool invert;
} target_invert_pin_t;

typedef struct {
  gpio_pins_t pin;
  bool invert;
  uint8_t label[PINIO_LABEL_LEN];
  uint8_t description[PINIO_DESCRIPTION_LEN];
} target_pinio_t;

#define TARGET_PINIO_MEMBERS                     \
  START_STRUCT(target_pinio_t)                   \
  MEMBER(pin, gpio_pins_t)                        \
  MEMBER(invert, bool)                           \
  TSTR_MEMBER(label, PINIO_LABEL_LEN)             \
  TSTR_MEMBER(description, PINIO_DESCRIPTION_LEN) \
  END_STRUCT()

#define TARGET_BUZZER_MEMBERS       \
  START_STRUCT(target_invert_pin_t) \
  MEMBER(pin, gpio_pins_t)          \
  MEMBER(invert, bool)              \
  END_STRUCT()

typedef struct {
  uint8_t index;
  gpio_pins_t rx;
  gpio_pins_t tx;
  gpio_pins_t inverter;
} target_serial_port_t;

#define TARGET_SERIAL_MEMBERS        \
  START_STRUCT(target_serial_port_t) \
  MEMBER(index, uint8_t)             \
  MEMBER(rx, gpio_pins_t)            \
  MEMBER(tx, gpio_pins_t)            \
  MEMBER(inverter, gpio_pins_t)      \
  END_STRUCT()

typedef struct {
  uint8_t index;
  gpio_pins_t sda;
  gpio_pins_t scl;
} target_i2c_port_t;

#define TARGET_I2C_MEMBERS        \
  START_STRUCT(target_i2c_port_t) \
  MEMBER(index, uint8_t)          \
  MEMBER(sda, gpio_pins_t)        \
  MEMBER(scl, gpio_pins_t)        \
  END_STRUCT()

typedef struct {
  uint8_t index;
  gpio_pins_t miso;
  gpio_pins_t mosi;
  gpio_pins_t sck;
} target_spi_port_t;

#define TARGET_SPI_MEMBERS        \
  START_STRUCT(target_spi_port_t) \
  MEMBER(index, uint8_t)          \
  MEMBER(miso, gpio_pins_t)       \
  MEMBER(mosi, gpio_pins_t)       \
  MEMBER(sck, gpio_pins_t)        \
  END_STRUCT()

typedef struct {
  spi_ports_t port;
  gpio_pins_t nss;
} target_spi_device_t;

typedef struct {
  uint8_t index;
  gpio_pins_t clk;
  gpio_pins_t cmd;
  gpio_pins_t d0;
  gpio_pins_t d1;
  gpio_pins_t d2;
  gpio_pins_t d3;
} target_sdio_port_t;

#define TARGET_SDIO_MEMBERS        \
  START_STRUCT(target_sdio_port_t) \
  MEMBER(index, uint8_t)           \
  MEMBER(clk, gpio_pins_t)         \
  MEMBER(cmd, gpio_pins_t)         \
  MEMBER(d0, gpio_pins_t)          \
  MEMBER(d1, gpio_pins_t)          \
  MEMBER(d2, gpio_pins_t)          \
  MEMBER(d3, gpio_pins_t)          \
  END_STRUCT()

typedef struct {
  spi_ports_t port;
  gpio_pins_t nss;
  // Selects an entry in sdio_ports (H743 SDMMC1 or SDMMC2, four-bit).
  // Mutually exclusive with SPI port/nss. Zero selects the legacy SPI path.
  uint8_t sdio;
} target_sdcard_t;

#define TARGET_SDCARD_MEMBERS   \
  START_STRUCT(target_sdcard_t) \
  MEMBER(port, uint8_t)         \
  MEMBER(nss, gpio_pins_t)      \
  MEMBER(sdio, uint8_t)         \
  END_STRUCT()

#define TARGET_SPI_DEVICE_MEMBERS   \
  START_STRUCT(target_spi_device_t) \
  MEMBER(port, uint8_t)             \
  MEMBER(nss, gpio_pins_t)          \
  END_STRUCT()

typedef struct {
  spi_ports_t port;
  gpio_pins_t nss;
  gpio_pins_t exti;
} target_gyro_spi_device_t;

#define TARGET_GYRO_SPI_DEVICE_MEMBERS   \
  START_STRUCT(target_gyro_spi_device_t) \
  MEMBER(port, uint8_t)                  \
  MEMBER(nss, gpio_pins_t)               \
  MEMBER(exti, gpio_pins_t)              \
  END_STRUCT()

typedef struct {
  spi_ports_t port;
  gpio_pins_t nss;
  gpio_pins_t exti;
  gpio_pins_t ant_sel;
  gpio_pins_t lna_en;
  gpio_pins_t tx_en;
  gpio_pins_t busy;
  bool busy_exti;
  gpio_pins_t reset;
} target_rx_spi_device_t;

#define TARGET_RX_SPI_DEVICE_MEMBERS   \
  START_STRUCT(target_rx_spi_device_t) \
  MEMBER(port, uint8_t)                \
  MEMBER(nss, gpio_pins_t)             \
  MEMBER(exti, gpio_pins_t)            \
  MEMBER(ant_sel, gpio_pins_t)         \
  MEMBER(lna_en, gpio_pins_t)          \
  MEMBER(tx_en, gpio_pins_t)           \
  MEMBER(busy, gpio_pins_t)            \
  MEMBER(busy_exti, bool)              \
  MEMBER(reset, gpio_pins_t)           \
  END_STRUCT()

// Analog video overlay drawn by the MCU itself: sync comes from a comparator
// on the camera signal; enable switches the video mux to the overlay level,
// white selects white over black.
typedef struct {
  gpio_pins_t white;
  gpio_pins_t enable;
  gpio_pins_t sync;
} target_video_osd_t;

#define TARGET_VIDEO_OSD_MEMBERS   \
  START_STRUCT(target_video_osd_t) \
  MEMBER(white, gpio_pins_t)       \
  MEMBER(enable, gpio_pins_t)      \
  MEMBER(sync, gpio_pins_t)        \
  END_STRUCT()

typedef struct {
  i2c_ports_t port;
} target_i2c_device_t;

#define TARGET_I2C_DEVICE_MEMBERS   \
  START_STRUCT(target_i2c_device_t) \
  MEMBER(port, uint8_t)             \
  END_STRUCT()

// Initial serial/receiver/vtx assignments supplied by the target.
// Zero-initialized fields mean "no target default" and preserve generic
// behavior; protocol strings unknown to the decoder map to the enum's
// INVALID value.
// Port numbers follow serial_ports_t: UART index for hardware ports,
// SERIAL_SOFT_PORT1 (101) and up for soft serial.
typedef struct {
  serial_ports_t rx;
  serial_ports_t smart_audio;
  serial_ports_t digital_vtx;
  serial_ports_t gps;
} target_defaults_serial_t;

#define TARGET_DEFAULTS_SERIAL_MEMBERS   \
  START_STRUCT(target_defaults_serial_t) \
  MEMBER(rx, uint8_t)                    \
  MEMBER(smart_audio, uint8_t)           \
  MEMBER(digital_vtx, uint8_t)           \
  MEMBER(gps, uint8_t)                   \
  END_STRUCT()

typedef struct {
  rx_protocol_t protocol;
} target_defaults_receiver_t;

#define TARGET_DEFAULTS_RECEIVER_MEMBERS       \
  START_STRUCT(target_defaults_receiver_t)     \
  MEMBER(protocol, rx_protocol_t)              \
  END_STRUCT()

typedef struct {
  vtx_protocol_t protocol;
} target_defaults_vtx_t;

#define TARGET_DEFAULTS_VTX_MEMBERS    \
  START_STRUCT(target_defaults_vtx_t)  \
  MEMBER(protocol, vtx_protocol_t)     \
  END_STRUCT()

typedef struct {
  target_defaults_serial_t serial;
  target_defaults_receiver_t receiver;
  target_defaults_vtx_t vtx;
} target_defaults_t;

#define TARGET_DEFAULTS_MEMBERS                \
  START_STRUCT(target_defaults_t)              \
  MEMBER(serial, target_defaults_serial_t)     \
  MEMBER(receiver, target_defaults_receiver_t) \
  MEMBER(vtx, target_defaults_vtx_t)           \
  END_STRUCT()

typedef struct {
  uint8_t name[32];
  uint8_t manufacturer[32];

  target_led_t leds[LED_MAX];
  target_serial_port_t serial_ports[SERIAL_PORT_MAX];
  target_serial_port_t serial_soft_ports[SERIAL_SOFT_COUNT];
  target_spi_port_t spi_ports[SPI_PORT_MAX];
  target_sdio_port_t sdio_ports[SDIO_PORT_MAX];
  target_i2c_port_t i2c_ports[I2C_PORT_MAX];

  target_gyro_spi_device_t gyro;
  uint8_t gyro_orientation;
  target_spi_device_t osd;
  target_video_osd_t video_osd;
  target_spi_device_t flash;
  target_sdcard_t sdcard;
  target_rx_spi_device_t rx_spi;

  target_i2c_device_t baro;

  gpio_pins_t usb_detect;
  target_pinio_t pinio[PINIO_MAX];
  gpio_pins_t vbat;
  gpio_pins_t ibat;
  gpio_pins_t rgb_led;

  target_invert_pin_t sdcard_detect;
  target_invert_pin_t buzzer;
  target_output_t outputs[MOTOR_PIN_MAX];

  vehicle_flags_t vehicles;
  uint16_t vbat_scale;
  uint16_t ibat_scale;

  target_dma_t dma[DMA_DEVICE_MAX];

  target_defaults_t defaults;
} target_t;

#define TARGET_MEMBERS                                                           \
  START_STRUCT(target_t)                                                         \
  TSTR_MEMBER(name, 32)                                                          \
  TSTR_MEMBER(manufacturer, 32)                                                  \
  ARRAY_MEMBER(leds, LED_MAX, target_led_t)                                      \
  INDEX_ARRAY_MEMBER(serial_ports, SERIAL_PORT_MAX, target_serial_port_t)        \
  INDEX_ARRAY_MEMBER(serial_soft_ports, SERIAL_SOFT_COUNT, target_serial_port_t) \
  INDEX_ARRAY_MEMBER(spi_ports, SPI_PORT_MAX, target_spi_port_t)                 \
  INDEX_ARRAY_MEMBER(sdio_ports, SDIO_PORT_MAX, target_sdio_port_t)              \
  INDEX_ARRAY_MEMBER(i2c_ports, I2C_PORT_MAX, target_i2c_port_t)                 \
  MEMBER(gyro, target_gyro_spi_device_t)                                         \
  MEMBER(gyro_orientation, uint8_t)                                              \
  MEMBER(osd, target_spi_device_t)                                               \
  MEMBER(video_osd, target_video_osd_t)                                          \
  MEMBER(flash, target_spi_device_t)                                             \
  MEMBER(sdcard, target_sdcard_t)                                                \
  MEMBER(rx_spi, target_rx_spi_device_t)                                         \
  MEMBER(baro, target_i2c_device_t)                                              \
  MEMBER(usb_detect, gpio_pins_t)                                                \
  ARRAY_MEMBER(pinio, PINIO_MAX, target_pinio_t)                                \
  MEMBER(vbat, gpio_pins_t)                                                      \
  MEMBER(ibat, gpio_pins_t)                                                      \
  MEMBER(rgb_led, gpio_pins_t)                                                   \
  MEMBER(sdcard_detect, target_invert_pin_t)                                     \
  MEMBER(buzzer, target_invert_pin_t)                                            \
  MEMBER(outputs, target_output_array)                                           \
  MEMBER(vehicles, vehicle_flags_t)                                              \
  MEMBER(vbat_scale, uint16_t)                                                   \
  MEMBER(ibat_scale, uint16_t)                                                   \
  MEMBER(dma, target_dma_array_t)                                                  \
  MEMBER(defaults, target_defaults_t)                                              \
  END_STRUCT()

typedef enum {
  FEATURE_BRUSHLESS = (1 << 1),
  FEATURE_OSD = (1 << 2),
  FEATURE_BLACKBOX = (1 << 3),
  FEATURE_DEBUG = (1 << 4),
} target_feature_t;

typedef struct {
  const char *mcu;
  const char *git_version;
  uint32_t firmware_version;
  uint32_t quic_protocol_version;

  uint32_t features;
  rx_protocol_t rx_protocols[RX_PROTOCOL_MAX];

  uint8_t gyro_id;
  uint8_t baro_id;     // baro_types_t found by baro_init(), BARO_TYPE_INVALID without one
  uint8_t airspeed_id; // airspeed_sensor_t detected for profile.wing.airspeed_sensor, AIRSPEED_SENSOR_NONE without one; IO detects again when a disarmed profile write changes the selection
  uint8_t vehicle_type;

  uint8_t uid[8]; // get_chip_uid64(), big-endian
} target_info_t;

#define TARGET_INFO_MEMBERS                            \
  START_STRUCT(target_info_t)                          \
  STR_MEMBER(mcu)                                      \
  STR_MEMBER(git_version)                              \
  MEMBER(firmware_version, uint32_t)                   \
  MEMBER(quic_protocol_version, uint32_t)              \
  MEMBER(features, uint32_t)                           \
  ARRAY_MEMBER(rx_protocols, RX_PROTOCOL_MAX, uint8_t) \
  MEMBER(gyro_id, uint8_t)                             \
  MEMBER(baro_id, uint8_t)                             \
  MEMBER(airspeed_id, uint8_t)                         \
  MEMBER(vehicle_type, uint8_t)                        \
  BSTR_MEMBER(uid, 8)                                  \
  END_STRUCT()

extern target_t target;
extern target_info_t target_info;

void target_set_feature(target_feature_t feat);
void target_reset_feature(target_feature_t feat);

void target_add_rx_protocol(rx_protocol_t proto);
bool target_has_rx_protocol(rx_protocol_t proto);

bool target_serial_port_valid(const target_serial_port_t *port);
bool target_gyro_spi_device_valid(const target_gyro_spi_device_t *dev);
bool target_spi_device_valid(const target_spi_device_t *dev);
bool target_sdcard_spi_valid();
bool target_sdcard_sdio_valid();
bool target_sdio_port_valid(const target_sdio_port_t *port);
bool target_spi_port_valid(const target_spi_port_t *port);
bool target_i2c_port_valid(const target_i2c_port_t *port);
// Fills the runtime fields of target_info; runs before USB can report it.
void target_info_init();
bool target_video_osd_valid(const target_video_osd_t *osd);
void target_init();

cbor_result_t cbor_encode_gpio_pins_t(cbor_value_t *enc, const gpio_pins_t *t);
cbor_result_t cbor_decode_gpio_pins_t(cbor_value_t *dec, gpio_pins_t *t);
cbor_result_t cbor_encode_vehicle_flags_t(cbor_value_t *enc, const vehicle_flags_t *t);
cbor_result_t cbor_decode_vehicle_flags_t(cbor_value_t *dec, vehicle_flags_t *t);
cbor_result_t cbor_encode_output_caps_t(cbor_value_t *enc, const output_caps_t *t);
cbor_result_t cbor_decode_output_caps_t(cbor_value_t *dec, output_caps_t *t);
cbor_result_t cbor_encode_target_output_array(cbor_value_t *enc, const target_output_t (*outputs)[MOTOR_PIN_MAX]);
cbor_result_t cbor_decode_target_output_array(cbor_value_t *dec, target_output_t (*outputs)[MOTOR_PIN_MAX]);

cbor_result_t cbor_encode_target_t(cbor_value_t *enc, const target_t *t);
cbor_result_t cbor_decode_target_t(cbor_value_t *dec, target_t *t);

cbor_result_t cbor_encode_target_dma_t(cbor_value_t *enc, const target_dma_t *dma);
cbor_result_t cbor_decode_target_dma_t(cbor_value_t *dec, target_dma_t *dma);
cbor_result_t cbor_encode_target_info_t(cbor_value_t *enc, const target_info_t *i);
cbor_result_t cbor_encode_target_dma_array_t(cbor_value_t *dec, const target_dma_array_t *dma);
cbor_result_t cbor_decode_target_dma_array_t(cbor_value_t *dec, target_dma_array_t *dma);
cbor_result_t cbor_encode_rx_protocol_t(cbor_value_t *enc, const rx_protocol_t *t);
cbor_result_t cbor_decode_rx_protocol_t(cbor_value_t *dec, rx_protocol_t *t);
cbor_result_t cbor_encode_vtx_protocol_t(cbor_value_t *enc, const vtx_protocol_t *t);
cbor_result_t cbor_decode_vtx_protocol_t(cbor_value_t *dec, vtx_protocol_t *t);
