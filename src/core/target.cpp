#include "core/target.h"

#include <ctype.h>
#include <string.h>

#include "core/failloop.h"
#include "driver/gpio.h"
#include "io/quic.h"
#include "util/cbor_helper.h"
#include "util/util.h"

FAST_RAM target_t target = {
    .name = "unknown",
};

#define _MACRO_STR(arg) #arg
#define MACRO_STR(name) _MACRO_STR(name)

target_info_t target_info = {
    .mcu = MACRO_STR(MCU_NAME),
    .git_version = MACRO_STR(GIT_VERSION),
    .firmware_version = FIRMWARE_VERSION,
    .quic_protocol_version = QUIC_PROTOCOL_VERSION,

#ifdef DEBUG
    .features = FEATURE_DEBUG,
#else
    .features = 0,
#endif
    // SPI radios are added by rx_spi_detect() once their hardware responds.
    .rx_protocols = {
#ifdef USE_RX_SERIAL
        RX_PROTOCOL_SERIAL_AUTO,
        RX_PROTOCOL_CRSF,
        RX_PROTOCOL_SBUS,
        RX_PROTOCOL_IBUS,
        RX_PROTOCOL_FPORT,
        RX_PROTOCOL_DSM,
        RX_PROTOCOL_REDPINE_SERIAL,
        RX_PROTOCOL_MAVLINK,
#endif
    },

    .gyro_id = 0x0,
    .baro_id = 0x0,
    .airspeed_id = 0x0,

#ifdef VEHICLE_ROVER
    .vehicle_type = VEHICLE_TYPE_ROVER,
#elif defined(VEHICLE_WING)
    .vehicle_type = VEHICLE_TYPE_WING,
#else
    .vehicle_type = VEHICLE_TYPE_MULTI,
#endif
};

#define START_STRUCT CBOR_START_STRUCT_ENCODER
#define END_STRUCT CBOR_END_STRUCT_ENCODER
#define MEMBER CBOR_ENCODE_MEMBER
#define STR_MEMBER CBOR_ENCODE_STR_MEMBER
#define TSTR_MEMBER CBOR_ENCODE_TSTR_MEMBER
#define ARRAY_MEMBER CBOR_ENCODE_ARRAY_MEMBER
#define INDEX_ARRAY_MEMBER CBOR_ENCODE_INDEX_ARRAY_MEMBER
#define STR_ARRAY_MEMBER CBOR_ENCODE_STR_ARRAY_MEMBER
#define BSTR_MEMBER CBOR_ENCODE_BSTR_MEMBER

TARGET_DMA_MEMBERS
TARGET_LED_MEMBERS
TARGET_PINIO_MEMBERS
TARGET_BUZZER_MEMBERS
TARGET_OUTPUT_MEMBERS
TARGET_SERIAL_MEMBERS
TARGET_SPI_MEMBERS
TARGET_SDIO_MEMBERS
TARGET_I2C_MEMBERS
TARGET_SPI_DEVICE_MEMBERS
TARGET_SDCARD_MEMBERS
TARGET_GYRO_SPI_DEVICE_MEMBERS
TARGET_RX_SPI_DEVICE_MEMBERS
TARGET_I2C_DEVICE_MEMBERS
TARGET_VIDEO_OSD_MEMBERS
TARGET_DEFAULTS_SERIAL_MEMBERS
TARGET_DEFAULTS_RECEIVER_MEMBERS
TARGET_DEFAULTS_VTX_MEMBERS
TARGET_DEFAULTS_MEMBERS
TARGET_MEMBERS
TARGET_INFO_MEMBERS

#undef START_STRUCT
#undef END_STRUCT
#undef MEMBER
#undef STR_MEMBER
#undef TSTR_MEMBER
#undef ARRAY_MEMBER
#undef INDEX_ARRAY_MEMBER
#undef STR_ARRAY_MEMBER
#undef BSTR_MEMBER

#define START_STRUCT CBOR_START_STRUCT_DECODER
#define END_STRUCT CBOR_END_STRUCT_DECODER
#define MEMBER CBOR_DECODE_MEMBER
#define STR_MEMBER CBOR_DECODE_STR_MEMBER
#define TSTR_MEMBER CBOR_DECODE_TSTR_MEMBER
#define ARRAY_MEMBER CBOR_DECODE_ARRAY_MEMBER
#define INDEX_ARRAY_MEMBER CBOR_DECODE_INDEX_ARRAY_MEMBER
#define STR_ARRAY_MEMBER CBOR_DECODE_STR_ARRAY_MEMBER

TARGET_DMA_MEMBERS
TARGET_LED_MEMBERS
TARGET_PINIO_MEMBERS
TARGET_BUZZER_MEMBERS
TARGET_OUTPUT_MEMBERS
TARGET_SERIAL_MEMBERS
TARGET_SPI_MEMBERS
TARGET_SDIO_MEMBERS
TARGET_I2C_MEMBERS
TARGET_GYRO_SPI_DEVICE_MEMBERS
TARGET_SPI_DEVICE_MEMBERS
TARGET_SDCARD_MEMBERS
TARGET_RX_SPI_DEVICE_MEMBERS
TARGET_I2C_DEVICE_MEMBERS
TARGET_VIDEO_OSD_MEMBERS
TARGET_DEFAULTS_SERIAL_MEMBERS
TARGET_DEFAULTS_RECEIVER_MEMBERS
TARGET_DEFAULTS_VTX_MEMBERS
TARGET_DEFAULTS_MEMBERS
TARGET_MEMBERS

#undef START_STRUCT
#undef END_STRUCT
#undef MEMBER
#undef STR_MEMBER
#undef TSTR_MEMBER
#undef ARRAY_MEMBER
#undef INDEX_ARRAY_MEMBER
#undef STR_ARRAY_MEMBER

static constexpr uint8_t pin_none_str[] = "NONE";

enum gpio_ports_t {
  GPIO_PORTA,
  GPIO_PORTB,
  GPIO_PORTC,
  GPIO_PORTD,
  GPIO_PORTE,
  GPIO_PORTF,
  GPIO_PORTG,
  GPIO_PORTH,
  GPIO_PORTI,
  GPIO_PORTJ,
  GPIO_PORTK,
  GPIO_PORTL,
  GPIO_PORTM,
  GPIO_PORTN,
  GPIO_PORTO,
  GPIO_PORTP,
  GPIO_PORT_MAX,
};

#ifdef RP2350
// One bank of up to 48 pins, named PA0 to PA47.
#define GPIO_PIN_MAX 48
#else
#define GPIO_PIN_MAX 16
#endif

static consteval auto make_gpio_pin_lookup() {
  struct {
    gpio_pins_t t[GPIO_PORT_MAX * GPIO_PIN_MAX];
  } r = {};
#define GPIO_AF(pin, af, tag)
#define GPIO_PIN(_port, _num) r.t[GPIO_PORT##_port * GPIO_PIN_MAX + _num] = PIN_##_port##_num;
#include "gpio_pins.in"
#undef GPIO_PIN
#undef GPIO_AF
  return r;
}

static constexpr auto gpio_pin_lookup = make_gpio_pin_lookup();

static consteval auto make_gpio_port_lookup() {
  struct {
    uint8_t t[PINS_MAX];
  } r = {};
#define GPIO_AF(pin, af, tag)
#define GPIO_PIN(_port, _num) r.t[PIN_##_port##_num] = GPIO_PORT##_port;
#include "gpio_pins.in"
#undef GPIO_PIN
#undef GPIO_AF
  return r;
}

static constexpr auto gpio_port_lookup = make_gpio_port_lookup();

cbor_result_t cbor_encode_gpio_pins_t(cbor_value_t *enc, const gpio_pins_t *t) {
  cbor_result_t res = CBOR_OK;

  uint8_t buf[4];
  uint8_t size = 3;

  if (*t != PIN_NONE) {
    const uint8_t port = gpio_port_lookup.t[*t];
    const uint8_t pin = gpio_pin_defs[*t].pin_index;

    buf[0] = 'P';
    buf[1] = 'A' + port;

    if (pin >= 10) {
      buf[2] = '0' + pin / 10;
      buf[3] = '0' + pin % 10;
      size = 4;
    } else {
      buf[2] = '0' + pin;
    }
  } else {
    memcpy(buf, pin_none_str, 4);
    size = 4;
  }

  CBOR_CHECK_ERROR(res = cbor_encode_tstr(enc, buf, size));

  return res;
}

cbor_result_t cbor_decode_gpio_pins_t(cbor_value_t *dec, gpio_pins_t *t) {
  cbor_result_t res = CBOR_OK;

  const uint8_t *tmp;
  uint32_t size;
  CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &tmp, &size));

  if (size > 4 || size < 3) {
    return CBOR_ERR_INVALID_TYPE;
  }

  uint8_t buf[4];
  for (uint32_t i = 0; i < size; i++) {
    buf[i] = toupper(tmp[i]);
  }

  if (size == 4 && memcmp(buf, pin_none_str, 4) == 0) {
    *t = PIN_NONE;
    return res;
  }

  if (buf[0] != 'P' || buf[1] < 'A' || (uint32_t)(buf[1] - 'A') >= GPIO_PORT_MAX) {
    return CBOR_ERR_INVALID_TYPE;
  }

  uint32_t pin = 0;
  if (size == 4) {
    if (!isdigit(buf[2]) || !isdigit(buf[3])) {
      return CBOR_ERR_INVALID_TYPE;
    }
    pin = (uint32_t)(buf[2] - '0') * 10 + (uint32_t)(buf[3] - '0');
  } else {
    if (!isdigit(buf[2])) {
      return CBOR_ERR_INVALID_TYPE;
    }
    pin = (uint32_t)(buf[2] - '0');
  }
  if (pin >= GPIO_PIN_MAX) {
    return CBOR_ERR_INVALID_TYPE;
  }

  const uint32_t val = (uint32_t)(buf[1] - 'A') * GPIO_PIN_MAX + pin;
  *t = gpio_pin_lookup.t[val];

  return res;
}

cbor_result_t cbor_encode_vehicle_flags_t(cbor_value_t *enc, const vehicle_flags_t *t) {
  cbor_result_t res = CBOR_OK;

  uint32_t count = 0;
  if (*t & VEHICLE_TYPE_MULTI)
    count++;
  if (*t & VEHICLE_TYPE_ROVER)
    count++;
  if (*t & VEHICLE_TYPE_WING)
    count++;

  CBOR_CHECK_ERROR(res = cbor_encode_array(enc, count));
  if (*t & VEHICLE_TYPE_MULTI) {
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "multi"));
  }
  if (*t & VEHICLE_TYPE_ROVER) {
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "rover"));
  }
  if (*t & VEHICLE_TYPE_WING) {
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "wing"));
  }

  return res;
}

cbor_result_t cbor_decode_vehicle_flags_t(cbor_value_t *dec, vehicle_flags_t *t) {
  cbor_result_t res = CBOR_OK;

  cbor_container_t array;
  CBOR_CHECK_ERROR(res = cbor_decode_array(dec, &array));

  vehicle_flags_t flags = 0;
  for (uint32_t i = 0; i < cbor_decode_array_size(dec, &array); i++) {
    const uint8_t *name;
    uint32_t name_len;
    CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &name, &name_len));
    if (buf_equal_string(name, name_len, "multi")) {
      flags |= VEHICLE_TYPE_MULTI;
    } else if (buf_equal_string(name, name_len, "rover")) {
      flags |= VEHICLE_TYPE_ROVER;
    } else if (buf_equal_string(name, name_len, "wing")) {
      flags |= VEHICLE_TYPE_WING;
    }
  }

  *t = flags;
  return res;
}

cbor_result_t cbor_encode_output_caps_t(cbor_value_t *enc, const output_caps_t *t) {
  cbor_result_t res = CBOR_OK;

  uint32_t count = 0;
  if (*t & OUTPUT_CAP_PWM) {
    count++;
  }
  if (*t & OUTPUT_CAP_DSHOT) {
    count++;
  }
  if (*t & OUTPUT_CAP_BRUSHED) {
    count++;
  }

  CBOR_CHECK_ERROR(res = cbor_encode_array(enc, count));
  if (*t & OUTPUT_CAP_PWM) {
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "pwm"));
  }
  if (*t & OUTPUT_CAP_DSHOT) {
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "dshot"));
  }
  if (*t & OUTPUT_CAP_BRUSHED) {
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "brushed"));
  }

  return res;
}

cbor_result_t cbor_decode_output_caps_t(cbor_value_t *dec, output_caps_t *t) {
  cbor_result_t res = CBOR_OK;

  cbor_container_t array;
  CBOR_CHECK_ERROR(res = cbor_decode_array(dec, &array));

  output_caps_t caps = 0;
  for (uint32_t i = 0; i < cbor_decode_array_size(dec, &array); i++) {
    const uint8_t *name;
    uint32_t name_len;
    CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &name, &name_len));
    if (buf_equal_string(name, name_len, "pwm")) {
      caps |= OUTPUT_CAP_PWM;
    } else if (buf_equal_string(name, name_len, "dshot")) {
      caps |= OUTPUT_CAP_DSHOT;
    } else if (buf_equal_string(name, name_len, "brushed")) {
      caps |= OUTPUT_CAP_BRUSHED;
    }
  }

  *t = caps;
  return res;
}

cbor_result_t cbor_encode_rx_protocol_t(cbor_value_t *enc, const rx_protocol_t *t) {
  cbor_result_t res = CBOR_OK;

  switch (*t) {
  case RX_PROTOCOL_CRSF:
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "crsf"));
    break;
  case RX_PROTOCOL_SBUS:
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "sbus"));
    break;
  default:
    // invalid encodes as an empty string, which the decoder maps back
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, ""));
    break;
  }

  return res;
}

cbor_result_t cbor_decode_rx_protocol_t(cbor_value_t *dec, rx_protocol_t *t) {
  cbor_result_t res = CBOR_OK;

  const uint8_t *name;
  uint32_t name_len;
  CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &name, &name_len));

  // unknown protocol names are ignored, never guessed
  *t = RX_PROTOCOL_INVALID;
  if (buf_equal_string(name, name_len, "crsf")) {
    *t = RX_PROTOCOL_CRSF;
  } else if (buf_equal_string(name, name_len, "sbus")) {
    *t = RX_PROTOCOL_SBUS;
  }

  return res;
}

cbor_result_t cbor_encode_vtx_protocol_t(cbor_value_t *enc, const vtx_protocol_t *t) {
  cbor_result_t res = CBOR_OK;

  switch (*t) {
  case VTX_PROTOCOL_SMART_AUDIO:
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "smart_audio"));
    break;
  case VTX_PROTOCOL_TRAMP:
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "tramp"));
    break;
  default:
    CBOR_CHECK_ERROR(res = cbor_encode_str(enc, ""));
    break;
  }

  return res;
}

cbor_result_t cbor_decode_vtx_protocol_t(cbor_value_t *dec, vtx_protocol_t *t) {
  cbor_result_t res = CBOR_OK;

  const uint8_t *name;
  uint32_t name_len;
  CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &name, &name_len));

  *t = VTX_PROTOCOL_INVALID;
  if (buf_equal_string(name, name_len, "smart_audio")) {
    *t = VTX_PROTOCOL_SMART_AUDIO;
  } else if (buf_equal_string(name, name_len, "tramp")) {
    *t = VTX_PROTOCOL_TRAMP;
  }

  return res;
}

cbor_result_t cbor_decode_target_output_array(cbor_value_t *dec, target_output_t (*outputs)[MOTOR_PIN_MAX]) {
  cbor_result_t res = CBOR_OK;

  memset(outputs, 0, MOTOR_PIN_MAX * sizeof(target_output_t));

  cbor_container_t array;
  CBOR_CHECK_ERROR(res = cbor_decode_array(dec, &array));

  const uint32_t array_size = cbor_decode_array_size(dec, &array);
  const uint32_t limit = MIN(MOTOR_PIN_MAX, array_size);
  for (uint32_t i = 0; i < limit; i++) {
    CBOR_CHECK_ERROR(res = cbor_decode_target_output_t(dec, &(*outputs)[i]));
    if (i >= DSHOT_OUTPUT_MAX) {
      (*outputs)[i].caps = (output_caps_t)((*outputs)[i].caps & ~OUTPUT_CAP_DSHOT);
    }
  }
  for (uint32_t i = limit; i < array_size; i++) {
    CBOR_CHECK_ERROR(res = cbor_decode_skip(dec));
  }

  return res;
}

cbor_result_t cbor_encode_target_output_array(cbor_value_t *enc, const target_output_t (*outputs)[MOTOR_PIN_MAX]) {
  cbor_result_t res = CBOR_OK;

  uint32_t count = 0;
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    const target_output_t *output = &(*outputs)[i];
    if (output->pin != PIN_NONE || output->caps != 0) {
      count = i + 1;
    }
  }

  CBOR_CHECK_ERROR(res = cbor_encode_array(enc, count));
  for (uint32_t i = 0; i < count; i++) {
    CBOR_CHECK_ERROR(res = cbor_encode_target_output_t(enc, &(*outputs)[i]));
  }

  return res;
}

void target_set_feature(target_feature_t feat) {
  target_info.features |= feat;
}

void target_reset_feature(target_feature_t feat) {
  target_info.features &= ~feat;
}

void target_add_rx_protocol(rx_protocol_t proto) {
  for (uint32_t i = 0; i < RX_PROTOCOL_MAX; i++) {
    if (target_info.rx_protocols[i] == proto) {
      // we already have proto
      break;
    }
    if (target_info.rx_protocols[i] == RX_PROTOCOL_INVALID) {
      // add proto
      target_info.rx_protocols[i] = proto;
      break;
    }
  }
}

bool target_has_rx_protocol(rx_protocol_t proto) {
  for (uint32_t i = 0; i < RX_PROTOCOL_MAX; i++) {
    if (target_info.rx_protocols[i] == proto) {
      // we already have proto
      return true;
    }
    if (target_info.rx_protocols[i] == RX_PROTOCOL_INVALID) {
      return false;
    }
  }
  return false;
}

bool target_serial_port_valid(const target_serial_port_t *port) {
  return port != NULL && port->index != 0 && (port->rx != PIN_NONE || port->tx != PIN_NONE);
}

bool target_spi_device_valid(const target_spi_device_t *dev) {
  return dev->port != SPI_PORT_INVALID && dev->nss != PIN_NONE;
}

bool target_sdcard_spi_valid() {
  return !target.sdcard.sdio && target.sdcard.port != SPI_PORT_INVALID && target.sdcard.nss != PIN_NONE;
}

bool target_sdcard_sdio_valid() {
#ifdef STM32H7
  const uint8_t index = target.sdcard.sdio;
  return index > 0 && index < SDIO_PORT_MAX && target.sdcard.port == SPI_PORT_INVALID && target.sdcard.nss == PIN_NONE &&
         target.sdio_ports[index].index == index && target_sdio_port_valid(&target.sdio_ports[index]);
#else
  return false;
#endif
}

bool target_sdio_port_valid(const target_sdio_port_t *port) {
  if (port->index == 0 || port->index >= SDIO_PORT_MAX)
    return false;
  const gpio_pins_t pins[] = {port->clk, port->cmd, port->d0, port->d1, port->d2, port->d3};
  for (uint32_t i = 0; i < 6; i++) {
    if (pins[i] == PIN_NONE || pins[i] >= PINS_MAX)
      return false;
    for (uint32_t j = 0; j < i; j++) {
      if (pins[i] == pins[j])
        return false;
    }
  }
  return true;
}

bool target_gyro_spi_device_valid(const target_gyro_spi_device_t *dev) {
  return dev->port != SPI_PORT_INVALID && dev->nss != PIN_NONE;
}

bool target_spi_port_valid(const target_spi_port_t *port) {
  return port->index != 0 && port->miso != PIN_NONE && port->mosi != PIN_NONE && port->sck != PIN_NONE;
}

bool target_video_osd_valid(const target_video_osd_t *osd) {
  return osd->white != PIN_NONE && osd->enable != PIN_NONE && osd->sync != PIN_NONE;
}

bool target_i2c_port_valid(const target_i2c_port_t *port) {
  return port->index != 0 && port->sda != PIN_NONE && port->scl != PIN_NONE;
}

void target_info_init() {
  const uint64_t uid = get_chip_uid64();
  for (uint32_t i = 0; i < sizeof(target_info.uid); i++) {
    target_info.uid[i] = uid >> (8 * (sizeof(target_info.uid) - 1 - i));
  }
}

void target_init() {
  if (strcmp((const char *)target.name, "unknown") == 0) {
    failloop(FAILLOOP_NO_TARGET);
  }

  uint8_t vehicles = target.vehicles;
  if (vehicles == 0) {
    vehicles = VEHICLE_TYPE_MULTI;
  }
#if defined(VEHICLE_ROVER)
  if ((vehicles & VEHICLE_TYPE_ROVER) == 0)
#elif defined(VEHICLE_WING)
  if ((vehicles & VEHICLE_TYPE_WING) == 0)
#else
  if ((vehicles & VEHICLE_TYPE_MULTI) == 0)
#endif
    failloop(FAILLOOP_VEHICLE);
}
