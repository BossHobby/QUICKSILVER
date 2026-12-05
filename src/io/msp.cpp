#include "msp.h"

#include <ctype.h>
#include <stdbool.h>
#include <string.h>

#include "control/control.h"
#include "core/debug.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/tasks.h"
#include "core/target.h"
#include "driver/interrupt.h"
#include "driver/motor.h"
#include "driver/osd/displayport.h"
#include "driver/reset.h"
#include "driver/serial.h"
#include "driver/serial_4way.h"
#include "io/usb_configurator.h"
#include "io/vtx.h"
#include "rx/rx.h"
#include "util/crc.h"
#include "util/util.h"

#define MSP_VTX_POWER_LABEL_LEN 3

// MSP_MOTOR and MSP_SET_MOTOR carry eight values, whatever the output count.
static constexpr uint8_t MSP_MOTOR_COUNT = 8;
static_assert(MSP_MOTOR_COUNT <= MOTOR_PIN_MAX);

enum {
  MSP_REBOOT_FIRMWARE = 0,
  MSP_REBOOT_BOOTLOADER_ROM,
  MSP_REBOOT_MSC,
  MSP_REBOOT_MSC_UTC,
  MSP_REBOOT_BOOTLOADER_FLASH,
  MSP_REBOOT_COUNT,
};

extern bool msp_vtx_detected;
extern vtx_status_t vtx_actual;
extern char msp_vtx_band_letters[VTX_BAND_MAX];
extern uint8_t msp_vtx_band_is_factory[VTX_BAND_MAX];
extern char msp_vtx_band_labels[VTX_BAND_MAX][8];
extern uint16_t msp_vtx_frequency_table[VTX_BAND_MAX][VTX_CHANNEL_MAX];

extern void msp_vtx_send_config_reply(msp_t *msp, msp_magic_t magic);

#ifdef USE_GPS
extern serial_port_t serial_gps;
#endif

// MCU type IDs matching Betaflight
typedef enum {
  MCU_TYPE_UNKNOWN = 0,
  MCU_TYPE_F103 = 1,
  MCU_TYPE_F303 = 2,
  MCU_TYPE_F40X = 3,
  MCU_TYPE_F411 = 4,
  MCU_TYPE_F446 = 5,
  MCU_TYPE_F722 = 6,
  MCU_TYPE_F745 = 7,
  MCU_TYPE_F746 = 8,
  MCU_TYPE_F765 = 9,
  MCU_TYPE_H750 = 10,
  MCU_TYPE_H743_REVISION_UNKNOWN = 11,
  MCU_TYPE_H743_REV_Y = 12,
  MCU_TYPE_H743_REV_X = 13,
  MCU_TYPE_H743_REV_V = 14,
  MCU_TYPE_H7A3 = 15,
  MCU_TYPE_H723_725 = 16,
  MCU_TYPE_G474 = 17,
  MCU_TYPE_H730 = 18,
  MCU_TYPE_AT32F435 = 255,
} mcu_type_id_t;

static uint8_t msp_get_mcu_type_id() {
#if defined(STM32F411)
  return MCU_TYPE_F411;
#elif defined(STM32F405) || defined(STM32F407)
  return MCU_TYPE_F40X;
#elif defined(STM32F446)
  return MCU_TYPE_F446;
#elif defined(STM32F722)
  return MCU_TYPE_F722;
#elif defined(STM32F745)
  return MCU_TYPE_F745;
#elif defined(STM32F746)
  return MCU_TYPE_F746;
#elif defined(STM32F765)
  return MCU_TYPE_F765;
#elif defined(STM32H743)
  return MCU_TYPE_H743_REVISION_UNKNOWN;
#elif defined(STM32H750)
  return MCU_TYPE_H750;
#elif defined(STM32H730)
  return MCU_TYPE_H730;
#elif defined(STM32H7A3)
  return MCU_TYPE_H7A3;
#elif defined(STM32H723) || defined(STM32H725)
  return MCU_TYPE_H723_725;
#elif defined(STM32G4) || defined(STM32G474)
  return MCU_TYPE_G474;
#elif defined(AT32F435) || defined(AT32F437)
  return MCU_TYPE_AT32F435;
#else
  return MCU_TYPE_UNKNOWN;
#endif
}

void msp_send_reply(msp_t *msp, msp_magic_t magic, uint16_t cmd, const uint8_t *data, uint32_t len) {
  if (msp->send) {
    msp->send(magic, '>', cmd, data, len);
  }
}

static void msp_send_error(msp_t *msp, msp_magic_t magic, uint16_t cmd) {
  if (msp->send) {
    msp->send(magic, '!', cmd, NULL, 0);
  }
}

static void msp_check_vtx_detected(msp_t *msp) {
#ifdef USE_VTX
  ATOMIC_BLOCK_ALL {
    if (msp->device == MSP_DEVICE_VTX && vtx_actual.power_table.levels != 0)
      msp_vtx_detected = true;
  }
#endif
}

#ifdef USE_SERIAL
typedef struct {
  serial_ports_t port;
  uint32_t baudrate;
  uint8_t stop_bits;
  bool half_duplex;
} msp_serial_passthrough_config_t;

#define MSP_BF_SERIAL_UART_FIRST 51

extern const usart_port_def_t usart_port_defs[SERIAL_PORT_MAX];

static bool msp_serial_port_available(serial_ports_t port) {
  return port > SERIAL_PORT_INVALID &&
         port < SERIAL_PORT_MAX &&
         target_serial_port_valid(&target.serial_ports[port]);
}

static uint8_t msp_betaflight_serial_id_for_port(serial_ports_t port) {
  if (!msp_serial_port_available(port) || usart_port_defs[port].channel_index == 0) {
    return 0;
  }

  return MSP_BF_SERIAL_UART_FIRST + usart_port_defs[port].channel_index - 1;
}

static bool msp_serial_port_from_betaflight_id(uint8_t identifier, serial_ports_t *port) {
  if (identifier < MSP_BF_SERIAL_UART_FIRST) {
    return false;
  }

  const uint8_t channel_index = identifier - MSP_BF_SERIAL_UART_FIRST + 1;
  for (uint32_t index = SERIAL_PORT1; index < SERIAL_PORT_MAX; index++) {
    const auto candidate = static_cast<serial_ports_t>(index);
    if (msp_serial_port_available(candidate) &&
        usart_port_defs[candidate].channel_index == channel_index) {
      *port = candidate;
      return true;
    }
  }

  return false;
}

static const uint32_t msp_betaflight_baudrates[MSP_BF_BAUD_COUNT] = {
    [MSP_BF_BAUD_AUTO] = 0,
    [MSP_BF_BAUD_9600] = 9600,
    [MSP_BF_BAUD_19200] = 19200,
    [MSP_BF_BAUD_38400] = 38400,
    [MSP_BF_BAUD_57600] = 57600,
    [MSP_BF_BAUD_115200] = 115200,
    [MSP_BF_BAUD_230400] = 230400,
    [MSP_BF_BAUD_250000] = 250000,
    [MSP_BF_BAUD_400000] = 400000,
    [MSP_BF_BAUD_460800] = 460800,
    [MSP_BF_BAUD_500000] = 500000,
    [MSP_BF_BAUD_921600] = 921600,
    [MSP_BF_BAUD_1000000] = 1000000,
    [MSP_BF_BAUD_1500000] = 1500000,
    [MSP_BF_BAUD_2000000] = 2000000,
    [MSP_BF_BAUD_2470000] = 2470000,
};

static uint8_t msp_betaflight_baudrate_index(uint32_t baudrate) {
  for (uint32_t i = 0; i < MSP_BF_BAUD_COUNT; i++) {
    if (msp_betaflight_baudrates[i] == baudrate) {
      return i;
    }
  }

  return MSP_BF_BAUD_AUTO;
}

static uint8_t msp_serial_stop_bits(serial_stop_bits_t stop_bits) {
  return stop_bits == SERIAL_STOP_BITS_2 ? 2 : 1;
}

static bool msp_serial_passthrough_config_from_serial(const serial_port_t *serial, msp_serial_passthrough_config_t *config) {
  if (serial->config.port == SERIAL_PORT_INVALID || serial->config.baudrate == 0) {
    return false;
  }

  config->port = serial->config.port;
  config->baudrate = serial->config.baudrate;
  config->stop_bits = msp_serial_stop_bits(serial->config.stop_bits);
  config->half_duplex = serial->config.half_duplex;
  return true;
}

static bool msp_find_passthrough_config_by_port(serial_ports_t port, msp_serial_passthrough_config_t *config) {
  if (!msp_serial_port_available(port)) {
    return false;
  }

  if (port == serial_rx.config.port) {
    return msp_serial_passthrough_config_from_serial(&serial_rx, config);
  }

#ifdef USE_GPS
  if (port == serial_gps.config.port) {
    return msp_serial_passthrough_config_from_serial(&serial_gps, config);
  }
#endif

#ifdef USE_VTX
  if (port == serial_vtx.config.port) {
    return msp_serial_passthrough_config_from_serial(&serial_vtx, config);
  }
#endif

#ifdef USE_DIGITAL_VTX
  if (port == serial_displayport.config.port) {
    return msp_serial_passthrough_config_from_serial(&serial_displayport, config);
  }
#endif

  return false;
}

static bool msp_find_passthrough_config_by_serial_id(uint8_t identifier, msp_serial_passthrough_config_t *config) {
  serial_ports_t port;
  return msp_serial_port_from_betaflight_id(identifier, &port) &&
         msp_find_passthrough_config_by_port(port, config);
}

static bool msp_find_passthrough_config_by_function(uint8_t function_index, msp_serial_passthrough_config_t *config) {
  if (function_index >= 32) {
    return false;
  }

  switch ((uint32_t)(1UL << function_index)) {
  case MSP_SERIAL_FUNCTION_MSP:
#ifdef USE_DIGITAL_VTX
    return msp_find_passthrough_config_by_port(serial_displayport.config.port, config);
#else
    break;
#endif

  case MSP_SERIAL_FUNCTION_RX_SERIAL:
    return msp_find_passthrough_config_by_port(serial_rx.config.port, config);

#ifdef USE_GPS
  case MSP_SERIAL_FUNCTION_GPS:
    return msp_find_passthrough_config_by_port(serial_gps.config.port, config);
#endif

#ifdef USE_VTX
  case MSP_SERIAL_FUNCTION_VTX_SMARTAUDIO:
    if (profile.vtx.protocol == VTX_PROTOCOL_SMART_AUDIO) {
      return msp_find_passthrough_config_by_port(serial_vtx.config.port, config);
    }
    break;

  case MSP_SERIAL_FUNCTION_VTX_TRAMP:
    if (profile.vtx.protocol == VTX_PROTOCOL_TRAMP) {
      return msp_find_passthrough_config_by_port(serial_vtx.config.port, config);
    }
    break;

  case MSP_SERIAL_FUNCTION_VTX_MSP:
    if (profile.vtx.protocol == VTX_PROTOCOL_MSP_VTX &&
        msp_find_passthrough_config_by_port(serial_vtx.config.port, config)) {
      return true;
    }
    break;
#endif

  default:
    break;
  }

#ifdef USE_DIGITAL_VTX
  if ((uint32_t)(1UL << function_index) == MSP_SERIAL_FUNCTION_VTX_MSP) {
    return msp_find_passthrough_config_by_port(serial_displayport.config.port, config);
  }
#endif

  return false;
}

static uint32_t msp_serial_function_mask_for_port(serial_ports_t port) {
  uint32_t function = 0;

  if (port == serial_rx.config.port) {
    function |= MSP_SERIAL_FUNCTION_RX_SERIAL;
  }

#ifdef USE_GPS
  if (port == serial_gps.config.port) {
    function |= MSP_SERIAL_FUNCTION_GPS;
  }
#endif

#ifdef USE_VTX
  if (port == serial_vtx.config.port) {
    switch (profile.vtx.protocol) {
    case VTX_PROTOCOL_SMART_AUDIO:
      function |= MSP_SERIAL_FUNCTION_VTX_SMARTAUDIO;
      break;
    case VTX_PROTOCOL_TRAMP:
      function |= MSP_SERIAL_FUNCTION_VTX_TRAMP;
      break;
    case VTX_PROTOCOL_MSP_VTX:
      function |= MSP_SERIAL_FUNCTION_VTX_MSP;
      break;
    case VTX_PROTOCOL_INVALID:
    case VTX_PROTOCOL_MAX:
      break;
    }
  }
#endif

#ifdef USE_DIGITAL_VTX
  if (port == serial_displayport.config.port) {
    function |= MSP_SERIAL_FUNCTION_MSP | MSP_SERIAL_FUNCTION_VTX_MSP;
  }
#endif

  return function;
}
#endif

static void msp_send_passthrough_result(msp_t *msp, msp_magic_t magic, uint16_t cmd, bool success) {
  uint8_t data[1] = {uint8_t(success)};
  msp_send_reply(msp, magic, cmd, data, 1);
}

static void msp_process_serial_cmd(msp_t *msp, msp_magic_t magic, uint16_t cmd, uint8_t *payload, uint16_t size, bool fault_mode = false) {
  bool maintenance = false;
  switch (cmd) {
  case MSP_SET_MOTOR:
  case MSP_SET_PASSTHROUGH:
  case MSP_SET_VTXTABLE_BAND:
  case MSP_REBOOT:
    maintenance = true;
    break;
  case MSP_SET_VTX_CONFIG:
  case MSP_SET_VTXTABLE_POWERLEVEL:
  case MSP_EEPROM_WRITE:
    maintenance = msp->device != MSP_DEVICE_VTX;
    break;
  default:
    break;
  }
  if (maintenance && (flags.arm_state || flags.in_air)) {
    msp_send_error(msp, magic, cmd);
    return;
  }

  // The fault loop runs with the scheduler suspended, and passthrough
  // delays through the kernel.
  if (fault_mode && cmd == MSP_SET_PASSTHROUGH) {
    msp_send_error(msp, magic, cmd);
    return;
  }

  // Parsing and telemetry do not take configuration ownership. Recheck after
  // a wait: Flight may have armed before this command acquired the mutex.
  mutex_guard_t configuration(profile_mutex, maintenance && !fault_mode);
  if (maintenance && (flags.arm_state || flags.in_air)) {
    msp_send_error(msp, magic, cmd);
    return;
  }
  if (maintenance)
    flight_reset_runtime();
  switch (cmd) {
  case MSP_API_VERSION: {
    uint8_t data[3] = {
        0,  // MSP_PROTOCOL_VERSION
        1,  // API_VERSION_MAJOR
        42, // API_VERSION_MINOR
    };
    msp_send_reply(msp, magic, cmd, data, 3);
    break;
  }
  case MSP_FC_VARIANT: {
    uint8_t data[4] = {'Q', 'U', 'I', 'C'};
    msp_send_reply(msp, magic, cmd, data, 4);
    break;
  }
  case MSP_FC_VERSION: {
    uint8_t data[3] = {
        (uint8_t)(target_info.firmware_version >> 16), // FC_VERSION_MAJOR
        (uint8_t)(target_info.firmware_version >> 8),  // FC_VERSION_MINOR
        (uint8_t)(target_info.firmware_version >> 0),  // FC_VERSION_PATCH_LEVEL
    };
    msp_send_reply(msp, magic, cmd, data, 3);
    break;
  }
  case MSP_BUILD_INFO: {
    uint8_t data[19];
    memcpy(data, MSP_BUILD_DATE_TIME, 19);
    msp_send_reply(msp, magic, cmd, data, 19);
    break;
  }
  case MSP_BOARD_INFO: {
    uint8_t buf[256];
    uint8_t *ptr = buf;

    // board identifier (4 bytes) - manufacturer field uppercase
    for (uint8_t i = 0; i < 4; i++) {
      *ptr++ = (i < sizeof(target.manufacturer) && target.manufacturer[i] != '\0') ? toupper((unsigned char)target.manufacturer[i]) : ' ';
    }

    *ptr++ = 0; // hardware revision low
    *ptr++ = 0; // hardware revision high

    *ptr++ = (target_info.features & FEATURE_OSD) ? 2 : 0; // board type: 0=FC, 2=FC+OSD

    *ptr++ = (1 << 0) | (1 << 1) | (1 << 3); // capabilities: VCP | Soft Serial | Flash Bootloader

    // target name - mcu type uppercase
    const char *target_name = target_info.mcu;
    const uint8_t target_name_len = strlen(target_name);
    *ptr++ = target_name_len;
    for (uint8_t i = 0; i < target_name_len; i++) {
      *ptr++ = toupper((unsigned char)target_name[i]);
    }

    // board name - target.name uppercase
    const char *board_name = (const char *)target.name;
    const uint8_t board_name_len = strnlen(board_name, sizeof(target.name));
    *ptr++ = board_name_len;
    for (uint8_t i = 0; i < board_name_len; i++) {
      *ptr++ = toupper((unsigned char)board_name[i]);
    }

    // manufacturer id - uppercase
    const char *manufacturer = (const char *)target.manufacturer;
    const uint8_t manufacturer_len = strnlen(manufacturer, sizeof(target.manufacturer));
    *ptr++ = manufacturer_len;
    for (uint8_t i = 0; i < manufacturer_len; i++) {
      *ptr++ = toupper((unsigned char)manufacturer[i]);
    }

    // signature (32 bytes) - device uid
#ifndef SIMULATOR
    memcpy(ptr, (uint8_t *)UID_BASE, 12);
    memset(ptr + 12, 0, 20);
#else
    memset(ptr, 0, 32);
#endif
    ptr += 32;

    *ptr++ = msp_get_mcu_type_id(); // mcu type id

    *ptr++ = 0; // configuration state (API 1.42)

    // gyro sample rate (API 1.43)
    const uint16_t gyro_rate_hz = state.looptime_autodetect > 0 ? (uint16_t)(1000000.0f / state.looptime_autodetect) : 8000;
    *ptr++ = gyro_rate_hz & 0xFF;
    *ptr++ = (gyro_rate_hz >> 8) & 0xFF;

    // configuration problems (API 1.43)
    const uint32_t config_problems = 0;
    *ptr++ = config_problems & 0xFF;
    *ptr++ = (config_problems >> 8) & 0xFF;
    *ptr++ = (config_problems >> 16) & 0xFF;
    *ptr++ = (config_problems >> 24) & 0xFF;

    // device counts (API 1.44)
    uint8_t spi_count = 0;
    if (target_gyro_spi_device_valid(&target.gyro))
      spi_count++;
    if (target_spi_device_valid(&target.osd))
      spi_count++;
    if (target_spi_device_valid(&target.flash))
      spi_count++;
    if (target_sdcard_spi_valid())
      spi_count++;
    *ptr++ = spi_count; // spi device count
    *ptr++ = 0;         // i2c device count

    msp_send_reply(msp, magic, cmd, buf, ptr - buf);
    break;
  }
  case MSP_UID: {
#ifdef SIMULATOR
    uint8_t data[12] = {
        0x0,
        0x0,
        0x0,
        0x0,

        0xd,
        0xe,
        0xa,
        0xd,

        0xb,
        0xe,
        0xe,
        0xf,
    };
    msp_send_reply(msp, magic, cmd, data, 12);
#else
    msp_send_reply(msp, magic, cmd, (uint8_t *)UID_BASE, 12);
#endif
    break;
  }
  case MSP_ANALOG: {
    const uint8_t vbat_legacy = (uint8_t)constrain(state.vbat_filtered / 0.1, 0, 255);
    const uint16_t mah_drawn = (uint16_t)constrain(state.ibat_drawn, 0, 0xFFFF);
    const uint16_t rssi = (uint16_t)constrain(state.rx_rssi * 1023 / 100, 0, 1023);
    const int16_t current = (int16_t)constrain(state.ibat / 10, -0x8000, 0x7FFF);
    const uint16_t voltage = (uint16_t)constrain(state.vbat_filtered / 0.01, 0, 0xFFFF);

    const uint8_t data[9] = {
        vbat_legacy,
        static_cast<uint8_t>(mah_drawn & 0xFF),
        static_cast<uint8_t>(mah_drawn >> 8),
        static_cast<uint8_t>(rssi & 0xFF),
        static_cast<uint8_t>(rssi >> 8),
        static_cast<uint8_t>(current & 0xFF),
        static_cast<uint8_t>(current >> 8),
        static_cast<uint8_t>(voltage & 0xFF),
        static_cast<uint8_t>(voltage >> 8),
    };

    msp_send_reply(msp, magic, cmd, data, 9);
    break;
  }
  case MSP_BATTERY_STATE: {
    const uint8_t cell_count = state.lipo_cell_count;
    const uint16_t capacity = 0; // battery capacity not stored in QUICKSILVER
    const uint8_t vbat_legacy = (uint8_t)constrain(state.vbat_filtered / 0.1, 0, 255);
    const uint16_t mah_drawn = (uint16_t)constrain(state.ibat_drawn, 0, 0xFFFF);
    const int16_t current = (int16_t)constrain(state.ibat / 10, -0x8000, 0x7FFF);
    // Battery state matching Betaflight's batteryState_e enum
    // 0 = BATTERY_OK, 1 = BATTERY_WARNING, 2 = BATTERY_CRITICAL
    const uint8_t battery_state = flags.lowbatt ? 1 : 0;
    const uint16_t voltage = (uint16_t)constrain(state.vbat_filtered / 0.01, 0, 0xFFFF);

    const uint8_t data[11] = {
        cell_count,
        static_cast<uint8_t>(capacity & 0xFF),
        static_cast<uint8_t>(capacity >> 8),
        vbat_legacy,
        static_cast<uint8_t>(mah_drawn & 0xFF),
        static_cast<uint8_t>(mah_drawn >> 8),
        static_cast<uint8_t>(current & 0xFF),
        static_cast<uint8_t>(current >> 8),
        battery_state,
        static_cast<uint8_t>(voltage & 0xFF),
        static_cast<uint8_t>(voltage >> 8),
    };

    msp_send_reply(msp, magic, cmd, data, 11);
    break;
  }
  case MSP_FEATURE_CONFIG: {
    uint8_t data[4] = {
        0x0,
        0x0,
        0x0,
        0x0,
    };
    msp_send_reply(msp, magic, cmd, data, 4);
    break;
  }
  case MSP_MOTOR_CONFIG: {
#ifdef VEHICLE_ROVER
    const uint8_t motor_count = 1;
#elif defined(VEHICLE_WING)
    uint8_t motor_count = 0;
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
      if (profile.outputs[i].protocol != OUTPUT_PROTOCOL_NONE && profile_output_has_throttle(i))
        motor_count++;
    }
    if (motor_count == 0)
      motor_count = 1;
#else
    const uint8_t motor_count = 4;
#endif
    const uint16_t data[5] = {
        1070,         // min throttle
        2000,         // max throttle
        1000,         // min command
        motor_count,  // motor count & motor pole count
        0,            // dshot telemetry & esc sensor
    };
    msp_send_reply(msp, magic, cmd, (uint8_t *)data, 5 * sizeof(uint16_t));
    break;
  }
  case MSP_MOTOR: {
    // we always have 4 motors, but blheli expects 8
    // these are pwm values
    uint16_t data[MSP_MOTOR_COUNT];
    memset(data, 0, sizeof(data));

    for (uint8_t i = 0; i < MSP_MOTOR_COUNT; i++) {
      if (motor_test.value[i] <= 0.0f) {
        data[i] = 1000;
      } else {
        data[i] = mapf(motor_test.value[i], 0.0f, 1.0f, 1000.f, 2000.f);
      }
    }

    msp_send_reply(msp, magic, cmd, (uint8_t *)data, sizeof(data));
    break;
  }
  case MSP_STATUS_EX:
  case MSP_STATUS: {
    const uint16_t looptime = state.looptime_us;
    const uint16_t i2c_errors = 0;
    const uint16_t sensors = 0x21; // ACC (bit 0) + GYRO (bit 5)
    
    // Pack flight mode flags similar to Betaflight
    // DJI expects ARMED flag in the packed flight mode flags
    uint32_t flight_mode = 0;
    if (flags.arm_state) {
      flight_mode |= 0x1; // ARMED flag at bit 0
    }
#ifdef VEHICLE_WING
    if (rx_aux_on(AUX_LEVELMODE) || state.wing_nav_state != WING_NAV_INACTIVE ||
        state.failsafe_phase == FAILSAFE_PHASE_STAGE1_GUARD ||
        (flags.arm_state && flags.wing_launch_available && state.wing_launch_state < WING_LAUNCH_DONE)) {
      flight_mode |= (1 << 1); // ANGLE mode at bit 1
    }
#elif !defined(VEHICLE_ROVER)
    // Add other active modes if needed
    if (rx_aux_on(AUX_LEVELMODE)) {
      flight_mode |= (1 << 1); // ANGLE mode at bit 1
    }
    if (rx_aux_on(AUX_HORIZON)) {
      flight_mode |= (1 << 2); // HORIZON mode at bit 2
    }
#endif
    
    const uint8_t pid_profile = 0;
    const uint16_t cpu_load = state.cpu_load;
    const uint16_t gyro_cycle = state.looptime_autodetect;
    
    const uint32_t arming_disable_flags = flags.arming_disabled_flags;
    
    // Build the response based on command type
    uint8_t data[30]; // Max possible size
    uint8_t *ptr = data;
    
    // Common fields for both MSP_STATUS and MSP_STATUS_EX
    *ptr++ = looptime & 0xFF;
    *ptr++ = looptime >> 8;
    *ptr++ = i2c_errors & 0xFF;
    *ptr++ = i2c_errors >> 8;
    *ptr++ = sensors & 0xFF;
    *ptr++ = sensors >> 8;
    *ptr++ = flight_mode & 0xFF;
    *ptr++ = (flight_mode >> 8) & 0xFF;
    *ptr++ = (flight_mode >> 16) & 0xFF;
    *ptr++ = (flight_mode >> 24) & 0xFF;
    *ptr++ = pid_profile;
    *ptr++ = cpu_load & 0xFF;
    *ptr++ = cpu_load >> 8;
    
    if (cmd == MSP_STATUS_EX) {
      *ptr++ = 1; // PID profile count
      *ptr++ = 0; // current control rate profile index
    } else {
      *ptr++ = gyro_cycle & 0xFF;
      *ptr++ = gyro_cycle >> 8;
    }
    
    // Extended flight mode flags header (always included)
    *ptr++ = 0; // byte count for extended flags (0 = no extra bytes)
    
    // Arming disable flags
    *ptr++ = 1; // arming disable flags count (1 = 4 bytes)
    *ptr++ = arming_disable_flags & 0xFF;
    *ptr++ = (arming_disable_flags >> 8) & 0xFF;
    *ptr++ = (arming_disable_flags >> 16) & 0xFF;
    *ptr++ = (arming_disable_flags >> 24) & 0xFF;
    
    // Config state flags
    *ptr++ = 0; // reboot required (bit 0)
    
    // CPU temperature (added in API 1.46)
    const uint16_t cpu_temp_celsius = (uint16_t)state.cpu_temp;
    *ptr++ = cpu_temp_celsius & 0xFF;
    *ptr++ = cpu_temp_celsius >> 8;
    
    // Control rate profile count
    *ptr++ = 1; // control rate profile count
    
    msp_send_reply(msp, magic, cmd, data, ptr - data);
    break;
  }
  case MSP_RC: {
    uint16_t data[16];

    data[0] = mapf(state.rx_filtered.roll, -1.0f, 1.0f, 1000.f, 2000.f);
    data[1] = mapf(state.rx_filtered.pitch, -1.0f, 1.0f, 1000.f, 2000.f);
    data[2] = mapf(state.rx_filtered.yaw, -1.0f, 1.0f, 1000.f, 2000.f);
    data[3] = mapf(state.rx_filtered.throttle, 0.0f, 1.0f, 1000.f, 2000.f);

    for (uint32_t i = 0; i < 12; i++) {
      data[i + 4] = 1000 + ((uint32_t)state.rx_channels[4 + i] * 1000) / AUX_VALUE_MAX;
    }

    msp_send_reply(msp, magic, cmd, (uint8_t *)data, 32);
    break;
  }
  case MSP_SET_MOTOR: {
    if (size < MSP_MOTOR_COUNT * sizeof(uint16_t)) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    motor_test.active = 0;
    for (uint8_t i = 0; i < MOTOR_PIN_MAX; i++) {
      uint16_t val = 1000;
      if (i < MSP_MOTOR_COUNT) {
        const uint16_t raw = ((uint16_t)payload[i * 2 + 1] << 8) | payload[i * 2];
        val = constrain(raw, 1000, 2000);
      }
      if (val == 1000) {
        motor_test.value[i] = MOTOR_OFF;
      } else {
        motor_test.value[i] = mapf(val, 1000.f, 2000.f, 0.0f, 1.0f);
        motor_test.active = 1;
      }
    }

    msp_send_reply(msp, magic, cmd, NULL, 0);
    break;
  }
  case MSP_SET_PASSTHROUGH: {
    msp_passthrough_mode_t mode = MSP_PASSTHROUGH_ESC_4WAY;
    uint8_t arg = 0;

    if (size != 0) {
      mode = static_cast<msp_passthrough_mode_t>(payload[0]);
    }
    if (size > 1) {
      arg = payload[1];
    }

    switch (mode) {
#ifdef USE_SERIAL
    case MSP_PASSTHROUGH_SERIAL_ID: {
      msp_serial_passthrough_config_t config = {};
      const bool success = msp_find_passthrough_config_by_serial_id(arg, &config);
      msp_send_passthrough_result(msp, magic, cmd, success);
      if (success) {
        usb_serial_passthrough(
            config.port,
            config.baudrate,
            config.stop_bits,
            config.half_duplex);
      }
      break;
    }
#endif
    case MSP_PASSTHROUGH_SERIAL_FUNCTION_ID: {
#ifdef USE_SERIAL
      msp_serial_passthrough_config_t config = {};
      const bool success = msp_find_passthrough_config_by_function(arg, &config);
      msp_send_passthrough_result(msp, magic, cmd, success);
      if (success) {
        usb_serial_passthrough(
            config.port,
            config.baudrate,
            config.stop_bits,
            config.half_duplex);
      }
#else
      msp_send_passthrough_result(msp, magic, cmd, false);
#endif
      break;
    }

    case MSP_PASSTHROUGH_ESC_4WAY: {
#ifdef USE_SERIAL_4WAY
      motor_test.active = 0;

      uint8_t count = serial_4way_init();
#ifdef VEHICLE_ROVER
      count = 1;
#endif
      uint8_t data[1] = {count};
      msp_send_reply(msp, magic, cmd, data, 1);

      serial_4way_process();
#else
      msp_send_passthrough_result(msp, magic, cmd, false);
#endif
      break;
    }

    default:
      msp_send_passthrough_result(msp, magic, cmd, false);
      break;
    }

    break;
  }

#ifdef USE_SERIAL
  case MSP2_COMMON_SERIAL_CONFIG: {
    uint8_t uart_count = 0;
    uint8_t data[1 + (SERIAL_PORT_MAX - 1) * 9];

    for (uint32_t index = SERIAL_PORT1; index < SERIAL_PORT_MAX; index++) {
    const auto port = static_cast<serial_ports_t>(index);
      if (msp_serial_port_available(port)) {
        uart_count++;
      }
    }

    uint8_t *ptr = data;
    *ptr++ = uart_count;

    for (uint32_t index = SERIAL_PORT1; index < SERIAL_PORT_MAX; index++) {
    const auto port = static_cast<serial_ports_t>(index);
      if (!msp_serial_port_available(port)) {
        continue;
      }

      *ptr++ = msp_betaflight_serial_id_for_port(port);
      const uint32_t function = msp_serial_function_mask_for_port(port);

      *ptr++ = (function >> 0) & 0xFF;
      *ptr++ = (function >> 8) & 0xFF;
      *ptr++ = (function >> 16) & 0xFF;
      *ptr++ = (function >> 24) & 0xFF;

      uint8_t msp_baudrate = MSP_BF_BAUD_115200;
      uint8_t gps_baudrate = MSP_BF_BAUD_57600;
      const uint8_t telemetry_baudrate = MSP_BF_BAUD_AUTO;
      const uint8_t blackbox_baudrate = MSP_BF_BAUD_115200;

#ifdef USE_DIGITAL_VTX
      if (port == serial_displayport.config.port) {
        msp_baudrate = msp_betaflight_baudrate_index(serial_displayport.config.baudrate);
      }
#endif

#ifdef USE_GPS
      if (port == serial_gps.config.port) {
        gps_baudrate = msp_betaflight_baudrate_index(serial_gps.config.baudrate);
      }
#endif

      *ptr++ = msp_baudrate;
      *ptr++ = gps_baudrate;
      *ptr++ = telemetry_baudrate;
      *ptr++ = blackbox_baudrate;
    }

    msp_send_reply(msp, magic, cmd, data, ptr - data);
    break;
  }
#endif
#ifdef USE_DIGITAL_VTX
  case MSP_SET_OSD_CANVAS: {
    // Only the goggle on the DisplayPort link knows its canvas.
    if (msp != &displayport_msp || size < 2) {
      msp_send_error(msp, magic, cmd);
      break;
    }
    displayport_set_canvas(payload[0], payload[1]);
    msp_send_reply(msp, magic, cmd, NULL, 0);
    break;
  }
#endif
#ifdef USE_VTX
  case MSP_VTX_CONFIG: {
    msp_check_vtx_detected(msp);
    msp_vtx_send_config_reply(msp, magic);
    break;
  }

  case MSP_SET_VTX_CONFIG: {
    if (size < 2) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    struct {
      vtx_band_t *band;
      vtx_channel_t *channel;
      vtx_pit_mode_t *pit_mode;
      vtx_power_level_t *power_level;
      vtx_power_table_t *power_table;
    } target = {
        .band = &vtx_actual.band,
        .channel = &vtx_actual.channel,
        .pit_mode = &vtx_actual.pit_mode,
        .power_level = &vtx_actual.power_level,
        .power_table = &vtx_actual.power_table,
    };

    if (msp->device != MSP_DEVICE_VTX) {
      target.band = &profile.vtx.band;
      target.channel = &profile.vtx.channel;
      target.pit_mode = &profile.vtx.pit_mode;
      target.power_level = &profile.vtx.power_level;
      target.power_table = &profile.vtx.power_table;
    }

    const uint16_t freq = ((uint16_t)payload[1] << 8) | payload[0];
    const int32_t channel_index = freq < unsigned(VTX_BAND_MAX) * unsigned(VTX_CHANNEL_MAX) ? (int32_t)freq : vtx_find_frequency_index(freq);
    // RX and DisplayPort may report VTX status concurrently. Publish only
    // fields present in this packet, with no transport call inside the block.
    ATOMIC_BLOCK_ALL {
      if (channel_index >= 0 && channel_index < (int32_t)(unsigned(VTX_BAND_MAX) * unsigned(VTX_CHANNEL_MAX))) {
        *target.band = static_cast<vtx_band_t>(channel_index / VTX_CHANNEL_MAX);
        *target.channel = static_cast<vtx_channel_t>(channel_index % VTX_CHANNEL_MAX);
      }
      if (size >= 4) {
        const uint8_t level_idx = MIN((uint8_t)(MAX(payload[2], (uint8_t)1) - 1), (uint8_t)(VTX_POWER_LEVEL_MAX - 1));
        *target.power_level = static_cast<vtx_power_level_t>(level_idx);
        *target.pit_mode = payload[3] ? VTX_PIT_MODE_ON : VTX_PIT_MODE_OFF;
      }
      if (size >= 11 && payload[7] >= 1 && payload[7] <= VTX_BAND_MAX && payload[8] >= 1 && payload[8] <= VTX_CHANNEL_MAX) {
        *target.band = static_cast<vtx_band_t>(payload[7] - 1);
        *target.channel = static_cast<vtx_channel_t>(payload[8] - 1);
      }
      if (size >= 15) {
        target.power_table->levels = MIN(payload[13], (uint8_t)VTX_POWER_LEVEL_MAX);
        if (payload[14]) {
          for (uint32_t i = 0; i < VTX_POWER_LEVEL_MAX; i++) {
            target.power_table->values[i] = 0;
            memset(target.power_table->labels[i], 0, VTX_POWER_LABEL_LEN);
          }
        }
      }
    }

    msp_check_vtx_detected(msp);
    msp_send_reply(msp, magic, cmd, NULL, 0);
    break;
  }

  case MSP_VTXTABLE_BAND: {
    if (size < 1) {
      msp_send_error(msp, magic, cmd);
      break;
    }
    const uint8_t band = payload[0];
    if (band <= 0 || band > VTX_BAND_MAX) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    uint8_t offset = 0;
    uint8_t buf[5 + 8 + VTX_CHANNEL_MAX * sizeof(uint16_t)];

    buf[offset++] = band;
    buf[offset++] = 8;

    for (uint32_t i = 0; i < 8; i++) {
      buf[offset++] = msp_vtx_band_labels[band - 1][i];
    }

    buf[offset++] = msp_vtx_band_letters[band - 1];
    buf[offset++] = msp_vtx_band_is_factory[band - 1];

    buf[offset++] = VTX_CHANNEL_MAX;
    for (uint32_t i = 0; i < VTX_CHANNEL_MAX; i++) {
      buf[offset++] = msp_vtx_frequency_table[band - 1][i] & 0xFF;
      buf[offset++] = msp_vtx_frequency_table[band - 1][i] >> 8;
    }

    msp_send_reply(msp, magic, cmd, buf, offset);
    break;
  }

  case MSP_SET_VTXTABLE_BAND: {
    if (size < 5) {
      msp_send_error(msp, magic, cmd);
      break;
    }
    const uint8_t band = payload[0];
    const uint8_t label_len = payload[1];
    if (band <= 0 || band > VTX_BAND_MAX || size < (uint32_t)(5 + label_len)) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    uint32_t offset = 2 + label_len;
    const uint8_t letter = payload[offset++];
    const uint8_t is_factory = payload[offset++];
    const uint8_t count = payload[offset++];
    if (count > VTX_CHANNEL_MAX || size < offset + (uint32_t)count * 2) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    for (uint8_t i = 0; i < 8; i++) {
      msp_vtx_band_labels[band - 1][i] = i >= label_len ? 0 : payload[2 + i];
    }

    msp_vtx_band_letters[band - 1] = letter;
    msp_vtx_band_is_factory[band - 1] = is_factory;

    for (uint32_t i = 0; i < count; i++) {
      msp_vtx_frequency_table[band - 1][i] = ((uint16_t)payload[offset + 1] << 8) | payload[offset];
      offset += 2;
    }

    msp_send_reply(msp, magic, cmd, NULL, 0);
    break;
  }

  case MSP_VTXTABLE_POWERLEVEL: {
    if (size < 1) {
      msp_send_error(msp, magic, cmd);
      break;
    }
    vtx_power_table_t power_table;
    ATOMIC_BLOCK_ALL {
      power_table = vtx_actual.power_table;
    }
    const uint8_t level = payload[0];
    const uint8_t max_levels = MIN(power_table.levels, (uint8_t)VTX_POWER_LEVEL_MAX);
    if (level <= 0 || level > max_levels) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    const uint16_t power = power_table.values[level - 1];

    uint8_t buf[4 + MSP_VTX_POWER_LABEL_LEN];
    buf[0] = level;
    buf[1] = power & 0xFF;
    buf[2] = power >> 8;
    buf[3] = MSP_VTX_POWER_LABEL_LEN;
    memcpy(buf + 4, power_table.labels[level - 1], MSP_VTX_POWER_LABEL_LEN);

    msp_send_reply(msp, magic, cmd, buf, sizeof(buf));
    break;
  }

  case MSP_SET_VTXTABLE_POWERLEVEL: {
    if (size < 4) {
      msp_send_error(msp, magic, cmd);
      break;
    }
    const uint8_t level = payload[0];
    const uint8_t label_len = payload[3];
    if (level <= 0 || level > VTX_POWER_LEVEL_MAX || size < (uint32_t)(4 + label_len)) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    if (msp->device == MSP_DEVICE_VTX) {
      ATOMIC_BLOCK_ALL {
        vtx_actual.power_table.values[level - 1] = ((uint16_t)payload[2] << 8) | payload[1];
        for (uint8_t i = 0; i < VTX_POWER_LABEL_LEN; i++) {
          vtx_actual.power_table.labels[level - 1][i] = i >= label_len ? 0 : payload[4 + i];
        }
        vtx_actual.power_table.levels = MIN((uint8_t)MAX(level, vtx_actual.power_table.levels), (uint8_t)VTX_POWER_LEVEL_MAX);
      }

      msp_send_reply(msp, magic, cmd, NULL, 0);
      break;
    }

    profile.vtx.power_table.values[level - 1] = ((uint16_t)payload[2] << 8) | payload[1];

    for (uint8_t i = 0; i < VTX_POWER_LABEL_LEN; i++) {
      profile.vtx.power_table.labels[level - 1][i] = i >= label_len ? 0 : payload[4 + i];
    }

    msp_send_reply(msp, magic, cmd, NULL, 0);
    break;
  }
#endif
  case MSP_EEPROM_WRITE: {
#ifdef USE_VTX
    if (msp->device == MSP_DEVICE_VTX) {
      msp_check_vtx_detected(msp);
    } else
#endif
        if (!flags.arm_state && msp->device != MSP_DEVICE_SPI_RX) {
      flash_save();
      flight_reset_runtime();
    }
    msp_send_reply(msp, magic, cmd, NULL, 0);
    break;
  }

  case MSP_REBOOT: {
    if (flags.arm_state) {
      msp_send_error(msp, magic, cmd);
      break;
    }

    const uint8_t reboot_mode = size >= 1 ? payload[0] : MSP_REBOOT_FIRMWARE;
    msp_send_reply(msp, magic, cmd, &reboot_mode, 1);
    time_delay_ms(100);

    switch (reboot_mode) {
    case MSP_REBOOT_FIRMWARE:
      system_reset();
      break;

    case MSP_REBOOT_BOOTLOADER_FLASH:
    case MSP_REBOOT_BOOTLOADER_ROM:
      system_reset_to_bootloader();
      break;

    default:
      break;
    }
    break;
  }

  default:
    msp_send_error(msp, magic, cmd);
    break;
  }
}

msp_status_t msp_process_serial(msp_t *msp, uint8_t data, bool fault_mode) {
  if (msp->buffer_offset >= msp->buffer_size) {
    msp->buffer_offset = 0;
    return MSP_ERROR;
  }

  msp->buffer[msp->buffer_offset] = data;
  msp->buffer_offset++;

  if (msp->buffer[0] != '$') {
    msp->buffer_offset = 0;
    return MSP_ERROR;
  }

  if (msp->buffer_offset < 3) {
    return MSP_EOF;
  }

  switch (msp->buffer[1]) {
  case 'M': {
    if (msp->buffer_offset < MSP_HEADER_LEN) {
      return MSP_EOF;
    }

    const uint8_t size = msp->buffer[3];
    const uint8_t cmd = msp->buffer[4];

    if (static_cast<uint32_t>(MSP_HEADER_LEN + size + 1) > msp->buffer_size) {
      msp->buffer_offset = 0;
      return MSP_ERROR;
    }
    if (msp->buffer_offset < static_cast<uint32_t>(MSP_HEADER_LEN + size + 1)) {
      return MSP_EOF;
    }

    uint8_t chksum = size ^ cmd;
    for (uint8_t i = 0; i < size; i++) {
      chksum ^= msp->buffer[MSP_HEADER_LEN + i];
    }

    if (msp->buffer[MSP_HEADER_LEN + size] != chksum) {
      msp->buffer_offset = 0;
      return MSP_ERROR;
    }

    msp_process_serial_cmd(msp, MSP1_MAGIC, cmd, msp->buffer + MSP_HEADER_LEN, size, fault_mode);
    msp->buffer_offset = 0;
    return MSP_SUCCESS;
  }

  case 'X': {
    if (msp->buffer_offset < MSP2_HEADER_LEN) {
      return MSP_EOF;
    }

    //  msp->buffer[3] flag
    const uint16_t cmd = (msp->buffer[5] << 8) | msp->buffer[4];
    const uint16_t size = (msp->buffer[7] << 8) | msp->buffer[6];

    if (static_cast<uint32_t>(MSP2_HEADER_LEN + size + 1) > msp->buffer_size) {
      msp->buffer_offset = 0;
      return MSP_ERROR;
    }
    if (msp->buffer_offset < static_cast<uint32_t>(MSP2_HEADER_LEN + size + 1)) {
      return MSP_EOF;
    }

    const uint8_t chksum = crc8_dvb_s2_data(0, msp->buffer + 3, size + 5);
    if (msp->buffer[MSP2_HEADER_LEN + size] != chksum) {
      msp->buffer_offset = 0;
      return MSP_ERROR;
    }

    msp_process_serial_cmd(msp, MSP2_MAGIC, cmd, msp->buffer + MSP2_HEADER_LEN, size, fault_mode);
    msp->buffer_offset = 0;
    return MSP_SUCCESS;
  }

  default:
    msp->buffer_offset = 0;
    return MSP_ERROR;
  }
}

msp_status_t msp_process_telemetry(msp_t *msp, uint8_t *data, uint32_t len) {
  if (!msp || !data || len < 1) {
    return MSP_EOF;
  }

  static uint16_t last_size = 0;
  static uint16_t last_cmd = 0;
  static uint8_t last_seq = 0;

  uint32_t offset = 0;
  const uint8_t status = data[offset++];
  const uint8_t version = (status & MSP_STATUS_VERSION_MASK) >> MSP_STATUS_VERSION_SHIFT;
  const uint8_t sequence = status & MSP_STATUS_SEQUENCE_MASK;
  if (version == 0 || version > 2) {
    last_size = 0;
    msp->buffer_offset = 0;
    return MSP_ERROR;
  }

  if (status & MSP_STATUS_START_MASK) { // first chunk
    last_size = 0;
    msp->buffer_offset = 0;

    uint16_t frame_size = 0;
    if (version == 1) {
      if (len < 3) {
        return MSP_EOF;
      }
      frame_size = data[offset++];
      last_cmd = data[offset++];
      if (frame_size == 0xFF) {
        if (len < 5) {
          return MSP_EOF;
        }
        frame_size = ((uint16_t)data[offset + 1] << 8) | data[offset];
        offset += 2;
      }
    } else {
      if (len < 6) {
        return MSP_EOF;
      }
      offset++; // skip flags
      last_cmd = ((uint16_t)data[offset + 1] << 8) | data[offset];
      offset += 2;
      frame_size = ((uint16_t)data[offset + 1] << 8) | data[offset];
      offset += 2;
    }

    if (frame_size > msp->buffer_size) {
      return MSP_ERROR;
    }

    last_size = frame_size;
  } else { // continuation chunk
    if (msp->buffer_offset >= last_size || ((last_seq + 1) & MSP_STATUS_SEQUENCE_MASK) != sequence) {
      last_size = 0;
      msp->buffer_offset = 0;
      return MSP_ERROR;
    }
  }

  last_seq = sequence;

  const uint32_t chunk_len = len - offset;
  const uint32_t remaining = last_size - msp->buffer_offset;
  const uint32_t copy_len = MIN(chunk_len, remaining);
  if (copy_len > 0) {
    memcpy(msp->buffer + msp->buffer_offset, data + offset, copy_len);
    msp->buffer_offset += copy_len;
  }

  if (msp->buffer_offset < last_size) {
    return MSP_EOF;
  }

  const uint16_t payload_size = last_size;
  last_size = 0;
  msp->buffer_offset = 0;
  quic_debugf("msp crsf 0x%x", last_cmd);
  msp_process_serial_cmd(msp, version == 1 ? MSP1_MAGIC : MSP2_MAGIC, last_cmd, msp->buffer, payload_size);
  return MSP_SUCCESS;
}
