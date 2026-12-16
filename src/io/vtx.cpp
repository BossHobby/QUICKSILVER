#include "io/vtx.h"

#include <stddef.h>
#include <string.h>

#include "control/control.h"
#include "core/debug.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "rx/rx.h"
#include "util/cbor_helper.h"
#include "util/util.h"

#ifdef USE_VTX

vtx_status_t vtx_actual;

static constexpr uint32_t VTX_POLL_DELAY_MS = 100;
static constexpr uint32_t VTX_APPLY_DELAY_MS = 50;

// Commands sent toward one setting since it was last reached or its target
// changed. After VTX_APPLY_TRIES the setting is left until either happens.
typedef struct {
  uint16_t target;
  uint8_t tries;
} vtx_apply_t;

static vtx_apply_t pit_apply;
static vtx_apply_t frequency_apply;
static vtx_apply_t power_apply;
static uint32_t vtx_delay_start = 0;
static uint32_t vtx_delay_ms = VTX_POLL_DELAY_MS;
static vtx_protocol_t initialized_protocol = VTX_PROTOCOL_INVALID;

// Time until the current retry delay expires; 1 tick when already due.
static TickType_t vtx_deadline() {
  const uint32_t elapsed_ms = time_millis() - vtx_delay_start;
  const uint32_t remaining_ms = vtx_delay_ms > elapsed_ms ? vtx_delay_ms - elapsed_ms : 1;
  return pdMS_TO_TICKS(remaining_ms);
}

static const vtx_device_t *vtx_device = NULL;
extern const vtx_device_t msp_vtx_device;
extern const vtx_device_t smart_audio_vtx_device;
extern const vtx_device_t tramp_vtx_device;

extern const uint16_t frequency_table[VTX_BAND_MAX][VTX_CHANNEL_MAX] = {
    {5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725}, // VTX_BAND_A
    {5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866}, // VTX_BAND_B
    {5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945}, // VTX_BAND_E
    {5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880}, // VTX_BAND_F
    {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917}, // VTX_BAND_R
    {5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621}, // VTX_BAND_L
    {5658, 5678, 5717, 5737, 5835, 5855, 5894, 5914}, // VTX_BAND_M
    {4990, 5020, 5050, 5080, 5110, 5140, 5170, 5200}, // VTX_BAND_H
    {4991, 5045, 5097, 5128, 5329, 5435, 5477, 5590}, // VTX_BAND_Y
    {5176, 5261, 5323, 5360, 5946, 5974, 6013, 6030}, // VTX_BAND_T
    {6090, 6070, 6050, 4970, 4950, 4930, 4910, 4890}, // VTX_BAND_XB
};

uint16_t vtx_frequency_from_channel(vtx_band_t band, vtx_channel_t channel) {
  return frequency_table[band][channel];
}

int8_t vtx_find_frequency_index(uint16_t frequency) {
  for (uint8_t band = 0; band < VTX_BAND_MAX; band++) {
    for (uint8_t channel = 0; channel < VTX_CHANNEL_MAX; channel++) {
      if (frequency == frequency_table[band][channel]) {
        return band * VTX_CHANNEL_MAX + channel;
      }
    }
  }
  return -1;
}

vtx_power_level_t vtx_power_level_index(vtx_power_table_t *power_table, uint16_t power) {
  const uint8_t levels = MIN<uint8_t>(power_table->levels, VTX_POWER_LEVEL_MAX);
  for (uint8_t level = 0; level < levels; level++) {
    if (power == power_table->values[level]) {
      return (vtx_power_level_t)level;
    }
  }
  return VTX_POWER_LEVEL_1;
}

void vtx_init() {
  vtx_delay_start = time_millis();
  initialized_protocol = VTX_PROTOCOL_INVALID;

  vtx_actual.protocol = VTX_PROTOCOL_INVALID;
  vtx_actual.band = VTX_BAND_MAX;
  vtx_actual.channel = VTX_CHANNEL_MAX;

  vtx_actual.pit_mode = VTX_PIT_MODE_MAX;
  vtx_actual.power_level = VTX_POWER_LEVEL_MAX;
}

static void vtx_init_protocol(vtx_protocol_t protocol) {
  switch (protocol) {
  case VTX_PROTOCOL_TRAMP:
    vtx_device = &tramp_vtx_device;
    break;

  case VTX_PROTOCOL_SMART_AUDIO:
    vtx_device = &smart_audio_vtx_device;
    break;

  case VTX_PROTOCOL_MSP_VTX:
    vtx_device = &msp_vtx_device;
    break;

  case VTX_PROTOCOL_INVALID:
  case VTX_PROTOCOL_MAX:
    vtx_device = NULL;
    return;
  }
  vtx_device->init();
}

// Whether to send another command toward target: not while the setting is
// reached, nor after its retries are spent until the target changes.
static bool vtx_apply_due(vtx_apply_t *apply, bool reached, uint16_t target) {
  if (reached || apply->target != target) {
    apply->target = target;
    apply->tries = 0;
  }
  return !reached && apply->tries < VTX_APPLY_TRIES;
}

static void vtx_apply_sent(vtx_apply_t *apply, bool sent) {
  if (sent) {
    vtx_delay_ms = VTX_APPLY_DELAY_MS;
    apply->tries++;
  } else {
    vtx_delay_ms = 10;
  }
}

// Each returns true once its setting needs no command, letting the caller
// move on to the next one.
static bool vtx_update_frequency() {
  const uint16_t frequency = frequency_table[profile.vtx.band][profile.vtx.channel];
  // A VTX on a frequency outside the table reports no band and channel.
  const bool actual_listed = vtx_actual.band < VTX_BAND_MAX && vtx_actual.channel < VTX_CHANNEL_MAX;
  const bool reached = actual_listed && frequency_table[vtx_actual.band][vtx_actual.channel] == frequency;
  if (!vtx_apply_due(&frequency_apply, reached, frequency))
    return true;
  vtx_apply_sent(&frequency_apply, vtx_device->set_frequency(profile.vtx.band, profile.vtx.channel));
  return false;
}

static bool vtx_update_powerlevel() {
  const bool reached = vtx_actual.power_level == profile.vtx.power_level;
  if (!vtx_apply_due(&power_apply, reached, profile.vtx.power_level))
    return true;
  vtx_apply_sent(&power_apply, vtx_device->set_power_level(profile.vtx.power_level));
  return false;
}

static bool vtx_update_pitmode(vtx_pit_mode_t pit_mode) {
  // SmartAudio before v2.1 reports no pit mode; there is nothing to apply.
  const bool reached = vtx_actual.pit_mode == pit_mode || vtx_actual.pit_mode == VTX_PIT_MODE_NO_SUPPORT;
  if (!vtx_apply_due(&pit_apply, reached, pit_mode))
    return true;
  vtx_apply_sent(&pit_apply, vtx_device->set_pit_mode(pit_mode));
  return false;
}

static vtx_pit_mode_t vtx_pit_mode_target() {
  const vtx_pit_mode_t pit_mode = profile.vtx.pit_mode;
  const auto pit_channel = profile.receiver.aux[AUX_VTX_PIT_MODE].channel;
  if ((pit_channel <= RX_CHANNEL_16 || pit_channel == RX_CHANNEL_ON) && pit_mode != VTX_PIT_MODE_NO_SUPPORT)
    return rx_aux_on(AUX_VTX_PIT_MODE) ? VTX_PIT_MODE_ON : VTX_PIT_MODE_OFF;
  return pit_mode;
}

TickType_t vtx_update() {
  if (profile.serial.smart_audio == SERIAL_PORT_INVALID &&
      serial_displayport.config.port == SERIAL_PORT_INVALID)
    return portMAX_DELAY;

  if (profile.serial.smart_audio != SERIAL_PORT_INVALID &&
      profile.serial.smart_audio == profile.serial.rx &&
      state.rx_protocol != RX_PROTOCOL_CRSF)
    return portMAX_DELAY;

  if ((time_millis() - vtx_delay_start) < vtx_delay_ms)
    return vtx_deadline();

  vtx_delay_ms = 0;
  vtx_delay_start = time_millis();

  const vtx_protocol_t protocol = profile.vtx.protocol;
  if (protocol == VTX_PROTOCOL_INVALID) {
    return portMAX_DELAY;
  }

  // Configuration cannot change while armed. In the air only the pit mode
  // switch acts, on a VTX detected on the ground, and the configured power is
  // restored since a VTX may leave pit mode at its lowest power. This reads the
  // profile without taking ownership. Keep a deadline so service resumes after
  // disarming.
  const bool airborne = flags.arm_state || flags.in_air;
  if (airborne && (initialized_protocol != protocol || vtx_actual.protocol != protocol))
    return pdMS_TO_TICKS(100);

  if (initialized_protocol != protocol) {
    mutex_guard_t configuration(profile_mutex);
    if (flags.arm_state || flags.in_air)
      return pdMS_TO_TICKS(100);
    vtx_actual.protocol = VTX_PROTOCOL_INVALID;
    vtx_init_protocol(protocol);
    initialized_protocol = protocol;
    pit_apply = {};
    frequency_apply = {};
    power_apply = {};
    vtx_delay_ms = VTX_APPLY_DELAY_MS;
    return vtx_deadline();
  }

  if (vtx_device == NULL)
    return portMAX_DELAY;

  const vtx_detect_status_t status = vtx_device->update(&vtx_actual);
  if (status < VTX_DETECT_SUCCESS) {
    vtx_delay_ms = VTX_POLL_DELAY_MS;
    return vtx_deadline();
  }

  if (airborne) {
    if (!vtx_update_pitmode(vtx_pit_mode_target()) || !vtx_update_powerlevel())
      return vtx_deadline();
    vtx_delay_ms = VTX_POLL_DELAY_MS;
    return vtx_deadline();
  }

  // Receive/dispatch above may itself execute a configuration command. Take
  // ownership only for applying settings, and recheck after any mutex wait;
  // an arm during the wait leaves the next pass to the airborne branch.
  mutex_guard_t configuration(profile_mutex);
  if (flags.arm_state || flags.in_air)
    return vtx_deadline();

  if (!vtx_update_pitmode(vtx_pit_mode_target()) || !vtx_update_frequency() || !vtx_update_powerlevel())
    return vtx_deadline();

  vtx_delay_ms = VTX_POLL_DELAY_MS;
  return vtx_deadline();
}

#else
void vtx_init() {}
TickType_t vtx_update() { return portMAX_DELAY; }
#endif

#define MEMBER CBOR_ENCODE_MEMBER
#define ARRAY_MEMBER CBOR_ENCODE_ARRAY_MEMBER
#define TSTR_ARRAY_MEMBER CBOR_ENCODE_TSTR_ARRAY_MEMBER

CBOR_START_STRUCT_ENCODER(vtx_power_table_t)
VTX_POWER_TABLE_MEMBERS
CBOR_END_STRUCT_ENCODER()

CBOR_START_STRUCT_ENCODER(profile_vtx_t)
PROFILE_VTX_MEMBERS
CBOR_END_STRUCT_ENCODER()

CBOR_START_STRUCT_ENCODER(vtx_status_t)
VTX_STATUS_MEMBERS
CBOR_END_STRUCT_ENCODER()

#undef MEMBER
#undef ARRAY_MEMBER
#undef TSTR_ARRAY_MEMBER

#define MEMBER CBOR_DECODE_MEMBER
#define ARRAY_MEMBER CBOR_DECODE_ARRAY_MEMBER
#define TSTR_ARRAY_MEMBER CBOR_DECODE_TSTR_ARRAY_MEMBER

CBOR_START_STRUCT_DECODER(vtx_power_table_t)
VTX_POWER_TABLE_MEMBERS
CBOR_END_STRUCT_DECODER()

CBOR_START_STRUCT_DECODER(profile_vtx_t)
PROFILE_VTX_MEMBERS
CBOR_END_STRUCT_DECODER()

#undef MEMBER
#undef ARRAY_MEMBER
#undef TSTR_ARRAY_MEMBER
