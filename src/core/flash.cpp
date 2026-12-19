#include "core/flash.h"

#include <stdlib.h>
#include <string.h>

#include "control/output.h"
#include "core/failloop.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/fmc.h"
#include "driver/serial.h"
#include "io/vtx.h"
#include "rx/rx.h"
#include "util/cbor_helper.h"

extern profile_t profile;

flash_storage_t flash_storage;

static void flash_write_magic(uint8_t *data, uint32_t magic) {
  *((uint32_t *)data) = magic;
}

static bool flash_compare_magic(uint32_t addr, uint32_t magic) {
  return ((uint32_t)fmc_read(addr)) == magic;
}

void flash_save(const target_t *saved_target) {
  rx_stop();

  if (sizeof(profile_t) > PROFILE_STORAGE_SIZE - FMC_MAGIC_SIZE) {
    failloop(FAILLOOP_FAULT);
  }

  uint8_t *buffer = (uint8_t *)malloc(PROFILE_STORAGE_SIZE);
  if (buffer == NULL) {
    failloop(FAILLOOP_FAULT);
  }

  __disable_irq();

  fmc_unlock();
  fmc_erase();

  {
    memset(buffer, 0, TARGET_STORAGE_SIZE);
    flash_write_magic(buffer, FMC_MAGIC | TARGET_STORAGE_OFFSET);

    cbor_value_t enc;
    cbor_encoder_init(&enc, buffer + FMC_MAGIC_SIZE, TARGET_STORAGE_SIZE - FMC_MAGIC_SIZE);

    cbor_result_t res = cbor_encode_target_t(&enc, saved_target);
    if (res < CBOR_OK) {
      fmc_lock();
      __enable_irq();
      failloop(FAILLOOP_FAULT);
    }

    fmc_write_buf(TARGET_STORAGE_OFFSET, buffer, TARGET_STORAGE_SIZE);
  }

  {
    memset(buffer, 0, FLASH_STORAGE_SIZE);
    flash_write_magic(buffer, FMC_MAGIC | FLASH_STORAGE_OFFSET);
    memcpy(buffer + FMC_MAGIC_SIZE, (uint8_t *)&flash_storage, sizeof(flash_storage_t));
    fmc_write_buf(FLASH_STORAGE_OFFSET, buffer, FLASH_STORAGE_SIZE);
  }

  {
    memset(buffer, 0, PROFILE_STORAGE_SIZE);
    flash_write_magic(buffer, FMC_MAGIC | PROFILE_STORAGE_OFFSET);
    memcpy(buffer + FMC_MAGIC_SIZE, (uint8_t *)&profile, sizeof(profile_t));
    fmc_write_buf(PROFILE_STORAGE_OFFSET, buffer, PROFILE_STORAGE_SIZE);
  }

  {
    memset(buffer, 0, MISSION_STORAGE_SIZE);
    flash_write_magic(buffer, MISSION_STORAGE_MAGIC);
    memcpy(buffer + FMC_MAGIC_SIZE, (uint8_t *)&mission, sizeof(mission_t));
    fmc_write_buf(MISSION_STORAGE_OFFSET, buffer, MISSION_STORAGE_SIZE);
  }

  fmc_lock();
  __enable_irq();
  free(buffer);
}

static bool target_defaults_port_defined(serial_ports_t port) {
  if (port > SERIAL_PORT_INVALID && port < SERIAL_PORT_MAX) {
    return target_serial_port_valid(&target.serial_ports[port]);
  }
  if (port > SERIAL_SOFT_INVALID && port < SERIAL_SOFT_MAX) {
    return target_serial_port_valid(&target.serial_soft_ports[port - SERIAL_SOFT_START]);
  }
  return false;
}

void target_defaults_apply(profile_t *profile) {
  const target_defaults_t *defaults = &target.defaults;

  // Serial roles reference ports by UART index (101+ for soft serial); a port
  // the target does not define is skipped, leaving the generic default.
  if (defaults->serial.rx != SERIAL_PORT_INVALID && target_defaults_port_defined(defaults->serial.rx)) {
    profile->serial.rx = defaults->serial.rx;
  }
  if (defaults->serial.smart_audio != SERIAL_PORT_INVALID && target_defaults_port_defined(defaults->serial.smart_audio)) {
    profile->serial.smart_audio = defaults->serial.smart_audio;
  }
  if (defaults->serial.digital_vtx != SERIAL_PORT_INVALID && target_defaults_port_defined(defaults->serial.digital_vtx)) {
    profile->serial.digital_vtx = defaults->serial.digital_vtx;
  }
  if (defaults->serial.gps != SERIAL_PORT_INVALID && target_defaults_port_defined(defaults->serial.gps)) {
    profile->serial.gps = defaults->serial.gps;
  }

  // Without a target default the profile keeps serial autodetection.
  if (defaults->receiver.protocol != RX_PROTOCOL_INVALID) {
    profile->receiver.protocol = defaults->receiver.protocol;
  }

  // A digital VTX is controlled over its DisplayPort link unless the target
  // names an analog protocol.
  if (profile->serial.digital_vtx != SERIAL_PORT_INVALID) {
    profile->vtx.protocol = VTX_PROTOCOL_MSP_VTX;
  }
  if (defaults->vtx.protocol == VTX_PROTOCOL_SMART_AUDIO || defaults->vtx.protocol == VTX_PROTOCOL_TRAMP) {
    profile->vtx.protocol = defaults->vtx.protocol;
  }
}

void flash_load() {
  uint8_t *buffer = (uint8_t *)malloc(PROFILE_STORAGE_SIZE);
  if (buffer == NULL) {
    failloop(FAILLOOP_FAULT);
  }

  if (flash_compare_magic(TARGET_STORAGE_OFFSET, (FMC_MAGIC | TARGET_STORAGE_OFFSET))) {
    fmc_read_buf(TARGET_STORAGE_OFFSET, buffer, TARGET_STORAGE_SIZE);

    cbor_value_t dec;
    cbor_decoder_init(&dec, buffer + FMC_MAGIC_SIZE, TARGET_STORAGE_SIZE - FMC_MAGIC_SIZE);

    cbor_result_t res = cbor_decode_target_t(&dec, &target);
    if (res < CBOR_OK) {
      failloop(FAILLOOP_FAULT);
    }
  }

  if (flash_compare_magic(FLASH_STORAGE_OFFSET, (FMC_MAGIC | FLASH_STORAGE_OFFSET))) {
    fmc_read_buf(FLASH_STORAGE_OFFSET, buffer, FLASH_STORAGE_SIZE);
    memcpy((uint8_t *)&flash_storage, buffer + FMC_MAGIC_SIZE, sizeof(flash_storage_t));
  }

  profile_set_defaults(&profile);
  target_defaults_apply(&profile);

  if (flash_compare_magic(PROFILE_STORAGE_OFFSET, (FMC_MAGIC | PROFILE_STORAGE_OFFSET))) {
    fmc_read_buf(PROFILE_STORAGE_OFFSET, buffer, PROFILE_STORAGE_SIZE);
    memcpy((uint8_t *)&profile, buffer + FMC_MAGIC_SIZE, sizeof(profile_t));
  }
  output_masks_update();

  if (flash_compare_magic(MISSION_STORAGE_OFFSET, MISSION_STORAGE_MAGIC)) {
    fmc_read_buf(MISSION_STORAGE_OFFSET, buffer, MISSION_STORAGE_SIZE);
    memcpy((uint8_t *)&mission, buffer + FMC_MAGIC_SIZE, sizeof(mission_t));
    // Flight trusts the count and coordinates; never fly a damaged block.
    if (!mission_valid(&mission))
      mission = {};
  }

#ifdef EXPRESS_LRS_UID
  if (profile.receiver.bind.elrs.is_set == 0x0 && profile.receiver.bind.elrs.magic != 0x37) {
    const uint8_t uid[6] = {EXPRESS_LRS_UID};
    profile.receiver.bind.elrs.is_set = 0x1;
    profile.receiver.bind.elrs.magic = 0x37;
    memcpy(profile.receiver.bind.elrs.uid, uid, 6);
  }
#endif

  free(buffer);
}
