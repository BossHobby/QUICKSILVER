#pragma once

#include "control/mission.h"
#include "core/profile.h"
#include "driver/fmc.h"
#include "rx/rx_spi.h"

#define FMC_MAGIC 0x12AA0001
#define FMC_MAGIC_SIZE 4

#define TARGET_STORAGE_OFFSET 0
#define TARGET_STORAGE_SIZE FLASH_ALIGN(4096)

#define FLASH_STORAGE_OFFSET (TARGET_STORAGE_OFFSET + TARGET_STORAGE_SIZE)
#define FLASH_STORAGE_SIZE FLASH_ALIGN(32)

typedef struct {
  float accelcal[3];
  // Gyro offset of the last commanded calibration in raw sensor counts, the
  // reference a boot calibration falls back on. A block saved before this
  // existed reads as not valid.
  float gyrocal[3];
  uint8_t gyrocal_valid;
  // Airspeed sensor zero, the first still reading of airspeed_zero_sensor
  // (airspeed_sensor_t) that later boots are checked against. It belongs to
  // the board, so profile writes leave it; QUIC_AIRSPEED_ZERO_MEASURE clears
  // the sensor to measure it again. Both fill what was padding, which a block
  // saved before them reads as no zero.
  uint8_t airspeed_zero_sensor;
  int16_t airspeed_zero; // 1 / AIRSPEED_ZERO_SCALE Pa
} flash_storage_t;
static constexpr float AIRSPEED_ZERO_SCALE = 10.0f; // flash_storage.airspeed_zero counts per pascal
static_assert(FMC_MAGIC_SIZE + sizeof(flash_storage_t) <= FLASH_STORAGE_SIZE, "flash_storage_t exceeds its block");

extern flash_storage_t flash_storage;

#define PROFILE_STORAGE_OFFSET (FLASH_STORAGE_OFFSET + FLASH_STORAGE_SIZE)
#define PROFILE_STORAGE_SIZE FLASH_ALIGN(4096 + 128 + 512)

// Kept out of the profile so mission uploads do not change its layout.
static constexpr uint32_t MISSION_STORAGE_OFFSET = PROFILE_STORAGE_OFFSET + PROFILE_STORAGE_SIZE;
static constexpr uint32_t MISSION_STORAGE_SIZE = FLASH_ALIGN(FMC_MAGIC_SIZE + sizeof(mission_t));
// The block is a raw mission_t copy: a changed layout size reads as no mission.
static constexpr uint32_t MISSION_STORAGE_MAGIC = (FMC_MAGIC | MISSION_STORAGE_OFFSET) ^ ((uint32_t)sizeof(mission_t) << 16);

void flash_save(const target_t *saved_target = &target);
void flash_load();

// Applies target.defaults serial/receiver/vtx initial assignments on top of
// generic profile defaults. Boot calls this before the saved profile overwrite
// so user settings, including port disable/autodetection, remain authoritative.
void target_defaults_apply(profile_t *profile);
