#pragma once

#include <stdint.h>

#include "util/util.h"

enum {
  WING_DEBUG_MODE,
  WING_DEBUG_LAUNCH_STATE,
  WING_DEBUG_AUTOTRIM_STATE,
  WING_DEBUG_FAILSAFE_PHASE,
  WING_DEBUG_AIRSPEED,          // state.airspeed, cm/s
  WING_DEBUG_AIRSPEED_MEASURED, // state.airspeed is measured, not the throttle model
  WING_DEBUG_WIND_NORTH,        // estimated wind, cm/s
  WING_DEBUG_WIND_EAST,
  WING_DEBUG_PITOT_AIRSPEED, // state.pitot_airspeed, cm/s
  WING_DEBUG_PITOT_TRUST,    // bit 0 the sensor is trusted, bit 1 the wind airspeed is recent, bits 2 and 3 pitot_fault_t
};

typedef enum {
  WING_MODE_MANUAL,
  WING_MODE_ACRO,
  WING_MODE_LEVEL,
  WING_MODE_NAV,
  WING_MODE_SPORT,
} wing_mode_t;

enum : uint8_t {
  WING_SAVE_AUTOTRIM = 1U << 0,
  WING_SAVE_CRUISE_SPEED = 1U << 1,
  WING_SAVE_PITOT_SCALE = 1U << 2,
  WING_SAVE_PITOT_ZERO = 1U << 3, // flash_storage.airspeed_zero
};

// Turn coordination and the gyro heading rate stop beyond this pitch, where
// bank is undefined.
static constexpr float WING_TURN_PITCH_LIMIT = 70.0f * DEGTORAD;

void pid_init();
// Flight: request or cancel a deferred profile save on the USB thread.
void wing_save_request(uint8_t reason);
void wing_save_cancel(uint8_t reason);
// Ground maintenance, run by the USB thread: save autotrim, a learned cruise
// speed or pitot calibration once the wing is disarmed and still.
void wing_save_update();
