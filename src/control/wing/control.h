#pragma once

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
};

typedef enum {
  WING_MODE_MANUAL,
  WING_MODE_ACRO,
  WING_MODE_LEVEL,
  WING_MODE_NAV,
} wing_mode_t;

// Turn coordination and the gyro heading rate stop beyond this pitch, where
// bank is undefined.
static constexpr float WING_TURN_PITCH_LIMIT = 70.0f * DEGTORAD;

void pid_init();
