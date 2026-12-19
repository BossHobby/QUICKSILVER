#include "control/rates.h"

#ifndef VEHICLE_ROVER

#include <math.h>

#include "control/control.h"
#include "core/profile.h"
#include "util/util.h"

#define pow3(x) ((x) * (x) * (x))
#define pow5(x) ((x) * (x) * (x) * (x) * (x))
#define BF_RC_RATE_INCREMENTAL 14.54f

vec3_t input_angle_vector(float roll, float pitch) {
  state.stick_vector.roll = fastsin(roll);
  state.stick_vector.pitch = fastsin(pitch);
  state.stick_vector.yaw = fastcos(roll) * fastcos(pitch);

  const float length = (state.stick_vector.roll * state.stick_vector.roll + state.stick_vector.pitch * state.stick_vector.pitch);
  if (length > 0.0f && state.stick_vector.yaw < 1.0f) {
    const float mag = 1.0f / sqrtf(length / (1.0f - state.stick_vector.yaw * state.stick_vector.yaw));
    state.stick_vector.roll *= mag;
    state.stick_vector.pitch *= mag;
  } else {
    state.stick_vector.roll = 0.0f;
    state.stick_vector.pitch = 0.0f;
  }

  return (vec3_t){
      .roll = constrain((state.GEstG.yaw * state.stick_vector.roll) - (state.GEstG.roll * state.stick_vector.yaw), -1.0f, 1.0f),
      .pitch = constrain(-((state.GEstG.pitch * state.stick_vector.yaw) - (state.GEstG.yaw * state.stick_vector.pitch)), -1.0f, 1.0f),
      .yaw = constrain(((state.GEstG.roll * state.stick_vector.pitch) - (state.GEstG.pitch * state.stick_vector.roll)), -1.0f, 1.0f),
  };
}

vec3_t input_stick_vector(float rx_input[]) {
  const float max_angle = profile.rate.level_max_angle * DEGTORAD;
  return input_angle_vector(rx_input[0] * max_angle, rx_input[1] * max_angle);
}

static vec3_t input_get_expo(const rate_t &rates) {
  uint32_t acro = 0;
  uint32_t angle = 0;
  switch (rates.mode) {
  case RATE_MODE_SILVERWARE:
    acro = SILVERWARE_ACRO_EXPO;
    angle = SILVERWARE_ANGLE_EXPO;
    break;
  case RATE_MODE_BETAFLIGHT:
    acro = angle = BETAFLIGHT_EXPO;
    break;
  case RATE_MODE_ACTUAL:
    acro = angle = ACTUAL_EXPO;
    break;
  }

  if (!rx_aux_on(AUX_LEVELMODE))
    return rates.rate[acro];

  vec3_t expo = rates.rate[angle];
#ifndef VEHICLE_WING
  // Horizon flies roll and pitch at acro rates, race mode only pitch.
  const bool horizon = rx_aux_on(AUX_HORIZON);
  if (horizon)
    expo.roll = rates.rate[acro].roll;
  if (horizon || rx_aux_on(AUX_RACEMODE))
    expo.pitch = rates.rate[acro].pitch;
#endif
  return expo;
}

static float calc_bf_rates(const uint32_t axis, float rc, float expo) {
  const float rc_abs = fabsf(rc);

  if (expo) {
    rc = rc * pow3(rc_abs) * expo + rc * (1 - expo);
  }

  float rc_rate = profile_current_rates()->rate[BETAFLIGHT_RC_RATE].axis[axis];
  if (rc_rate > 2.0f) {
    rc_rate += BF_RC_RATE_INCREMENTAL * (rc_rate - 2.0f);
  }

  float angle_rate = 200.0f * rc_rate * rc;
  const float super_rate = profile_current_rates()->rate[BETAFLIGHT_SUPER_RATE].axis[axis];
  if (super_rate) {
    const float super_factor = 1.0f / constrain(1.0f - (rc_abs * super_rate), 0.01f, 1.00f);
    angle_rate *= super_factor;
  }

  return angle_rate * DEGTORAD;
}

static float calc_sw_rates(const uint32_t axis, float rc, float expo) {
  const float max_rate = profile_current_rates()->rate[SILVERWARE_MAX_RATE].axis[axis];
  const float rate_expo = pow3(rc) * expo + rc * (1 - expo);
  return rate_expo * max_rate * DEGTORAD;
}

static float calc_actual_rates(const uint32_t axis, float rc, float expo) {
  const float rc_abs = fabsf(rc);
  const float rate_expo = rc_abs * (pow5(rc) * expo + rc * (1 - expo));
  const float center_sensitivity = profile_current_rates()->rate[ACTUAL_CENTER_SENSITIVITY].axis[axis];
  const float max_rate = profile_current_rates()->rate[ACTUAL_MAX_RATE].axis[axis];
  const float stick_movement = MAX(0, max_rate - center_sensitivity);
  return (rc * center_sensitivity + stick_movement * rate_expo) * DEGTORAD;
}

float input_rate_max(uint32_t axis) {
  switch (profile_current_rates()->mode) {
  case RATE_MODE_SILVERWARE:
    return profile_current_rates()->rate[SILVERWARE_MAX_RATE].axis[axis] * DEGTORAD;
  case RATE_MODE_BETAFLIGHT:
    return calc_bf_rates(axis, 1.0f, 0.0f);
  case RATE_MODE_ACTUAL:
    return profile_current_rates()->rate[ACTUAL_MAX_RATE].axis[axis] * DEGTORAD;
  }

  return 1.0f * DEGTORAD;
}

static float calc_rates(const rate_modes_t mode, const uint32_t axis, float rc, float expo) {
  switch (mode) {
  case RATE_MODE_SILVERWARE:
    return calc_sw_rates(axis, rc, expo);
  case RATE_MODE_BETAFLIGHT:
    return calc_bf_rates(axis, rc, expo);
  case RATE_MODE_ACTUAL:
    return calc_actual_rates(axis, rc, expo);
  }
  return 0.0f;
}

vec3_t input_rates_calc() {
  const rate_t &current = *profile_current_rates();
  const vec3_t expo = input_get_expo(current);

  vec3_t rates;
#pragma GCC unroll 1
  for (uint32_t axis = 0; axis < 3; axis++) {
    rates.axis[axis] = calc_rates(current.mode, axis, state.rx_filtered.axis[axis], expo.axis[axis]);
  }
  return rates;
}

#ifdef VEHICLE_WING
static float calc_manual_expo(float rc, float expo) {
  rc = constrain(rc, -1.0f, 1.0f);
  expo = constrain(expo, 0.0f, 1.0f);
  return rc * (1.0f - expo + expo * rc * rc);
}

// Manual mode's surface command per axis, -1 to +1: the stick through the
// rate profile's manual expo, softer around center with full throw at full stick.
vec3_t input_manual_calc() {
  const vec3_t expo = profile_current_rates()->rate[RATE_MANUAL_EXPO];
  return (vec3_t){{
      calc_manual_expo(state.rx_filtered.roll, expo.roll),
      calc_manual_expo(state.rx_filtered.pitch, expo.pitch),
      calc_manual_expo(state.rx_filtered.yaw, expo.yaw),
  }};
}
#endif

float input_throttle_calc(float throttle) {
  const float expo = profile.rate.throttle_expo;
  const float mid = constrain(profile.rate.throttle_mid, 0.01f, 0.99f);
  const float throttle_minus_mid = throttle - mid;

  float divisor = 1;
  if (throttle_minus_mid > 0.0f) {
    divisor = 1 - mid;
  }
  if (throttle_minus_mid < 0.0f) {
    divisor = mid;
  }

  return constrain(mid + throttle_minus_mid * (1 - expo + expo * (throttle_minus_mid * throttle_minus_mid) / (divisor * divisor)), 0.0f, 1.0f);
}

#endif
