#include "control/multi/motor.h"

#include <float.h>

#include "control/control.h"
#include "control/output.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/motor.h"
#include "io/usb_configurator.h"
#include "io/vbat.h"
#include "util/util.h"

// options for mix throttle lowering if enabled
// 0 - 100 range ( 100 = full reduction / 0 = no reduction )
#ifndef MIX_THROTTLE_REDUCTION_PERCENT
#define MIX_THROTTLE_REDUCTION_PERCENT 10
#endif

// limit reduction and increase to this amount ( 0.0 - 1.0)
// 0.0 = no action
// 0.5 = reduce up to 1/2 throttle
// 1.0 = reduce all the way to zero
#ifndef MIX_THROTTLE_REDUCTION_MAX
#define MIX_THROTTLE_REDUCTION_MAX 0.5f
#endif

#ifndef MIX_MOTOR_MAX
#define MIX_MOTOR_MAX 1.0f
#endif

#ifndef MIX_THROTTLE_INCREASE_MAX
#define MIX_THROTTLE_INCREASE_MAX 0.2f
#endif

// Throttle per second the brushed over-throttle reduction builds and releases.
static constexpr float OVERTHROTTLE_RISE_RATE = 5.0f;
static constexpr float OVERTHROTTLE_FALL_RATE = 10.0f;

static float overthrottlefilt = 0.0f;

extern profile_t profile;

static bool motor_slot_is_mixed(uint32_t i) {
  if (!state.output_active[i]) {
    return false;
  }
  const output_protocol_t protocol = profile.outputs[i].protocol;
  return protocol == OUTPUT_PROTOCOL_DSHOT || protocol == OUTPUT_PROTOCOL_BRUSHED;
}

// Motor speed follows command x voltage, so the PID output scales with the
// chemistry's reference over the cell voltage to keep its authority through
// the pack. A cell cannot read above the detection divisor, so the
// compensation follows the voltage no higher.
// Thrust follows the voltage under load: use the sag filter rather than the
// slower display filter.
static float motor_voltage_compensation() {
  if (!profile.voltage.pid_voltage_compensation)
    return 1.0f;

  const float cell_voltage = state.vbat_sag_filtered / (float)state.lipo_cell_count;
  const battery_cell_t &cell = vbat_cell();
  return cell.comp_reference / constrain(cell_voltage, cell.comp_min, cell.detect_max);
}

static void motor_brushless_mixer_scale_calc(float throttle) {
  // Before lift-off, add throttle directly without airmode scaling/boost.
  if (flags.on_ground || !flags.in_air) {
    for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
      if (motor_slot_is_mixed(i)) {
        state.output[i] += throttle;
      }
    }
    return;
  }

  float min = FLT_MAX;
  float max = -FLT_MAX;
  bool has_motor = false;

  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    if (!motor_slot_is_mixed(i)) {
      continue;
    }
    has_motor = true;
    if (state.output[i] < min) {
      min = state.output[i];
    }
    if (state.output[i] > max) {
      max = state.output[i];
    }
  }

  if (!has_motor) {
    return;
  }

  const float range = max - min;
  const float scale = range > 1.0f ? 1.0f / range : 1.0f;

  const float scaled_min = min * scale;
  const float scaled_max = max * scale;
  const float scaled_throttle = constrain(throttle, -scaled_min, 1.0f - scaled_max);

  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    if (motor_slot_is_mixed(i)) {
      state.output[i] = state.output[i] * scale + scaled_throttle;
    }
  }
}

static void motor_brushed_mixer_scale_calc(float throttle) {
  // throttle reduction
  float overthrottle = 0.0f;

  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    if (!motor_slot_is_mixed(i)) {
      continue;
    }
    state.output[i] += throttle;

    if (state.output[i] > overthrottle)
      overthrottle = state.output[i];
  }

  overthrottle -= MIX_MOTOR_MAX;

  if (overthrottle > (float)MIX_THROTTLE_REDUCTION_MAX)
    overthrottle = (float)MIX_THROTTLE_REDUCTION_MAX;

  if (overthrottle > overthrottlefilt)
    overthrottlefilt += OVERTHROTTLE_RISE_RATE * state.looptime;
  else
    overthrottlefilt -= OVERTHROTTLE_FALL_RATE * state.looptime;

  if (overthrottlefilt > (float)MIX_THROTTLE_REDUCTION_MAX)
    overthrottlefilt = (float)MIX_THROTTLE_REDUCTION_MAX;
  if (overthrottlefilt < -0.1f)
    overthrottlefilt = -0.1f;

  overthrottle = overthrottlefilt;

  if (overthrottle < 0.0f)
    overthrottle = -0.0001f;

  // reduce by a percentage only, so we get an inbetween performance
  overthrottle *= ((float)MIX_THROTTLE_REDUCTION_PERCENT / 100.0f);

  if (overthrottle > 0.0f) { // exceeding max motor thrust
    for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
      if (motor_slot_is_mixed(i)) {
        state.output[i] -= overthrottle;
      }
    }
  }

  // Brushed airmode - throttle increase
  if (flags.in_air == 1) {
    float underthrottle = 0.0f;

    for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
      if (motor_slot_is_mixed(i) && state.output[i] < underthrottle)
        underthrottle = state.output[i];
    }

    // limit to half throttle max reduction
    if (underthrottle < -(float)MIX_THROTTLE_INCREASE_MAX)
      underthrottle = -(float)MIX_THROTTLE_INCREASE_MAX;

    if (underthrottle < 0.0f) {
      for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
        if (motor_slot_is_mixed(i))
          state.output[i] -= underthrottle;
      }
    }
  }
}

COLD_CODE void motor_test_calc(bool motortest_usb) {
  if (motortest_usb) {
    // set mix according to values we got via usb
    for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
      state.output[i] = motor_test.value[i];
      state.output_active[i] = profile.outputs[i].protocol != OUTPUT_PROTOCOL_NONE;
    }
  } else {
    output_activate_count(MULTI_MOTOR_COUNT);
    // set mix according to sticks
    if (state.rx_filtered.roll < -0.5f || state.rx_filtered.pitch < -0.5f) {
      state.output[MOTOR_FR] = 0;
    } else {
      state.output[MOTOR_FR] = state.throttle;
    }

    if (state.rx_filtered.roll > 0.5f || state.rx_filtered.pitch < -0.5f) {
      state.output[MOTOR_FL] = 0;
    } else {
      state.output[MOTOR_FL] = state.throttle;
    }

    if (state.rx_filtered.roll < -0.5f || state.rx_filtered.pitch > 0.5f) {
      state.output[MOTOR_BR] = 0;
    } else {
      state.output[MOTOR_BR] = state.throttle;
    }

    if (state.rx_filtered.roll > 0.5f || state.rx_filtered.pitch > 0.5f) {
      state.output[MOTOR_BL] = 0;
    } else {
      state.output[MOTOR_BL] = state.throttle;
    }
  }
}

void motor_mixer_reset(void) {
  overthrottlefilt = 0.0f;
}

HOT_CODE void motor_mixer_calc(void) {
  // Compensate ahead of the mixer scaling so it sees the real demand. Throttle
  // stays as commanded: the pilot keeps the stick feel, and navigation trims
  // its hover with the altitude integral.
  const float voltage_compensation = motor_voltage_compensation();
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = state.throttle;
  state.mixer_source[OUTPUT_SOURCE_ROLL] = state.pidoutput.roll * voltage_compensation;
  state.mixer_source[OUTPUT_SOURCE_PITCH] = state.pidoutput.pitch * voltage_compensation;
  state.mixer_source[OUTPUT_SOURCE_YAW] = state.pidoutput.yaw * voltage_compensation;

  output_apply_mixer_rules();

  if (profile_outputs_use_protocol(OUTPUT_PROTOCOL_DSHOT)) {
    motor_brushless_mixer_scale_calc(state.throttle);
  } else {
    motor_brushed_mixer_scale_calc(state.throttle);
  }
}
