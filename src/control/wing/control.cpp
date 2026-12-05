#include "control/wing/control.h"

#include <math.h>
#include <stddef.h>

#include "control/angle_pid.h"
#include "control/control.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/rates.h"
#include "control/wing/airspeed.h"
#include "control/wing/autolaunch.h"
#include "control/wing/autotrim.h"
#include "control/wing/navigation.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/motor.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "osd/render.h"
#include "util/util.h"

// Turn coordination stops growing at this bank and fades out between the
// fade angles; it also stops beyond WING_TURN_PITCH_LIMIT.
static constexpr float TURN_BANK_LIMIT = 60.0f * DEGTORAD;
static constexpr float TURN_FADE_START = 70.0f * DEGTORAD;
static constexpr float TURN_FADE_END = 80.0f * DEGTORAD;
// A slower airspeed estimate does not turn the wing any faster.
static constexpr float TURN_MIN_SPEED = 5.0f; // m/s

motor_test_t motor_test = {
    .active = 0,
    .value = {0.0f},
};

static void wing_apply_outputs(float throttle, float aileron, float elevator, float rudder) {
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = throttle;
  state.mixer_source[OUTPUT_SOURCE_ROLL] = constrain(aileron, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_PITCH] = constrain(elevator, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_YAW] = constrain(rudder, -1.0f, 1.0f);
  output_apply_mixer_rules();
  output_finalize_motor_values();
  output_write_values();
  output_write_all();
}

COLD_CODE static void wing_apply_test_outputs() {
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    state.output[i] = motor_test.value[i];
    state.output_active[i] = profile.outputs[i].protocol != OUTPUT_PROTOCOL_NONE;
  }
  output_finalize_motor_values();
  output_write_values();
  output_write_all();
}

static wing_mode_t wing_active_mode() {
  // Navigation runs only when armed, airborne and out of launch. It owns a
  // failsafe when failsafe RTH is enabled, otherwise it has already stopped.
  if (state.wing_nav_state != WING_NAV_INACTIVE) {
    return WING_MODE_NAV;
  }
  // Stage 1 centers the sticks; level the wings rather than hold an attitude.
  if (state.failsafe_phase == FAILSAFE_PHASE_STAGE1_GUARD) {
    return WING_MODE_LEVEL;
  }
  if (rx_aux_on(AUX_LEVELMODE)) {
    return WING_MODE_LEVEL;
  }
  if (rx_aux_on(AUX_ACROMODE)) {
    return WING_MODE_ACRO;
  }
  return WING_MODE_MANUAL;
}

// Body rates of a coordinated turn at the current bank: the heading turns at
// g * tan(bank) / V about earth-up. The angle loop only sees attitude, so
// without these it holds that rotation off, sagging the nose and opposing the
// rudder through every turn.
static vec3_t wing_turn_rates() {
  const float roll = state.attitude.roll;
  const float pitch = state.attitude.pitch;
  // Without a measured airspeed an unset cruise speed leaves none.
  if (!flags.in_air || state.airspeed <= 0.0f || fabsf(pitch) > WING_TURN_PITCH_LIMIT)
    return (vec3_t){};

  const float fade = constrain((TURN_FADE_END - fabsf(roll)) / (TURN_FADE_END - TURN_FADE_START), 0.0f, 1.0f);
  const float bank = constrain(roll, -TURN_BANK_LIMIT, TURN_BANK_LIMIT);
  const float sin_bank = fastsin(bank);
  const float cos_bank = fastcos(bank);
  const float speed = MAX(state.airspeed, TURN_MIN_SPEED);
  const float turn_rate = fade * GRAVITY * sin_bank / (cos_bank * speed);

  // Earth-up rotation in body axes; pitch is positive nose-down.
  const float cos_pitch = fastcos(pitch);
  return (vec3_t){{
      turn_rate * fastsin(pitch),
      -turn_rate * sin_bank * cos_pitch,
      turn_rate * cos_bank * cos_pitch,
  }};
}

static void wing_calc_stabilized(wing_mode_t mode, bool launch_stabilized) {
  if (launch_stabilized) {
    // The launch angle is independent of the pilot's level-mode limit.
    state.angle_error = input_angle_vector(0.0f, wing_launch_target_pitch());
    state.setpoint = (vec3_t){{angle_pid(0), angle_pid(1), 0.0f}} + wing_turn_rates();
  } else if (mode == WING_MODE_LEVEL) {
    const float max_angle = profile.rate.level_max_angle * DEGTORAD;
    state.angle_error = input_angle_vector(state.rx_filtered.roll * max_angle, state.rx_filtered.pitch * max_angle);
    state.setpoint = (vec3_t){{angle_pid(0), angle_pid(1), input_rates_calc().yaw}};
    if (profile.wing.turn_coordination)
      state.setpoint += wing_turn_rates();
  } else if (mode == WING_MODE_NAV) {
    // Until cruise locks its course, the pilot banks and yaws as in Level.
    const bool steer = state.wing_nav_state == WING_NAV_CRUISE_STEER || state.wing_nav_state == WING_NAV_CRUISE_NO_GPS;
    const float roll = steer ? state.rx_filtered.roll * profile.rate.level_max_angle * DEGTORAD : wing_nav_command.roll;
    state.angle_error = input_angle_vector(roll, wing_nav_pitch());
    state.setpoint = (vec3_t){{angle_pid(0), angle_pid(1), steer ? input_rates_calc().yaw : 0.0f}} + wing_turn_rates();
  } else {
    state.setpoint = input_rates_calc();
  }

  state.error.roll = state.setpoint.roll - state.gyro.roll;
  state.error.pitch = state.setpoint.pitch - state.gyro.pitch;
  state.error.yaw = state.setpoint.yaw - state.gyro.yaw;
  pid_calc();
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = state.throttle;
  state.mixer_source[OUTPUT_SOURCE_ROLL] = constrain(state.pidoutput.roll, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_PITCH] = constrain(state.pidoutput.pitch, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_YAW] = constrain(state.pidoutput.yaw, -1.0f, 1.0f);
}

static void wing_update_throttle() {
  if (!flags.arm_state) {
    state.throttle = 0.0f;
    flags.in_air = 0;
    return;
  }

  if (state.rx_filtered.throttle < 0.05f) {
    state.throttle = 0.0f;
  } else {
    state.throttle = (state.rx_filtered.throttle - 0.05f) * 1.0526316f;
  }

  if (state.rx_filtered.throttle > THROTTLE_SAFETY) {
    flags.in_air = 1;
  }
}

bool control_failsafe_active() {
  return flags.failsafe_outputs_blocked;
}

HOT_CODE void control() {
  const bool armed_at_start = flags.arm_state;
  const float previous_throttle = state.throttle;
  bool motortest_usb = false;
  if (flags.usb_active && motor_test.active) {
    flags.arm_state = 1;
    flags.on_ground = 0;
    flags.motortest_override = 1;
    flags.controls_override = 0;
    motortest_usb = true;
  } else {
    flags.motortest_override = 0;
  }

  control_failsafe_update();
  if (flags.controls_override) {
    state.rx_filtered = state.rx_override;
  }

  control_update_arming();
  wing_update_throttle();
  state.throttle = wing_autolaunch_throttle();
  // Stage 1 centers the sticks before navigation's next 10 ms update. Keep
  // the applied throttle for that handoff, including navigation's slew seed.
  if (flags.arm_state && flags.in_air && flags.failsafe && profile.navigation.rth_on_failsafe)
    state.throttle = previous_throttle;
  wing_launch_reset_pids_if_needed();
  const wing_mode_t wing_mode = wing_active_mode();
  if (wing_mode == WING_MODE_NAV)
    state.throttle = wing_nav_command.throttle;
  wing_airspeed_update();
  const bool launch_stabilized = wing_launch_in_progress();
  if (wing_mode == WING_MODE_MANUAL && !launch_stabilized) {
    pid_reset_i();
    state.mixer_source[OUTPUT_SOURCE_THROTTLE] = state.throttle;
    state.mixer_source[OUTPUT_SOURCE_ROLL] = constrain(state.rx_filtered.roll, -1.0f, 1.0f);
    state.mixer_source[OUTPUT_SOURCE_PITCH] = constrain(state.rx_filtered.pitch, -1.0f, 1.0f);
    state.mixer_source[OUTPUT_SOURCE_YAW] = constrain(state.rx_filtered.yaw, -1.0f, 1.0f);
  } else {
    wing_calc_stabilized(wing_mode, launch_stabilized);
  }

  if (flags.motortest_override) {
    if (motortest_usb) {
      wing_apply_test_outputs();
    } else {
      wing_apply_outputs(state.throttle, state.rx_filtered.roll, state.rx_filtered.pitch, state.rx_filtered.yaw);
    }
  } else if (!flags.arm_state || flags.failsafe_outputs_blocked) {
    flags.on_ground = 1;
    state.throttle = 0.0f;
    if (osd_menu_active()) {
      // The sticks drive the menu, not the preflight surface check.
      wing_apply_outputs(MOTOR_OFF, 0.0f, 0.0f, 0.0f);
    } else {
      wing_apply_outputs(
          MOTOR_OFF,
          state.mixer_source[OUTPUT_SOURCE_ROLL],
          state.mixer_source[OUTPUT_SOURCE_PITCH],
          state.mixer_source[OUTPUT_SOURCE_YAW]);
    }
  } else {
    // Once airborne, retain flight IMU filtering through unpowered glides.
    flags.on_ground = !flags.in_air;
    wing_apply_outputs(
        state.mixer_source[OUTPUT_SOURCE_THROTTLE],
        state.mixer_source[OUTPUT_SOURCE_ROLL],
        state.mixer_source[OUTPUT_SOURCE_PITCH],
        state.mixer_source[OUTPUT_SOURCE_YAW]);
  }
  // Update centers after writing this loop's outputs, as in INAV's switched trim.
  wing_update_autotrim(armed_at_start, wing_mode);
  wing_airspeed_save(armed_at_start);

  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_MODE, wing_mode);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_LAUNCH_STATE, state.wing_launch_state);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_AUTOTRIM_STATE, state.wing_autotrim_state);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_FAILSAFE_PHASE, state.failsafe_phase);
}
