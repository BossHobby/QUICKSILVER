#include "control/wing/control.h"

#include <atomic>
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
#include "core/flash.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/motor.h"
#include "driver/servo.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "osd/render.h"
#include "util/mutex.h"
#include "util/util.h"

// Turn coordination stops growing at this bank and fades out between the
// fade angles; it also stops beyond WING_TURN_PITCH_LIMIT, where bank is undefined.
static constexpr float TURN_BANK_LIMIT = 60.0f * DEGTORAD;
static constexpr float TURN_FADE_START = 70.0f * DEGTORAD;
static constexpr float TURN_FADE_END = 80.0f * DEGTORAD;
// A slower airspeed estimate does not turn the wing any faster.
static constexpr float TURN_MIN_SPEED = 5.0f; // m/s

// Blend from automatic to pilot throttle when leaving powered navigation so a
// lowered stick does not cut the motor abruptly on handback.
static constexpr uint32_t THROTTLE_HANDBACK_TIME_US = 500000U;
static constexpr uint32_t GLIDER_IN_AIR_TIME_MS = 250;

typedef enum : uint8_t {
  HANDBACK_IDLE,
  HANDBACK_ARMED,
  HANDBACK_BLENDING,
} handback_state_t;

static struct {
  handback_state_t state;
  float from;
  uint32_t start_us;
} handback;

static uint32_t gps_in_air_start_ms;

// Pending profile-save reasons (WING_SAVE_*), set by Flight and consumed by
// wing_save_update() on the USB ground-maintenance thread.
static std::atomic<uint8_t> save_pending{0};
static_assert(std::atomic<uint8_t>::is_always_lock_free);

motor_test_t motor_test = {
    .active = 0,
    .value = {0.0f},
};

void wing_save_request(uint8_t reason) {
  save_pending.fetch_or(reason, std::memory_order_relaxed);
}

void wing_save_cancel(uint8_t reason) {
  save_pending.fetch_and((uint8_t)~reason, std::memory_order_relaxed);
}

COLD_CODE void wing_save_update() {
  if (save_pending.load(std::memory_order_relaxed) == 0)
    return;
  // A disarmed wing may still be gliding, and the save masks interrupts.
  if (state.gps_health.lock && state.gps_speed >= WING_FLYING_MIN_SPEED)
    return;
  mutex_guard_t configuration(profile_mutex);
  // Flight may have armed or cancelled autotrim while this thread waited for the lock.
  if (flags.arm_state || (state.gps_health.lock && state.gps_speed >= WING_FLYING_MIN_SPEED))
    return;
  const uint8_t pending = save_pending.load(std::memory_order_relaxed);
  if (pending == 0)
    return;
  flight_reset_runtime();
  flash_save();
  if (state.wing_autotrim_state == WING_AUTOTRIM_SAVE_PENDING)
    state.wing_autotrim_state = WING_AUTOTRIM_SAVED;
  // The profile write includes any learned cruise speed.
  wing_airspeed_mark_saved();
  save_pending.store(0, std::memory_order_relaxed);
}

static void wing_write_outputs() {
#ifdef MOTOR_BEEPS
  if (flags.on_ground && !flags.motortest_override &&
      ((flags.usb_active == 0 && flags.rx_ready && flags.failsafe &&
        (time_millis() - state.failsafe_time_ms) > MOTOR_BEEPS_TIMEOUT) ||
       rx_aux_on(AUX_BUZZER_ENABLE))) {
    motor_beep();
    servo_update();
    return;
  }
#endif
#ifdef NOMOTORS
  motor_set_all(MOTOR_OFF);
#endif
  output_write_all();
}

static void wing_apply_outputs(float throttle, float aileron, float elevator, float rudder) {
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = throttle;
  state.mixer_source[OUTPUT_SOURCE_ROLL] = constrain(aileron, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_PITCH] = constrain(elevator, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_YAW] = constrain(rudder, -1.0f, 1.0f);
  output_apply_mixer_rules();
  output_finalize_motor_values();
  output_write_values();
  wing_write_outputs();
}

COLD_CODE static void wing_apply_test_outputs() {
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    state.output[i] = motor_test.value[i];
    state.output_active[i] = profile.outputs[i].protocol != OUTPUT_PROTOCOL_NONE;
  }
  output_finalize_motor_values();
  output_write_values();
  wing_write_outputs();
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
  if (rx_aux_on(AUX_SPORTMODE)) {
    return WING_MODE_SPORT;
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
  const bool sport = mode == WING_MODE_SPORT && !launch_stabilized;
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
    state.angle_error = input_angle_vector(roll, wing_nav_command.pitch);
    state.setpoint = (vec3_t){{angle_pid(0), angle_pid(1), steer ? input_rates_calc().yaw : 0.0f}} + wing_turn_rates();
  } else if (sport) {
    // Sport damps measured rotation; pilot deflection goes straight to surfaces.
    angle_pid_reset();
    state.setpoint = {};
  } else {
    angle_pid_reset();
    state.setpoint = input_rates_calc();
  }

  state.error.roll = state.setpoint.roll - state.gyro.roll;
  state.error.pitch = state.setpoint.pitch - state.gyro.pitch;
  state.error.yaw = state.setpoint.yaw - state.gyro.yaw;
  pid_calc(sport);
  vec3_t surfaces = state.pidoutput;
  if (sport) {
    surfaces.roll += state.rx_filtered.roll;
    surfaces.pitch += state.rx_filtered.pitch;
    surfaces.yaw += state.rx_filtered.yaw;
  }
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = state.throttle;
  state.mixer_source[OUTPUT_SOURCE_ROLL] = constrain(surfaces.roll, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_PITCH] = constrain(surfaces.pitch, -1.0f, 1.0f);
  state.mixer_source[OUTPUT_SOURCE_YAW] = constrain(surfaces.yaw, -1.0f, 1.0f);
}

static void wing_update_throttle() {
  if (!flags.arm_state) {
    state.throttle = 0.0f;
    flags.in_air = 0;
    gps_in_air_start_ms = 0;
    return;
  }

  if (state.rx_filtered.throttle < 0.05f) {
    state.throttle = 0.0f;
  } else {
    const float linear = (state.rx_filtered.throttle - 0.05f) * 1.0526316f;
    state.throttle = input_throttle_calc(constrain(linear, 0.0f, 1.0f));
  }

  if (state.rx_filtered.throttle > THROTTLE_SAFETY) {
    flags.in_air = 1;
    return;
  }
  // Unpowered gliders never raise throttle: latch in_air after sustained GPS
  // flight speed away from launch height while armed. Speed alone is also a
  // plane carried at a run, which must not let navigation start the motor.
  const bool gps_flying = flags.gps_valid && state.gps_speed >= WING_FLYING_MIN_SPEED &&
                          flags.altitude_valid && fabsf(state.altitude) > WING_FLYING_MIN_ALTITUDE;
  if (!flags.in_air && !wing_launch_in_progress() && gps_flying) {
    const uint32_t now_ms = time_millis();
    if (gps_in_air_start_ms == 0)
      gps_in_air_start_ms = now_ms;
    else if (now_ms - gps_in_air_start_ms >= GLIDER_IN_AIR_TIME_MS)
      flags.in_air = 1;
  } else {
    gps_in_air_start_ms = 0;
  }
}

static float wing_throttle_handback(wing_mode_t wing_mode, float throttle) {
  if (!flags.arm_state || wing_launch_in_progress()) {
    handback = {};
    return throttle;
  }
  if (wing_mode == WING_MODE_NAV) {
    if (state.wing_nav_state == WING_NAV_DESCEND) {
      handback = {};
    } else {
      handback.state = HANDBACK_ARMED;
      handback.from = wing_nav_command.throttle;
    }
    return wing_nav_command.throttle;
  }
  // Failsafe without navigation cut the throttle; a recovered link must not
  // blend back from the navigation throttle.
  if (flags.failsafe) {
    handback = {};
    return throttle;
  }
  if (handback.state == HANDBACK_ARMED) {
    handback.state = HANDBACK_BLENDING;
    handback.start_us = time_micros();
  }
  if (handback.state != HANDBACK_BLENDING)
    return throttle;
  const uint32_t elapsed_us = time_micros() - handback.start_us;
  if (elapsed_us >= THROTTLE_HANDBACK_TIME_US) {
    handback.state = HANDBACK_IDLE;
    return throttle;
  }
  const float remaining = 1.0f - (float)elapsed_us / (float)THROTTLE_HANDBACK_TIME_US;
  return throttle + (handback.from - throttle) * remaining;
}

bool control_failsafe_active() {
  return flags.failsafe_outputs_blocked;
}

HOT_CODE void control() {
  const float previous_throttle = state.throttle;

  control_failsafe_update();
  control_update_arming();

  if (flags.usb_active && motor_test.active) {
    flags.motortest_override = 1;
    flags.controls_override = 0;
  } else {
    flags.motortest_override = 0;
  }

  if (flags.controls_override) {
    state.rx_filtered = state.rx_override;
  }

  wing_update_throttle();
  state.throttle = wing_autolaunch_throttle();
  // Stage 1 centers the sticks before navigation's next 10 ms update. Keep
  // the applied throttle for that handoff, including navigation's slew seed.
  if (flags.arm_state && flags.in_air && flags.failsafe && profile.navigation.rth_on_failsafe)
    state.throttle = previous_throttle;
  wing_launch_reset_pids_if_needed();
  const wing_mode_t wing_mode = wing_active_mode();
  state.throttle = wing_throttle_handback(wing_mode, state.throttle);
  wing_airspeed_update();
  const bool launch_stabilized = wing_launch_in_progress();
  if (wing_mode == WING_MODE_MANUAL && !launch_stabilized) {
    // Manual requests no body rate and skips pid_calc(); seed its history
    // so re-entering a stabilized mode sees no stale setpoint or gyro step.
    angle_pid_reset();
    state.setpoint = {};
    state.error = state.gyro * -1.0f;
    pid_reset();
    state.pid_p_term = {};
    state.pid_d_term = {};
    state.pidoutput = {};
    state.mixer_source[OUTPUT_SOURCE_THROTTLE] = state.throttle;
    state.mixer_source[OUTPUT_SOURCE_ROLL] = constrain(state.rx_filtered.roll, -1.0f, 1.0f);
    state.mixer_source[OUTPUT_SOURCE_PITCH] = constrain(state.rx_filtered.pitch, -1.0f, 1.0f);
    state.mixer_source[OUTPUT_SOURCE_YAW] = constrain(state.rx_filtered.yaw, -1.0f, 1.0f);
  } else {
    wing_calc_stabilized(wing_mode, launch_stabilized);
  }

  if (flags.motortest_override) {
    flags.on_ground = 1;
    wing_apply_test_outputs();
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
  wing_update_autotrim(wing_mode);

  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_MODE, wing_mode);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_LAUNCH_STATE, state.wing_launch_state);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_AUTOTRIM_STATE, state.wing_autotrim_state);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_FAILSAFE_PHASE, state.failsafe_phase);
}
