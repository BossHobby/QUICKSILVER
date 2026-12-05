#include "control/wing/autolaunch.h"

#include <math.h>
#include <stdint.h>

#include "control/control.h"
#include "control/imu.h"
#include "control/mission.h"
#include "control/navigation.h"
#include "control/pid.h"
#include "control/wing/navigation.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/time.h"
#include "util/util.h"

static constexpr uint32_t WING_LAUNCH_IDLE_SPINUP_MS = 1500;
static constexpr float WING_LAUNCH_GPS_MAX_PITCH = 45.0f * DEGTORAD;
static constexpr uint32_t WING_LAUNCH_MAX_THROW_MS = 500;
static constexpr float WING_FLYING_ACCEL_THRESHOLD = 0.3f;
static constexpr uint32_t WING_FLYING_ACCEL_TIME_MS = 250;

static struct {
  uint32_t state_start_ms;
  uint32_t detect_start_ms;
  uint32_t detected_ms;
  uint32_t release_ms; // 0 while the throw is still accelerating.
  float throttle_start;
  float takeoff_altitude;
  bool takeoff_altitude_valid;
  bool flying_detected;
  uint32_t flying_detect_start_ms;
} launch;

// The autolaunch switch requests a launch, as does the mission switch for a
// route starting with TAKEOFF; either keeps it running.
static bool wing_launch_switch_on() {
  return rx_aux_on(AUX_AUTOLAUNCH) ||
         (rx_aux_on(AUX_MISSION) && mission.count > 0 && mission.waypoints[0].type == MISSION_WAYPOINT_TAKEOFF);
}

static bool wing_launch_sticks_moved() {
  const float deadband = profile.wing.autolaunch.stick_deadband;
  return fabsf(state.rx_filtered.roll) >= deadband ||
         fabsf(state.rx_filtered.pitch) >= deadband;
}

static void wing_launch_set_state(wing_launch_state_t next_state) {
  state.wing_launch_state = next_state;
  launch.state_start_ms = time_millis();
  if (next_state != WING_LAUNCH_WAIT) {
    launch.detect_start_ms = 0;
  }
  if (next_state == WING_LAUNCH_IDLE) {
    launch.flying_detected = false;
    launch.flying_detect_start_ms = 0;
  }
  if (next_state == WING_LAUNCH_DETECTED) {
    launch.detected_ms = launch.state_start_ms;
    launch.release_ms = 0;
  }
  if (next_state == WING_LAUNCH_MOTOR_DELAY || next_state == WING_LAUNCH_ACTIVE) {
    launch.takeoff_altitude = state.gps_altitude;
    launch.takeoff_altitude_valid = state.gps_health.lock;
  }
}

static bool wing_launch_abort_allowed(uint32_t now_ms) {
  return now_ms - launch.detected_ms >= profile.wing.autolaunch.min_time_ms && wing_launch_sticks_moved();
}

// Before the throw, roll or pitch with the throttle below launch idle drops
// the launch for a manual takeoff; a held throttle keeps the plane in hand
// from bumping the sticks.
static bool wing_launch_ground_abort() {
  const bool throttle_low = state.rx_filtered.throttle < THROTTLE_SAFETY ||
                            state.throttle < profile.wing.autolaunch.idle_throttle;
  return throttle_low && wing_launch_sticks_moved();
}

static bool wing_launch_is_flying() {
  if (launch.flying_detected || state.wing_launch_state == WING_LAUNCH_DONE) {
    return true;
  }

  // GPS speed is ground speed and wind shifts it either way, so climb at
  // launch throttle is the GPS evidence of flight.
  const bool throttle_condition = state.throttle >= profile.wing.autolaunch.throttle;
  const bool altitude_condition = launch.takeoff_altitude_valid && fabsf(state.gps_altitude - launch.takeoff_altitude) > WING_FLYING_MIN_ALTITUDE;

  return state.gps_health.lock && throttle_condition && altitude_condition;
}

static void wing_launch_update_flying_detected(uint32_t now_ms) {
  if (state.wing_launch_state < WING_LAUNCH_SPINUP || state.wing_launch_state >= WING_LAUNCH_DONE || launch.flying_detected) {
    return;
  }

  if (wing_launch_is_flying()) {
    launch.flying_detected = true;
    return;
  }

  // accel_raw.pitch reads positive nose-down at rest, so forward acceleration is negative.
  const bool accel_condition = -state.accel_raw.pitch > (WING_FLYING_ACCEL_THRESHOLD * ACC_1G);
  if (!accel_condition) {
    launch.flying_detect_start_ms = 0;
    return;
  }
  if (launch.flying_detect_start_ms == 0) {
    launch.flying_detect_start_ms = now_ms;
  }
  if (now_ms - launch.flying_detect_start_ms >= WING_FLYING_ACCEL_TIME_MS) {
    launch.flying_detected = true;
  }
}

static bool wing_launch_probably_not_flying() {
  return !wing_launch_is_flying();
}

static float wing_launch_ramp(float start, float end, uint32_t elapsed_ms, uint16_t duration_ms) {
  const float t = constrain((float)elapsed_ms / (float)MAX(duration_ms, 1), 0.0f, 1.0f);
  return start + (end - start) * t;
}

static bool wing_launch_throw_accelerating() {
  // A forward throw reads negative on accel_raw.pitch (positive nose-down at rest).
  return -state.accel_raw.pitch > profile.wing.autolaunch.accel_threshold * ACC_1G;
}

static bool wing_launch_detected() {
  // Attitude is positive nose-down: accept level to 45 degrees nose-up.
  const bool launch_attitude = state.attitude.pitch <= 0.0f && state.attitude.pitch >= -WING_LAUNCH_GPS_MAX_PITCH;
  // A held airframe has no ground speed regardless of wind.
  const bool gps_launched = state.gps_health.lock && state.gps_speed > profile.wing.autolaunch.velocity_threshold && launch_attitude;

  return wing_launch_throw_accelerating() || gps_launched;
}

static bool wing_launch_max_altitude_reached() {
  return profile.wing.autolaunch.max_altitude > 0.0f &&
         launch.takeoff_altitude_valid &&
         state.gps_health.lock &&
          state.gps_altitude - launch.takeoff_altitude >= profile.wing.autolaunch.max_altitude;
}

// Disarmed, launch only tracks the switches and stays idle. A TAKEOFF
// launches held in hand at its waypoint, with GPS to show it.
COLD_CODE static void wing_launch_disarmed() {
  flags.wing_launch_available = rx_aux_on(AUX_AUTOLAUNCH) ||
                                (wing_launch_switch_on() && flags.gps_valid &&
                                 nav_within(mission.waypoints[0].coord, MISSION_TAKEOFF_MAX_DISTANCE));
  wing_launch_set_state(WING_LAUNCH_IDLE);
}

// Launch takes over from arming, so an always-on switch leaves the disarmed
// surfaces on the sticks for preflight checks and OSD menus.
bool wing_launch_in_progress() {
  return flags.arm_state && wing_launch_switch_on() && flags.wing_launch_available &&
         !flags.failsafe && state.wing_launch_state < WING_LAUNCH_DONE;
}

// Pitch attitude target during autolaunch, positive nose-down.
float wing_launch_target_pitch() {
  // pitch_angle is a climb angle; attitude targets are positive nose-down.
  const float target_pitch = -profile.wing.autolaunch.pitch_angle * DEGTORAD;
  if (state.wing_launch_state != WING_LAUNCH_FINISH)
    return target_pitch;
  const uint32_t elapsed_ms = time_millis() - launch.state_start_ms;
  const float t = constrain((float)elapsed_ms / (float)MAX(profile.wing.autolaunch.finish_ms, 1), 0.0f, 1.0f);
  return target_pitch * (1.0f - t) + state.rx_filtered.pitch * profile.rate.level_max_angle * DEGTORAD * t;
}

void wing_launch_reset_pids_if_needed() {
  if (!wing_launch_switch_on() || !flags.wing_launch_available || state.wing_launch_state >= WING_LAUNCH_DONE) {
    return;
  }
  if (state.wing_launch_state < WING_LAUNCH_SPINUP || wing_launch_probably_not_flying()) {
    pid_reset_i();
  }
}

float wing_autolaunch_throttle() {
  if (!flags.arm_state) {
    wing_launch_disarmed();
    return state.throttle;
  }
  // Launch runs at most once per arm: DONE or ABORTED holds until disarm, so
  // neither a recovered link nor a re-enabled switch may restart it in flight.
  if (state.wing_launch_state >= WING_LAUNCH_DONE) {
    flags.wing_launch_available = false;
    return state.throttle;
  }
  if (flags.failsafe || !wing_launch_switch_on()) {
    if (flags.wing_launch_available) {
      // Throttle already latched in_air before release. A link loss must not
      // let navigation bypass the throw detection or hand-clear delay.
      if (flags.failsafe && state.wing_launch_state < WING_LAUNCH_SPINUP)
        control_failsafe_disarm();
      wing_launch_set_state(WING_LAUNCH_ABORTED);
    }
    flags.wing_launch_available = false;
    return state.throttle;
  }
  if (!flags.wing_launch_available) {
    return state.throttle;
  }

  const uint32_t now_ms = time_millis();
  const uint32_t elapsed_ms = now_ms - launch.state_start_ms;
  wing_launch_update_flying_detected(now_ms);
  if (state.wing_launch_state < WING_LAUNCH_DETECTED && wing_launch_ground_abort()) {
    wing_launch_set_state(WING_LAUNCH_ABORTED);
    return state.throttle;
  }
  switch (state.wing_launch_state) {
  case WING_LAUNCH_IDLE:
    if (state.rx_filtered.throttle < THROTTLE_SAFETY) {
      return 0.0f;
    }
    if (profile.wing.autolaunch.idle_delay_ms > 0 || profile.wing.autolaunch.idle_throttle > 0.0f) {
      wing_launch_set_state(WING_LAUNCH_IDLE_DELAY);
    } else {
      wing_launch_set_state(WING_LAUNCH_WAIT);
    }
    return 0.0f;

  case WING_LAUNCH_IDLE_DELAY: {
    if (state.rx_filtered.throttle < THROTTLE_SAFETY) {
      wing_launch_set_state(WING_LAUNCH_IDLE);
      return 0.0f;
    }
    const uint32_t idle_wait_ms = profile.wing.autolaunch.idle_delay_ms + (profile.wing.autolaunch.idle_throttle > 0.0f ? WING_LAUNCH_IDLE_SPINUP_MS : 0);
    if (elapsed_ms >= idle_wait_ms) {
      wing_launch_set_state(WING_LAUNCH_WAIT);
    }
    if (profile.wing.autolaunch.idle_throttle <= 0.0f) {
      return 0.0f;
    }
    if (elapsed_ms <= profile.wing.autolaunch.idle_delay_ms) {
      return 0.0f;
    }
    return wing_launch_ramp(0.0f, profile.wing.autolaunch.idle_throttle, elapsed_ms - profile.wing.autolaunch.idle_delay_ms, WING_LAUNCH_IDLE_SPINUP_MS);

  }
  case WING_LAUNCH_WAIT: {
    if (state.rx_filtered.throttle < THROTTLE_SAFETY) {
      wing_launch_set_state(WING_LAUNCH_IDLE);
      return 0.0f;
    }
    const bool detected = wing_launch_detected();
    if (detected) {
      if (launch.detect_start_ms == 0) {
        launch.detect_start_ms = now_ms;
      }
      if (now_ms - launch.detect_start_ms >= profile.wing.autolaunch.detect_time_ms) {
        wing_launch_set_state(WING_LAUNCH_DETECTED);
      }
    } else {
      launch.detect_start_ms = 0;
    }
    return profile.wing.autolaunch.idle_throttle;

  }
  case WING_LAUNCH_DETECTED:
    wing_launch_set_state(WING_LAUNCH_MOTOR_DELAY);
    return profile.wing.autolaunch.idle_throttle;

  case WING_LAUNCH_MOTOR_DELAY:
    if (wing_launch_abort_allowed(now_ms)) {
      wing_launch_set_state(WING_LAUNCH_ABORTED);
      return 0.0f;
    }
    // The delay clears the throwing hand, so it starts at release: when the
    // throw stops accelerating, or after a capped throw duration.
    if (launch.release_ms == 0 &&
        (!wing_launch_throw_accelerating() || now_ms - launch.detected_ms >= WING_LAUNCH_MAX_THROW_MS)) {
      launch.release_ms = now_ms;
    }
    if (launch.release_ms != 0 && now_ms - launch.release_ms >= profile.wing.autolaunch.motor_delay_ms) {
      launch.throttle_start = profile.wing.autolaunch.idle_throttle;
      wing_launch_set_state(WING_LAUNCH_SPINUP);
    }
    return profile.wing.autolaunch.idle_throttle;

  case WING_LAUNCH_SPINUP:
    if (wing_launch_abort_allowed(now_ms)) {
      wing_launch_set_state(WING_LAUNCH_ABORTED);
      return 0.0f;
    }
    if (elapsed_ms >= profile.wing.autolaunch.spinup_ms) {
      wing_launch_set_state(WING_LAUNCH_ACTIVE);
      return profile.wing.autolaunch.throttle;
    }
    return wing_launch_ramp(launch.throttle_start, profile.wing.autolaunch.throttle, elapsed_ms, profile.wing.autolaunch.spinup_ms);

  case WING_LAUNCH_ACTIVE:
    if (wing_launch_abort_allowed(now_ms)) {
      wing_launch_set_state(WING_LAUNCH_ABORTED);
      return state.throttle;
    }
    if (elapsed_ms >= profile.wing.autolaunch.timeout_ms || wing_launch_max_altitude_reached()) {
      launch.throttle_start = profile.wing.autolaunch.throttle;
      wing_launch_set_state(WING_LAUNCH_FINISH);
      return launch.throttle_start;
    }
    return profile.wing.autolaunch.throttle;

  case WING_LAUNCH_FINISH:
    // Navigation takes over from the launch's attitude and throttle itself;
    // otherwise they blend to the sticks.
    if (state.wing_nav_state != WING_NAV_INACTIVE || elapsed_ms >= profile.wing.autolaunch.finish_ms || wing_launch_sticks_moved()) {
      wing_launch_set_state(WING_LAUNCH_DONE);
      return state.throttle;
    }
    return wing_launch_ramp(launch.throttle_start, state.throttle, elapsed_ms, profile.wing.autolaunch.finish_ms);

  case WING_LAUNCH_DONE:
  case WING_LAUNCH_ABORTED:
    return state.throttle;
  }
  return state.throttle;
}
