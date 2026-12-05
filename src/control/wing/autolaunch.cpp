#include "control/wing/autolaunch.h"

#include <math.h>
#include <stdint.h>

#include "control/control.h"
#include "control/imu.h"
#include "control/mission.h"
#include "control/navigation.h"
#include "control/pid.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/time.h"
#include "util/util.h"

static constexpr uint32_t WING_LAUNCH_IDLE_SPINUP_MS = 1500;
static constexpr float WING_LAUNCH_GPS_MAX_PITCH = 45.0f * DEGTORAD;
static constexpr uint32_t WING_LAUNCH_MAX_THROW_MS = 500;
static constexpr float WING_LAUNCH_RELEASE_ACCEL = 0.3f; // g along the nose

typedef enum : uint8_t {
  LAUNCH_ALT_NONE,
  LAUNCH_ALT_BARO,
  LAUNCH_ALT_GPS,
} launch_alt_source_t;

static struct {
  uint32_t state_start_ms;
  uint32_t detect_start_ms;
  uint32_t detected_ms;
  uint32_t release_ms; // 0 while the throw is still accelerating.
  float throttle_start;
  float takeoff_altitude;
  launch_alt_source_t takeoff_altitude_source;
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
    launch.takeoff_altitude_source = LAUNCH_ALT_NONE;
  }
  if (next_state == WING_LAUNCH_DETECTED) {
    launch.detected_ms = launch.state_start_ms;
    launch.release_ms = 0;
  }
  if (next_state == WING_LAUNCH_MOTOR_DELAY || next_state == WING_LAUNCH_ACTIVE) {
    if (flags.altitude_valid) {
      launch.takeoff_altitude = state.altitude;
      launch.takeoff_altitude_source = LAUNCH_ALT_BARO;
    } else if (state.gps_health.lock) {
      launch.takeoff_altitude = state.gps_altitude;
      launch.takeoff_altitude_source = LAUNCH_ALT_GPS;
    } else {
      launch.takeoff_altitude = 0.0f;
      launch.takeoff_altitude_source = LAUNCH_ALT_NONE;
    }
  }
}

static bool wing_launch_altitude_gain(float *gain) {
  switch (launch.takeoff_altitude_source) {
  case LAUNCH_ALT_BARO:
    if (!flags.altitude_valid)
      return false;
    *gain = state.altitude - launch.takeoff_altitude;
    return true;
  case LAUNCH_ALT_GPS:
    if (!state.gps_health.lock)
      return false;
    *gain = state.gps_altitude - launch.takeoff_altitude;
    return true;
  case LAUNCH_ALT_NONE:
  default:
    return false;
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

static float wing_launch_forward_accel() {
  // accel_raw.pitch reads positive nose-down at rest; subtracting GEstG.pitch
  // removes gravity so nose-up pitch alone does not mimic forward acceleration.
  return -(state.accel_raw.pitch - state.GEstG.pitch);
}

static float wing_launch_ramp(float start, float end, uint32_t elapsed_ms, uint16_t duration_ms) {
  const float t = constrain((float)elapsed_ms / (float)MAX(duration_ms, 1), 0.0f, 1.0f);
  return start + (end - start) * t;
}

static bool wing_launch_throw_accelerating() {
  return wing_launch_forward_accel() > profile.wing.autolaunch.accel_threshold * ACC_1G;
}

// The accelerometer reads every force but gravity. In the hand that is the
// grip carrying the weight and pushing; free, only drag and the idle
// propeller remain, so the raw reading along the nose falls near zero at any
// attitude. Gravity stays in on purpose: a wing held nose-up still reads it.
static bool wing_launch_released() {
  return -state.accel_raw.pitch < WING_LAUNCH_RELEASE_ACCEL * ACC_1G;
}

static bool wing_launch_detected() {
  // Attitude is positive nose-down: accept level to 45 degrees nose-up.
  const bool launch_attitude = state.attitude.pitch <= 0.0f && state.attitude.pitch >= -WING_LAUNCH_GPS_MAX_PITCH;
  // A held airframe has no ground speed regardless of wind.
  const bool gps_launched = state.gps_health.lock && state.gps_speed > profile.wing.autolaunch.velocity_threshold && launch_attitude;

  return wing_launch_throw_accelerating() || gps_launched;
}

static bool wing_launch_max_altitude_reached() {
  float gain = 0.0f;
  return profile.wing.autolaunch.max_altitude > 0.0f &&
         wing_launch_altitude_gain(&gain) &&
         gain >= profile.wing.autolaunch.max_altitude;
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
  if (wing_launch_in_progress() && state.wing_launch_state < WING_LAUNCH_SPINUP) {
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
    // hand's force leaves the airframe, or after a capped throw duration.
    if (launch.release_ms == 0 &&
        (wing_launch_released() || now_ms - launch.detected_ms >= WING_LAUNCH_MAX_THROW_MS)) {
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
