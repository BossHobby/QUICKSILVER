#include "control/wing/airspeed.h"

#include <math.h>
#include <stdint.h>

#include "control/control.h"
#include "control/navigation.h"
#include "control/wing/autolaunch.h"
#include "control/wing/control.h"
#include "control/wing/navigation.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "util/util.h"

// The throttle model is coarse and stays within the WING_SPEED_SCALE limits.
// Idle glides read slow although they keep near cruise airspeed, so the slow
// limit stays close.
// Airspeed lags throttle and attitude changes by about this time constant.
static constexpr float SPEED_THROTTLE_FILTER_TIME = 2.0f; // seconds
// A climb the airframe cannot power trades airspeed for height. With a
// measured airspeed, navigation's nose-up limit falls from the whole climb
// angle at CLIMB_FULL_SPEED of the cruise speed to level at CLIMB_LEVEL_SPEED,
// and pitches gently nose-down below it to recover airspeed rather than stall.
static constexpr float CLIMB_FULL_SPEED = 0.8f;
static constexpr float CLIMB_LEVEL_SPEED = 0.6f;
static constexpr float STALL_GLIDE_SPEED = 0.45f;
static constexpr float STALL_GLIDE_ANGLE = 5.0f * DEGTORAD;
// Wind without an airspeed sensor: a coordinated wing flies along its nose, so
// GPS velocity less the wind has no component across it, as ArduPilot's
// synthetic sideslip. Turning shows the wind from every side; each GPS fix
// corrects the wind and the offset of the gyro heading from the nose.
static constexpr float WIND_WALK = 0.05f;                   // m/s per sqrt(s) the wind may change
static constexpr float WIND_HEADING_WALK = 0.5f * DEGTORAD; // rad per sqrt(s) the gyro heading may drift
static constexpr float WIND_VELOCITY_NOISE = 0.7f;          // m/s across the nose: GPS velocity and sideslip
static constexpr float WIND_MAX_SPEED_ACCURACY = 2.0f;      // m/s, reject noisier GPS velocity solutions
static constexpr float WIND_INITIAL_SIGMA = 5.0f;           // m/s per axis
static constexpr float WIND_INITIAL_HEADING_SIGMA = 0.7f;   // rad, of the ground track as the nose direction
static constexpr float WIND_START_MIN_SPEED = 3.0f;         // m/s ground speed that gives the first nose direction
static constexpr float WIND_GATE = 4.0f;                    // innovation limit in standard deviations
static constexpr uint8_t WIND_MAX_REJECTS = 30;             // consecutive fixes, 3 s at 10 Hz, before starting over
// A wing cannot change airspeed faster than this; a GPS velocity that says so
// along the nose is a glitch the gate across it cannot see.
static constexpr float WIND_MAX_ACCELERATION = 10.0f;       // m/s^2
// The wind gives the airspeed once turns have narrowed it to this, or this
// share of the airspeed on a fast wing, whose heading drift moves more wind;
// and the nose has swept this far since the estimate started: straight flight
// and a launch's wobble fit any wind along the track.
static constexpr float WIND_VALID_SIGMA = 1.5f;             // m/s, both axes together
static constexpr float WIND_VALID_SHARE = 0.1f;
static constexpr float WIND_VALID_TURN = 90.0f * DEGTORAD;
// Cruise speed learning converts a measured airspeed to cruise throttle with
// the throttle model, which only holds near cruise: idle glides pin it at its
// limit and would bias the result.
static constexpr float SPEED_LEARN_MAX_SCALE_OFFSET = 0.2f;
// Its throttle per degree of climb is a rough share too: flown, climbs at the
// throttle it calls cruise lost a quarter of the airspeed. Learn in level flight.
static constexpr float SPEED_LEARN_MAX_CLIMB_RATE = 1.0f;   // m/s
// The cruise speed stays put through a flight, so gains and the climb limit
// keep their reference; once landed it moves this share of the way to the
// flight's average, measured over at least this many GPS fixes.
static constexpr float SPEED_LEARN_SHARE = 0.5f;
static constexpr uint32_t SPEED_LEARN_MIN_SAMPLES = 100;    // 10 s at 10 Hz
// The learned value stays within the range a user can set.
static constexpr float SPEED_LEARN_MIN = 5.0f;              // m/s, 18 km/h
static constexpr float SPEED_LEARN_MAX = 50.0f;             // m/s, 180 km/h
static constexpr float SPEED_LEARN_SAVE_CHANGE = 0.5f;      // m/s since the last save

static float speed_throttle;              // filtered level-flight throttle equivalent
static float throttle_speed_scale = 1.0f; // cruise / airspeed by the throttle model
// state.airspeed is measured. The throttle model's cannot show a slow wing: it
// reads the airspeed from the throttle navigation commands.
static bool airspeed_measured;

typedef enum : uint8_t {
  WIND_STOPPED,
  WIND_RUNNING,
  WIND_PAUSED, // steep pitch paused heading integration; inflate heading variance on resume
} wind_state_t;

static struct {
  wind_state_t state;
  float heading;        // gyro-integrated earth heading, radians; its offset to the nose is estimated
  float x[3];           // wind north and east, m/s, and that offset, radians
  float p[3][3];        // their covariance
  float airspeed;       // GPS velocity less the wind along the nose at the latest fix, m/s
  float heading_change; // gyro heading change since that fix, kept apart so float resolution holds
  float turned;         // heading change since the estimate started, radians, and its range
  float turned_min;
  float turned_max;
  uint32_t gps_ms;      // latest GPS fix taken
  uint8_t rejects;      // consecutive fixes beyond the gate
} wind;

static struct {
  uint32_t gps_ms;      // latest GPS fix measured at
  uint32_t samples;     // measurements this flight
  float sum;            // of this flight's cruise speed measurements, m/s
  float saved_speed;    // profile.navigation.cruise_speed in flash
  float expected_speed; // latest cruise_speed left by learning, to spot ground edits
  bool initialized;
  bool save_pending;
} speed_learn;

// Earth-up turn rate from body rates, rad/s; pitch is positive nose-down.
// Meaningless beyond WING_TURN_PITCH_LIMIT, where its users stop.
static float wing_heading_rate() {
  const float roll = state.attitude.roll;
  return (fastcos(roll) * state.gyro.yaw - fastsin(roll) * state.gyro.pitch) / fastcos(state.attitude.pitch);
}

static bool wing_gps_velocity_fresh() {
  return state.gps_health.lock &&
         state.gps_health.spoofing < GPS_SPOOFING_INDICATED &&
         state.gps_health.jamming != GPS_JAMMING_CRITICAL &&
         !flags.gps_glitch &&
         state.gps_speed_accuracy <= WIND_MAX_SPEED_ACCURACY &&
         time_millis() - state.gps_last_update_ms <= NAV_GPS_STALE_MS;
}

// No wind, and the nose along the ground track, until turns tell them apart.
static void wing_wind_start() {
  const vec2_t velocity = vec3_horizontal(state.gps_velocity);
  wind.x[0] = wind.x[1] = 0.0f;
  wind.x[2] = wrap_rad(atan2approx_rad(velocity.east, velocity.north) - wind.heading);
  for (auto &row : wind.p)
    row[0] = row[1] = row[2] = 0.0f;
  wind.p[0][0] = wind.p[1][1] = WIND_INITIAL_SIGMA * WIND_INITIAL_SIGMA;
  wind.p[2][2] = WIND_INITIAL_HEADING_SIGMA * WIND_INITIAL_HEADING_SIGMA;
  wind.airspeed = vec2_magnitude(velocity);
  wind.turned = wind.turned_min = wind.turned_max = 0.0f;
  wind.rejects = 0;
  wind.state = WIND_RUNNING;
}

// Runs once per GPS fix, so it stays out of line from the per-pass gate.
__attribute__((noinline)) static void wing_correct_wind(uint32_t gps_ms) {
  const float dt = MIN((gps_ms - wind.gps_ms) * 0.001f, 1.0f);
  wind.gps_ms = gps_ms;
  wind.heading = wrap_rad(wind.heading + wind.heading_change);
  wind.turned += wind.heading_change;
  wind.turned_min = MIN(wind.turned_min, wind.turned);
  wind.turned_max = MAX(wind.turned_max, wind.turned);
  wind.heading_change = 0.0f;
  if (wind.state == WIND_STOPPED) {
    // A slower ground track has no direction to start the nose from.
    if (state.gps_speed >= WIND_START_MIN_SPEED)
      wing_wind_start();
    return;
  }

  wind.p[0][0] += WIND_WALK * WIND_WALK * dt;
  wind.p[1][1] += WIND_WALK * WIND_WALK * dt;
  wind.p[2][2] += WIND_HEADING_WALK * WIND_HEADING_WALK * dt;

  // Air velocity along and across the nose; across is the innovation.
  const float nose = wind.heading + wind.x[2];
  const float c = fastcos(nose), s = fastsin(nose);
  const float north = state.gps_velocity.north - wind.x[0];
  const float east = state.gps_velocity.east - wind.x[1];
  const float along = north * c + east * s;
  const float across = north * s - east * c;
  const float h[3] = {-s, c, along};
  float ph[3];
  for (uint32_t i = 0; i < 3; i++)
    ph[i] = wind.p[i][0] * h[0] + wind.p[i][1] * h[1] + wind.p[i][2] * h[2];
  const float vel_noise = MAX(WIND_VELOCITY_NOISE, state.gps_speed_accuracy);
  const float variance = h[0] * ph[0] + h[1] * ph[1] + h[2] * ph[2] + vel_noise * vel_noise;
  if (across * across > WIND_GATE * WIND_GATE * variance) {
    // Sustained disagreement means the estimate settled on a wrong nose direction.
    if (++wind.rejects > WIND_MAX_REJECTS) {
      wind.state = WIND_STOPPED;
      return;
    }
  } else {
    wind.rejects = 0;
    for (uint32_t i = 0; i < 3; i++) {
      const float gain = ph[i] / variance;
      wind.x[i] -= gain * across;
      for (uint32_t j = 0; j < 3; j++)
        wind.p[i][j] -= gain * ph[j];
    }
    // Keep the covariance symmetric and positive semi-definite in float32.
    for (uint32_t i = 0; i < 3; i++) {
      wind.p[i][i] = MAX(wind.p[i][i], 0.0f);
      for (uint32_t j = i + 1; j < 3; j++) {
        const float sym = 0.5f * (wind.p[i][j] + wind.p[j][i]);
        wind.p[i][j] = wind.p[j][i] = sym;
      }
    }
    wind.x[2] = wrap_rad(wind.x[2]);
  }

  // A fix beyond the gate leaves the wind as it was and still gives the
  // airspeed along the nose.
  const float corrected = wind.heading + wind.x[2];
  const float airspeed = (state.gps_velocity.north - wind.x[0]) * fastcos(corrected) + (state.gps_velocity.east - wind.x[1]) * fastsin(corrected);
  wind.airspeed = slew(wind.airspeed, airspeed, WIND_MAX_ACCELERATION * dt);
  // Flying backward through the air is the nose estimate turned around.
  if (wind.airspeed <= 0.0f)
    wind.state = WIND_STOPPED;
}

// Correct the wind with each GPS fix in flight. Without fixes it keeps its
// estimate; on the ground and through autolaunch it starts over. Beyond
// WING_TURN_PITCH_LIMIT earth heading rate is singular, so pause integration
// and keep the converged wind vector. The nose may have turned any amount
// meanwhile, a half loop reverses it: on recovery take it from the air
// velocity the kept wind leaves, as at the start.
static void wing_update_wind() {
  if (!flags.in_air || wing_launch_in_progress()) {
    wind.state = WIND_STOPPED;
    wind.heading_change = 0.0f;
    return;
  }
  if (fabsf(state.attitude.pitch) > WING_TURN_PITCH_LIMIT) {
    if (wind.state == WIND_RUNNING)
      wind.state = WIND_PAUSED;
    wind.heading_change = 0.0f;
    return;
  }
  if (wind.state == WIND_PAUSED) {
    if (!wing_gps_velocity_fresh())
      return;
    const float north = state.gps_velocity.north - wind.x[0];
    const float east = state.gps_velocity.east - wind.x[1];
    wind.x[2] = wrap_rad(atan2approx_rad(east, north) - wind.heading);
    wind.p[0][2] = wind.p[2][0] = wind.p[1][2] = wind.p[2][1] = 0.0f;
    wind.p[2][2] = WIND_INITIAL_HEADING_SIGMA * WIND_INITIAL_HEADING_SIGMA;
    wind.airspeed = sqrtf(north * north + east * east);
    wind.heading_change = 0.0f;
    wind.state = WIND_RUNNING;
  }
  wind.heading_change += wing_heading_rate() * state.looptime;

  const uint32_t gps_ms = state.gps_last_update_ms;
  if (wing_gps_velocity_fresh() && gps_ms != wind.gps_ms)
    wing_correct_wind(gps_ms);
}

// The wind is narrow enough to give the airspeed from GPS velocity.
static bool wing_wind_valid() {
  const float sigma = MAX(WIND_VALID_SIGMA, WIND_VALID_SHARE * wind.airspeed);
  return wind.state != WIND_STOPPED && wing_gps_velocity_fresh() && wind.turned_max - wind.turned_min >= WIND_VALID_TURN &&
         wind.p[0][0] + wind.p[1][1] <= sigma * sigma;
}

// Learn the airspeed at cruise throttle from a measured airspeed, converted
// with the throttle model's share of cruise speed. The throttle model's own
// airspeed is the cruise speed itself and teaches nothing. Each flight's
// average moves the cruise speed once the flight ends.
COLD_CODE static void wing_commit_cruise_speed() {
  float *cruise_speed = &profile.navigation.cruise_speed;
  // Respect an explicitly disabled cruise speed (0 disables speed scaling).
  if (*cruise_speed <= 0.0f)
    return;
  const float current = constrain(*cruise_speed, SPEED_LEARN_MIN, SPEED_LEARN_MAX);
  const float flown = speed_learn.sum / speed_learn.samples;
  *cruise_speed = constrain(current + SPEED_LEARN_SHARE * (flown - current), SPEED_LEARN_MIN, SPEED_LEARN_MAX);
  speed_learn.expected_speed = *cruise_speed;
  speed_learn.save_pending |= fabsf(*cruise_speed - speed_learn.saved_speed) >= SPEED_LEARN_SAVE_CHANGE;
  if (speed_learn.save_pending)
    wing_save_request(WING_SAVE_CRUISE_SPEED);
}

static void wing_learn_cruise_speed() {
  float *cruise_speed = &profile.navigation.cruise_speed;
  if (!flags.in_air) {
    if (!speed_learn.initialized || *cruise_speed != speed_learn.expected_speed) {
      speed_learn.saved_speed = speed_learn.expected_speed = *cruise_speed;
      speed_learn.initialized = true;
      speed_learn.save_pending = false;
      wing_save_cancel(WING_SAVE_CRUISE_SPEED);
    }
    if (speed_learn.samples >= SPEED_LEARN_MIN_SAMPLES)
      wing_commit_cruise_speed();
    speed_learn.samples = 0;
    speed_learn.sum = 0.0f;
    return;
  }
  // Once per GPS fix, the rate the wind airspeed changes at.
  const uint32_t gps_ms = state.gps_last_update_ms;
  if (!airspeed_measured || gps_ms == speed_learn.gps_ms ||
      fabsf(throttle_speed_scale - 1.0f) > SPEED_LEARN_MAX_SCALE_OFFSET || fabsf(state.velocity.up) > SPEED_LEARN_MAX_CLIMB_RATE)
    return;
  speed_learn.gps_ms = gps_ms;
  speed_learn.sum += state.airspeed * throttle_speed_scale;
  speed_learn.samples++;
}

// Airspeed from the best source: GPS velocity less the wind once turns have
// shown it, else a throttle model. Steady thrust balances drag (proportional
// to V^2) plus the climb component, so the model's V^2 follows throttle less
// the climb share navigation feeds forward.
void wing_airspeed_update() {
  wing_update_wind();

  const float cruise_throttle = profile.navigation.cruise_throttle;
  const float cruise_speed = profile.navigation.cruise_speed;
  airspeed_measured = false;
  flags.wind_valid = wing_wind_valid();
  if (!flags.arm_state || !flags.in_air || wing_launch_in_progress()) {
    speed_throttle = cruise_throttle;
    throttle_speed_scale = 1.0f;
    state.airspeed = flags.arm_state && flags.in_air ? cruise_speed : 0.0f;
  } else {
    throttle_speed_scale = 1.0f;
    if (cruise_throttle > 0.0f) {
      // Attitude pitch is positive nose-down.
      const float climb_deg = -state.attitude.pitch * RADTODEG;
      const float level_throttle = state.throttle - WING_THROTTLE_PER_CLIMB_DEG * climb_deg;
      speed_throttle += (level_throttle - speed_throttle) * constrain(state.looptime / SPEED_THROTTLE_FILTER_TIME, 0.0f, 1.0f);

      const float speed_sq_ratio = constrain(speed_throttle / cruise_throttle,
                                             1.0f / (WING_SPEED_SCALE_MAX * WING_SPEED_SCALE_MAX),
                                             1.0f / (WING_SPEED_SCALE_MIN * WING_SPEED_SCALE_MIN));
      throttle_speed_scale = 1.0f / sqrtf(speed_sq_ratio);
    } else {
      speed_throttle = cruise_throttle;
    }
    state.airspeed = cruise_speed / throttle_speed_scale;

    if (flags.wind_valid) {
      state.wind_speed = {{wind.x[0], wind.x[1]}};
      airspeed_measured = true;
      state.airspeed = wind.airspeed;
    }
  }

  wing_learn_cruise_speed();

  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_AIRSPEED, (int16_t)constrain(state.airspeed * 100.0f, 0.0f, 32767.0f));
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_AIRSPEED_MEASURED, airspeed_measured);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_WIND_NORTH, (int16_t)constrain(state.wind_speed.north * 100.0f, -32768.0f, 32767.0f));
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_WIND_EAST, (int16_t)constrain(state.wind_speed.east * 100.0f, -32768.0f, 32767.0f));
}

// Steepest climb navigation may command at the current measured airspeed,
// radians positive nose-up (negative below CLIMB_LEVEL_SPEED to pitch the
// nose down and recover airspeed rather than stall).
float wing_airspeed_max_climb() {
  const float cruise_speed = profile.navigation.cruise_speed;
  if (!airspeed_measured || cruise_speed <= 0.0f)
    return WING_MAX_CLIMB_ANGLE;
  const float ratio = state.airspeed / cruise_speed;
  if (ratio >= CLIMB_LEVEL_SPEED) {
    const float margin = constrain((ratio - CLIMB_LEVEL_SPEED) / (CLIMB_FULL_SPEED - CLIMB_LEVEL_SPEED), 0.0f, 1.0f);
    return WING_MAX_CLIMB_ANGLE * margin;
  }
  const float deficit = constrain((CLIMB_LEVEL_SPEED - ratio) / (CLIMB_LEVEL_SPEED - STALL_GLIDE_SPEED), 0.0f, 1.0f);
  return -STALL_GLIDE_ANGLE * deficit;
}

COLD_CODE void wing_airspeed_mark_saved() {
  speed_learn.saved_speed = speed_learn.expected_speed = profile.navigation.cruise_speed;
  speed_learn.initialized = true;
  speed_learn.save_pending = false;
}
