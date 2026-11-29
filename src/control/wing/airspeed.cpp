#include "control/wing/airspeed.h"

#include <math.h>
#include <stdint.h>

#include "control/control.h"
#include "control/navigation.h"
#include "control/wing/autolaunch.h"
#include "control/wing/control.h"
#include "control/wing/navigation.h"
#include "core/profile.h"
#include "core/flash.h"
#include "core/project.h"
#include "driver/airspeed/airspeed.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "util/util.h"

// The throttle model is coarse and stays within the WING_SPEED_SCALE limits.
// Idle glides read slow although they keep near cruise airspeed, so the slow
// limit stays close.
// Airspeed lags throttle and attitude changes by about this time constant.
static constexpr float SPEED_THROTTLE_FILTER_TIME = 2.0f; // seconds
// Sea-level density converts dynamic pressure to indicated airspeed, which
// sets surface authority; true airspeed is about 5% higher per 1000 m.
static constexpr float AIR_DENSITY = 1.225f; // kg/m^3
// Smooths sensor noise in the dynamic pressure.
static constexpr float AIRSPEED_FILTER_TIME = 0.1f; // seconds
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
// Straight flight shows nothing of the wind along the nose, and the estimate
// keeps claiming the wind it last saw: flown through a climb into 20 km/h more
// wind, its airspeed was 20 km/h wrong for as long as the leg lasted. The wind
// airspeed judges the sensor only while the nose has swept WIND_VALID_TURN
// within this time and this altitude band.
static constexpr uint32_t WIND_RECENT_TIME_MS = 60000;
static constexpr float WIND_RECENT_ALTITUDE = 20.0f; // meters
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
// Pitot scale learning. GPS velocity less the wind is the airspeed the sensor
// should read; the ratio of the dynamic pressure it implies to the sensor's,
// each summed over the fixes of a flight, scales the sensor's pressure. That
// covers the tube's placement, the air density and a wrongly selected sensor
// range. The stored scale counts as this much summed pressure, about 20 s of
// fixes at cruise, so the scale moves smoothly as a flight adds to it. The
// zero offset cannot be learned this way: the estimate's noise over the narrow
// speed range a wing flies would be read as an offset.
static constexpr float PITOT_SCALE_PRIOR = 20000.0f; // Pa
// Slow flight leaves a zero offset error a large share of the pressure.
static constexpr float PITOT_SCALE_MIN_PRESSURE = 30.0f; // Pa, 7 m/s
static constexpr float PITOT_SCALE_MIN = 0.25f;
static constexpr float PITOT_SCALE_MAX = 4.0f;
static constexpr float PITOT_SCALE_SAVE_CHANGE = 0.02f; // since the last save
// Pitot trust. The estimates fly the wing without a sensor, so the sensor
// replaces them only once it has stayed within this ratio of a recent wind
// airspeed for this long in the flight, and gives way again after disagreeing
// with one as long: a wrong scale shows there. Gusts the GPS velocity shows
// late stay inside the ratio.
static constexpr float PITOT_TRUST_RATIO = 1.3f;
static constexpr float PITOT_TRUST_TIME = 3.0f; // seconds
// A failed tube does not wait for a turn. One that came off reads a stalled
// wing, which holds navigation's nose down and raises the gains: lift follows
// the dynamic pressure, so a wing carrying its load factor on less than this
// share of the cruise pressure is not flying on what the sensor reads. Flown,
// slow flight before a landing kept 0.37. A sealed tube follows the static
// pressure instead, 12 Pa per meter: climbing it reads a fast wing within tens
// of meters, descending it passes through zero and reads backward.
static constexpr float PITOT_FAULT_MIN_LIFT = 0.2f;
static constexpr float PITOT_FAULT_MAX_PRESSURE = 4.0f; // of the cruise pressure, twice the cruise speed
static constexpr float PITOT_FAULT_TIME = 2.0f;         // seconds

static float speed_throttle;              // filtered level-flight throttle equivalent
static float throttle_speed_scale = 1.0f; // cruise / airspeed by the throttle model
// state.airspeed is measured. The throttle model's cannot show a slow wing: it
// reads the airspeed from the throttle navigation commands.
static bool airspeed_measured;

static struct {
  float pressure;     // filtered differential pressure, Pa
  uint32_t last_ms;   // latest sample
  bool valid;         // a sample has been filtered
  bool zero_mismatch; // as the latest sample reported
} measured_airspeed;

typedef enum {
  PITOT_FAULT_NONE,
  PITOT_FAULT_LOW,  // less pressure than the wing's load factor needs, or backward
  PITOT_FAULT_HIGH, // more pressure than the wing flies at
} pitot_fault_t;

static struct {
  float time;       // seconds the sensor has contradicted the verdict
  float fault_time; // seconds a trusted sensor has read what the wing cannot fly at
  float sign;       // of the sensor's pressure when it earned the trust: the tube order
  bool trusted;     // the sensor agreed with the wind airspeed in this flight
} pitot_trust;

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
  // The latest stretch of flight within WIND_RECENT_TIME_MS and
  // WIND_RECENT_ALTITUDE of its start, and the range of turned through it.
  uint32_t recent_ms;
  float recent_altitude;
  float recent_min;
  float recent_max;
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

static struct {
  uint32_t gps_ms;      // latest GPS fix measured at
  float pressure;       // sum of this flight's sensor pressure magnitudes, Pa
  float reference;      // sum of the dynamic pressure of the wind airspeed at the same fixes, Pa
  float saved_scale;    // profile.wing.airspeed_scale in flash
  float expected_scale; // latest airspeed_scale left by learning, to spot ground edits
  bool initialized;
  bool save_pending;
} pitot_learn;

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
  wind.recent_ms = wind.gps_ms;
  wind.recent_altitude = state.altitude;
  wind.recent_min = wind.recent_max = 0.0f;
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
  if (gps_ms - wind.recent_ms > WIND_RECENT_TIME_MS || fabsf(state.altitude - wind.recent_altitude) > WIND_RECENT_ALTITUDE) {
    wind.recent_ms = gps_ms;
    wind.recent_altitude = state.altitude;
    wind.recent_min = wind.recent_max = wind.turned;
  }
  wind.recent_min = MIN(wind.recent_min, wind.turned);
  wind.recent_max = MAX(wind.recent_max, wind.turned);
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

// The wind airspeed is one to judge the airspeed sensor by: turns have shown
// the wind lately and near this altitude.
static bool wing_wind_recent() {
  return flags.wind_valid && wind.recent_max - wind.recent_min >= WIND_VALID_TURN;
}

// The stored pitot scale with what this flight has measured so far.
static float wing_pitot_scale() {
  const float stored = constrain(profile.wing.airspeed_scale, PITOT_SCALE_MIN, PITOT_SCALE_MAX);
  const float scale = (stored * PITOT_SCALE_PRIOR + pitot_learn.reference) / (PITOT_SCALE_PRIOR + pitot_learn.pressure);
  return constrain(scale, PITOT_SCALE_MIN, PITOT_SCALE_MAX);
}

// The sensor's airspeed replaces the estimates only when the user asks for it
// and the flight has shown it right.
static bool wing_pitot_used() {
  return pitot_trust.trusted && profile.wing.airspeed_use;
}

// What a trusted sensor reads that the wing cannot be flying at, whatever the
// wind. The cruise speed is the wing's reference pressure.
static pitot_fault_t wing_pitot_fault() {
  const float cruise_speed = profile.navigation.cruise_speed;
  if (!pitot_trust.trusted || cruise_speed <= 0.0f)
    return PITOT_FAULT_NONE;
  const float cruise_pressure = 0.5f * AIR_DENSITY * cruise_speed * cruise_speed;
  const float pressure = wing_pitot_scale() * measured_airspeed.pressure * pitot_trust.sign;
  if (pressure < PITOT_FAULT_MIN_LIFT * fabsf(state.accel.axis[2]) * cruise_pressure)
    return PITOT_FAULT_LOW;
  if (pressure > PITOT_FAULT_MAX_PRESSURE * cruise_pressure)
    return PITOT_FAULT_HIGH;
  return PITOT_FAULT_NONE;
}

// Compare the sensor with the wind airspeed while that is recent. Without one
// the verdict stands, so a trusted sensor carries on through straight legs and
// a GPS loss, where only a fault takes the trust away; a sensor dropout has to
// earn it again.
__attribute__((noinline)) static void wing_update_pitot_trust() {
  if (!flags.pitot_valid) {
    pitot_trust = {};
    return;
  }
  pitot_trust.fault_time = wing_pitot_fault() != PITOT_FAULT_NONE ? pitot_trust.fault_time + state.looptime : 0.0f;
  if (pitot_trust.fault_time >= PITOT_FAULT_TIME) {
    pitot_trust = {};
    return;
  }
  const bool agrees = state.pitot_airspeed <= wind.airspeed * PITOT_TRUST_RATIO &&
                      wind.airspeed <= state.pitot_airspeed * PITOT_TRUST_RATIO;
  if (!wing_wind_recent() || agrees == pitot_trust.trusted) {
    pitot_trust.time = 0.0f;
    return;
  }
  pitot_trust.time += state.looptime;
  if (pitot_trust.time >= PITOT_TRUST_TIME) {
    pitot_trust.trusted = agrees;
    pitot_trust.sign = measured_airspeed.pressure < 0.0f ? -1.0f : 1.0f;
    pitot_trust.time = 0.0f;
  }
}

// Filters the IO sensor's samples and publishes their airspeed, on the ground
// too: the first airborne pass starts from a settled value and the sensor can
// be checked before a flight. The sign of the pressure follows the tube
// order, so filter it signed and use its magnitude.
__attribute__((noinline)) static void wing_update_measured_airspeed() {
  airspeed_sample_t sample;
  if (airspeed_take_sample(sample)) {
    const uint32_t elapsed_ms = sample.timestamp_ms - measured_airspeed.last_ms;
    if (!measured_airspeed.valid || elapsed_ms > AIRSPEED_STALE_MS) {
      measured_airspeed.pressure = sample.pressure;
    } else {
      const float dt = elapsed_ms * 0.001f;
      measured_airspeed.pressure += dt / (AIRSPEED_FILTER_TIME + dt) * (sample.pressure - measured_airspeed.pressure);
    }
    measured_airspeed.valid = true;
    measured_airspeed.last_ms = sample.timestamp_ms;
    measured_airspeed.zero_mismatch = sample.zero_status == AIRSPEED_ZERO_MISMATCH;
    // The first zero the detected sensor measures, usually indoors during
    // setup, is the one later boots are checked against. A boot's own zero
    // near it applies to that boot only; the stored one changes when the
    // calibration command clears it to measure another.
    // IO reads both; Flight preempts it, so it sees them written together.
    if (sample.zero_status == AIRSPEED_ZERO_MEASURED && flash_storage.airspeed_zero_sensor != sample.sensor) {
      flash_storage.airspeed_zero = (int16_t)constrain(sample.zero * AIRSPEED_ZERO_SCALE, -32767.0f, 32767.0f);
      flash_storage.airspeed_zero_sensor = sample.sensor;
      wing_save_request(WING_SAVE_PITOT_ZERO);
    }
    state.pitot_airspeed = sqrtf(2.0f * wing_pitot_scale() * fabsf(measured_airspeed.pressure) / AIR_DENSITY);
  }
  flags.pitot_valid = measured_airspeed.valid && time_millis() - measured_airspeed.last_ms <= AIRSPEED_STALE_MS;
  if (!flags.pitot_valid)
    state.pitot_airspeed = 0.0f;
  flags.pitot_zero_mismatch = flags.pitot_valid && !flags.arm_state && measured_airspeed.zero_mismatch;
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
  // Once per GPS fix, the rate the wind airspeed changes at. A sensor's
  // airspeed would only fold its calibration error into the cruise reference.
  const uint32_t gps_ms = state.gps_last_update_ms;
  if (!airspeed_measured || wing_pitot_used() || gps_ms == speed_learn.gps_ms ||
      fabsf(throttle_speed_scale - 1.0f) > SPEED_LEARN_MAX_SCALE_OFFSET || fabsf(state.velocity.up) > SPEED_LEARN_MAX_CLIMB_RATE)
    return;
  speed_learn.gps_ms = gps_ms;
  speed_learn.sum += state.airspeed * throttle_speed_scale;
  speed_learn.samples++;
}

// Learn the pitot scale at each GPS fix while a recent wind gives the
// airspeed, whether or not the sensor is used. The flight's scale applies as
// it forms and moves to the profile once the flight ends.
__attribute__((noinline)) static void wing_learn_pitot_scale() {
  float *airspeed_scale = &profile.wing.airspeed_scale;
  if (!flags.in_air) {
    if (!pitot_learn.initialized || *airspeed_scale != pitot_learn.expected_scale) {
      pitot_learn.saved_scale = pitot_learn.expected_scale = *airspeed_scale;
      pitot_learn.initialized = true;
      pitot_learn.save_pending = false;
      wing_save_cancel(WING_SAVE_PITOT_SCALE);
    }
    if (pitot_learn.pressure > 0.0f) {
      *airspeed_scale = pitot_learn.expected_scale = wing_pitot_scale();
      pitot_learn.save_pending |= fabsf(*airspeed_scale - pitot_learn.saved_scale) >= PITOT_SCALE_SAVE_CHANGE;
      if (pitot_learn.save_pending)
        wing_save_request(WING_SAVE_PITOT_SCALE);
    }
    pitot_learn.pressure = 0.0f;
    pitot_learn.reference = 0.0f;
    return;
  }
  const uint32_t gps_ms = state.gps_last_update_ms;
  const float reference = 0.5f * AIR_DENSITY * wind.airspeed * wind.airspeed;
  if (!wing_wind_recent() || !flags.pitot_valid || gps_ms == pitot_learn.gps_ms || reference < PITOT_SCALE_MIN_PRESSURE)
    return;
  pitot_learn.gps_ms = gps_ms;
  // Beyond the scale's range the sensor is not measuring this airspeed: a
  // blocked or loose tube would only drive the stored scale to its limit.
  const float pressure = fabsf(measured_airspeed.pressure);
  if (reference > pressure * PITOT_SCALE_MAX || reference < pressure * PITOT_SCALE_MIN)
    return;
  pitot_learn.pressure += pressure;
  pitot_learn.reference += reference;
}

// Airspeed from the best source: an airspeed sensor the profile uses once it
// has agreed with the wind airspeed, GPS velocity less the wind once turns
// have shown it, else a throttle model. The model keeps running behind the
// others so a dropout falls back to a settled value. Steady thrust balances
// drag (proportional to V^2) plus the climb component, so the model's V^2
// follows throttle less the climb share navigation feeds forward.
void wing_airspeed_update() {
  wing_update_wind();
  wing_update_measured_airspeed();

  const float cruise_throttle = profile.navigation.cruise_throttle;
  const float cruise_speed = profile.navigation.cruise_speed;
  airspeed_measured = false;
  flags.wind_valid = wing_wind_valid();
  if (!flags.arm_state || !flags.in_air || wing_launch_in_progress()) {
    speed_throttle = cruise_throttle;
    throttle_speed_scale = 1.0f;
    state.airspeed = flags.arm_state && flags.in_air ? cruise_speed : 0.0f;
    pitot_trust = {};
  } else {
    wing_update_pitot_trust();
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
    if (wing_pitot_used()) {
      airspeed_measured = true;
      state.airspeed = state.pitot_airspeed;
    }
  }

  wing_learn_cruise_speed();
  wing_learn_pitot_scale();

  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_AIRSPEED, (int16_t)constrain(state.airspeed * 100.0f, 0.0f, 32767.0f));
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_AIRSPEED_MEASURED, airspeed_measured);
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_WIND_NORTH, (int16_t)constrain(state.wind_speed.north * 100.0f, -32768.0f, 32767.0f));
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_WIND_EAST, (int16_t)constrain(state.wind_speed.east * 100.0f, -32768.0f, 32767.0f));
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_PITOT_AIRSPEED, (int16_t)constrain(state.pitot_airspeed * 100.0f, 0.0f, 32767.0f));
  blackbox_set_debug(BBOX_DEBUG_WING, WING_DEBUG_PITOT_TRUST, pitot_trust.trusted | wing_wind_recent() << 1 | wing_pitot_fault() << 2);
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
  pitot_learn.saved_scale = pitot_learn.expected_scale = profile.wing.airspeed_scale;
  pitot_learn.initialized = true;
  pitot_learn.save_pending = false;
}
