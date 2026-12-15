#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "control/control.h"
#include "control/sixaxis.h"
#include "control/imu.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "util/filter.h"
#include "util/quaternion.h"
#include "util/util.h"
#include "util/vector.h"

// Gravity correction time constants in seconds.
#define GRAVITY_GROUND_FILTER_TIME 0.15f
#define GRAVITY_FLIGHT_FILTER_TIME 6.0f
#define ACCEL_FILTER_HZ 10.0f

// accel magnitude limits for drift correction
#define ACC_MIN 0.7f
#define ACC_MAX 1.3f

// A biased gyro turns the predicted gravity away from the accelerometer's at a
// steady rate, which the gravity filter only follows at a standing error.
// Integrating that error learns the bias: critically damped against the flight
// filter, it settles in about a minute in flight. Real rotation agrees with the
// accelerometer and teaches nothing; rotation about gravity is unobservable.
static constexpr float GYRO_BIAS_GAIN = 1.0f / (4.0f * GRAVITY_FLIGHT_FILTER_TIME * GRAVITY_FLIGHT_FILTER_TIME); // 1/s^2
// Disarmed, the ground filter leaves a standing error 40 times smaller, which
// the flight gain would take a quarter of an hour to learn from. This gain
// learns it within GYRO_BIAS_GROUND_TIME, so a bad calibration is gone before
// takeoff.
static constexpr float GYRO_BIAS_GROUND_TIME = 5.0f; // seconds
static constexpr float GYRO_BIAS_GROUND_GAIN = 1.0f / (GYRO_BIAS_GROUND_TIME * GRAVITY_GROUND_FILTER_TIME); // 1/s^2
// Carried or held for a throw, every step reads as a tilt of a few degrees,
// which this gain turns into a bias of degrees per second; arming freezes
// whatever the stride left. Disarmed, the bias is only learned once the
// filtered accelerometer and gyro have both held within these tolerances for
// GYRO_BIAS_REST_TIME: a gyro offset is steady, handling is not.
static constexpr float GYRO_BIAS_REST_TIME = 1.0f;            // seconds
static constexpr float GYRO_BIAS_REST_ACCEL = 0.03f * ACC_1G; // about 2 degrees of tilt
static constexpr float GYRO_BIAS_REST_GYRO = 2.0f * DEGTORAD; // rad/s
static constexpr float GYRO_BIAS_MAX = 10.0f * DEGTORAD; // rad/s per axis
// Bias learned in one attitude ends up along gravity in another, where the
// accelerometer cannot correct it and it turns the heading. That share decays
// to the gyro calibration's zero: as fast as learning on the ground, and over
// the minute flight learning takes.
static constexpr float GYRO_BIAS_FLIGHT_UNOBSERVED_TIME = 60.0f; // seconds
// Fast rotation loads the accelerometer, and a coordinated turn reads as level
// while the gyro turns about a tilted axis: either stops the learning.
static constexpr float GYRO_BIAS_MAX_SPIN = 20.0f * DEGTORAD; // rad/s, any axis
static constexpr float GYRO_BIAS_MAX_TURN = 8.0f * DEGTORAD;  // rad/s about gravity

// mahony ahrs parameters
#define MAHONY_KP 0.25f // accelerometer correction gain
#define MAHONY_DISARMED_KP_MULTIPLIER 10.0f

// gps heading fusion parameters
#define GPS_HEADING_KP 1.0f // gps heading correction gain per second
#define GPS_MIN_SPEED 1.0f // m/s minimum speed for gps
#define GPS_TRUST_SPEED 5.0f // m/s full trust speed
#define GPS_FULL_HEADING_ACCURACY 5.0f // degrees, full course weight
#define GPS_MAX_HEADING_ACCURACY 15.0f // degrees, reject course at or above this uncertainty
#define GPS_HEADING_STALE_MS 500U
// Navigation steering this far off the nose is turning the ground track
// faster than the course settles onto it.
static constexpr float NAV_COURSE_OFFSET_MAX = 15.0f; // degrees
#define CONFIDENCE_TIME_CONSTANT 2.0f // seconds of consistent forward motion
// Like Betaflight, GPS course or an observed heading counts toward confidence
// within this much error.
static constexpr float HEADING_ALIGNED_ERROR = 15.0f; // degrees
// Heading observed from accelerations: unlike course, it holds whichever way
// the vehicle moves relative to its nose.
static constexpr float ACCEL_HEADING_TIME = 2.0f;      // seconds, correction time constant
static constexpr float ACCEL_HEADING_MAX_RATE = 45.0f; // degrees/s
// Noisier GPS velocity than this differentiates into a false tilt.
static constexpr float GPS_ACCEL_MAX_SPEED_ACCURACY = 0.5f; // m/s

#ifdef VEHICLE_WING
#define GPS_HEADING_ROLL_LIMIT 25.0f // degrees
// Slower through the air, its direction is too uncertain to take the
// acceleration along it.
static constexpr float PATH_ACCEL_MIN_SPEED = 3.0f; // m/s
// The angle of attack is taken from the climb rate above this airspeed and
// with this much of gravity on body up, and its sine kept to the -5 to 20
// degrees a wing flies at.
static constexpr float AOA_MIN_SPEED = 5.0f;   // m/s
static constexpr float AOA_MIN_UPRIGHT = 0.3f; // of 1 g
static constexpr float AOA_SIN_MIN = -0.087f;
static constexpr float AOA_SIN_MAX = 0.342f;
#else
#define GPS_HEADING_ROLL_LIMIT 10.0f // degrees
#endif

typedef struct {
  quat_t orientation;
  float yaw_suppression;
  uint32_t last_gps_heading_update_ms;
  bool gps_heading_initialized;
  bool gps_heading_rejected; // navigation rejected the heading; reseed it during acquisition
  bool gps_heading_sample_seen;
  bool armed;
} attitude_state_t;

static attitude_state_t attitude_state;
static bool gps_enabled; // GPS heading correction is configured at IMU initialization.
static vec3_t gyro_bias;  // rad/s in state.gyro axes, learned from the gravity reference
// Disarmed readings the craft has rested at, and for how long, in seconds.
static struct {
  vec3_t accel;
  vec3_t gyro;
  float time;
} rest;
// Two PT1 passes, not one PT2: the cutoff correction would differ.
static filter_t<vec3_t> accel_filter[2];

static vec3_t mahony_correct(vec3_t gyro, vec3_t gravity_estimate) {
  // Compare normalized measured gravity with the quaternion's predicted gravity.
  const quat_t &q = attitude_state.orientation;
  const vec3_t gravity_body = {{
      2.0f * (q.x * q.z - q.w * q.y),
      2.0f * (q.w * q.x + q.y * q.z),
      q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z,
  }};

  // error is cross product between estimated and measured gravity
  const vec3_t error = vec3_cross(gravity_estimate, gravity_body);

  const float kp = flags.arm_state ? MAHONY_KP : MAHONY_KP * MAHONY_DISARMED_KP_MULTIPLIER;
  return gyro + error * kp;
}

static void imu_publish_heading() {
  const float heading = state.attitude.yaw * RADTODEG;
  state.heading = heading < 0.0f ? heading + 360.0f : heading;
}

// Rotate the attitude about the world z axis (gravity) by up to pi, changing
// yaw only: the published yaw and heading follow at once, so a later
// correction in the same pass compares against the turned heading.
static void imu_rotate_yaw(float angle) {
  const vec3_t z_axis = {{0, 0, 1}};
  const quat_t correction = quat_from_axis_angle(&z_axis, angle);
  attitude_state.orientation = quat_multiply(&correction, &attitude_state.orientation);
  quat_normalize(&attitude_state.orientation);
  state.attitude.yaw = wrap_rad(state.attitude.yaw + angle);
  imu_publish_heading();
  state.heading_correction_total = wrap_rad(state.heading_correction_total + angle);
}

static uint8_t gps_heading_sensor_blocks() {
  uint8_t sensor_blocks = 0;
  if (!state.gps_health.lock) sensor_blocks |= HEADING_NO_FIX;
  if (time_millis() - state.gps_last_update_ms > GPS_HEADING_STALE_MS)
    sensor_blocks |= HEADING_STALE;
  if (!float_is_finite(state.gps_speed) || state.gps_speed <= GPS_MIN_SPEED)
    sensor_blocks |= HEADING_LOW_SPEED;
  if (!float_is_finite(state.gps_heading) || !float_is_finite(state.gps_heading_accuracy) || state.gps_heading_accuracy < 0 || state.gps_heading_accuracy >= GPS_MAX_HEADING_ACCURACY)
    sensor_blocks |= HEADING_POOR_ACCURACY;
  return sensor_blocks;
}

// Publish all motion-related rejection reasons, then weight usable course data.
static float gps_heading_gain() {
  state.heading_correction_flags = 0;
  if (state.nav_state >= NAV_STATE_CLIMB && state.nav_state != NAV_STATE_ACQUIRE_HEADING) {
    if (state.nav_state != NAV_STATE_NAVIGATE)
      state.heading_correction_flags |= HEADING_NAV_PHASE;
    // Course is only a nose reference while commanding forward motion, along
    // the nose or a known offset from it.
    if (state.rx_override.pitch <= 0.02f || fabsf(state.rx_override.roll) >= state.rx_override.pitch || state.attitude.pitch <= 0 ||
        fabsf(state.nav_course_offset) > NAV_COURSE_OFFSET_MAX)
      state.heading_correction_flags |= HEADING_NOT_FORWARD;
    if (state.heading_correction_flags) return 0.0f;

    const float bearing = state.nav_target_bearing * DEGTORAD;
    const vec2_t target_dir = {{fastcos(bearing), fastsin(bearing)}};
    const float speed_target = vec2_dot(vec3_horizontal(state.gps_velocity), target_dir);
    const float recovery = constrain((state.gps_speed - speed_target) / GPS_TRUST_SPEED, 0.0f, 3.5f);
    const float speed_quality = constrain((state.gps_speed - GPS_MIN_SPEED) / (GPS_TRUST_SPEED - GPS_MIN_SPEED), 0.0f, 1.0f);
    return GPS_HEADING_KP * speed_quality * (constrain(state.attitude.pitch / (30.0f * DEGTORAD), 0.0f, 2.0f) + recovery);
  }

  // Weight course by how likely motion is to follow the nose.
  // Ground speed alone cannot distinguish forward flight from wind drift or tail-first flight.
  const float roll_angle_deg = fabsf(state.attitude.roll * RADTODEG);
  const float roll_suppression = MAX(1.0f - roll_angle_deg / GPS_HEADING_ROLL_LIMIT, 0.0f);
  float pitch_gain = 1.0f;
#ifdef VEHICLE_MULTI
  pitch_gain = constrain(state.attitude.pitch / (10.0f * DEGTORAD), 0.0f, 5.0f);
#endif

  if (roll_suppression <= 0) state.heading_correction_flags |= HEADING_ROLL;
  if (attitude_state.yaw_suppression < 0.1f)
    state.heading_correction_flags |= HEADING_YAW;
  if (pitch_gain <= 0 && (attitude_state.gps_heading_initialized || state.nav_state >= NAV_STATE_CLIMB))
    state.heading_correction_flags |= HEADING_NOT_FORWARD;
  if (flags.controls_override && state.nav_state < NAV_STATE_CLIMB)
    state.heading_correction_flags |= HEADING_NOT_FORWARD;
  if (state.nav_state >= NAV_STATE_CLIMB && (state.rx_override.pitch <= 0.02f || state.attitude.pitch < 5.0f * DEGTORAD))
    state.heading_correction_flags |= HEADING_NOT_FORWARD;
  if (state.heading_correction_flags) return 0.0f;

  const float speed_ratio = state.gps_speed / 2.0f;
  const float speed_gain = speed_ratio < 1.0f ? speed_ratio * speed_ratio : MIN(speed_ratio, 10.0f);
  return GPS_HEADING_KP * attitude_state.yaw_suppression * roll_suppression * speed_gain * pitch_gain;
}

__attribute__((noinline)) static void gps_heading_update(float dt) {
  // Track yaw transients every loop, including between GPS packets.
  const float yaw_ratio = MIN(fabsf(state.gyro.yaw) * RADTODEG / 10.0f, 1.0f);
  const float yaw_factor = 1.0f - yaw_ratio * yaw_ratio;
  attitude_state.yaw_suppression = MIN(yaw_factor, attitude_state.yaw_suppression + dt / (1.0f + dt) * (yaw_factor - attitude_state.yaw_suppression));
  // A rejection lasts only for the acquisition navigation starts with it.
  if (state.nav_state != NAV_STATE_ACQUIRE_HEADING)
    attitude_state.gps_heading_rejected = false;

  const uint8_t sensor_blocks = gps_heading_sensor_blocks();
  if (sensor_blocks) {
    state.heading_correction_flags = sensor_blocks;
    // Low speed alone does not invalidate integrated yaw; an unavailable GPS does.
    if (sensor_blocks & (HEADING_NO_FIX | HEADING_STALE))
      state.heading_confidence = fmaxf(state.heading_confidence - dt * 0.02f, 0.0f);
    return;
  }
  if (attitude_state.gps_heading_sample_seen && state.gps_last_update_ms == attitude_state.last_gps_heading_update_ms) return;

  float gps_dt = dt;
  if (attitude_state.gps_heading_sample_seen) {
    const uint32_t sample_delta_ms = state.gps_last_update_ms - attitude_state.last_gps_heading_update_ms;
    gps_dt = constrain(sample_delta_ms * 0.001f, dt, 0.2f);
  }
  attitude_state.gps_heading_sample_seen = true;
  attitude_state.last_gps_heading_update_ms = state.gps_last_update_ms;

  const float motion_gain = gps_heading_gain();
  if (state.heading_correction_flags) return;
  const float accuracy_weight = constrain((GPS_MAX_HEADING_ACCURACY - state.gps_heading_accuracy) / (GPS_MAX_HEADING_ACCURACY - GPS_FULL_HEADING_ACCURACY), 0.0f, 1.0f);
  const float fusion_gain = motion_gain * accuracy_weight;

  // A rejected heading reseeds once forward speed dominates the course; slower,
  // the course still swings with the momentum the rejection left. Acquisition
  // flies the nose without earth-frame steering, so the snap moves nothing.
  bool reseed = false;
  if (attitude_state.gps_heading_rejected) {
    if (state.gps_speed < GPS_TRUST_SPEED)
      return;
    attitude_state.gps_heading_rejected = false;
    reseed = true;
  }

  // Calculate heading error. On a wing with a converged wind estimate, fuse
  // the air-relative nose direction rather than the crabbed ground track so
  // heading aligns with the airframe and nav_observe_heading().
  float target_heading = state.gps_heading * DEGTORAD;
  // Navigation may steer the ground track off the nose by a known angle.
  if (state.nav_state == NAV_STATE_NAVIGATE)
    target_heading -= state.nav_course_offset * DEGTORAD;
#ifdef VEHICLE_WING
  if (flags.wind_valid) {
    const float air_north = state.gps_velocity.north - state.wind_speed.north;
    const float air_east = state.gps_velocity.east - state.wind_speed.east;
    if (air_north * air_north + air_east * air_east > GPS_MIN_SPEED * GPS_MIN_SPEED)
      target_heading = atan2approx_rad(air_east, air_north);
  }
#endif
  const float heading_error = wrap_rad(target_heading - state.attitude.yaw);

  // Seed once during ordinary flight; never snap yaw while an override
  // steers in the earth frame.
  if ((!attitude_state.gps_heading_initialized && !flags.controls_override) || reseed) {
    attitude_state.gps_heading_initialized = true;
    // Seeding a yaw reference is not proof of its reliability.
    // Confidence still needs multiple consistent GPS observations after this sample.
    imu_rotate_yaw(heading_error);
    return;
  }

  // Require alignment within HEADING_ALIGNED_ERROR. The observation
  // strength sets how quickly confidence follows that alignment, not its level:
  // slowing down or flying at a shallow tilt weakens the evidence without
  // contradicting the integrated heading.
  const float alignment = MAX(1.0f - fabsf(heading_error) / (HEADING_ALIGNED_ERROR * DEGTORAD), 0.0f);
  const float evidence_dt = MIN(fusion_gain, 1.0f) * gps_dt;
  state.heading_confidence += evidence_dt / (CONFIDENCE_TIME_CONSTANT + evidence_dt) * (alignment - state.heading_confidence);

  // apply gps heading correction if suppression allows
  if (fusion_gain > 0.01f) {
    attitude_state.gps_heading_initialized = true;

    const float correction_limit = (state.nav_state >= NAV_STATE_CLIMB ? 45.0f : 10.0f) * DEGTORAD * gps_dt;
    const float correction_angle = constrain(heading_error * (1.0f - expf(-fusion_gain * gps_dt)), -correction_limit, correction_limit);
    imu_rotate_yaw(correction_angle);
  }
}

static void imu_update_attitude(bool gravity_valid) {
  if (!gps_enabled) {
    state.attitude.roll = atan2approx_rad(state.GEstG.roll, state.GEstG.yaw);
    const float horizontal = sqrtf(state.GEstG.roll * state.GEstG.roll + state.GEstG.yaw * state.GEstG.yaw);
    state.attitude.pitch = atan2approx_rad(state.GEstG.pitch, horizontal);
    return;
  }

  // The legacy IMU stores gravity as {right, forward, up} and integrates it with {-pitch, roll, yaw}.
  // In the quaternion body frame gravity evolves as -omega x gravity: swap its horizontal axes and negate gyro pitch.
  const vec3_t gravity = {{state.GEstG.pitch, state.GEstG.roll, state.GEstG.yaw}};
  vec3_t gyro = {{state.gyro.roll - gyro_bias.roll, gyro_bias.pitch - state.gyro.pitch, state.gyro.yaw - gyro_bias.yaw}};
  if (gravity_valid)
    gyro = mahony_correct(gyro, gravity);
  attitude_state.orientation = quat_integrate(&attitude_state.orientation, &gyro, state.looptime);

  if (flags.arm_state && !attitude_state.armed)
    state.heading_confidence = 0.0f;
  attitude_state.armed = flags.arm_state;
  gps_heading_update(state.looptime);

  // Publish the corrected orientation, after GPS heading correction.
  quat_to_euler(&attitude_state.orientation, &state.attitude.roll, &state.attitude.pitch, &state.attitude.yaw);
  // Preserve Quicksilver's positive nose-down pitch convention.
  state.attitude.pitch = -state.attitude.pitch;

  // Euler extraction already bounds yaw to +/-180 degrees.
  imu_publish_heading();
  // Publish rejected samples too, so diagnostics do not freeze.
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 0, (int16_t)(state.heading * 10));
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 1, (int16_t)(state.gps_heading * 10));
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 3, (int16_t)(state.heading_confidence * 1000));
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 7, state.heading_correction_flags);
  // 0.1 degrees; -1 means the receiver supplied a non-finite accuracy.
  const int16_t heading_accuracy = float_is_finite(state.gps_heading_accuracy) ? (int16_t)constrain(state.gps_heading_accuracy * 10.0f, 0.0f, 32767.0f) : -1;
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 8, heading_accuracy);
}

static void imu_reset_attitude() {
  gps_enabled = profile.serial.gps != SERIAL_PORT_INVALID;
  state.attitude = {};
  attitude_state = {};
  state.heading = 0.0f;
  state.heading_confidence = 0.0f;
  state.heading_correction_flags = HEADING_NO_FIX;
  attitude_state.orientation = quat_identity();
  attitude_state.yaw_suppression = 1.0f;
}

void imu_observe_heading(float error, float dt) {
  if (!gps_enabled || !float_is_finite(error))
    return;
  const float alignment = MAX(1.0f - fabsf(error) / (HEADING_ALIGNED_ERROR * DEGTORAD), 0.0f);
  state.heading_confidence += dt / (CONFIDENCE_TIME_CONSTANT + dt) * (alignment - state.heading_confidence);
  const float limit = ACCEL_HEADING_MAX_RATE * DEGTORAD * dt;
  const float correction = constrain(error * dt / (ACCEL_HEADING_TIME + dt), -limit, limit);
  imu_rotate_yaw(correction);
  attitude_state.gps_heading_initialized = true;
}

void imu_reject_heading() {
  state.heading_confidence = 0.0f;
  attitude_state.gps_heading_rejected = true;
}

void imu_filter_update() {
  for (auto &pass : accel_filter) {
    pass.coeff(FILTER_LP_PT1, ACCEL_FILTER_HZ, state.looptime_autodetect);
  }
}

void imu_reset_gyro_bias() {
  gyro_bias = {};
}

void imu_init() {
  // init the gravity vector with accel values
  for (int sample = 0; sample < 100; sample++) {
    sixaxis_read();

    state.GEstG += (state.accel_raw - state.GEstG) * 0.15f;
    time_delay_us(1000);
  }

  for (auto &pass : accel_filter) {
    pass.init(FILTER_LP_PT1, ACCEL_FILTER_HZ, state.looptime_autodetect);
  }
  imu_reset_gyro_bias();
  imu_reset_attitude();
}

#ifdef VEHICLE_WING
// Cosine and sine of the angle of attack: the shares of the airspeed along
// the nose and toward body down. The climb rate over the airspeed is the
// flight path's angle above the horizon, the gravity estimate has the nose's,
// and the angle of attack is what lies between them in the plane of the nose
// and body up.
static vec2_t imu_angle_of_attack() {
  const vec3_t up = state.GEstG * (1.0f / ACC_1G);
  // The sine of the nose's angle above the horizon, and how much of earth up
  // lies in that plane: the cosine of the bank.
  const float nose = -up.pitch;
  const float upright = sqrtf(nose * nose + up.yaw * up.yaw);
  if (state.airspeed < AOA_MIN_SPEED || up.yaw < AOA_MIN_UPRIGHT)
    return {{1.0f, 0.0f}};
  const float climb = constrain(state.velocity.up / (state.airspeed * upright), -1.0f, 1.0f);
  const float sine = (nose * sqrtf(1.0f - climb * climb) - up.yaw * climb) / upright;
  const float limited = constrain(sine, AOA_SIN_MIN, AOA_SIN_MAX);
  return {{sqrtf(1.0f - limited * limited), limited}};
}

// The accelerometer measures gravity plus motion. A wing flying along its nose
// at airspeed V and turning at the body rates reads their cross product on top
// of gravity; in a coordinated turn that keeps the whole load on body up, so
// the gravity estimate levels. Body rates and the airspeed estimate give this
// acceleration without a heading, which GPS course biases by the crab angle.
// The air meets the wing from below the nose by the angle of attack. Taken
// along the nose instead, part of a slow turn's acceleration read as tilt:
// over a degree in a 35 degree bank at 50 km/h and 10 degrees.
//
// Speeding up or slowing down along the flight path reads as tilt too: a
// throttle cut's drag deceleration pitched the estimate about 10 degrees nose
// down, which also failed navigation's GPS speed check. GPS acceleration along
// the velocity through the air gives it. Both come from the same lagging GPS
// samples, so a turn's centripetal acceleration, which the body rates cover,
// stays out of it. It acts along the level nose; the climb's share is small.
static vec3_t imu_gravity_reference(vec3_t accel) {
  // Held for a throw, the wing turns without flying along its nose.
  const bool in_hand = flags.wing_launch_available && state.wing_launch_state < WING_LAUNCH_DETECTED;
  if (!flags.in_air || in_hand)
    return accel;

  // Legacy body axes are {left, back, up}; rates are positive right roll,
  // right yaw and nose-down pitch. Turning right adds a rightward
  // acceleration, and pulling the nose up adds load along body up. The
  // airspeed's share toward body down adds the rest of the cross product.
  const vec2_t angle_of_attack = imu_angle_of_attack();
  const float forward = state.airspeed * angle_of_attack.axis[0] * (ACC_1G / GRAVITY);
  const float down = state.airspeed * angle_of_attack.axis[1] * (ACC_1G / GRAVITY);
  accel.roll += forward * state.gyro.yaw - down * state.gyro.roll;
  accel.pitch -= down * state.gyro.pitch;
  accel.yaw += forward * state.gyro.pitch;

  if (state.gps_speed_accuracy > GPS_ACCEL_MAX_SPEED_ACCURACY)
    return accel;
  const vec2_t air = flags.wind_valid ? vec3_horizontal(state.gps_velocity) - state.wind_speed : vec3_horizontal(state.gps_velocity);
  const float air_speed = vec2_magnitude(air);
  if (air_speed < PATH_ACCEL_MIN_SPEED)
    return accel;
  const float along = vec2_dot(state.gps_accel, air) / air_speed * (ACC_1G / GRAVITY);

  // Project the nose onto the plane normal to the gravity estimate.
  const vec3_t up = state.GEstG * (1.0f / ACC_1G);
  const vec3_t nose = {{0.0f, -1.0f, 0.0f}};
  const vec3_t level_forward = nose - up * vec3_dot(nose, up);
  const float level_forward_length = vec3_magnitude(level_forward);
  if (level_forward_length < 0.1f)
    return accel;
  return accel - level_forward * (along / level_forward_length);
}
#else
// Removes the GPS acceleration, projected into the body axes. Out of line: it
// only runs while navigation steers.
__attribute__((noinline)) static vec3_t imu_remove_gps_accel(vec3_t accel, float north, float east) {
  const float heading = state.heading * DEGTORAD;
  const float cos_heading = fastcos(heading);
  const float sin_heading = fastsin(heading);
  const float forward = (north * cos_heading + east * sin_heading) * (ACC_1G / GRAVITY);
  const float left = (north * sin_heading - east * cos_heading) * (ACC_1G / GRAVITY);

  // Legacy body axes are {left, back, up}. Project the nose onto the plane
  // normal to the gravity estimate to find the level forward and left axes.
  const vec3_t up = state.GEstG * (1.0f / ACC_1G);
  const vec3_t nose = {{0.0f, -1.0f, 0.0f}};
  const vec3_t level_forward = nose - up * vec3_dot(nose, up);
  const float level_forward_length = vec3_magnitude(level_forward);
  if (level_forward_length < 0.1f)
    return accel;
  const vec3_t forward_axis = level_forward * (1.0f / level_forward_length);
  const vec3_t left_axis = vec3_cross(up, forward_axis);
  return accel - (forward_axis * forward + left_axis * left);
}

// The accelerometer measures gravity plus motion. Multirotor RTH drag
// deceleration otherwise reads as tilt, so the level command holds a real
// attitude offset. Remove the horizontal acceleration GPS measures, turned by
// heading: only while navigation steers on a trusted heading clear of the
// ground, and the receiver trusts its velocity, whose noise would otherwise
// differentiate into false tilt. Leveling during CLIMB is a drag brake too.
// Taking off and landing, the ground may hold the craft still.
static vec3_t imu_gravity_reference(vec3_t accel) {
  const bool steering = state.nav_state >= NAV_STATE_CLIMB && state.nav_state != NAV_STATE_ACQUIRE_HEADING &&
                        state.nav_state != NAV_STATE_HEADING_FAILED && state.ground_effect == GROUND_EFFECT_NONE;
  if (!steering || !flags.gps_valid || state.gps_speed_accuracy > GPS_ACCEL_MAX_SPEED_ACCURACY ||
      state.heading_confidence < NAV_MIN_HEADING_CONFIDENCE)
    return accel;
  const float north = state.gps_accel.north;
  const float east = state.gps_accel.east;
  if (north == 0.0f && east == 0.0f)
    return accel;
  return imu_remove_gps_accel(accel, north, east);
}
#endif

// Restart the rest whenever a disarmed reading leaves the one it began at.
static void imu_update_rest() {
  const vec3_t accel = state.accel - rest.accel;
  const vec3_t gyro = state.gyro - rest.gyro;
  if (flags.arm_state ||
      vec3_dot(accel, accel) > GYRO_BIAS_REST_ACCEL * GYRO_BIAS_REST_ACCEL ||
      vec3_dot(gyro, gyro) > GYRO_BIAS_REST_GYRO * GYRO_BIAS_REST_GYRO) {
    rest.accel = state.accel;
    rest.gyro = state.gyro;
    rest.time = 0.0f;
    return;
  }
  rest.time += state.looptime;
}

// Learn the gyro bias from how far the predicted gravity leads the unit
// reference.
static void imu_update_gyro_bias(vec3_t reference) {
  if (vec3_dot(state.gyro, state.gyro) > GYRO_BIAS_MAX_SPIN * GYRO_BIAS_MAX_SPIN)
    return;
  if (!flags.arm_state && rest.time < GYRO_BIAS_REST_TIME)
    return;
  // Both in vec3_rotate()'s {-pitch, roll, yaw} axes: the corrected rate, then
  // the rotation from the reference to the prediction.
  const vec3_t rate = {{gyro_bias.pitch - state.gyro.pitch, state.gyro.roll - gyro_bias.roll, state.gyro.yaw - gyro_bias.yaw}};
  if (fabsf(vec3_dot(rate, state.GEstG)) > GYRO_BIAS_MAX_TURN * ACC_1G)
    return;
  // Every vehicle is on the ground filter while disarmed.
  const float gain = flags.arm_state ? GYRO_BIAS_GAIN : GYRO_BIAS_GROUND_GAIN;
  const vec3_t error = vec3_cross(reference, state.GEstG) * (gain * state.looptime / (ACC_1G * ACC_1G));
  gyro_bias.roll = constrain(gyro_bias.roll + error.axis[1], -GYRO_BIAS_MAX, GYRO_BIAS_MAX);
  gyro_bias.pitch = constrain(gyro_bias.pitch - error.axis[0], -GYRO_BIAS_MAX, GYRO_BIAS_MAX);
  gyro_bias.yaw = constrain(gyro_bias.yaw + error.axis[2], -GYRO_BIAS_MAX, GYRO_BIAS_MAX);

  const float unobserved_time = flags.arm_state ? GYRO_BIAS_FLIGHT_UNOBSERVED_TIME : GYRO_BIAS_GROUND_TIME;
  const vec3_t up = state.GEstG * (1.0f / ACC_1G);
  const vec3_t bias = {{-gyro_bias.pitch, gyro_bias.roll, gyro_bias.yaw}};
  const vec3_t decay = up * (vec3_dot(bias, up) * state.looptime / unobserved_time);
  gyro_bias.roll -= decay.axis[1];
  gyro_bias.pitch += decay.axis[0];
  gyro_bias.yaw -= decay.axis[2];
}

HOT_CODE void imu_calc() {
  // Predict gravity from the gyro delta less the learned bias, then correct it with filtered acceleration.
  const vec3_t delta = state.gyro_delta_angle - gyro_bias * state.looptime;
  const vec3_t rot = {{-delta.axis[1], delta.axis[0], delta.axis[2]}};
  state.GEstG = vec3_rotate(state.GEstG, rot);

  state.accel = accel_filter[1].step(accel_filter[0].step(state.accel_raw));
  imu_update_rest();

  const vec3_t gravity_reference = imu_gravity_reference(state.accel);

  const float refmag_squared = vec3_dot(gravity_reference, gravity_reference);
  if (refmag_squared > (ACC_MIN * ACC_1G) * (ACC_MIN * ACC_1G) && refmag_squared < (ACC_MAX * ACC_1G) * (ACC_MAX * ACC_1G)) {
    const vec3_t reference = gravity_reference * (ACC_1G / sqrtf(refmag_squared));
    imu_update_gyro_bias(reference);
    const float filter_time = flags.on_ground ? GRAVITY_GROUND_FILTER_TIME : GRAVITY_FLIGHT_FILTER_TIME;
    // Filter times are time constants. The gyro rotates GEstG between passes,
    // so the correction blends in place instead of through a filter_t.
    const float blend = constrain(state.looptime / filter_time, 0.0f, 1.0f);
    state.GEstG += (reference - state.GEstG) * blend;
  }

  // Normalize once for both control consumers and attitude correction.
  const float gravity_magnitude = vec3_magnitude(state.GEstG);
  const bool gravity_valid = float_is_finite(gravity_magnitude) && gravity_magnitude > 0.01f;
  if (gravity_valid) {
    state.GEstG *= ACC_1G / gravity_magnitude;
  }

  imu_update_attitude(gravity_valid);
}

#ifdef PIO_UNIT_TESTING
void imu_test_attitude_init() { imu_reset_attitude(); }

void imu_test_attitude_update() {
  // Isolated attitude tests supply gravity directly, bypassing the IMU stage.
  const float magnitude = vec3_magnitude(state.GEstG);
  const bool valid = float_is_finite(magnitude) && magnitude > 0.01f;
  if (valid)
    state.GEstG *= ACC_1G / magnitude;
  imu_update_attitude(valid);
}
#endif
