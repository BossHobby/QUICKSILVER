#include "mock_helpers.h"
#include "mock_outputs.h"
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "control/control.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/wing/airspeed.h"
#include "control/wing/control.h"
#include "control/wing/navigation.h"
#include "core/failloop.h"
#include "core/flash.h"
#include "core/profile.h"
#include "driver/airspeed/airspeed.h"
#include "driver/fmc.h"
#include "driver/motor.h"
#include "driver/servo.h"
#include "driver/time.h"
#include "rx/crsf.h"
#include "util/util.h"

extern const profile_t default_profile;
extern void run_wing_safety_tests();
extern void run_wing_navigation_tests();
// Most tests check mixing, trim and launch with surfaces that follow the sticks
// one to one: no Manual expo and full elevon weights.
void wing_test_linear_surfaces() {
  profile_current_rates()->rate[RATE_MANUAL_EXPO] = {};
  for (uint32_t i = 0; i < MIXER_RULE_MAX; i++) {
    profile_mixer_rule_t *rule = &profile.mixer[i];
    if (rule->source == OUTPUT_SOURCE_ROLL || rule->source == OUTPUT_SOURCE_PITCH)
      rule->weight = rule->weight < 0 ? -100 : 100;
  }
}
void setUp() {
  profile_mutex_init();
  profile = default_profile;
  wing_test_linear_surfaces();
  state = {};
  flash_storage = {};
  flags = {};
  target = {};
  fault = FAILLOOP_NONE;
  pwm_rate = 0;
  time_test_set_us(1000000);
  flags.rx_ready = 1;
  profile.receiver.aux[AUX_PREARM].channel = RX_CHANNEL_ON;
  control_update_arming();
  control_update_arming();
  state.looptime = 0.001f;
  state.looptime_inverse = 1000.0f;
  state.GEstG.yaw = 1.0f;
  pid_init();
  wing_save_cancel(WING_SAVE_AUTOTRIM | WING_SAVE_CRUISE_SPEED);
  wing_airspeed_mark_saved();
  for (unsigned i = 0; i < 4; i++) {
    target.outputs[i].pin = (gpio_pins_t)(PIN_A0 + i);
    target.outputs[i].caps = OUTPUT_CAP_PWM | OUTPUT_CAP_DSHOT;
  }
  output_masks_update();
}
void tearDown() {}

static void pwm_motor() {
  profile.outputs[0].protocol = OUTPUT_PROTOCOL_PWM;
  output_masks_update();
  servo_init();
}
static void write_throttle(float value) {
  state.mixer_source[OUTPUT_SOURCE_THROTTLE] = value;
  output_apply_mixer_rules();
  output_scale_motors();
  output_write_values();
  output_write_all();
}
static void test_pwm_throttle_range_and_limit() {
  pwm_motor();
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
  flags.arm_state = 1;
  profile.motor.motor_limit = 100;
  write_throttle(0.0f);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
  write_throttle(0.5f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pwm_values[0]);
  write_throttle(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, pwm_values[0]);
  profile.motor.motor_limit = 50;
  write_throttle(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pwm_values[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, state.thrsum);
}
static void test_pwm_motor_stops_but_disarmed_surfaces_work() {
  pwm_motor();
  state.mixer_source[OUTPUT_SOURCE_ROLL] = 0.3f;
  write_throttle(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.3f, pwm_values[1]);
  flags.arm_state = 1;
  flags.failsafe_outputs_blocked = 1;
  write_throttle(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pwm_values[1]);
  flags.failsafe_outputs_blocked = 0;
  write_throttle(1.0f);
  output_stop_all();
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
}

static void test_level_tilt_moves_disarmed_surfaces_without_integral() {
  pwm_motor();
  state.aux_active = 1U << AUX_LEVELMODE;
  state.GEstG.pitch = 0.5f;
  state.GEstG.yaw = 0.8660254f;
  for (int i = 0; i < 20; i++) {
    control();
  }
  TEST_ASSERT_FALSE(flags.arm_state);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_i_term.pitch);
  TEST_ASSERT_LESS_THAN_FLOAT(-0.6f, pwm_values[1]);
  TEST_ASSERT_LESS_THAN_FLOAT(-0.6f, pwm_values[2]);
}
static float roll_feedforward() {
  return state.pidoutput.roll - state.pid_p_term.roll - state.pid_i_term.roll - state.pid_d_term.roll;
}
static void test_pid_gains_follow_airspeed() {
  state.setpoint.roll = 0.1f;
  state.error.roll = 0.1f;
  state.airspeed = profile.navigation.cruise_speed;
  pid_calc();
  const float cruise_p = state.pid_p_term.roll;
  const float cruise_ff = roll_feedforward();

  // At 1 / 1.25 of cruise airspeed the surfaces have 1 / 1.5625 of the authority.
  state.airspeed = profile.navigation.cruise_speed / 1.25f;
  pid_calc();
  TEST_ASSERT_FLOAT_WITHIN(0.001f * cruise_p, 1.5625f * cruise_p, state.pid_p_term.roll);
  TEST_ASSERT_FLOAT_WITHIN(0.001f * cruise_ff, 1.25f * cruise_ff, roll_feedforward());
}
static void test_pwm_shared_rate_validation() {
  servo_init();
  TEST_ASSERT_EQUAL(50, pwm_rate);
  profile.servo.pwm_rate_hz = 334;
  pwm_rate = 0;
  servo_init();
  TEST_ASSERT_EQUAL(FAILLOOP_OUTPUT, fault);
  TEST_ASSERT_EQUAL(0, pwm_rate);
  profile.servo.pwm_rate_hz = 333;
  fault = FAILLOOP_NONE;
  servo_init();
  TEST_ASSERT_EQUAL(FAILLOOP_NONE, fault);
  TEST_ASSERT_EQUAL(333, pwm_rate);
  profile.servo.pwm_rate_hz = 0;
  servo_init();
  TEST_ASSERT_EQUAL(FAILLOOP_OUTPUT, fault);
}
static void arm() {
  state.aux_active = (1U << AUX_ARMING) | (1U << AUX_PREARM);
  control();
  TEST_ASSERT_TRUE(flags.arm_state);
}
static void fly_throttle(float throttle, float seconds) {
  state.rx_filtered.throttle = throttle / 1.0526316f + 0.05f;
  for (int i = 0; i < (int)(seconds / state.looptime); i++)
    control();
}
static void test_throttle_model_estimates_airspeed_from_throttle_and_climb() {
  const float cruise = profile.navigation.cruise_throttle;
  const float cruise_speed = profile.navigation.cruise_speed;
  arm();
  state.looptime = 0.01f;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.airspeed);
  fly_throttle(cruise, 1.0f);
  TEST_ASSERT_TRUE(flags.in_air);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, cruise_speed, state.airspeed);

  // Three quarters of the level throttle is about sqrt(3 / 4) of cruise
  // airspeed, after the airspeed has had time to settle.
  fly_throttle(cruise * 0.75f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(0.75f, cruise_speed, state.airspeed);
  fly_throttle(cruise * 0.75f, 20.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, cruise_speed * sqrtf(0.75f), state.airspeed);

  // Climb throttle holds cruise airspeed; attitude pitch is positive nose-down.
  state.attitude.pitch = -10.0f * DEGTORAD;
  fly_throttle(cruise + 10.0f * WING_THROTTLE_PER_CLIMB_DEG, 20.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, cruise_speed, state.airspeed);

  // An idle glide is bounded by the model's slow limit.
  state.attitude.pitch = 0.0f;
  fly_throttle(0.0f, 20.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, cruise_speed / 1.25f, state.airspeed);

  state.aux_active &= ~(1U << AUX_ARMING);
  control();
  TEST_ASSERT_FALSE(flags.arm_state);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.airspeed);
}
static uint16_t crsf_airspeed_reading() {
  uint8_t frame[CRSF_FRAME_SIZE_MAX] = {};
  TEST_ASSERT_EQUAL_UINT32(6U, crsf_tlm_frame_airspeed(frame));
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_AIRSPEED, frame[2]);
  return (uint16_t)(frame[3] << 8 | frame[4]);
}
static void test_crsf_airspeed_reports_state_airspeed() {
  TEST_ASSERT_EQUAL_UINT16(0, crsf_airspeed_reading());

  // 0.1 km/h, as on the OSD.
  state.airspeed = 12.0f;
  TEST_ASSERT_EQUAL_UINT16(432, crsf_airspeed_reading());
}
extern void airspeed_test_sample(float pressure, uint32_t timestamp_ms, float zero = 0.0f, airspeed_zero_t zero_status = AIRSPEED_ZERO_STORED);
static float dynamic_pressure(float airspeed) {
  return 0.5f * 1.225f * airspeed * airspeed;
}
// Advances time per loop with a 50 Hz sensor sample, as IO publishes them.
static void fly_pressure(float throttle, float pressure, float seconds) {
  state.rx_filtered.throttle = throttle / 1.0526316f + 0.05f;
  const int loops = (int)(seconds / state.looptime);
  const int sample_loops = MAX((int)(0.02f / state.looptime), 1);
  for (int i = 0; i < loops; i++) {
    time_test_advance_us((uint32_t)(state.looptime * 1e6f));
    if (i % sample_loops == 0)
      airspeed_test_sample(pressure, time_millis());
    control();
  }
}
// setUp restarts the clock; a sample stamped at boot stays stale for later tests.
static void leave_airspeed_sensor_stale() {
  airspeed_test_sample(0.0f, 0);
  control();
}
static void test_measured_airspeed_waits_for_the_wind_airspeed() {
  const float cruise = profile.navigation.cruise_throttle;
  profile.navigation.cruise_speed = 15.0f;
  profile.wing.airspeed_use = 1;
  state.looptime = 0.01f;

  // On the ground the airspeed stays zero, so gains apply as tuned; the
  // sensor's own reading shows.
  fly_pressure(0.0f, dynamic_pressure(12.0f), 0.5f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.airspeed);
  TEST_ASSERT_TRUE(flags.pitot_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 12.0f, state.pitot_airspeed);

  // In flight nothing has shown the sensor right yet: the throttle model
  // stands, however long the sensor reads.
  state.rx_filtered.throttle = 0.0f;
  arm();
  fly_pressure(cruise, dynamic_pressure(20.0f), 10.0f);
  TEST_ASSERT_TRUE(flags.in_air);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 20.0f, state.pitot_airspeed);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 15.0f, state.airspeed);
  leave_airspeed_sensor_stale();
}
static void test_unused_airspeed_sensor_is_published_only() {
  const float cruise = profile.navigation.cruise_throttle;
  profile.navigation.cruise_speed = 15.0f;
  state.looptime = 0.01f;

  arm();
  fly_pressure(cruise, dynamic_pressure(20.0f), 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 20.0f, state.pitot_airspeed);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 15.0f, state.airspeed);
  leave_airspeed_sensor_stale();
}
static vec3_t turn_setpoint_change(float roll) {
  state.attitude.roll = roll;
  state.GEstG = {{fastsin(roll), 0.0f, fastcos(roll)}};
  profile.wing.turn_coordination = 0;
  control();
  const vec3_t uncoordinated = state.setpoint;
  profile.wing.turn_coordination = 1;
  control();
  return state.setpoint - uncoordinated;
}
static void test_level_turn_coordination_adds_turn_rates() {
  arm();
  fly_throttle(profile.navigation.cruise_throttle, 0.01f);
  state.aux_active |= 1U << AUX_LEVELMODE;

  // g * tan(30 deg) / 15 m/s about earth-up: nose up and yaw into the turn.
  const float turn_rate = 9.80665f * tanf(30.0f * DEGTORAD) / profile.navigation.cruise_speed;
  const vec3_t right = turn_setpoint_change(30.0f * DEGTORAD);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.0f, right.roll);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, -turn_rate * 0.5f, right.pitch);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, turn_rate * 0.8660254f, right.yaw);

  const vec3_t left = turn_setpoint_change(-30.0f * DEGTORAD);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, -turn_rate * 0.5f, left.pitch);
  TEST_ASSERT_FLOAT_WITHIN(0.002f, -turn_rate * 0.8660254f, left.yaw);

  // At 1 / 1.2 of cruise airspeed the same bank turns 1.2 times faster.
  state.looptime = 0.01f;
  fly_throttle(profile.navigation.cruise_throttle / 1.44f, 20.0f);
  const vec3_t slow = turn_setpoint_change(30.0f * DEGTORAD);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 1.2f * right.pitch, slow.pitch);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 1.2f * right.yaw, slow.yaw);

  // Beyond the fade the turn is no longer a coordinated level turn.
  const vec3_t knife_edge = turn_setpoint_change(85.0f * DEGTORAD);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, knife_edge.pitch);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, knife_edge.yaw);
}
static void test_turn_coordination_waits_for_flight() {
  state.aux_active = 1U << AUX_LEVELMODE;
  const vec3_t change = turn_setpoint_change(30.0f * DEGTORAD);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, change.pitch);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, change.yaw);
}
static void test_navigation_always_coordinates_turns() {
  arm();
  fly_throttle(profile.navigation.cruise_throttle, 0.01f);
  profile.wing.turn_coordination = 0;
  state.wing_nav_state = WING_NAV_LOITER;
  wing_nav_command = {.roll = 30.0f * DEGTORAD, .pitch = 0.0f, .throttle = profile.navigation.cruise_throttle};
  state.attitude.roll = 30.0f * DEGTORAD;
  state.GEstG = {{0.5f, 0.0f, 0.8660254f}};
  control();
  const float turn_rate = 9.80665f * tanf(30.0f * DEGTORAD) / profile.navigation.cruise_speed;
  TEST_ASSERT_FLOAT_WITHIN(0.002f, turn_rate * 0.8660254f, state.setpoint.yaw);
}
// Fly at cruise throttle for the given time at a constant bank and airspeed
// in a steady wind, with 10 Hz GPS velocity.
static float gps_glitch_north = 0.0f; // added to the next GPS fix only
static void fly_gps(float bank, float airspeed, float wind_north, float wind_east, float seconds) {
  const float turn_rate = bank == 0.0f ? 0.0f : 9.80665f * tanf(bank) / airspeed;
  // Heading from elapsed time rather than summed steps, wrapped between calls,
  // so float resolution does not bias the simulated turn.
  static float start_heading = 0.0f;
  const int loops = (int)(seconds / state.looptime);
  state.attitude.roll = bank;
  state.GEstG = {{sinf(bank), 0.0f, cosf(bank)}};
  state.gyro = {{0.0f, -turn_rate * sinf(bank), turn_rate * cosf(bank)}};
  state.gps_health.lock = true;
  state.rx_filtered.throttle = profile.navigation.cruise_throttle / 1.0526316f + 0.05f;
  for (int i = 0; i < loops; i++) {
    time_test_advance_us((uint32_t)(state.looptime * 1e6f));
    if (i % (int)(0.1f / state.looptime) == 0) {
      const float heading = start_heading + turn_rate * (i + 1) * state.looptime;
      state.gps_velocity.north = airspeed * cosf(heading) + wind_north + gps_glitch_north;
      gps_glitch_north = 0.0f;
      state.gps_velocity.east = airspeed * sinf(heading) + wind_east;
      state.gps_speed = vec2_magnitude(vec3_horizontal(state.gps_velocity));
      state.gps_last_update_ms = time_millis();
    }
    control();
  }
  start_heading = fmodf(start_heading + turn_rate * loops * state.looptime, 2.0f * M_PI_F);
}
// A half loop reverses the nose while steep pitch pauses the heading
// integration. The kept wind must go on giving the airspeed, not read the
// reversed flight as flying backward.
static void test_wind_gives_airspeed_after_half_loop() {
  state.looptime = 0.002f;
  arm();
  fly_gps(30.0f * DEGTORAD, 15.0f, 5.0f, -3.0f, 30.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  const float heading = atan2f(state.gps_velocity.east + 3.0f, state.gps_velocity.north - 5.0f) + M_PI_F;

  state.attitude.roll = 0.0f;
  state.GEstG = {{0.0f, 0.0f, 1.0f}};
  state.gyro = {};
  const int fix_loops = (int)(0.1f / state.looptime);
  for (int i = 0; i < 3000; i++) {
    // One second over the top, then level on the opposite heading.
    state.attitude.pitch = i < 500 ? -80.0f * DEGTORAD : 0.0f;
    time_test_advance_us((uint32_t)(state.looptime * 1e6f));
    if (i % fix_loops == 0) {
      if (i >= 500) {
        state.gps_velocity.north = 15.0f * cosf(heading) + 5.0f;
        state.gps_velocity.east = 15.0f * sinf(heading) - 3.0f;
        state.gps_speed = vec2_magnitude(vec3_horizontal(state.gps_velocity));
      }
      state.gps_last_update_ms = time_millis();
    }
    control();
    if (i >= 500) {
      TEST_ASSERT_TRUE(flags.wind_valid);
      TEST_ASSERT_FLOAT_WITHIN(1.0f, 15.0f, state.airspeed);
    }
  }
  TEST_ASSERT_FLOAT_WITHIN(0.6f, 5.0f, state.wind_speed.north);
  TEST_ASSERT_FLOAT_WITHIN(0.6f, -3.0f, state.wind_speed.east);
}

static void test_airspeed_follows_gps_and_wind_once_turns_show_the_wind() {
  state.looptime = 0.002f;
  arm();
  // Straight flight cannot tell wind from airspeed: the throttle model stands.
  fly_gps(0.0f, 11.0f, 6.0f, -4.0f, 30.0f);
  TEST_ASSERT_FALSE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, state.airspeed);

  // Turning shows the wind: the wing flies slower than the throttle model
  // can show. Sinking, so this flight does not teach the cruise speed.
  state.velocity.up = -2.0f;
  fly_gps(30.0f * DEGTORAD, 11.0f, 6.0f, -4.0f, 30.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 11.0f, state.airspeed);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 6.0f, state.wind_speed.north);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, -4.0f, state.wind_speed.east);

  // Straight again, the wind is known: a gust shows as airspeed.
  fly_gps(0.0f, 14.0f, 6.0f, -4.0f, 5.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 14.0f, state.airspeed);

  // Without GPS velocity the throttle model takes over again.
  state.gps_health.lock = false;
  control();
  TEST_ASSERT_FALSE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, state.airspeed);
}
// Land and disarm; the wing stops, so the ground maintenance thread persists pending saves.
static void land() {
  state.gps_speed = 0.0f;
  state.gps_velocity = {};
  state.rx_filtered.throttle = 0.0f;
  state.aux_active &= ~(1U << AUX_ARMING);
  control();
  control();
  wing_save_update();
  TEST_ASSERT_FALSE(flags.in_air);
}
static void test_cruise_speed_holds_through_a_flight_and_moves_half_way_once_landed() {
  profile_t initial = profile;
  fmc_write_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&initial, sizeof(initial));
  state.looptime = 0.002f;
  arm();
  // Straight flight in wind shows ground speed only and teaches nothing.
  fly_gps(0.0f, 20.0f, 6.0f, -4.0f, 30.0f);
  TEST_ASSERT_TRUE(flags.in_air);
  // Turns show the wind and with it the airspeed; the cruise speed keeps
  // through the flight, as the reference of gains and the climb limit.
  fly_gps(30.0f * DEGTORAD, 20.0f, 6.0f, -4.0f, 120.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 20.0f, state.airspeed);
  TEST_ASSERT_EQUAL_FLOAT(15.0f, profile.navigation.cruise_speed);

  // Disarming updates the profile without Flight touching flash; the ground
  // maintenance thread persists it once the wing stops.
  state.gps_speed = 0.0f;
  state.gps_velocity = {};
  state.rx_filtered.throttle = 0.0f;
  state.aux_active &= ~(1U << AUX_ARMING);
  control();
  control();
  TEST_ASSERT_FALSE(flags.in_air);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 17.5f, profile.navigation.cruise_speed);
  profile_t saved = {};
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_FLOAT(15.0f, saved.navigation.cruise_speed);
  wing_save_update();
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_FLOAT(profile.navigation.cruise_speed, saved.navigation.cruise_speed);
}
static constexpr float KPH = 1.0f / 3.6f;
static void test_cruise_speed_converges_over_flights() {
  state.looptime = 0.002f;
  // Sub-0.5 m/s steps accumulate across flights and persist once >= 0.5 m/s.
  profile_t initial = profile;
  fmc_write_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&initial, sizeof(initial));
  arm();
  fly_gps(15.0f * DEGTORAD, 15.8f, 0.0f, 0.0f, 30.0f);
  land();
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 15.4f, profile.navigation.cruise_speed);
  profile_t saved = {};
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_FLOAT(15.0f, saved.navigation.cruise_speed);
  arm();
  fly_gps(15.0f * DEGTORAD, 15.8f, 0.0f, 0.0f, 30.0f);
  land();
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 15.6f, profile.navigation.cruise_speed);
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 15.6f, saved.navigation.cruise_speed);

  // 126 km/h from the learned reference, in gentle 15 degree turns.
  for (int flight = 0; flight < 5; flight++) {
    arm();
    fly_gps(15.0f * DEGTORAD, 126.0f * KPH, 4.0f, 2.0f, 120.0f);
    land();
  }
  TEST_ASSERT_FLOAT_WITHIN(3.0f * KPH, 126.0f * KPH, profile.navigation.cruise_speed);
}
static void test_cruise_speed_learns_only_level_near_cruise() {
  state.looptime = 0.002f;
  arm();
  // Climbing steeply at cruise throttle, the throttle model pins its speed
  // estimate at the slow limit and cannot convert airspeed to cruise speed.
  state.attitude.pitch = -30.0f * DEGTORAD;
  fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 0.0f, 60.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  // Level in pitch but climbing, its climb share is no better.
  state.attitude.pitch = 0.0f;
  state.velocity.up = 2.0f;
  fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 0.0f, 60.0f);
  land();
  TEST_ASSERT_EQUAL_FLOAT(15.0f, profile.navigation.cruise_speed);
}
static void test_cruise_speed_needs_ten_seconds_of_measurements() {
  state.looptime = 0.002f;
  arm();
  // The wind shows after a quarter turn; too little of the flight is left.
  fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 0.0f, 12.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  land();
  TEST_ASSERT_EQUAL_FLOAT(15.0f, profile.navigation.cruise_speed);
}
static void test_cruise_speed_stays_accurate_through_long_loiter() {
  state.looptime = 0.002f;
  arm();
  // Ten minutes of circling turns the plane through about a hundred circles.
  fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 1.0f, 600.0f);
  land();
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 17.5f, profile.navigation.cruise_speed);
}
static void test_cruise_speed_ignores_gps_glitch_and_stays_in_range() {
  state.looptime = 0.002f;
  arm();
  // Corrupted fixes are rejected across the nose and slewed along it.
  for (int i = 0; i < 20; i++) {
    gps_glitch_north = 15.0f;
    fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 0.0f, 0.5f);
    fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 0.0f, 10.0f);
  }
  land();
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 17.5f, profile.navigation.cruise_speed);

  // The learned value stays within the range a user can set, 180 km/h.
  for (int flight = 0; flight < 3; flight++) {
    arm();
    fly_gps(30.0f * DEGTORAD, 70.0f, 0.0f, 0.0f, 60.0f);
    land();
  }
  TEST_ASSERT_EQUAL_FLOAT(50.0f, profile.navigation.cruise_speed);
}
// Circle at 20 m/s in wind with a pitot that reads the given airspeed.
static void fly_gps_pressure(float pitot_airspeed, float seconds) {
  for (int i = 0; i < (int)(seconds / 0.1f); i++) {
    airspeed_test_sample(dynamic_pressure(pitot_airspeed), time_millis());
    fly_gps(30.0f * DEGTORAD, 20.0f, 3.0f, 0.0f, 0.1f);
  }
}
static float stored_pitot_zero() {
  return flash_storage.airspeed_zero / AIRSPEED_ZERO_SCALE;
}
static void test_first_pitot_zero_is_stored_and_later_ones_only_warn() {
  state.looptime = 0.01f;
  target_info.airspeed_id = AIRSPEED_SENSOR_MS4525;

  // The first zero the detected sensor measures goes to the board's storage,
  // and the ground maintenance thread writes it to flash.
  airspeed_test_sample(0.0f, time_millis(), 12.0f, AIRSPEED_ZERO_MEASURED);
  control();
  wing_save_update();
  TEST_ASSERT_EQUAL_FLOAT(12.0f, stored_pitot_zero());
  TEST_ASSERT_EQUAL_UINT8(AIRSPEED_SENSOR_MS4525, flash_storage.airspeed_zero_sensor);
  flash_storage_t saved;
  fmc_read_buf(FLASH_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_INT16(flash_storage.airspeed_zero, saved.airspeed_zero);
  TEST_ASSERT_EQUAL_UINT8(AIRSPEED_SENSOR_MS4525, saved.airspeed_zero_sensor);
  TEST_ASSERT_FALSE(flags.pitot_zero_mismatch);

  // A still reading away from it warns until the wing is armed and leaves it.
  airspeed_test_sample(dynamic_pressure(5.0f), time_millis(), 12.0f, AIRSPEED_ZERO_MISMATCH);
  control();
  TEST_ASSERT_EQUAL_FLOAT(12.0f, stored_pitot_zero());
  TEST_ASSERT_TRUE(flags.pitot_zero_mismatch);

  // The zero a boot flies with, near the stored one, is that boot's only.
  arm();
  airspeed_test_sample(dynamic_pressure(5.0f), time_millis(), 14.0f);
  control();
  TEST_ASSERT_FALSE(flags.pitot_zero_mismatch);
  TEST_ASSERT_EQUAL_FLOAT(12.0f, stored_pitot_zero());
  land();

  // Cleared by the calibration command, it waits for a freshly measured zero: the offset in
  // use until then is the one being replaced.
  flash_storage.airspeed_zero_sensor = AIRSPEED_SENSOR_NONE;
  airspeed_test_sample(0.0f, time_millis(), 12.0f);
  control();
  TEST_ASSERT_EQUAL_UINT8(AIRSPEED_SENSOR_NONE, flash_storage.airspeed_zero_sensor);
  airspeed_test_sample(0.0f, time_millis(), 9.0f, AIRSPEED_ZERO_MEASURED);
  control();
  TEST_ASSERT_EQUAL_FLOAT(9.0f, stored_pitot_zero());
  TEST_ASSERT_EQUAL_UINT8(AIRSPEED_SENSOR_MS4525, flash_storage.airspeed_zero_sensor);

  // Another sensor type measures its own.
  target_info.airspeed_id = AIRSPEED_SENSOR_DLVR;
  airspeed_test_sample(0.0f, time_millis(), -3.0f, AIRSPEED_ZERO_MEASURED);
  control();
  TEST_ASSERT_EQUAL_FLOAT(-3.0f, stored_pitot_zero());
  TEST_ASSERT_EQUAL_UINT8(AIRSPEED_SENSOR_DLVR, flash_storage.airspeed_zero_sensor);
  target_info.airspeed_id = AIRSPEED_SENSOR_NONE;
  leave_airspeed_sensor_stale();
}
static void test_measured_airspeed_leads_while_it_agrees_with_the_wind_airspeed() {
  state.looptime = 0.002f;
  profile.wing.airspeed_use = 1;
  arm();
  // Turns show the wind and the sensor agrees with its airspeed.
  fly_gps_pressure(21.0f, 20.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);

  // A blocked tube reads a stalled wing: the wind airspeed takes over.
  fly_gps_pressure(1.0f, 2.0f);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);
  fly_gps_pressure(1.0f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 1.0f, state.pitot_airspeed);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, state.airspeed);

  // Cleared, the sensor leads again once it has agreed for a while.
  fly_gps_pressure(21.0f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, state.airspeed);
  TEST_ASSERT_TRUE(state.airspeed != state.pitot_airspeed);
  fly_gps_pressure(21.0f, 2.0f);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);

  // Trusted, it carries on without GPS velocity to compare with.
  state.gps_health.lock = false;
  fly_pressure(profile.navigation.cruise_throttle, dynamic_pressure(17.0f), 2.0f);
  TEST_ASSERT_FALSE(flags.wind_valid);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);

  // A dropout returns to the throttle model, and the sensor has to earn its
  // place again.
  for (int i = 0; i < 300; i++) {
    time_test_advance_us(2000);
    control();
  }
  TEST_ASSERT_FALSE(flags.pitot_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 15.0f, state.airspeed);
  fly_pressure(profile.navigation.cruise_throttle, dynamic_pressure(17.0f), 5.0f);
  TEST_ASSERT_TRUE(flags.pitot_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 15.0f, state.airspeed);
  leave_airspeed_sensor_stale();
}
// Straight in the wind of fly_gps_pressure, with the pitot's raw pressure.
static void fly_straight_pressure(float pressure, float airspeed, float seconds) {
  for (int i = 0; i < (int)(seconds / 0.1f); i++) {
    airspeed_test_sample(pressure, time_millis());
    fly_gps(0.0f, airspeed, 3.0f, 0.0f, 0.1f);
  }
}
static void test_wind_airspeed_judges_the_sensor_only_after_a_recent_turn() {
  state.looptime = 0.002f;
  profile.wing.airspeed_use = 1;
  arm();
  fly_gps_pressure(20.0f, 20.0f);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);

  // Climbed out of the turn's altitude, more wind on the tail reads as
  // airspeed to the estimate, which keeps the wind it turned in; the sensor
  // stays.
  state.altitude += 50.0f;
  fly_straight_pressure(dynamic_pressure(20.0f), 28.0f, 10.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, state.airspeed);

  // A wrong sensor is found out by the next turn.
  fly_gps_pressure(10.0f, 20.0f);
  TEST_ASSERT_TRUE(state.airspeed != state.pitot_airspeed);
  land();
  leave_airspeed_sensor_stale();
}
static void test_trusted_sensor_gives_way_to_a_failed_tube_without_a_turn() {
  state.looptime = 0.002f;
  profile.wing.airspeed_use = 1;
  state.accel = {{0.0f, 0.0f, 1.0f}};
  // Off, sealed in a climb, and sealed in a descent, which reads backward.
  const float failed[] = {dynamic_pressure(3.0f), dynamic_pressure(35.0f), -dynamic_pressure(20.0f)};
  for (const float pressure : failed) {
    arm();
    fly_gps_pressure(20.0f, 20.0f);
    TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);
    state.altitude += 50.0f;
    fly_straight_pressure(pressure, 20.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);
    fly_straight_pressure(pressure, 20.0f, 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, state.airspeed);
    land();
  }
  // Slow flight the wing can carry keeps the sensor.
  arm();
  fly_gps_pressure(20.0f, 20.0f);
  state.altitude += 50.0f;
  fly_straight_pressure(dynamic_pressure(9.0f), 20.0f, 5.0f);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);
  land();
  state.accel = {};
  leave_airspeed_sensor_stale();
}
static void test_cruise_speed_not_learned_with_airspeed_sensor() {
  state.looptime = 0.002f;
  profile.wing.airspeed_use = 1;
  arm();
  // The pitot reads 10% low; turns would fold that error into cruise speed.
  fly_gps_pressure(18.0f, 60.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_EQUAL_FLOAT(state.pitot_airspeed, state.airspeed);
  land();
  TEST_ASSERT_EQUAL_FLOAT(15.0f, profile.navigation.cruise_speed);
  leave_airspeed_sensor_stale();
}
static void test_cruise_speed_learned_beside_unused_airspeed_sensor() {
  state.looptime = 0.002f;
  arm();
  fly_gps_pressure(18.0f, 600.0f);
  land();
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 17.5f, profile.navigation.cruise_speed);
  leave_airspeed_sensor_stale();
}
static void test_pitot_scale_follows_the_wind_airspeed() {
  state.looptime = 0.002f;
  arm();
  // Before turns show the wind the sensor reads as stored.
  fly_gps_pressure(18.0f, 3.0f);
  TEST_ASSERT_FALSE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 18.0f, state.pitot_airspeed);

  // The scale applies as the flight shows it and is stored once landed.
  fly_gps_pressure(18.0f, 600.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 20.0f, state.pitot_airspeed);
  land();
  const float scale = (20.0f * 20.0f) / (18.0f * 18.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, scale, profile.wing.airspeed_scale);

  // The next flight starts from the stored scale.
  arm();
  fly_gps_pressure(18.0f, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 20.0f, state.pitot_airspeed);
  land();

  // A blocked tube or a sensor off by more than the limits correct teaches
  // nothing.
  profile.wing.airspeed_scale = 1.0f;
  arm();
  fly_gps_pressure(8.0f, 600.0f);
  land();
  TEST_ASSERT_EQUAL_FLOAT(1.0f, profile.wing.airspeed_scale);
  leave_airspeed_sensor_stale();
}
static void test_gliding_retains_airborne_state_and_motor_cutoff() {
  arm();
  state.rx_filtered.throttle = 0.5f;
  control();
  TEST_ASSERT_TRUE(flags.in_air);
  TEST_ASSERT_FALSE(flags.on_ground);
  state.rx_filtered.throttle = 0.0f;
  control();
  TEST_ASSERT_TRUE(flags.in_air);
  TEST_ASSERT_FALSE(flags.on_ground);
  TEST_ASSERT_EQUAL_FLOAT(MOTOR_OFF, state.output[0]);
  state.aux_active = 0;
  control();
  TEST_ASSERT_FALSE(flags.in_air);
  TEST_ASSERT_TRUE(flags.on_ground);
}
// The switch is turned on while armed.
static void start_autotrim() {
  state.aux_active &= ~(1U << AUX_AUTOTRIM);
  control();
  state.aux_active |= (1U << AUX_AUTOTRIM);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);
}

// In Manual the capture applies once the held sticks center.
static void finish_autotrim() {
  time_test_advance_us(2000000);
  control();
  if (state.wing_autotrim_state == WING_AUTOTRIM_CENTER_STICKS) {
    state.rx_filtered.roll = 0.0f;
    state.rx_filtered.pitch = 0.0f;
    state.rx_filtered.yaw = 0.0f;
    control();
  }
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
}

static void test_autotrim_requires_switch_and_averages_applied_surfaces_once() {
  arm();
  pwm_motor();
  profile.outputs[1].invert = true;
  profile.outputs[1].trim = 100;
  profile.outputs[1].min = -400;
  profile.outputs[3].trim = 20;
  state.rx_filtered.roll = 0.2f;
  state.rx_filtered.pitch = 0.1f;
  state.rx_filtered.yaw = -0.1f;
  control();
  time_test_advance_us(3000000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(100, profile.outputs[1].trim);
  start_autotrim(); // Applied elevons: -0.2, -0.1; rudder: -0.08.
  state.rx_filtered.roll = 0.4f;
  state.rx_filtered.pitch = 0.2f;
  time_test_advance_us(1999000);
  control(); // Applied elevons: -0.4 (limited), -0.2.
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(100, profile.outputs[1].trim);
  time_test_advance_us(1000);
  control();
  // The held sticks are the trim; applying it under them would double it.
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_CENTER_STICKS, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(100, profile.outputs[1].trim);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -0.4f, pwm_values[1]);
  time_test_advance_us(3000000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_CENTER_STICKS, state.wing_autotrim_state);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -0.4f, pwm_values[1]);
  state.rx_filtered = {};
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(-333, profile.outputs[1].trim);
  TEST_ASSERT_EQUAL_INT(-167, profile.outputs[2].trim);
  TEST_ASSERT_EQUAL_INT(-80, profile.outputs[3].trim);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[0].trim);
  control();
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -0.333f, pwm_values[1]);
  state.aux_active &= ~(1U << AUX_AUTOTRIM);
  control();
  TEST_ASSERT_EQUAL_INT(100, profile.outputs[1].trim);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[2].trim);
  TEST_ASSERT_EQUAL_INT(20, profile.outputs[3].trim);
  start_autotrim();
}

static void test_pid_integral_stays_on_its_surface_in_turns() {
  arm();
  flags.in_air = 1;
  profile.pid.pid_rates[0].ki = (vec3_t){{100.0f, 100.0f, 0.0f}};
  pid_rates_update();
  state.error = (vec3_t){{0.1f, 0.1f, 0.0f}};
  for (unsigned i = 0; i < 1000; i++)
    pid_calc();
  const vec3_t trim = state.pid_i_term;
  TEST_ASSERT_TRUE(trim.roll > 0.1f);

  // A banked turn pitches and yaws the body; the trims stay with their surfaces.
  profile.pid.pid_rates[0].ki = {};
  pid_rates_update();
  state.error = {};
  state.gyro_delta_angle = (vec3_t){{0.0f, 0.3f * state.looptime, 0.6f * state.looptime}};
  for (unsigned i = 0; i < 5000; i++)
    pid_calc();
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, trim.roll, state.pid_i_term.roll);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, trim.pitch, state.pid_i_term.pitch);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, state.pid_i_term.yaw);
}

// Roll integral after a second of this rate command and error, from a trim
// of 0.2 held before it.
static float roll_integral_after_command(float setpoint, float error) {
  arm();
  flags.in_air = 1;
  profile.pid.pid_rates[0].ki = (vec3_t){{100.0f, 100.0f, 0.0f}};
  profile.pid.pid_rates[0].kff = {}; // a saturated output would stop the integral by itself
  state.looptime = 0.000125f;
  state.looptime_autodetect = 125.0f;
  pid_init(); // the relax filter settles on the command within the second
  state.setpoint = {};
  state.error = (vec3_t){{0.1f, 0.0f, 0.0f}};
  for (unsigned i = 0; i < 20000 && state.pid_i_term.roll < 0.2f; i++)
    pid_calc();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.2f, state.pid_i_term.roll);
  state.setpoint.roll = setpoint;
  state.error.roll = error;
  for (float t = 0.0f; t < 1.0f; t += state.looptime)
    pid_calc();
  return state.pid_i_term.roll;
}

static void test_integral_does_not_grow_on_a_commanded_rate() {
  TEST_ASSERT_TRUE(roll_integral_after_command(0.0f, 0.05f) > 0.25f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.2f, roll_integral_after_command(120.0f * DEGTORAD, 0.05f));
}

static void test_integral_unwinds_on_a_commanded_rate() {
  TEST_ASSERT_TRUE(roll_integral_after_command(-120.0f * DEGTORAD, -0.05f) < 0.17f);
}

static void test_autotrim_captures_integral_correction_before_reset() {
  arm();
  state.aux_active |= (1U << AUX_ACROMODE);
  flags.in_air = 1;
  profile.pid.pid_rates[0].ki = (vec3_t){{100.0f, 100.0f, 100.0f}};
  pid_rates_update();
  state.error = (vec3_t){{0.05f, 0.1f, -0.075f}};
  for (unsigned i = 0; i < 1000; i++)
    pid_calc();
  profile.pid.pid_rates[0].ki = {};
  pid_rates_update();
  start_autotrim();
  const float before = pwm_values[1];
  TEST_ASSERT_TRUE(before > 0.1f);
  finish_autotrim();
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, before, pwm_values[1]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, state.pid_i_term.roll);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, state.pid_i_term.pitch);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, state.pid_i_term.yaw);

  control();
  TEST_ASSERT_FLOAT_WITHIN(0.001f, before, pwm_values[1]);
}

static void test_autotrim_cancel_during_capture_and_on_early_disarm() {
  arm();
  state.rx_filtered.roll = 0.2f;
  start_autotrim();
  time_test_advance_us(1000000);
  state.aux_active &= ~(1U << AUX_AUTOTRIM);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[1].trim);
  start_autotrim();
  state.aux_active &= ~(1U << AUX_ARMING);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[1].trim);
  time_test_advance_us(3000000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  // The switch is still on, but the next arm waits for it to be cycled.
  state.aux_active |= 1U << AUX_ARMING;
  control();
  time_test_advance_us(3000000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  start_autotrim();
}

static void test_autotrim_saves_on_disarm_with_switch_on() {
  arm();
  state.rx_filtered.roll = 0.2f;
  start_autotrim();
  finish_autotrim();
  // Armed, ground maintenance does not touch flash.
  wing_save_update();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
  state.aux_active &= ~(1U << AUX_ARMING);
  control();
  control();
  // Flight itself never writes flash; the ground maintenance thread does.
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
  state.gps_health.lock = 1;
  state.gps_speed = 10.0f; // A disarmed wing still gliding defers the save.
  wing_save_update();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
  state.gps_speed = 0.0f;
  wing_save_update();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVED, state.wing_autotrim_state);
  profile_t saved = {};
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_INT(200, saved.outputs[1].trim);
  TEST_ASSERT_EQUAL_INT(-200, saved.outputs[2].trim);
  // No repeated save while the switch remains on.
  profile.outputs[1].trim = 123;
  control();
  wing_save_update();
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_INT(200, saved.outputs[1].trim);
  state.aux_active &= ~(1U << AUX_AUTOTRIM);
  control();
  TEST_ASSERT_EQUAL_INT(123, profile.outputs[1].trim);
}

static void test_autotrim_failsafe_keeps_captured_trim() {
  arm();
  state.rx_filtered.roll = 0.2f;
  start_autotrim();
  finish_autotrim();
  flags.failsafe_signal_lost = 1;
  control();
  TEST_ASSERT_TRUE(flags.failsafe);
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(200, profile.outputs[1].trim);
}

static void test_autotrim_failsafe_cancels_capture() {
  arm();
  state.rx_filtered.roll = 0.2f;
  start_autotrim();
  flags.failsafe_signal_lost = 1;
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  time_test_advance_us(3000000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[1].trim);
}

static void test_autotrim_switch_off_on_disarm_cancels_without_saving() {
  profile_t saved = profile;
  saved.outputs[1].trim = 321;
  fmc_write_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  arm();
  state.rx_filtered.roll = 0.2f;
  start_autotrim();
  finish_autotrim();
  state.aux_active &= ~((1U << AUX_AUTOTRIM) | (1U << AUX_ARMING));
  control();
  wing_save_update();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[1].trim);
  fmc_read_buf(PROFILE_STORAGE_OFFSET + FMC_MAGIC_SIZE, (uint8_t *)&saved, sizeof(saved));
  TEST_ASSERT_EQUAL_INT(321, saved.outputs[1].trim);
}

static void test_autotrim_bounds_centers_and_excludes_throttle_mixes() {
  arm();
  pwm_motor();
  // A PWM throttle output must not be trimmed even with a roll mix attached.
  profile.mixer[6] = {.output_index = 0, .source = OUTPUT_SOURCE_ROLL, .weight = 10};
  output_masks_update();
  state.rx_filtered.roll = 0.8f;
  start_autotrim();
  finish_autotrim();
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[0].trim);
  TEST_ASSERT_EQUAL_INT(500, profile.outputs[1].trim);
  TEST_ASSERT_EQUAL_INT(-500, profile.outputs[2].trim);
}

static void test_autotrim_waits_for_steady_flight() {
  arm();
  state.rx_filtered.roll = 0.2f;
  state.aux_active |= (1U << AUX_AUTOTRIM);
  state.gyro.pitch = 1.0f;
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);
  time_test_advance_us(3000000);
  control(); // Rotating: no capture.
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);

  state.gyro.pitch = 0.0f;
  control();
  time_test_advance_us(1999000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);
  time_test_advance_us(1000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_CENTER_STICKS, state.wing_autotrim_state);
  state.rx_filtered.roll = 0.0f;
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_SAVE_PENDING, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(200, profile.outputs[1].trim);
}

static void test_autotrim_leaves_channel_mixes_out_of_trim() {
  arm();
  // Flaperon with flaps up at -30%, cancelled by the existing trim.
  profile.mixer[6] = {.output_index = 1, .source = OUTPUT_SOURCE_RX_CHANNEL, .source_index = 5, .weight = 30};
  output_masks_update();
  state.rx_channels[5] = 0;
  profile.outputs[1].trim = 300;
  state.rx_filtered.roll = 0.2f;
  start_autotrim();
  const float held = pwm_values[1];
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.2f, held);
  finish_autotrim();
  TEST_ASSERT_EQUAL_INT(500, profile.outputs[1].trim);

  // With the sticks released the flaps still need their offset.
  state.rx_filtered = {};
  control();
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, held, pwm_values[1]);
}

static void test_autotrim_ignores_turns_and_stabilized_stick_input() {
  arm();
  state.aux_active |= 1U << AUX_ACROMODE;
  start_autotrim();

  state.gyro.yaw = 25.0f * DEGTORAD;
  control();
  time_test_advance_us(3000000);
  control(); // Turning: no capture.
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);

  state.gyro.yaw = 0.0f;
  state.rx_filtered.roll = 0.2f;
  control();
  time_test_advance_us(3000000);
  control(); // Acro stick input: no capture.
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);

  state.rx_filtered.roll = 0.0f;
  control();
  finish_autotrim();
}

static void test_autotrim_switch_on_at_arming_must_be_cycled() {
  state.aux_active = 1U << AUX_PREARM;
  control(); // Disarmed with the switch off, as at boot.
  state.aux_active = (1U << AUX_ARMING) | (1U << AUX_PREARM) | (1U << AUX_AUTOTRIM);
  control();
  TEST_ASSERT_TRUE(flags.arm_state);
  state.rx_filtered.throttle = 0.5f;
  state.rx_filtered.roll = 0.2f; // Climbing out holding a correction.
  control();
  time_test_advance_us(3000000);
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_IDLE, state.wing_autotrim_state);
  TEST_ASSERT_EQUAL_INT(0, profile.outputs[1].trim);

  start_autotrim();
  finish_autotrim();
  TEST_ASSERT_EQUAL_INT(200, profile.outputs[1].trim);
}

static void test_autotrim_reports_missing_surfaces() {
  arm();
  for (unsigned i = 0; i < MIXER_RULE_MAX; i++) {
    if (profile.mixer[i].source != OUTPUT_SOURCE_THROTTLE)
      profile.mixer[i] = {};
  }
  output_masks_update();
  state.aux_active |= 1U << AUX_AUTOTRIM;
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_NO_SURFACE, state.wing_autotrim_state);
}

static void test_autotrim_captures_slow_nose_high_flight() {
  arm();
  state.rx_filtered.roll = 0.2f;
  state.aux_active |= 1U << AUX_AUTOTRIM;
  control();
  TEST_ASSERT_EQUAL(WING_AUTOTRIM_ACTIVE, state.wing_autotrim_state);

  // Hanging nose-high into a headwind: far from the accelerometer's level,
  // which may itself be miscalibrated.
  state.attitude.pitch = -25.0f * DEGTORAD;
  state.attitude.roll = 12.0f * DEGTORAD;
  finish_autotrim();
  TEST_ASSERT_EQUAL_INT(200, profile.outputs[1].trim);
}

static void test_failsafe_stops_surfaces_at_trimmed_center() {
  pwm_motor();
  profile.outputs[1].trim = 100;
  profile.outputs[2].invert = true;
  profile.outputs[2].trim = 50;
  profile.outputs[3].trim = 300;
  profile.outputs[3].max = 200;
  flags.failsafe_outputs_blocked = 1;
  write_throttle(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, pwm_values[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, pwm_values[1]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.05f, pwm_values[2]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.2f, pwm_values[3]);
}

static void test_wind_rejects_degraded_gps_and_survives_steep_pitch() {
  state.looptime = 0.002f;
  arm();
  fly_gps(30.0f * DEGTORAD, 15.0f, 5.0f, -3.0f, 30.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.4f, 5.0f, state.wind_speed.north);
  TEST_ASSERT_FLOAT_WITHIN(0.4f, -3.0f, state.wind_speed.east);

  // Degraded GPS speed accuracy or critical jamming must not be trusted.
  state.gps_speed_accuracy = 5.0f;
  control();
  TEST_ASSERT_FALSE(flags.wind_valid);
  state.gps_speed_accuracy = 0.0f;
  state.gps_health.jamming = GPS_JAMMING_CRITICAL;
  control();
  TEST_ASSERT_FALSE(flags.wind_valid);
  state.gps_health.jamming = GPS_JAMMING_OK;

  // Brief steep pitch pauses integration without discarding the wind vector.
  state.attitude.pitch = -80.0f * DEGTORAD;
  control();
  state.attitude.pitch = 0.0f;
  fly_gps(30.0f * DEGTORAD, 15.0f, 5.0f, -3.0f, 5.0f);
  TEST_ASSERT_TRUE(flags.wind_valid);
  TEST_ASSERT_FLOAT_WITHIN(0.6f, 5.0f, state.wind_speed.north);
  TEST_ASSERT_FLOAT_WITHIN(0.6f, -3.0f, state.wind_speed.east);

  // An explicitly disabled cruise_speed (0) is not overwritten on landing.
  profile.navigation.cruise_speed = 0.0f;
  land();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, profile.navigation.cruise_speed);
}

int main() {
  if (!test_storage_open()) return 1;
  UNITY_BEGIN();
  RUN_TEST(test_pwm_throttle_range_and_limit);
  RUN_TEST(test_pwm_motor_stops_but_disarmed_surfaces_work);
  RUN_TEST(test_level_tilt_moves_disarmed_surfaces_without_integral);
  RUN_TEST(test_pid_gains_follow_airspeed);
  RUN_TEST(test_pid_integral_stays_on_its_surface_in_turns);
  RUN_TEST(test_throttle_model_estimates_airspeed_from_throttle_and_climb);
  RUN_TEST(test_crsf_airspeed_reports_state_airspeed);
  RUN_TEST(test_measured_airspeed_waits_for_the_wind_airspeed);
  RUN_TEST(test_first_pitot_zero_is_stored_and_later_ones_only_warn);
  RUN_TEST(test_unused_airspeed_sensor_is_published_only);
  RUN_TEST(test_level_turn_coordination_adds_turn_rates);
  RUN_TEST(test_turn_coordination_waits_for_flight);
  RUN_TEST(test_navigation_always_coordinates_turns);
  RUN_TEST(test_airspeed_follows_gps_and_wind_once_turns_show_the_wind);
  RUN_TEST(test_cruise_speed_holds_through_a_flight_and_moves_half_way_once_landed);
  RUN_TEST(test_cruise_speed_converges_over_flights);
  RUN_TEST(test_cruise_speed_needs_ten_seconds_of_measurements);
  RUN_TEST(test_cruise_speed_learns_only_level_near_cruise);
  RUN_TEST(test_cruise_speed_stays_accurate_through_long_loiter);
  RUN_TEST(test_cruise_speed_ignores_gps_glitch_and_stays_in_range);
  RUN_TEST(test_measured_airspeed_leads_while_it_agrees_with_the_wind_airspeed);
  RUN_TEST(test_cruise_speed_not_learned_with_airspeed_sensor);
  RUN_TEST(test_cruise_speed_learned_beside_unused_airspeed_sensor);
  RUN_TEST(test_pitot_scale_follows_the_wind_airspeed);
  RUN_TEST(test_wind_airspeed_judges_the_sensor_only_after_a_recent_turn);
  RUN_TEST(test_trusted_sensor_gives_way_to_a_failed_tube_without_a_turn);
  RUN_TEST(test_pwm_shared_rate_validation);
  RUN_TEST(test_gliding_retains_airborne_state_and_motor_cutoff);
  RUN_TEST(test_autotrim_requires_switch_and_averages_applied_surfaces_once);
  RUN_TEST(test_integral_does_not_grow_on_a_commanded_rate);
  RUN_TEST(test_integral_unwinds_on_a_commanded_rate);
  RUN_TEST(test_autotrim_captures_integral_correction_before_reset);
  RUN_TEST(test_autotrim_cancel_during_capture_and_on_early_disarm);
  RUN_TEST(test_autotrim_saves_on_disarm_with_switch_on);
  RUN_TEST(test_autotrim_failsafe_keeps_captured_trim);
  RUN_TEST(test_autotrim_failsafe_cancels_capture);
  RUN_TEST(test_autotrim_switch_off_on_disarm_cancels_without_saving);
  RUN_TEST(test_autotrim_bounds_centers_and_excludes_throttle_mixes);
  RUN_TEST(test_autotrim_waits_for_steady_flight);
  RUN_TEST(test_autotrim_leaves_channel_mixes_out_of_trim);
  RUN_TEST(test_autotrim_ignores_turns_and_stabilized_stick_input);
  RUN_TEST(test_autotrim_switch_on_at_arming_must_be_cycled);
  RUN_TEST(test_autotrim_reports_missing_surfaces);
  RUN_TEST(test_autotrim_captures_slow_nose_high_flight);
  RUN_TEST(test_failsafe_stops_surfaces_at_trimmed_center);
  RUN_TEST(test_wind_rejects_degraded_gps_and_survives_steep_pitch);
  RUN_TEST(test_wind_gives_airspeed_after_half_loop);
  run_wing_safety_tests();
  run_wing_navigation_tests();
  const int result = UNITY_END();
  test_storage_close();
  return result;
}
