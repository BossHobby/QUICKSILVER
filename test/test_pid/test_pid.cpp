#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

// Include mock helpers
#include "mock_helpers.h"
#include "mock_outputs.h"

// Include the PID module
#include "control/control.h"
#include "control/angle_pid.h"
#ifdef VEHICLE_MULTI
#include "control/multi/motor.h"
#include "control/multi/turtle_mode.h"
#endif
#include "control/pid.h"
#include "core/profile.h"
#include "core/target.h"
#include "driver/motor.h"
#include "driver/time.h"
#include "util/util.h"

#ifdef VEHICLE_MULTI
extern void control_test_flight_mode(void);
extern float control_test_throttle_input(void);
extern float simulator_motor_values[MOTOR_PIN_MAX];
#endif

// Test fixtures
static void pid_setUp(void) {
  // Reset hardware mocks before each test
  mock_hardware_reset_all();

  // Initialize default profile values
  memset(&profile, 0, sizeof(profile));
  memset(&state, 0, sizeof(state));
  memset(&flags, 0, sizeof(flags));

  // Set reasonable defaults
  profile.pid.pid_rates[0].kp.roll = 1.0f;
  profile.pid.pid_rates[0].kp.pitch = 1.0f;
  profile.pid.pid_rates[0].kp.yaw = 1.0f;

  profile.pid.pid_rates[0].ki.roll = 0.5f;
  profile.pid.pid_rates[0].ki.pitch = 0.5f;
  profile.pid.pid_rates[0].ki.yaw = 0.5f;

  profile.pid.pid_rates[0].kd.roll = 0.1f;
  profile.pid.pid_rates[0].kd.pitch = 0.1f;
  profile.pid.pid_rates[0].kd.yaw = 0.1f;

  // Initialize voltage profile
  profile.voltage.pid_voltage_compensation = PID_VOLTAGE_COMPENSATION_NONE;

  // Initialize control state
  state.looptime = 0.000125f; // 8kHz
  state.looptime_inverse = 1.0f / state.looptime; // 8000Hz
  state.vbat_sag_filtered = 4.0f;
  state.lipo_cell_count = 1;
  state.airspeed = 0.0f; // no airspeed: wing gains apply as tuned

  // Initialize PID
  pid_init();
}


#ifdef VEHICLE_WING
void test_wing_rate_feedforward_tracks_target_while_disarmed() {
  pid_setUp();
  profile.pid.pid_rates[0] = {};
  profile.pid.pid_rates[0].kff = (vec3_t){{44.0f, 30.0f, 10.0f}};
  pid_rates_update();
  state.setpoint = (vec3_t){{1.0f, -0.5f, 0.2f}};
  state.gyro = state.setpoint;
  state.error = {};
  for (int i = 0; i < 100; i++) {
    pid_calc();
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.44f, state.pidoutput.roll);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.15f, state.pidoutput.pitch);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.02f, state.pidoutput.yaw);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_i_term.roll);

  state.setpoint = {};
  // Settle the shared I-term relax filter before the next test.
  for (int i = 0; i < 1000; i++) {
    pid_calc();
  }
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.roll);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.pitch);
}

void test_wing_rate_feedforward_profile_switch_and_limits() {
  pid_setUp();
  profile.pid.pid_rates[0] = {};
  profile.pid.pid_rates[0].kff = (vec3_t){{100, 100, 100}};
  pid_rates_update();
  state.setpoint = (vec3_t){{10, -10, 10}};
  pid_calc();
  // Wing surfaces use full travel on every axis.
  TEST_ASSERT_EQUAL_FLOAT(1.0f, state.pidoutput.roll);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, state.pidoutput.pitch);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, state.pidoutput.yaw);

  profile.pid.pid_rates[1] = {};
  profile.pid.pid_profile = PID_PROFILE_2;
  pid_rates_update();
  pid_calc();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.roll);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.pitch);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.yaw);
  state.setpoint = {};
  for (int i = 0; i < 1000; i++) {
    pid_calc();
  }
}
#endif

#ifdef VEHICLE_MULTI
void test_horizon_error_matches_setpoint(void) {
  for (int race = 0; race < 2; race++) {
    pid_setUp();
    profile.pid.small_angle.kp = profile.pid.big_angle.kp = 10.0f;
    profile.pid.small_angle.kd = profile.pid.big_angle.kd = 0.1f;
    state.aux_active = (1U << AUX_LEVELMODE) | (1U << AUX_HORIZON);
    if (race) {
      state.aux_active |= 1U << AUX_RACEMODE;
    }
    state.GEstG = (vec3_t){{0.1f, 0.2f, 0.9746794f}};
    state.gyro = (vec3_t){{0.3f, -0.2f, 0.0f}};
    state.angle_error = (vec3_t){0};
    angle_pid(0);
    angle_pid(1);
    control();
    TEST_ASSERT_GREATER_THAN_FLOAT(0.01f, fabsf(state.angle_error.roll));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, state.setpoint.roll - state.gyro.roll, state.error.roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, state.setpoint.pitch - state.gyro.pitch, state.error.pitch);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, state.setpoint.yaw - state.gyro.yaw, state.error.yaw);
  }
}

void test_multi_horizon_and_racemode_yaw_and_angle_reset(void) {
  const uint32_t modes[] = {
      (1U << AUX_LEVELMODE) | (1U << AUX_RACEMODE),
      (1U << AUX_LEVELMODE) | (1U << AUX_HORIZON),
      (1U << AUX_LEVELMODE) | (1U << AUX_RACEMODE) | (1U << AUX_HORIZON),
  };
  for (uint32_t mode : modes) {
    for (int inverted = 0; inverted < 2; inverted++) {
      pid_setUp();
      profile.rate.rates[0].mode = RATE_MODE_SILVERWARE;
      profile.rate.level_max_angle = 65.0f;
      profile.rate.rates[0].rate[SILVERWARE_MAX_RATE] = {{360.0f, 360.0f, 360.0f}};
      profile.pid.small_angle.kp = profile.pid.big_angle.kp = 10.0f;
      state.aux_active = mode;
      state.rx_filtered = {{0.2f, 0.1f, 0.5f, 0.4f}};
      state.gyro = {{0.1f, -0.2f, 0.3f}};
      state.GEstG = inverted ? (vec3_t){{0.0f, 0.0f, -1.0f}} : (vec3_t){{0.3f, 0.2f, 0.9327f}};
      state.attitude = inverted ? (vec3_t){{M_PI_F, 0.0f, 0.0f}} : (vec3_t){{0.3f, 0.2f, 0.0f}};

      control_test_flight_mode();
      for (int axis = 0; axis < 3; axis++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, state.setpoint.axis[axis] - state.gyro.axis[axis], state.error.axis[axis]);
      }
      // Inverted must stay body-frame positive yaw instead of reversing sign.
      if (inverted) {
        TEST_ASSERT_GREATER_THAN_FLOAT(1.0f, state.setpoint.yaw);
      }
    }
  }

  // Switching through Acro resets stale angle_pid derivative history.
  pid_setUp();
  profile.rate.level_max_angle = 65.0f;
  profile.pid.small_angle.kp = profile.pid.big_angle.kp = 0.0f;
  profile.pid.small_angle.kd = profile.pid.big_angle.kd = 1.0f;
  state.GEstG = {{0.5f, 0.0f, 0.866f}};
  state.aux_active = 1U << AUX_LEVELMODE;
  control_test_flight_mode();

  state.aux_active = 0; // Acro resets angle_pid lasterror.
  control_test_flight_mode();

  state.GEstG = {{0.0f, 0.0f, 1.0f}};
  state.aux_active = 1U << AUX_LEVELMODE;
  control_test_flight_mode();
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, state.setpoint.roll);
}

void test_multi_pilot_throttle_without_idle_up_and_override(void) {
  pid_setUp();
  flags.arm_state = 1;
  profile.rate.throttle_mid = 0.5f;
  profile.rate.throttle_expo = 0.6f;
  state.aux_active = 0; // AUX_IDLE_UP off

  state.rx_filtered.throttle = 0.049f;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, control_test_throttle_input());

  // Continuity across the 5% deadband even with strong throttle expo.
  state.rx_filtered.throttle = 0.0501f;
  const float just_above = control_test_throttle_input();
  TEST_ASSERT_TRUE(just_above >= 0.0f && just_above < 0.01f);

  // Full stick must map to 1.0, not > 1.0.
  state.rx_filtered.throttle = 1.0f;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, control_test_throttle_input());

  // Control override (e.g. turtle mode) must bypass the !AUX_IDLE_UP deadband.
  flags.controls_override = 1;
  state.rx_filtered.throttle = 0.04f;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.04f, control_test_throttle_input());
}

void test_multi_brushless_mixer_pre_air_negative_and_hex(void) {
  pid_setUp();
  profile.motor.motor_limit = 100.0f;
  // Configure a 6-motor DShot hexacopter.
  for (uint32_t i = 0; i < 6; i++) {
    profile.outputs[i] = {.target_output = (uint8_t)i, .protocol = OUTPUT_PROTOCOL_DSHOT, .min = 0, .max = 1000};
    target.outputs[i] = {.pin = (gpio_pins_t)(PIN_A0 + i), .caps = OUTPUT_CAP_DSHOT};
    profile.mixer[i] = {.output_index = (uint8_t)i, .source = OUTPUT_SOURCE_ROLL, .weight = (int8_t)(i < 3 ? 100 : -100)};
  }
  profile_output_update();

  // Before in_air latches, throttle must still be applied to every active motor.
  flags.arm_state = 1;
  flags.on_ground = 0;
  flags.in_air = 0;
  state.throttle = 0.08f;
  state.pidoutput = {};
  motor_mixer_calc();
  for (uint32_t i = 0; i < 6; i++) {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.08f, state.output[i]);
  }

  // In air with all mixed outputs negative (asymmetric custom mix), max must not stick at FLT_MIN.
  for (uint32_t i = 0; i < 6; i++) {
    profile.mixer[i] = {.output_index = (uint8_t)i, .source = OUTPUT_SOURCE_ROLL, .weight = -100};
  }
  flags.in_air = 1;
  state.throttle = 0.5f;
  state.pidoutput = {{0.2f, 0.0f, 0.0f}};
  motor_mixer_calc();
  // All motors have raw mix -0.2 -> range = 0, scale = 1, scaled_throttle = 0.5 -> output = 0.3.
  for (uint32_t i = 0; i < 6; i++) {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, state.output[i]);
  }
}

void test_multi_usb_motortest_stays_disarmed_on_ground(void) {
  pid_setUp();
  profile.motor.motor_limit = 100.0f;
  for (uint32_t i = 0; i < 6; i++) {
    profile.outputs[i] = {.target_output = (uint8_t)i, .protocol = OUTPUT_PROTOCOL_DSHOT, .min = 0, .max = 1000};
    target.outputs[i] = {.pin = (gpio_pins_t)(PIN_A0 + i), .caps = OUTPUT_CAP_DSHOT};
    motor_test.value[i] = MOTOR_OFF;
  }
  // A servo beside the motors, its slot left off by the test.
  profile.outputs[6] = {.target_output = 6, .protocol = OUTPUT_PROTOCOL_PWM, .trim = 100, .min = -1000, .max = 1000};
  target.outputs[6] = {.pin = (gpio_pins_t)(PIN_A0 + 6), .caps = OUTPUT_CAP_PWM};
  motor_test.value[6] = MOTOR_OFF;
  profile_output_update();

  flags.usb_active = 1;
  flags.on_ground = 1;
  motor_test.active = 1;
  motor_test.value[0] = 0.25f;
  motor_test.value[5] = 0.40f;
  control();

  TEST_ASSERT_EQUAL_UINT8(0, flags.arm_state);
  TEST_ASSERT_EQUAL_UINT8(1, flags.on_ground);
  TEST_ASSERT_EQUAL_UINT8(0, flags.in_air);
  TEST_ASSERT_EQUAL_UINT8(1, flags.motortest_override);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, simulator_motor_values[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.40f, simulator_motor_values[5]);
  TEST_ASSERT_EQUAL_FLOAT(MOTOR_OFF, simulator_motor_values[1]);
  // The servo rests at its trimmed center, not at the end of its travel.
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, pwm_values[6]);

  motor_test.active = 0;
  flags.usb_active = 0;
  control();
}

void test_multi_turtle_mode_arming_failsafe_and_in_air(void) {
  pid_setUp();
  profile.motor.motor_limit = 100.0f;
  profile.motor.turtle_throttle_percent = 25.0f;
  profile.receiver.aux[AUX_PREARM].channel = RX_CHANNEL_ON;
  for (uint32_t i = 0; i < 4; i++) {
    profile.outputs[i] = {.target_output = (uint8_t)i, .protocol = OUTPUT_PROTOCOL_DSHOT, .min = 0, .max = 1000};
    target.outputs[i] = {.pin = (gpio_pins_t)(PIN_A0 + i), .caps = OUTPUT_CAP_DSHOT};
  }
  profile_output_update();

  // Clear arming latch with RX ready and arm switch low.
  flags.rx_ready = 1;
  flags.on_ground = 1;
  flags.failsafe_signal_lost = 0;
  state.GEstG = {{0.0f, 0.0f, -1.0f}};
  state.aux_active = (1U << AUX_PREARM) | (1U << AUX_TURTLE);
  for (int i = 0; i < 3; i++) {
    control();
  }
  TEST_ASSERT_EQUAL_UINT8(1, flags.turtle_ready);

  // Arm upside down: turtle must take override on the very same pass (no forward mixer pass).
  state.aux_active |= (1U << AUX_ARMING) | (1U << AUX_IDLE_UP);
  control();
  TEST_ASSERT_EQUAL_UINT8(1, flags.arm_state);
  TEST_ASSERT_EQUAL_UINT8(1, flags.turtle);
  TEST_ASSERT_EQUAL_UINT8(1, flags.motortest_override);
  TEST_ASSERT_EQUAL_UINT8(1, flags.controls_override);

  // Deflect stick to rotate: 25% turtle throttle must NOT latch in_air.
  state.rx.roll = 1.0f;
  control();
  control();
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, state.throttle);
  TEST_ASSERT_EQUAL_UINT8(0, flags.in_air);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, simulator_motor_values[MOTOR_FR]);
  TEST_ASSERT_EQUAL_FLOAT(MOTOR_OFF, simulator_motor_values[MOTOR_FL]);

  // Signal loss must exit turtle mode and stop motors rather than spinning all 4.
  flags.failsafe_signal_lost = 1;
  control();
  TEST_ASSERT_EQUAL_UINT8(0, flags.motortest_override);
  TEST_ASSERT_EQUAL_UINT8(0, flags.controls_override);
  TEST_ASSERT_EQUAL_UINT8(0, flags.turtle_ready);
  for (uint32_t i = 0; i < 4; i++) {
    TEST_ASSERT_EQUAL_FLOAT(MOTOR_OFF, simulator_motor_values[i]);
  }

  // Link back, still inverted with the turtle switch on: the ended sequence
  // disarms instead of handing the inverted quad to the mixer.
  flags.failsafe_signal_lost = 0;
  state.rx_filtered.throttle = 0.5f;
  control();
  control();
  TEST_ASSERT_EQUAL_UINT8(0, flags.arm_state);
  for (uint32_t i = 0; i < 4; i++) {
    TEST_ASSERT_EQUAL_FLOAT(MOTOR_OFF, simulator_motor_values[i]);
  }
}
#endif

void test_pid_rates_update_preserves_integral(void) {
  pid_setUp();
  flags.arm_state = flags.in_air = 1;
  profile.pid.pid_rates[0].kd = (vec3_t){0};
  pid_rates_update();
  state.error.roll = 0.1f;
  for (int i = 0; i < 20; i++) {
    pid_calc();
  }
  const float integral = state.pid_i_term.roll;
  TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, integral);

  profile.pid.pid_rates[1].kp = (vec3_t){{62.8f, 62.8f, 31.4f}};
  profile.pid.pid_rates[1].ki = (vec3_t){0};
  profile.pid.pid_rates[1].kd = (vec3_t){0};
  profile.pid.pid_profile = PID_PROFILE_2;
  pid_rates_update();
  pid_calc();
  TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.01f, state.pid_p_term.roll);
  TEST_ASSERT_EQUAL_FLOAT(integral, state.pid_i_term.roll);

  profile.pid.pid_rates[1].kp.roll *= 2.0f;
  pid_rates_update();
  pid_calc();
  TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.02f, state.pid_p_term.roll);
  TEST_ASSERT_EQUAL_FLOAT(integral, state.pid_i_term.roll);
}

void test_pid_filter_update_retains_history_on_period_change(void) {
  pid_setUp();
  state.looptime_autodetect = 125.0f;
  profile.filter.dterm[0].type = FILTER_LP_PT1;
  profile.filter.dterm[0].cutoff_freq = 100.0f;
  profile.pid.pid_rates[0].kd.roll = 1.0f;
  pid_init();

  state.gyro.roll = 0.001f;
  pid_calc();
  const float omega = 2.0f * M_PI_F * 100.0f;
  const float alpha = omega * state.looptime / (1.0f + omega * state.looptime);
  const float expected = -0.001f / 37500.0f * state.looptime_inverse * alpha;
  TEST_ASSERT_FLOAT_WITHIN(1e-8f, expected, state.pid_d_term.roll);

  state.looptime_autodetect = 250.0f;
  state.looptime = 0.00025f;
  state.looptime_inverse = 4000.0f;
  control_filter_update(false);
  pid_calc(); // No new gyro delta; the existing filter tail must survive.
  const float next_alpha = omega * state.looptime / (1.0f + omega * state.looptime);
  TEST_ASSERT_FLOAT_WITHIN(1e-8f, expected * (1.0f - next_alpha), state.pid_d_term.roll);

  profile.filter.dterm[0].type = FILTER_LP_PT2;
  control_filter_update(true);
  pid_calc();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_d_term.roll);
  state.gyro.roll += 0.001f;
  pid_calc();
  const float pt2_step = omega * 1.55377397403f * state.looptime;
  const float pt2_alpha = pt2_step / (1.0f + pt2_step);
  TEST_ASSERT_FLOAT_WITHIN(1e-8f, -0.001f / 37500.0f * state.looptime_inverse * pt2_alpha * pt2_alpha, state.pid_d_term.roll);
}

// Test basic proportional control
void test_pid_proportional_control(void) {
  pid_setUp();
  // Setup
  state.error.roll = 1.0f; // 1 radian error
  state.error.pitch = 0.5f;
  state.error.yaw = 0.0f;

  // Disable I and D terms for this test
  profile.pid.pid_rates[0].ki.roll = 0.0f;
  profile.pid.pid_rates[0].ki.pitch = 0.0f;
  profile.pid.pid_rates[0].ki.yaw = 0.0f;
  profile.pid.pid_rates[0].kd.roll = 0.0f;
  profile.pid.pid_rates[0].kd.pitch = 0.0f;
  profile.pid.pid_rates[0].kd.yaw = 0.0f;

  // Reset integral state
  pid_init();

  // Execute
  pid_calc();

  // Verify proportional outputs
  // Note: outputs are scaled by pid_scales
  const float roll_scale = 1.0f / 628.0f;
  const float pitch_scale = 1.0f / 628.0f;
  TEST_ASSERT_EQUAL_FLOAT(1.0f * roll_scale, state.pidoutput.roll);
  TEST_ASSERT_EQUAL_FLOAT(0.5f * pitch_scale, state.pidoutput.pitch);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.yaw);
}

// Test integral accumulation
void test_pid_integral_accumulation(void) {
  pid_setUp();
  flags.arm_state = 1;
  flags.in_air = 1;
  state.error.roll = 0.1f;

  // Enable only integral term
  profile.pid.pid_rates[0].kp.roll = 0.0f;
  profile.pid.pid_rates[0].kd.roll = 0.0f;
  profile.pid.pid_rates[0].ki.roll = 50.0f;

  pid_init();

  constexpr int steps = 20;
  for (int i = 0; i < steps; i++) {
    pid_calc();
  }

  // Simpson's 1/3 rule over a step from 0 to steady error e accumulates
  // (1/3 + 5/3 + 2 * (steps - 2)) * e * dt * (ki / 100) = 2 * (steps - 1) * e * dt * (ki / 100).
  const float expected_integral = 2.0f * (steps - 1) * state.error.roll * state.looptime * (profile.pid.pid_rates[0].ki.roll / 100.0f);
  TEST_ASSERT_TRUE(expected_integral > 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, expected_integral, state.pid_i_term.roll);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, expected_integral, state.pidoutput.roll);

  pid_reset_i();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_i_term.roll);
}

// Test derivative calculation - gyro response
void test_pid_derivative_calculation(void) {
  pid_setUp();
  // Setup - only D term enabled
  profile.pid.pid_rates[0].kp.roll = 0.0f;
  profile.pid.pid_rates[0].ki.roll = 0.0f;
  profile.pid.pid_rates[0].kd.roll = 1.0f;

  state.gyro.roll = 0.0f;
  state.setpoint.roll = 0.0f;
  pid_init();
  pid_calc();

  // A rising gyro rate is opposed.
  state.gyro.roll = 1.0f;
  pid_calc();
  TEST_ASSERT_TRUE(state.pidoutput.roll < -0.1f);
}

// The D term acts on the gyro alone: a setpoint change does not move it.
void test_pid_dterm_ignores_setpoint(void) {
  pid_setUp();
  profile.pid.pid_rates[0].kp.roll = 0.0f;
  profile.pid.pid_rates[0].ki.roll = 0.0f;
  profile.pid.pid_rates[0].kd.roll = 1.0f;

  state.gyro.roll = 0.0f;
  state.setpoint.roll = 0.0f;
  pid_init();
  pid_calc();

  state.setpoint.roll = 1.0f;
  pid_calc();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_d_term.roll);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.roll);
}

#ifdef VEHICLE_MULTI
// Output from kff alone for a setpoint ramping at the given rate.
static float feedforward_ramp_output(float rate) {
  for (int i = 0; i < 2000; i++) {
    state.setpoint.roll += rate * state.looptime;
    pid_calc();
  }
  return state.pidoutput.roll;
}

static void feedforward_setUp(void) {
  pid_setUp();
  profile.pid.pid_rates[0] = {};
  profile.pid.pid_rates[0].kff.roll = 75.0f;
  state.looptime_autodetect = 125.0f;
  state.rx_filter_hz = 50.0f;
  flags.controls_override = 0;
  state.gyro = {};
  state.setpoint = {};
  state.error = {};
  pid_init();
  pid_calc();
}

void test_pid_feedforward_follows_setpoint_rate(void) {
  feedforward_setUp();
  // kff shares kd's scale: 75 / 37500 output per rad/s^2.
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.02f, feedforward_ramp_output(10.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_d_term.roll);

  // A steady setpoint needs none.
  for (int i = 0; i < 2000; i++) {
    pid_calc();
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, state.pidoutput.roll);
}

void test_pid_feedforward_ignores_overrides(void) {
  feedforward_setUp();
  flags.controls_override = 1;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, feedforward_ramp_output(10.0f));

  // Handing back steps the setpoint without any stick movement.
  flags.controls_override = 0;
  state.setpoint.roll = 0.0f;
  pid_calc();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pidoutput.roll);

  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.02f, feedforward_ramp_output(10.0f));
}

void test_pid_level_tilt_on_ground_does_not_wind_up_iterm(void) {
  pid_setUp();
  flags.arm_state = 1;
  flags.in_air = 0;
  profile.pid.pid_rates[0].kp = {};
  profile.pid.pid_rates[0].kd = {};
  profile.pid.pid_rates[0].ki = {{100.0f, 100.0f, 100.0f}};
  pid_init();

  // Resting tilt produces nonzero angle setpoint with centered sticks.
  state.rx_filtered = {};
  state.setpoint = {{1.5f, -1.0f, 0.0f}};
  state.error = state.setpoint;
  for (int i = 0; i < 100; i++) {
    pid_calc();
  }
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_i_term.roll);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_i_term.pitch);
}
#endif

void test_pid_iterm_decay_clamps_large_looptime(void) {
  pid_setUp();
  flags.arm_state = 1;
  flags.in_air = 1;
  profile.pid.pid_rates[0].kp = {};
  profile.pid.pid_rates[0].kd = {};
  profile.pid.pid_rates[0].ki = {{100.0f, 100.0f, 100.0f}};
  pid_init();

  state.error.roll = 1.0f;
  for (int i = 0; i < 100; i++) {
    pid_calc();
  }
  TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, state.pid_i_term.roll);

  // Disarm with a long loop pause (> 50 ms ITERM_DECAY_TIME): must clamp to 0, not invert sign.
  flags.arm_state = 0;
  flags.in_air = 0;
  state.looptime = 0.2f;
  state.looptime_inverse = 5.0f;
  pid_calc();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.pid_i_term.roll);
}

// Test voltage compensation
void test_pid_voltage_compensation(void) {
  pid_setUp();
  // Enable voltage compensation
  profile.voltage.pid_voltage_compensation = PID_VOLTAGE_COMPENSATION_ACTIVE;
  
  state.error.roll = 1.0f;
  state.lipo_cell_count = 4;

  // A full pack needs no boost.
  state.vbat_sag_filtered = 16.0f;
  pid_calc();
  const float full_p_term = state.pid_p_term.roll;
  TEST_ASSERT_NOT_EQUAL(0.0f, full_p_term);

  // Sag under load raises P immediately; the slow display voltage is ignored.
  state.vbat_sag_filtered = 12.0f;
  state.vbat_cell_avg = 4.0f;
  pid_calc();
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.2078f, state.pid_p_term.roll / full_p_term);
}

// Test complete PID loop
void test_pid_complete_loop(void) {
  pid_setUp();
  // Setup realistic values
  state.error.roll = 0.5f;
  state.error.pitch = -0.3f;
  state.error.yaw = 0.1f;

  pid_init();
  
  // Run for several iterations
  for (int i = 0; i < 5; i++) {
    pid_calc();
    
    // Verify outputs are within reasonable range
    TEST_ASSERT_FLOAT_WITHIN(10.0f, 0.0f, state.pidoutput.roll);
    TEST_ASSERT_FLOAT_WITHIN(10.0f, 0.0f, state.pidoutput.pitch);
    TEST_ASSERT_FLOAT_WITHIN(10.0f, 0.0f, state.pidoutput.yaw);
    
    // Simulate changing errors
    state.error.roll *= 0.9f;
    state.error.pitch *= 0.9f;
    state.error.yaw *= 0.9f;
  }
}
void test_angle_pid_uses_legacy_dterm_timefactor(void) {
  pid_setUp();

  profile.pid.small_angle.kp = 10.0f;
  profile.pid.small_angle.kd = 1.0f;
  profile.pid.big_angle.kp = 0.0f;
  profile.pid.big_angle.kd = 0.0f;

  state.angle_error.roll = 0.0f;
  angle_pid(0);

  state.angle_error.roll = 0.1f;
  const float output = angle_pid(0);

  const float p_term = 0.1f * 10.0f * (1.0f - 0.1f);
  const float d_term = 0.1f * 1.0f * (1.0f - 0.1f) * (0.0032f * state.looptime_inverse);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, p_term + d_term, output);
}

void test_angle_pid_rth_damps_rotation_without_target_kick(void) {
  pid_setUp();
  state.nav_state = NAV_STATE_CLIMB;
  profile.pid.small_angle.kp = profile.pid.big_angle.kp = 1;
  profile.pid.small_angle.kd = profile.pid.big_angle.kd = 3;
  for (int axis = 0; axis < 2; axis++) {
    state.angle_error.axis[axis] = 0;
    angle_pid(axis);
    state.angle_error.axis[axis] = 0.2f;
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.2f, angle_pid(axis));
    state.angle_error.axis[axis] = -0.2f;
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, -0.2f, angle_pid(axis));
    state.angle_error.axis[axis] = 0;
    state.gyro.axis[axis] = 1;
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, -0.0096f, angle_pid(axis));
    state.gyro.axis[axis] = -1;
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0096f, angle_pid(axis));
    state.gyro.axis[axis] = 0;
    state.nav_state = NAV_STATE_INACTIVE;
    TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0, angle_pid(axis));
    state.nav_state = NAV_STATE_CLIMB;
  }
}

void test_angle_pid_failsafe_hold_damps_without_kick(void) {
  pid_setUp();
  flags.failsafe_hold = 1;
  profile.pid.small_angle.kp = profile.pid.big_angle.kp = 1.0f;
  profile.pid.small_angle.kd = profile.pid.big_angle.kd = 3.0f;

  state.angle_error.roll = 0.0f;
  angle_pid(0);
  state.angle_error.roll = 0.2f;
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f, angle_pid(0));
  state.gyro.roll = 1.0f;
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.2f - 0.0096f, angle_pid(0));
}
