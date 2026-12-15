#include <math.h>
#include <stdio.h>
#include <unity.h>

#include "control/control.h"
#include "control/imu.h"
#include "control/mission.h"
#include "control/multi/motor.h"
#include "control/multi/navigation.h"
#include "control/navigation.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/sixaxis.h"
#include "core/profile.h"
#include "driver/baro/baro.h"
#include "driver/motor.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "io/gps.h"
#include "mock_helpers.h"
#include "rx/rx.h"
#include "sim/craft.h"
#include "sim/sensors.h"
#include "util/filter.h"

// Deterministic control integration test of the simulated quad (sim/craft.h),
// integrated at 1 ms. Its physical heading starts at 35 degrees; the estimator
// must discover it.
//
// Flight runs sixaxis_read/imu_calc/rx_process/control/blackbox_capture/nav_update
// in production order. Native sixaxis_read is a no-op: feed gyro (rad/s), its
// measured delta, and specific force R^T*(acceleration-gravity)/g, NOT a gravity
// estimate. Motor feedback is simulator_motor_values after output routing,
// limiting and driver update. GPS uses real NAV-PVT parsing at 10 Hz (optional
// 80/120 ms jitter, delayed truth, 0.06 m/s deterministic velocity noise).
// Barometer altitude enters the IO mailbox at 50 Hz with 3 cm sinusoidal noise.
// RC uses complete AETR frames and the RX mailbox at 100 Hz, including LQI loss
// timing. The pilot height helper only supplies RC before RTH/after handback.
//
// Limits: one idealized rigid airframe, constant battery/thrust coefficient,
// ideal calibrated inertial sensors, flat earth near the equator, no propwash,
// ground effect, vibration, bounce, tip-over or actuator damage. Ground contact
// stops a descent and supports the vehicle; impacts deeper than 2 cm fail. Native sensor/ESC electrical
// drivers, GPS boot negotiation, Blackbox storage and FreeRTOS scheduling are
// not exercised. This is control regression coverage, not flight-safety proof.
// Run: SKIP_TARGETS_CHECKOUT=1 pio test -e multi-test --filter test_navigation

extern float simulator_motor_values[MOTOR_PIN_MAX];
extern serial_port_t serial_gps;
extern void simulator_rx_test_frame(const uint16_t *channels);
extern void baro_test_sample(float altitude, uint32_t timestamp_ms);

namespace {
static constexpr double DT = SIM_DT;
static constexpr double MASS = 0.6;
static constexpr double MAX_THRUST = 6;
// A generic quad, the airframe of sitl/craft/quad.
static constexpr multirotor_airframe_t QUAD = {
    .mass = MASS,
    .max_thrust = MAX_THRUST,
    .arm = 0.1,
    .inertia_roll = 0.0025,
    .inertia_pitch = 0.0025,
    .inertia_yaw = 0.0045,
    .reaction_torque = 0.015,
    .rotational_damping = 0.002,
    .drag = 0.3,
    .motor_lag = 0.025,
};
static constexpr unsigned HISTORY_SIZE = 512;

// The gyro driver is absent natively: feed its outputs, the measured delta and
// the specific force, NOT a gravity estimate. The yaw gyro reads high by
// yaw_bias (rad/s), drifting the integrated heading.
static void imu_sample(const multirotor_t &truth, double yaw_bias = 0) {
  truth.imu_sample(state.gyro, state.accel_raw);
  state.gyro.yaw += float(yaw_bias);
  state.gyro_raw = state.gyro;
  state.gyro_delta_angle = state.gyro * float(SIM_DT);
}

static void gps_sample(const sim_fix_t &fix, unsigned sample, double velocity_noise, double accuracy, double speed_accuracy) {
  sim_nav_pvt_t packet;
  sim_nav_pvt(packet, fix, time_millis(), sample, velocity_noise, accuracy, speed_accuracy);
  TEST_ASSERT_EQUAL_UINT32(sizeof(packet), ring_buffer_write_multi(serial_gps.rx_buffer, packet, sizeof(packet)));
}

struct scenario_t {
  const char *name;
  unsigned gps_delay_ms = 0;
  bool gps_jitter = false;
  double wind_north = 0, wind_east = 0;
  float configured_hover = 0.5f;
  bool climbing_departure = false;
  double velocity_noise = 0; // m/s, amplitude of uniform GPS velocity noise
  double baro_noise = 0;     // meters, standard deviation of turbulent barometer noise
  double ground_dip = 0;     // meters the barometer reads low with rotors spinning on the ground
  double baro_lag = 0;       // seconds, first-order response of the barometer and its filtering
  double wash_height = 0;    // meters above the ground where the wash begins to build, full on it
};

struct flight_t {
  scenario_t scenario;
  multirotor_t truth{QUAD};
  sim_fix_t history[HISTORY_SIZE] = {};
  unsigned tick = 0, next_gps = 0, gps_count = 0;
  bool arm = false, rth = false, mission_switch = false, poshold = false, rc_available = true, gps_available = true, baro_available = true;
  float roll = 0, pitch = 0, yaw = 0, throttle = 0;
  double gps_velocity_bias[2] = {}; // north, east m/s; reported velocity disagrees with position
  double gps_offset[2] = {};        // north, east meters; reported position glitches by this much
  double gps_height_error = 0;      // meters the reported altitude is off
  bool gps_frozen = false;          // the receiver keeps reporting the fix it froze at
  sim_fix_t frozen_fix = {};
  unsigned frozen_count = 0;
  double gps_accuracy = 0.5;        // meters, reported horizontal accuracy
  double gps_speed_accuracy = 0.1;  // m/s, reported speed accuracy
  double gyro_yaw_bias = 0;         // rad/s the yaw gyro reads high
  double baro_drift = 0;            // meters the barometer reads high, from temperature or weather
  double return_height = 0, takeover_height = 0;
  double baro_error = 0;
  double baro_wash = 0; // meters the barometer reads low from rotor wash
  double baro_reading = 0;
  double envelope = 250; // meters from home the scenario stays within
  char context[512];

  explicit flight_t(scenario_t config) : scenario(config) {
    mock_hardware_reset_all();
    time_test_reset();
    state = {};
    flags = {};
    flags.on_ground = 1;
    target = {};
    mission = {};
    profile_set_defaults(&profile);
    for (unsigned i = 0; i < 4; i++) {
      // Deliberately permute physical pins; plant reads actual mapped outputs.
      const unsigned pin = (i + 2) % 4;
      profile.outputs[i].target_output = pin;
      target.outputs[pin].pin = static_cast<gpio_pins_t>(PIN_A0 + pin);
      target.outputs[pin].caps = OUTPUT_CAP_DSHOT;
    }
    output_masks_update();
    for (auto &aux : profile.receiver.aux) aux = {RX_CHANNEL_OFF, 0, 0};
    profile.receiver.aux[AUX_ARMING] = {static_cast<rx_channel_t>(4), AUX_VALUE_MID, AUX_VALUE_MAX};
    profile.receiver.aux[AUX_RETURN_TO_HOME] = {static_cast<rx_channel_t>(5), AUX_VALUE_MID, AUX_VALUE_MAX};
    profile.receiver.aux[AUX_MISSION] = {static_cast<rx_channel_t>(6), AUX_VALUE_MID, AUX_VALUE_MAX};
    profile.receiver.aux[AUX_POSHOLD] = {static_cast<rx_channel_t>(7), AUX_VALUE_MID, AUX_VALUE_MAX};
    profile.receiver.aux[AUX_PREARM] = {RX_CHANNEL_ON, 0, 0};
    profile.receiver.aux[AUX_LEVELMODE] = {RX_CHANNEL_ON, 0, 0};
    profile.receiver.aux[AUX_IDLE_UP] = {RX_CHANNEL_ON, 0, 0};
    profile.serial.gps = SERIAL_PORT1;
    profile.rate.level_max_angle = 35;
    profile.navigation.rth_altitude = 12;
    profile.navigation.travel_speed = 6;
    profile.navigation.throttle_min = 0.1f;
    profile.navigation.throttle_max = 0.85f;
    profile.navigation.throttle_hover = config.configured_hover;
    profile.navigation.rth_on_failsafe = true;
    state.looptime = DT;
    state.looptime_inverse = 1 / DT;
    state.looptime_autodetect = DT * 1e6;
    state.rx_filter_hz = 50;
    state.lipo_cell_count = 1;
    state.vbat_sag_filtered = 4.0f;
    state.vbat_cell_avg = 4.0f;
    motor_init();
    motor_set_all(MOTOR_OFF);
    motor_update();
    baro_init();
    nav_init();
    sixaxis_init();
    pid_init();
    rx_init();
    gps_init();
    // Receiver boot/config exchange is outside this control integration test.
    gps_status.state = GPS_RUNNING;
    gps_status.version = 0x000A0000U;
    ring_buffer_clear(serial_gps.rx_buffer);
    ring_buffer_clear(serial_gps.tx_buffer);
    truth.set_attitude(0, 0, 35 * M_PI / 180);
    imu_sample(truth, gyro_yaw_bias);
    imu_init();
  }

  void check(bool condition, const char *message) {
    if (condition) return;
    snprintf(context, sizeof(context), "%s: %s t=%.3f rth=%u fs=%u arm=%u disabled=%u truth=(%.2f,%.2f,%.2f) v=(%.2f,%.2f,%.2f) est_alt=%.2f tilt=%.1f/%.1f heading=%.1f confidence=%.2f throttle=%.3f motors=(%.3f,%.3f,%.3f,%.3f)",
        scenario.name, message, tick * DT, unsigned(state.nav_state), unsigned(state.failsafe_phase), unsigned(flags.arm_state), unsigned(flags.arming_disabled_flags),
        truth.position[0], truth.position[1], -truth.position[2], truth.velocity[0], truth.velocity[1], -truth.velocity[2],
        double(state.altitude), double(state.attitude.roll) * 180 / M_PI, double(state.attitude.pitch) * 180 / M_PI, double(state.heading), double(state.heading_confidence), double(state.throttle),
        double(simulator_motor_values[2]), double(simulator_motor_values[3]), double(simulator_motor_values[0]), double(simulator_motor_values[1]));
    TEST_FAIL_MESSAGE(context);
  }

  void step() {
    time_test_advance_us(1000);
    history[tick % HISTORY_SIZE] = {truth.position[0], truth.position[1], -truth.position[2], truth.velocity[0], truth.velocity[1], truth.velocity[2]};
    if (tick >= next_gps) {
      sim_fix_t fix = history[(tick + HISTORY_SIZE - scenario.gps_delay_ms) % HISTORY_SIZE];
      fix.vn += gps_velocity_bias[0];
      fix.ve += gps_velocity_bias[1];
      fix.north += gps_offset[0];
      fix.east += gps_offset[1];
      fix.height += gps_height_error;
      if (!gps_frozen) {
        frozen_fix = fix;
        frozen_count = gps_count;
      }
      if (gps_available) gps_sample(frozen_fix, frozen_count, scenario.velocity_noise, gps_accuracy, gps_speed_accuracy);
      next_gps += scenario.gps_jitter ? (gps_count % 2 ? 80 : 120) : 100;
      gps_count++;
    }
    if (tick % 10 == 0) {
      // Drain virtual TX; let GPS's normal model-change timeout run.
      ring_buffer_clear(serial_gps.tx_buffer);
      serial_gps.tx_done = true;
      gps_task();
    }
    if (baro_available && tick % 20 == 0) {
      // Turbulence wanders the static pressure over about 0.4 s, with a
      // standard deviation of baro_noise.
      baro_error += 0.05 * (scenario.baro_noise * sim_noise(tick / 20, 2) * 11 - baro_error);
      // Rotor wash on the ground raises the static pressure, as logged: it
      // builds within 0.4 s of spin-up or touchdown, none shows during a
      // descent, and it clears within a second of lift-off.
      const double spin = (truth.speed[0] + truth.speed[1] + truth.speed[2] + truth.speed[3]) / 4;
      const double wash_depth = truth.position[2] + 0.05 + scenario.wash_height;
      const double wash_share = scenario.wash_height > 0 ? fmin(1, wash_depth / scenario.wash_height) : 1;
      const double wash = wash_depth > 0 ? scenario.ground_dip * fmin(1, spin / 0.3) * wash_share : 0;
      baro_wash += (1 - exp(-0.02 / 0.3)) * (wash - baro_wash);
      const double pressure_height = -truth.position[2] + 0.03 * sin(tick * DT * 2.3) + baro_error - baro_wash + baro_drift;
      baro_reading += (scenario.baro_lag > 0 ? 1 - exp(-0.02 / scenario.baro_lag) : 1) * (pressure_height - baro_reading);
      baro_test_sample(baro_reading, time_millis());
    }
    if (rc_available && tick % 10 == 0) {
      uint16_t channels[RX_CHANNEL_MAX] = {};
      channels[0] = lround((double(roll) + 1) * 0.5 * AUX_VALUE_MAX);
      channels[1] = lround((double(pitch) + 1) * 0.5 * AUX_VALUE_MAX);
      channels[2] = lroundf(throttle * AUX_VALUE_MAX);
      channels[3] = lround((double(yaw) + 1) * 0.5 * AUX_VALUE_MAX);
      channels[4] = arm ? AUX_VALUE_MAX : 0;
      channels[5] = rth ? AUX_VALUE_MAX : 0;
      channels[6] = mission_switch ? AUX_VALUE_MAX : 0;
      channels[7] = poshold ? AUX_VALUE_MAX : 0;
      flags.rx_ready = 1; // Native transport has no RF detection handshake.
      rx_lqi_got_packet();
      simulator_rx_test_frame(channels);
    }
    // SIMULATOR rx_process omits link timeout; use the normal LQI timeout.
    rx_lqi_update(100);
    rx_update();
    imu_sample(truth, gyro_yaw_bias);
    sixaxis_read();
    imu_calc();
    rx_process();
    control();
    blackbox_capture(); // Logging disabled by AUX; same Flight call order.
    nav_update();
    state.loop_counter++;
    float motors[4];
    for (unsigned i = 0; i < 4; i++) {
      motors[i] = simulator_motor_values[(i + 2) % 4];
      check(motors[i] == MOTOR_OFF || (isfinite(motors[i]) && motors[i] >= 0 && motors[i] <= 1), "invalid motor output");
      if (!flags.arm_state) check(motors[i] == MOTOR_OFF, "disarmed motor running");
      if (flags.in_air && flags.arm_state) check(motors[i] != MOTOR_OFF, "airborne motor stopped");
    }
    truth.step(motors);
    tick++;
    check(isfinite(truth.position[2]) && truth.position[2] <= 0.02 && truth.position[2] > -40, "ground impact or altitude envelope");
    check(truth.rotation[2][2] > 0.5, "tilt exceeds 60 degrees");
    check(hypot(truth.position[0], truth.position[1]) < envelope, "position envelope");
  }

  void run(unsigned milliseconds) {
    for (unsigned i = 0; i < milliseconds; i++) step();
  }

  // Scripted pilot uses truth only to hold height through RC during departure.
  // Never runs during automatic flight; it cannot steer or trim RTH outputs.
  void pilot_height(double height) {
    const double acceleration = fmax(-3, fmin(3, 1.5 * (height + truth.position[2]) + 2.0 * truth.velocity[2]));
    const double motor = sqrt(MASS * (GRAVITY + acceleration) / (4 * MAX_THRUST * truth.rotation[2][2]));
    const double idle = 0.0001 + double(profile.motor.digital_idle) * 0.01;
    throttle = (motor - idle) / (1 - idle);
  }

  void depart() {
    run(3000);
    check(!flags.arm_state && state.gps_health.lock && flags.altitude_valid, "ground initialization");
    arm = true;
    run(300);
    check(flags.arm_state && flags.home_valid, "arming and home capture");
    for (unsigned i = 0; i < 4000; i++) {
      pilot_height(scenario.climbing_departure ? 2 + i * DT : 8);
      step();
    }
    check(-truth.position[2] > (scenario.climbing_departure ? 3 : 5), "takeoff");
    pitch = 0.4f;
    for (unsigned i = 0; i < 12000; i++) {
      pilot_height(scenario.climbing_departure ? 6 + i * DT : 8);
      step();
    }
    check(hypot(truth.position[0], truth.position[1]) > 40, "departure distance");
    check(state.heading_confidence > 0.6f, "heading learned from motion");
    const double heading_error = remainder(double(state.heading) - atan2(truth.rotation[1][0], truth.rotation[0][0]) * 180 / M_PI, 360);
    check(fabs(heading_error) < 8, "heading agrees with independent truth");
    check(fabs(double(state.altitude) + truth.position[2]) < 1, "altitude estimate");
    pitch = 0;
    truth.wind[0] = scenario.wind_north;
    truth.wind[1] = scenario.wind_east;
  }

  void start_return() {
    takeover_height = -truth.position[2];
    return_height = takeover_height + double(profile.navigation.rth_altitude);
    rth = true;
    run(100);
    check(state.nav_state >= NAV_STATE_CLIMB, "RTH accepted");
  }

  void finish_return() {
    for (unsigned i = 0; i < 90000; i++) {
      step();
      check(state.nav_state >= NAV_STATE_CLIMB && flags.arm_state, "RTH remains armed and active");
      check(-truth.position[2] > takeover_height - 2 && -truth.position[2] < return_height + 3, "RTH altitude transient bounded");
      if (i >= 80000) {
        check(state.nav_state == NAV_STATE_HOLD, "sustained home hover");
        check(hypot(truth.position[0], truth.position[1]) < 3, "sustained home position error below 3m");
        check(fabs(-truth.position[2] - return_height) < 1, "sustained home altitude error below 1m");
        check(hypot(truth.velocity[0], truth.velocity[1]) < 1, "settled horizontal speed");
      }
    }
    printf("%s: home error=%.2fm altitude=%.2fm heading confidence=%.2f\n", scenario.name,
        hypot(truth.position[0], truth.position[1]), -truth.position[2], double(state.heading_confidence));
  }
};
} // namespace

void test_navigation_plant_specific_force_and_motor_signs() {
  // A ballistic body has zero specific force; feeding a gravity vector here
  // would silently give the estimator perfect attitude during acceleration.
  multirotor_t falling{QUAD};
  falling.position[2] = -10;
  const float stopped[4] = {MOTOR_OFF, MOTOR_OFF, MOTOR_OFF, MOTOR_OFF};
  falling.step(stopped);
  imu_sample(falling);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, state.accel_raw.roll);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, state.accel_raw.pitch);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, state.accel_raw.yaw);
  TEST_ASSERT_TRUE(falling.velocity[2] > 0);

  multirotor_t hovering{QUAD};
  hovering.position[2] = -10;
  float motors[4];
  for (unsigned i = 0; i < 4; i++) {
    motors[i] = sqrt(MASS * GRAVITY / (4 * MAX_THRUST));
    hovering.speed[i] = double(motors[i]);
  }
  for (unsigned i = 0; i < 1000; i++) hovering.step(motors);
  imu_sample(hovering);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -10, hovering.position[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1, state.accel_raw.yaw);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, state.gyro.roll);

  // Left-rear thrust produces right roll, nose-down pitch and positive yaw.
  motors[0] += 0.1f;
  hovering.step(motors);
  imu_sample(hovering);
  TEST_ASSERT_TRUE(state.gyro.roll > 0 && state.gyro.pitch > 0 && state.gyro.yaw > 0);
  TEST_ASSERT_TRUE(hovering.speed[0] < double(motors[0])); // Motor response is not instantaneous.
}

void test_navigation_motor_loop_nominal() {
  flight_t flight({"nominal"});
  flight.depart();
  flight.start_return();
  flight.finish_return();
}

void test_navigation_motor_loop_delayed_gps_and_wind() {
  flight_t flight({"delay/wind", 250, true, 2.0, -1.5});
  flight.depart();
  flight.start_return();
  flight.finish_return();
}

void test_navigation_motor_loop_brakes_in_wind() {
  // Headwind on the way home: cruise drag needs more than half the tilt limit.
  flight_t flight({"brake/wind", 100, true, 5.0, 2.0});
  profile.rate.level_max_angle = 30;
  flight.depart();
  flight.start_return();
  const double start[2] = {flight.truth.position[0], flight.truth.position[1]};
  // Braking from the departure speed at the 2 m/s^2 navigation limit; leveling
  // instead drifts downwind until navigation fails.
  const double takeover_speed = hypot(flight.truth.velocity[0], flight.truth.velocity[1]);
  const double stopping_distance = takeover_speed * takeover_speed / (2 * 2.0);
  double drift = 0, speed_error = 0;
  unsigned cruise_samples = 0;
  for (unsigned i = 0; i < 60000 && state.nav_state != NAV_STATE_HOLD; i++) {
    const double speed = hypot(flight.truth.velocity[0], flight.truth.velocity[1]);
    flight.step();
    if (state.nav_state == NAV_STATE_CLIMB || state.nav_state == NAV_STATE_TURN)
      drift = fmax(drift, hypot(flight.truth.position[0] - start[0], flight.truth.position[1] - start[1]));
    const double distance = hypot(flight.truth.position[0], flight.truth.position[1]);
    if (state.nav_state == NAV_STATE_NAVIGATE && distance > 30 && distance < 50) {
      speed_error += double(profile.navigation.travel_speed) - speed;
      cruise_samples++;
    }
  }
  flight.check(cruise_samples > 1000, "cruise segment flown");
  speed_error /= cruise_samples;
  printf("%s: climb/turn drift=%.2fm stopping=%.2fm cruise speed error=%.2fm/s\n", flight.scenario.name,
      drift, stopping_distance, speed_error);
  // Beyond the stopping distance: the jerk-limited onset of the brake and the
  // velocity loop's response, then the hold settles where the brake ended.
  flight.check(drift < stopping_distance + 6, "climb and turn hold position in wind");
  flight.check(fabs(speed_error) < 0.25, "cruise trim reaches the commanded speed");
  flight.finish_return();
}

void test_navigation_motor_loop_guided_hold_stops_smoothly() {
  flight_t flight({"guided hold", 100, true, 1.0, -1.0});
  flight.depart();
  // The mission switch grants guided flight; without a mission it flies nothing yet.
  flight.mission_switch = true;
  flight.run(100);
  flight.check(flags.guided_ready && state.nav_state < NAV_STATE_CLIMB, "guided flight granted");
  nav_command_t command = {.type = NAV_COMMAND_GOTO, .id = 1};
  // Home is the 0/0 origin, which reads as an unset waypoint: aim 1 m north of it.
  command.waypoint = {.coord = {.lon = 0, .lat = 90}, .altitude = int16_t(lroundf(state.altitude)), .speed = 60}; // 6 m/s
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "GOTO accepted");
  for (unsigned i = 0; i < 30000 && !(state.nav_state == NAV_STATE_NAVIGATE && hypot(flight.truth.velocity[0], flight.truth.velocity[1]) > 5.5); i++)
    flight.step();
  flight.check(state.nav_state == NAV_STATE_NAVIGATE, "cruising toward the GOTO target");

  const double stop_from[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double speed = hypot(flight.truth.velocity[0], flight.truth.velocity[1]);
  command = {.type = NAV_COMMAND_HOLD, .id = 2};
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "HOLD accepted");
  double travel = 0;
  for (unsigned i = 0; i < 20000; i++) {
    flight.step();
    flight.check(state.nav_target == NAV_TARGET_GUIDED &&
                     (state.nav_state == NAV_STATE_BRAKE || state.nav_state == NAV_STATE_HOLD),
                 "HOLD hovers in place");
    flight.check(flight.truth.rotation[2][2] > cos(25 * M_PI / 180), "HOLD brakes without a hard reversal");
    travel = fmax(travel, hypot(flight.truth.position[0] - stop_from[0], flight.truth.position[1] - stop_from[1]));
  }
  const double rest = hypot(flight.truth.position[0] - stop_from[0], flight.truth.position[1] - stop_from[1]);
  printf("%s: speed=%.2fm/s travel=%.2fm rest=%.2fm\n", flight.scenario.name, speed, travel, rest);
  // It holds where the brake ends instead of flying back to where HOLD began.
  // The 2 m/s^2 brake profile plus the velocity loop's response time.
  flight.check(travel < speed * speed / (2 * 2.0) + speed * 1.5, "HOLD stopping distance");
  flight.check(travel - rest < 3, "HOLD keeps the point where it stopped");
  flight.check(hypot(flight.truth.velocity[0], flight.truth.velocity[1]) < 0.5, "HOLD settles");
}

void test_navigation_motor_loop_poshold() {
  // Wind across the hold; the pilot leaves the throttle stick where it was.
  flight_t flight({"poshold", 100, true, 2.0, -1.5});
  flight.depart();
  const double height = -flight.truth.position[2];
  flight.poshold = true;
  flight.run(100);
  flight.check(state.nav_state == NAV_STATE_POSHOLD, "position hold engaged");

  // Brakes from the departure speed, then holds where it stopped.
  const auto settle_and_hold = [&](const char *what) {
    flight.run(15000);
    const double point[2] = {flight.truth.position[0], flight.truth.position[1]};
    double drift = 0, altitude_error = 0;
    for (unsigned i = 0; i < 15000; i++) {
      flight.step();
      flight.check(state.nav_state == NAV_STATE_POSHOLD, "position hold stays engaged");
      drift = fmax(drift, hypot(flight.truth.position[0] - point[0], flight.truth.position[1] - point[1]));
      altitude_error = fmax(altitude_error, fabs(-flight.truth.position[2] - height));
    }
    printf("%s: %s drift=%.2fm altitude error=%.2fm\n", flight.scenario.name, what, drift, altitude_error);
    flight.check(drift < 2, "holds the point where it stopped");
    flight.check(altitude_error < 1, "holds the engagement altitude");
  };
  settle_and_hold("first hold");

  // The throttle stick does nothing.
  const float pilot_throttle = flight.throttle;
  flight.throttle = 1;
  flight.run(5000);
  flight.check(fabs(-flight.truth.position[2] - height) < 1, "throttle stick ignored");
  flight.throttle = pilot_throttle;

  // Yaw turns in place at the pilot's rates.
  const double nose = atan2(flight.truth.rotation[1][0], flight.truth.rotation[0][0]);
  const double point[2] = {flight.truth.position[0], flight.truth.position[1]};
  flight.yaw = 0.3f;
  flight.run(1500);
  flight.yaw = 0;
  flight.run(3000);
  const double turned = remainder(atan2(flight.truth.rotation[1][0], flight.truth.rotation[0][0]) - nose, 2 * M_PI) * 180 / M_PI;
  flight.check(turned > 30, "yaw stick turns");
  flight.check(hypot(flight.truth.position[0] - point[0], flight.truth.position[1] - point[1]) < 3, "turns in place");

  // Pitch flies along the nose; released, it holds the new point.
  const double heading = atan2(flight.truth.rotation[1][0], flight.truth.rotation[0][0]);
  flight.pitch = 0.6f;
  flight.run(6000);
  flight.pitch = 0;
  const double moved[2] = {flight.truth.position[0] - point[0], flight.truth.position[1] - point[1]};
  const double distance = hypot(moved[0], moved[1]);
  const double direction = remainder(atan2(moved[1], moved[0]) - heading, 2 * M_PI) * 180 / M_PI;
  printf("%s: repositioned %.1fm at %.1f degrees off the nose\n", flight.scenario.name, distance, direction);
  flight.check(distance > 10 && fabs(direction) < 20, "pitch stick flies forward over the ground");
  settle_and_hold("after reposition");

  // The switch off hands back.
  flight.poshold = false;
  flight.run(100);
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override, "switch off hands back");
}

void test_navigation_motor_loop_poshold_rc_loss_returns() {
  flight_t flight({"poshold RC loss", 100, true});
  flight.depart();
  flight.poshold = true;
  flight.run(3000);
  flight.check(state.nav_state == NAV_STATE_POSHOLD, "position hold engaged");

  // Failsafe RTH owns the loss from position hold like any other flight.
  flight.rc_available = false;
  flight.run(2000);
  flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state >= NAV_STATE_CLIMB &&
                   state.nav_state != NAV_STATE_POSHOLD && state.nav_target == NAV_TARGET_HOME,
               "RC timeout in position hold starts failsafe RTH");

  // A flapping link with deflected sticks neither stops nor restarts the return.
  flight.yaw = 0.4f;
  for (unsigned i = 0; i < 3; i++) {
    flight.rc_available = true;
    flight.run(100);
    flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state != NAV_STATE_POSHOLD,
                 "brief recovered link keeps the return");
    flight.rc_available = false;
    flight.run(400);
  }
  flight.yaw = 0;
  flight.rc_available = true;
  flight.run(1500);
  flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state != NAV_STATE_POSHOLD,
               "stable centered link retains the return");
}

void test_navigation_motor_loop_goto_flies_smoothly() {
  flight_t flight({"goto smooth", 100, true, 1.0, -0.5});
  flight.depart();
  flight.mission_switch = true;
  flight.run(100);
  nav_command_t command = {.type = NAV_COMMAND_HOLD, .id = 1};
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "HOLD accepted");
  flight.run(15000);
  flight.check(state.nav_state == NAV_STATE_HOLD, "hovering before the GOTO");

  // 80 m straight ahead of where it hovers, from a standstill to a stop.
  const double from[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double to[2] = {from[0] + 80, from[1]};
  command = {.type = NAV_COMMAND_GOTO, .id = 2};
  command.waypoint = {.coord = {.lon = int32_t(lround(to[1] * 1e7 / 111194.93)), .lat = int32_t(lround(to[0] * 1e7 / 111194.93))},
                      .altitude = int16_t(lroundf(state.altitude)), .speed = 80}; // 8 m/s
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "GOTO accepted");

  double overshoot = 0, top_speed = 0, tilt_rate = 0, previous_tilt = NAN;
  double path = 0;
  const float flight_distance = state.flight_distance;
  unsigned arrived = 0;
  for (unsigned i = 0; i < 60000; i++) {
    flight.step();
    path += hypot(flight.truth.velocity[0], flight.truth.velocity[1]) * DT;
    const double tilt = acos(fmin(1.0, flight.truth.rotation[2][2]));
    if (i % 20 == 0) {
      // Over 20 ms windows; the attitude loop itself is much faster.
      if (!isnan(previous_tilt)) tilt_rate = fmax(tilt_rate, fabs(tilt - previous_tilt) / 0.02);
      previous_tilt = tilt;
    }
    overshoot = fmax(overshoot, flight.truth.position[0] - to[0]);
    top_speed = fmax(top_speed, hypot(flight.truth.velocity[0], flight.truth.velocity[1]));
    if (!arrived && hypot(flight.truth.position[0] - to[0], flight.truth.position[1] - to[1]) < 1 &&
        hypot(flight.truth.velocity[0], flight.truth.velocity[1]) < 0.3)
      arrived = i;
  }
  printf("%s: arrived after %.1fs top speed=%.2fm/s overshoot=%.2fm peak tilt rate=%.0fdeg/s\n", flight.scenario.name,
      arrived * 1e-3, top_speed, overshoot, tilt_rate * 180 / M_PI);
  // Shaped acceleration flown as tilt: 21.5 s and no overshoot before, when
  // the velocity loop's lag set a long, creeping approach.
  flight.check(arrived && arrived < 20000, "settles on the GOTO target");
  flight.check(overshoot < 0.75, "stops on the target without overshooting");
  const double flown = state.flight_distance - flight_distance;
  printf("%s: flight distance %.1fm over a %.1fm path\n", flight.scenario.name, flown, path);
  flight.check(fabs(flown - path) < 0.05 * path, "flight distance follows the path flown");
}

void test_navigation_motor_loop_climb_holds_position() {
  flight_t flight({"climb hold", 100, true, 1.5, -1.0});
  flight.depart();
  // GPS velocity reads 0.6 m/s east of the position track; a zero-velocity
  // loop alone would drift 0.6 m/s west for the whole climb.
  flight.gps_velocity_bias[1] = 0.6;
  const double origin[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double climb_to = -flight.truth.position[2] + 25;
  mission = {.count = 1, .end_action = MISSION_END_HOLD};
  mission.waypoints[0] = {
      .coord = {.lon = int32_t(lround(origin[1] * 1e7 / 111194.93)),
                .lat = int32_t(lround((origin[0] + 60) * 1e7 / 111194.93))},
      .altitude = int16_t(lround(climb_to)),
  };
  flight.mission_switch = true;
  flight.run(100);
  flight.check(state.nav_target == NAV_TARGET_MISSION && state.nav_state == NAV_STATE_CLIMB, "mission climbs in place");

  // Measure from where the brake has stopped the vehicle.
  for (unsigned i = 0; i < 10000 && hypot(flight.truth.velocity[0], flight.truth.velocity[1]) > 0.3; i++)
    flight.step();
  const double rest[2] = {flight.truth.position[0], flight.truth.position[1]};
  double wander = 0;
  unsigned climb_ms = 0;
  while (state.nav_state == NAV_STATE_CLIMB || state.nav_state == NAV_STATE_TURN) {
    flight.step();
    flight.check(++climb_ms < 30000, "climb and turn finish");
    wander = fmax(wander, hypot(flight.truth.position[0] - rest[0], flight.truth.position[1] - rest[1]));
  }
  printf("%s: climb and turn %.1fs, wander=%.2fm\n", flight.scenario.name, climb_ms * 1e-3, wander);
  flight.check(state.nav_state == NAV_STATE_NAVIGATE, "navigates after the climb");
  flight.check(wander < 3, "climb and turn hold the point where the brake stopped");
}

void test_navigation_motor_loop_wrong_hover() {
  const float settings[] = {0.2f, 0.75f};
  for (float hover : settings) {
    flight_t flight({hover < 0.5f ? "low hover" : "high hover", 100, true, 0, 0, hover, true});
    flight.depart();
    flight.check(state.hover_throttle == 0, "climbing departure has no learned hover trim");
    flight.start_return();
    flight.finish_return();
  }
}

void test_navigation_motor_loop_sensor_outages() {
  flight_t flight({"sensor outages", 150, true});
  flight.depart();
  flight.start_return();
  for (unsigned i = 0; i < 20000 && state.nav_state != NAV_STATE_NAVIGATE; i++) flight.step();
  flight.check(state.nav_state == NAV_STATE_NAVIGATE, "navigating before outage");
  flight.run(1000);
  for (unsigned sensor = 0; sensor < 2; sensor++) {
    const double height = -flight.truth.position[2];
    flight.gps_available = sensor != 0;
    flight.baro_available = sensor != 1;
    for (unsigned i = 0; i < 2000; i++) {
      flight.step();
      flight.check(state.nav_state >= NAV_STATE_CLIMB && flags.arm_state, "temporary outage preserves RTH");
      flight.check(fabs(-flight.truth.position[2] - height) < 2, "outage altitude hold");
      if (i > 1000) {
        flight.check(state.rx_override.roll == 0 && state.rx_override.pitch == 0 && state.nav_yaw_rate == 0, "stale sensor levels craft");
        flight.check(sensor == 0 ? !flags.gps_valid : !flags.altitude_valid, "missing sensor becomes stale");
      }
    }
    flight.gps_available = flight.baro_available = true;
    flight.run(1500);
    flight.check(flags.gps_valid && flags.altitude_valid && state.nav_state >= NAV_STATE_CLIMB, "sensor reacquisition");
  }
  flight.finish_return();
}

void test_navigation_motor_loop_rc_loss_and_handback() {
  flight_t flight({"RC recovery", 100, true});
  flight.depart();
  flight.run(100); // Publish centered attitude sticks before disconnecting.
  flight.takeover_height = -flight.truth.position[2];
  flight.return_height = flight.takeover_height + double(profile.navigation.rth_altitude);
  flight.rc_available = false;
  flight.run(2000);
  flight.check(flags.failsafe_signal_lost && state.failsafe_owner == FAILSAFE_OWNER_RTH && flags.controls_override, "RC timeout starts failsafe RTH");
  // Remain disconnected beyond MOTOR_BEEPS_TIMEOUT: airborne failsafe must
  // continue writing motor commands instead of entering the ground beeper.
  flight.finish_return();

  // Deflected sticks on brief link recoveries must not interrupt the return.
  flight.yaw = 0.4f;
  for (unsigned i = 0; i < 3; i++) {
    flight.rc_available = true;
    flight.run(100);
    flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH, "brief recovered link cannot hand back");
    flight.rc_available = false;
    flight.run(400);
  }
  flight.yaw = 0;
  flight.rc_available = true;
  flight.run(1500);
  flight.check(!flags.failsafe_signal_lost && state.failsafe_owner == FAILSAFE_OWNER_RTH, "stable centered link retains automatic control");

  // A deliberate yaw input acknowledges recovery without commanding lateral
  // tilt. Low throttle exposes an abrupt handback as a motor/height transient.
  const double height = -flight.truth.position[2];
  const float automatic_throttle = state.throttle;
  flight.throttle = 0.12f;
  flight.yaw = 0.4f;
  for (unsigned i = 0; i < 200 && state.nav_state >= NAV_STATE_CLIMB; i++) flight.step();
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override && !flags.failsafe && flags.arm_state, "pilot acknowledgement releases override");
  flight.check(fabsf(state.throttle - automatic_throttle) < 0.02f, "handback starts from automatic throttle");
  flight.yaw = 0;
  float previous = state.throttle;
  for (unsigned i = 0; i < 500; i++) {
    flight.step();
    flight.check(fabsf(state.throttle - previous) < 0.01f, "handback throttle slew");
    previous = state.throttle;
    flight.check(fabs(-flight.truth.position[2] - height) < 1, "handback altitude transient");
  }
  flight.check(state.throttle < 0.15f, "pilot throttle ultimately owns output");
  for (unsigned i = 0; i < 5000; i++) { flight.pilot_height(height); flight.step(); }
  flight.check(fabs(-flight.truth.position[2] - height) < 1 && flags.arm_state && state.nav_state < NAV_STATE_CLIMB, "pilot recovers height after handback");
  flight.arm = false;
  flight.run(20);
  flight.check(!flags.arm_state, "pilot disarm");
}

void test_navigation_motor_loop_mission() {
  flight_t flight({"mission", 100, true, 1.0, 0.5});
  flight.depart();
  // A square leg sequence from the departure point, changing altitude on the way.
  const double origin[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double route[3][4] = {{30, 0, 11, 0}, {30, 30, 14, 0}, {0, 30, 10, 3}}; // north, east, altitude, speed m/s
  mission = {.count = 3, .end_action = MISSION_END_HOLD};
  for (unsigned i = 0; i < 3; i++) {
    mission.waypoints[i] = {
        .coord = {.lon = int32_t(lround((origin[1] + route[i][1]) * 1e7 / 111194.93)),
                  .lat = int32_t(lround((origin[0] + route[i][0]) * 1e7 / 111194.93))},
        .altitude = int16_t(route[i][2]),
        .speed = uint8_t(route[i][3] * 10),
    };
  }
  const double takeover_height = -flight.truth.position[2];
  flight.mission_switch = true;
  flight.run(100);
  flight.check(state.nav_target == NAV_TARGET_MISSION && state.nav_state >= NAV_STATE_CLIMB, "mission accepted");

  // Each waypoint is reached before the next becomes active.
  double closest[3] = {1e9, 1e9, 1e9};
  // Altitude halfway along the legs between waypoints, while still descending or climbing.
  double halfway[3] = {NAN, NAN, NAN};
  for (unsigned i = 0; i < 90000; i++) {
    flight.step();
    flight.check(state.nav_target == NAV_TARGET_MISSION && flags.arm_state, "mission remains armed and active");
    const unsigned index = state.mission_index;
    flight.check(index < 3, "waypoint index stays within the route");
    const double north = flight.truth.position[0] - origin[0] - route[index][0];
    const double east = flight.truth.position[1] - origin[1] - route[index][1];
    closest[index] = fmin(closest[index], hypot(north, east));
    if (index > 0 && isnan(halfway[index]) && hypot(north, east) < 15) halfway[index] = -flight.truth.position[2];
    if (index > 0) flight.check(closest[index - 1] < 4, "previous waypoint reached before advancing");
    if (index == 1 && state.nav_state == NAV_STATE_NAVIGATE && fabs(east + route[1][1] / 2) < 0.5)
      flight.check(fabs(-flight.truth.position[2] - (route[0][2] + route[1][2]) / 2) < 1, "altitude changes evenly along the leg");
    flight.check(-flight.truth.position[2] > fmin(takeover_height, 10) - 2 && -flight.truth.position[2] < 16, "mission altitude bounded");
    if (i >= 80000) {
      flight.check(index == 2 && state.nav_state == NAV_STATE_HOLD, "holds the last waypoint");
      flight.check(hypot(north, east) < 3, "sustained last waypoint position error below 3m");
      flight.check(fabs(-flight.truth.position[2] - route[2][2]) < 1, "sustained last waypoint altitude error below 1m");
    }
  }
  printf("%s: last waypoint error=%.2fm altitude=%.2fm closest=(%.2f,%.2f,%.2f) halfway=(%.2f,%.2f)\n", flight.scenario.name,
      closest[2], -flight.truth.position[2], closest[0], closest[1], closest[2], halfway[1], halfway[2]);
  for (unsigned i = 1; i < 3; i++)
    flight.check(fabs(halfway[i] - 0.5 * (route[i - 1][2] + route[i][2])) < 1, "altitude changes over the whole leg");

  // Switching the mission off hands control back to the pilot.
  flight.mission_switch = false;
  flight.run(100);
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override && flags.arm_state, "mission switch hands back");
}

void test_navigation_motor_loop_wrong_heading() {
  // Acro flying can leave the integrated heading far off while its confidence
  // still reads as usable. Turn the airframe without a gyro reading to model it.
  const struct { scenario_t scenario; double error_deg; } cases[] = {
      {{"wrong heading", 100, true}, 100},
      {{"reversed heading/wind", 250, true, 2.0, -1.5}, 170},
  };
  for (const auto &test : cases) {
    flight_t flight(test.scenario);
    flight.depart();
    const double half = test.error_deg * M_PI / 360;
    const double c = cos(half), s = sin(half);
    const double q[4] = {flight.truth.q[0], flight.truth.q[1], flight.truth.q[2], flight.truth.q[3]};
    flight.truth.q[0] = c * q[0] - s * q[3];
    flight.truth.q[1] = c * q[1] - s * q[2];
    flight.truth.q[2] = c * q[2] + s * q[1];
    flight.truth.q[3] = c * q[3] + s * q[0];
    flight.truth.update_rotation();
    flight.start_return();
    const double start[2] = {flight.truth.position[0], flight.truth.position[1]};
    bool acquired = false;
    double stray = 0;
    for (unsigned i = 0; i < 40000 && !(acquired && state.nav_state == NAV_STATE_NAVIGATE); i++) {
      flight.step();
      acquired |= state.nav_state == NAV_STATE_ACQUIRE_HEADING;
      stray = fmax(stray, hypot(flight.truth.position[0] - start[0], flight.truth.position[1] - start[1]));
    }
    printf("%s: stray before relearning=%.2fm\n", flight.scenario.name, stray);
    flight.check(acquired && state.nav_state == NAV_STATE_NAVIGATE, "diverging return relearns the heading");
    flight.check(stray < 130, "divergence caught before flying far off");
    flight.finish_return();
  }
}

void test_navigation_motor_loop_gusty_cruise() {
  // Navigation optimizes for the distance closing at a steady rate: gusts may
  // move the speed, but should not pitch the vehicle back and forth.
  // Real receivers report velocity with about 0.2 m/s of noise, and the
  // barometer reads turbulence in forward flight.
  flight_t flight({"gusty cruise", 100, true, 0, 0, 0.5f, false, 0.35, 0.4});
  flight.depart();
  flight.mission_switch = true;
  flight.run(100);
  nav_command_t command = {.type = NAV_COMMAND_GOTO, .id = 1};
  // Waypoints store whole meters.
  const int16_t altitude = int16_t(lroundf(state.altitude));
  command.waypoint = {.coord = {.lon = int32_t(lround(-70 * 1e7 / 111194.93)), .lat = int32_t(lround(-70 * 1e7 / 111194.93))},
                      .altitude = altitude};
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "GOTO accepted");

  double previous_distance = -1, closing_sum = 0, closing_square = 0, pitch_sum = 0, pitch_square = 0, top_speed = 0;
  double throttle_sum = 0, throttle_square = 0, altitude_square = 0, altitude_worst = 0;
  unsigned samples = 0, cruising = 0;
  for (unsigned i = 0; i < 90000 && state.nav_state != NAV_STATE_HOLD; i++) {
    const double t = flight.tick * DT;
    // Two incommensurate gust periods around a steady crosswind.
    flight.truth.wind[0] = 1.5 * sin(0.7 * t) + 0.8 * sin(1.9 * t + 1);
    flight.truth.wind[1] = 1.0 + 1.2 * sin(0.5 * t + 2);
    flight.step();
    const double distance = hypot(flight.truth.position[0] + 70, flight.truth.position[1] + 70);
    // Cruise begins once the leg has had time to reach its speed.
    if (state.nav_state == NAV_STATE_NAVIGATE && !cruising) cruising = i + 6000;
    if (state.nav_state != NAV_STATE_NAVIGATE || i < cruising || distance < 40 || flight.tick % 100) continue;
    if (previous_distance > 0 && distance < 220) {
      const double closing = (previous_distance - distance) / 0.1;
      const double pitch = double(state.rx_override.pitch) * profile.rate.level_max_angle;
      closing_sum += closing;
      closing_square += closing * closing;
      pitch_sum += pitch;
      pitch_square += pitch * pitch;
      top_speed = fmax(top_speed, hypot(flight.truth.velocity[0], flight.truth.velocity[1]));
      throttle_sum += double(state.throttle);
      throttle_square += double(state.throttle) * double(state.throttle);
      const double altitude_error = -flight.truth.position[2] - altitude;
      altitude_square += altitude_error * altitude_error;
      altitude_worst = fmax(altitude_worst, fabs(altitude_error));
      samples++;
    }
    previous_distance = distance;
  }
  flight.check(samples > 200, "cruise segment flown");
  const auto spread = [samples](double sum, double square) {
    const double mean = sum / samples;
    return sqrt(fmax(square / samples - mean * mean, 0));
  };
  const double pitch_spread = spread(pitch_sum, pitch_square);
  printf("%s: closing=%.2f+-%.2fm/s pitch=%.1f+-%.2fdeg top speed=%.2fm/s throttle=+-%.3f altitude rms=%.2fm worst=%.2fm\n",
      flight.scenario.name, closing_sum / samples, spread(closing_sum, closing_square), pitch_sum / samples, pitch_spread,
      top_speed, spread(throttle_sum, throttle_square), sqrt(altitude_square / samples), altitude_worst);
  flight.check(top_speed < double(profile.navigation.travel_speed) + 2, "gusts do not run away with the speed");
  // Trimming the cruise speed at the full integral rate reaches 1.5 degrees here.
  flight.check(pitch_spread < 1.45, "cruise pitch rides out gusts");
  flight.check(altitude_worst < 1, "altitude holds within a meter");
}

static mission_waypoint_t flight_waypoint(double north, double east, int16_t altitude, uint8_t type) {
  return {
      .coord = {.lon = int32_t(lround(east * 1e7 / 111194.93)), .lat = int32_t(lround(north * 1e7 / 111194.93))},
      .altitude = altitude,
      .type = type,
  };
}

// Distance from the line through a and b, meters.
static double flight_cross_track(const double *a, const double *b, double north, double east) {
  const double leg[2] = {b[0] - a[0], b[1] - a[1]};
  return fabs(leg[0] * (east - a[1]) - leg[1] * (north - a[0])) / hypot(leg[0], leg[1]);
}

void test_navigation_motor_loop_pass_mission() {
  flight_t flight({"pass", 100, true, 1.0, 0.5});
  flight.depart();
  // Two 90 degree corners flown through, then a stop on the last waypoint.
  const double origin[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double route[3][2] = {{origin[0] + 50, origin[1]}, {origin[0] + 50, origin[1] + 50}, {origin[0], origin[1] + 50}};
  const uint8_t types[3] = {MISSION_WAYPOINT_PASS, MISSION_WAYPOINT_PASS, MISSION_WAYPOINT_STOP};
  mission = {.count = 3, .end_action = MISSION_END_HOLD};
  for (unsigned i = 0; i < 3; i++)
    mission.waypoints[i] = flight_waypoint(route[i][0], route[i][1], 10, types[i]);
  flight.mission_switch = true;
  flight.run(100);
  flight.check(state.nav_target == NAV_TARGET_MISSION && state.nav_state >= NAV_STATE_CLIMB, "mission accepted");

  double corner_speed[2] = {1e9, 1e9}; // slowest within 10 m of each corner
  double cross_track = 0;              // worst after settling onto each later leg
  double corner_miss[2] = {1e9, 1e9};  // closest approach to each corner
  for (unsigned i = 0; i < 80000; i++) {
    flight.step();
    flight.check(state.nav_target == NAV_TARGET_MISSION && flags.arm_state, "mission remains armed and active");
    const unsigned index = state.mission_index;
    const double north = flight.truth.position[0], east = flight.truth.position[1];
    const double speed = hypot(flight.truth.velocity[0], flight.truth.velocity[1]);
    for (unsigned c = 0; c < 2; c++)
      corner_miss[c] = fmin(corner_miss[c], hypot(north - route[c][0], east - route[c][1]));
    if (index > 0) {
      flight.check(state.nav_state != NAV_STATE_TURN, "corners are flown through without stopping to turn");
      const double from_corner = hypot(north - route[index - 1][0], east - route[index - 1][1]);
      if (index < 3 && from_corner < 10)
        corner_speed[index - 1] = fmin(corner_speed[index - 1], speed);
      // Measured once the corner is behind and before the final stop.
      if (from_corner > 25 && hypot(north - route[index][0], east - route[index][1]) > 10)
        cross_track = fmax(cross_track, flight_cross_track(route[index - 1], route[index], north, east));
    }
    if (i >= 70000) {
      flight.check(index == 2 && state.nav_state == NAV_STATE_HOLD, "holds the last waypoint");
      flight.check(hypot(north - route[2][0], east - route[2][1]) < 3, "stops on the last waypoint");
    }
  }
  printf("%s: corner speed=(%.2f,%.2f)m/s corner miss=(%.2f,%.2f)m cross-track=%.2fm\n", flight.scenario.name,
      corner_speed[0], corner_speed[1], corner_miss[0], corner_miss[1], cross_track);
  for (double speed : corner_speed)
    flight.check(speed > 1.5 && speed < 1e9, "corner speed carried through the waypoint");
  flight.check(cross_track < 5, "later legs follow the line between waypoints");
}

void test_navigation_motor_loop_arc_mission() {
  flight_t flight({"arc", 100, true, 1.0, 0.5});
  flight.depart();
  // North, then round a half circle of 30 m radius that carries on from that
  // leg and comes back south, both flown through, and a stop.
  const double origin[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double route[3][2] = {{origin[0] + 60, origin[1]}, {origin[0] + 60, origin[1] + 60}, {origin[0] + 20, origin[1] + 60}};
  const double center[2] = {origin[0] + 60, origin[1] + 30};
  const uint8_t types[3] = {MISSION_WAYPOINT_PASS, MISSION_WAYPOINT_PASS, MISSION_WAYPOINT_STOP};
  mission = {.count = 3, .end_action = MISSION_END_HOLD};
  for (unsigned i = 0; i < 3; i++)
    mission.waypoints[i] = flight_waypoint(route[i][0], route[i][1], 10, types[i]);
  mission.waypoints[1].arc = 180;
  flight.mission_switch = true;
  flight.run(100);
  flight.check(state.nav_target == NAV_TARGET_MISSION && state.nav_state >= NAV_STATE_CLIMB, "mission accepted");

  double radial_error = 0, top = 0, slowest = 1e9, heading_error = 0;
  for (unsigned i = 0; i < 80000; i++) {
    flight.step();
    flight.check(state.nav_target == NAV_TARGET_MISSION && flags.arm_state, "mission remains armed and active");
    const double north = flight.truth.position[0], east = flight.truth.position[1];
    if (state.mission_index > 0)
      flight.check(state.nav_state != NAV_STATE_TURN, "the arc is flown without stopping to turn");
    if (state.mission_index == 1) {
      const double speed = hypot(flight.truth.velocity[0], flight.truth.velocity[1]);
      radial_error = fmax(radial_error, fabs(hypot(north - center[0], east - center[1]) - 30));
      top = fmax(top, north - center[0]);
      slowest = fmin(slowest, speed);
      // The nose follows the arc round, east at its top.
      if (fabs(east - center[1]) < 1)
        heading_error = fmax(heading_error, fabs(remainder(state.heading - 90.0, 360.0)));
    }
    if (i >= 70000) {
      flight.check(state.mission_index == 2 && state.nav_state == NAV_STATE_HOLD, "holds the last waypoint");
      flight.check(hypot(north - route[2][0], east - route[2][1]) < 3, "stops on the last waypoint");
    }
  }
  printf("%s: radial error=%.2fm top=%.2fm slowest=%.2fm/s heading error=%.1fdeg\n", flight.scenario.name,
      radial_error, top, slowest, heading_error);
  flight.check(top > 26, "flies round the arc rather than along its chord");
  flight.check(radial_error < 2, "follows the arc");
  flight.check(slowest > 3, "speed carried round the arc");
  flight.check(heading_error < 20, "nose follows the arc");
}

void test_navigation_motor_loop_long_arc() {
  flight_t flight({"long arc", 100, true, 1.0, 0.5});
  flight.depart();
  // Three quarters of a circle of 12 m radius between stops 17 m apart: the
  // second is never farther away than the arc is long.
  const double origin[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double route[2][2] = {{origin[0] + 30, origin[1]}, {origin[0] + 42, origin[1] + 12}};
  const double center[2] = {origin[0] + 42, origin[1]};
  mission = {.count = 2, .end_action = MISSION_END_HOLD};
  for (unsigned i = 0; i < 2; i++)
    mission.waypoints[i] = flight_waypoint(route[i][0], route[i][1], 10, MISSION_WAYPOINT_STOP);
  mission.waypoints[1].arc = 270;
  flight.mission_switch = true;
  flight.run(100);

  double radial_error = 0, farthest = 0, fastest = 0;
  for (unsigned i = 0; i < 80000; i++) {
    flight.step();
    flight.check(state.nav_target == NAV_TARGET_MISSION && flags.arm_state, "mission remains armed and active");
    flight.check(state.nav_state != NAV_STATE_NAV_FAILED, "the arc counts as progress");
    const double north = flight.truth.position[0], east = flight.truth.position[1];
    if (state.mission_index == 1 && !nav_route.complete && state.nav_state == NAV_STATE_NAVIGATE) {
      radial_error = fmax(radial_error, fabs(hypot(north - center[0], east - center[1]) - 12));
      farthest = fmax(farthest, hypot(north - route[1][0], east - route[1][1]));
      fastest = fmax(fastest, hypot(flight.truth.velocity[0], flight.truth.velocity[1]));
    }
    if (i >= 70000) {
      flight.check(state.mission_index == 1 && state.nav_state == NAV_STATE_HOLD, "holds the last waypoint");
      flight.check(hypot(north - route[1][0], east - route[1][1]) < 3, "stops on the last waypoint");
    }
  }
  printf("%s: radial error=%.2fm farthest=%.2fm fastest=%.2fm/s\n", flight.scenario.name, radial_error, farthest, fastest);
  flight.check(farthest > 20, "flies round the far side of the circle");
  flight.check(radial_error < 2, "follows the arc");
  // Slower than the travel speed the wider arc is flown at.
  flight.check(fastest < 4.7, "speed limited for the arc's radius");
}

struct leg_sway_t {
  double cross_rms, cross_worst, roll_spread, yaw_rate_spread, heading_worst;
};

// A long mission leg at the logged cruise settings, 211 degrees through a
// crosswind. Cross-track is measured on truth; roll is the navigation command.
// poor_gps reports the logged accuracy, 5 m and 1.5 m/s, with velocity errors
// that wander over seconds around velocity_bias, and position errors of wander.
// gyro_drift is degrees/s the yaw gyro reads high from the start of the leg.
static leg_sway_t flight_long_leg(scenario_t scenario, double gust, double wander, double velocity_bias = 0, unsigned poor_gps = 0, double gyro_drift = 0) {
  flight_t flight(scenario);
  flight.envelope = 700;
  flight.depart();
  profile.navigation.travel_speed = 8.33f;
  profile.rate.level_max_angle = 65;
  const double course = 211 * M_PI / 180;
  const double along[2] = {cos(course), sin(course)};
  const double across[2] = {-along[1], along[0]};
  const double start[2] = {flight.truth.position[0], flight.truth.position[1]};
  const double end[2] = {start[0] + 420 * along[0], start[1] + 420 * along[1]};
  mission = {.count = 1, .end_action = MISSION_END_HOLD};
  mission.waypoints[0] = flight_waypoint(end[0], end[1], 10, MISSION_WAYPOINT_STOP);
  flight.gyro_yaw_bias = gyro_drift * M_PI / 180;
  flight.mission_switch = true;
  flight.run(100);

  double cross_sum = 0, cross_square = 0, cross_worst = 0, roll_sum = 0, roll_square = 0, yaw_sum = 0, yaw_square = 0, heading_square = 0, heading_worst = 0;
  unsigned samples = 0, cruising = 0;
  for (unsigned i = 0; i < 90000 && state.nav_state != NAV_STATE_HOLD; i++) {
    const double t = flight.tick * DT;
    const double cross_wind = scenario.wind_east + gust * (sin(0.7 * t) + 0.6 * sin(1.9 * t + 1));
    const double head_wind = scenario.wind_north + 0.6 * gust * sin(0.5 * t + 2);
    flight.truth.wind[0] = cross_wind * across[0] - head_wind * along[0];
    flight.truth.wind[1] = cross_wind * across[1] - head_wind * along[1];
    // The receiver's position wanders slowly, as the logged accuracy did.
    const double drift = wander * (sin(0.31 * t) + 0.7 * sin(0.53 * t + 1.3));
    flight.gps_offset[0] = drift * across[0];
    flight.gps_offset[1] = drift * across[1];
    const double velocity_error = (poor_gps & 2) ? 0.8 * (sin(0.9 * t + 0.4) + 0.7 * sin(2.3 * t)) : 0;
    const double speed_error = (poor_gps & 2) ? 0.6 * sin(1.3 * t + 2.1) : 0;
    flight.gps_velocity_bias[0] = (velocity_bias + velocity_error) * across[0] + speed_error * along[0];
    flight.gps_velocity_bias[1] = (velocity_bias + velocity_error) * across[1] + speed_error * along[1];
    if (poor_gps & 1) {
      flight.gps_accuracy = 5;
      flight.gps_speed_accuracy = 1.5;
    }
    flight.step();
    flight.check(state.nav_target == NAV_TARGET_MISSION && flags.arm_state, "mission remains armed and active");
    if (state.nav_state == NAV_STATE_NAVIGATE && !cruising) cruising = i + 8000;
    const double north = flight.truth.position[0], east = flight.truth.position[1];
    if (state.nav_state != NAV_STATE_NAVIGATE || !cruising || i < cruising || hypot(north - end[0], east - end[1]) < 60 || flight.tick % 20)
      continue;
    const double cross = (north - start[0]) * across[0] + (east - start[1]) * across[1];
    const double roll = double(state.rx_override.roll) * profile.rate.level_max_angle;
    cross_sum += cross;
    cross_square += cross * cross;
    cross_worst = fmax(cross_worst, fabs(cross));
    roll_sum += roll;
    roll_square += roll * roll;
    yaw_sum += double(state.nav_yaw_rate);
    yaw_square += double(state.nav_yaw_rate) * double(state.nav_yaw_rate);
    const double heading_error = remainder(double(state.heading) - atan2(flight.truth.rotation[1][0], flight.truth.rotation[0][0]) * 180 / M_PI, 360);
    heading_square += heading_error * heading_error;
    heading_worst = fmax(heading_worst, fabs(heading_error));
    samples++;
  }
  flight.check(samples > 500, "cruise segment flown");
  const auto spread = [samples](double sum, double square) {
    const double mean = sum / samples;
    return sqrt(fmax(square / samples - mean * mean, 0));
  };
  const leg_sway_t result = {sqrt(cross_square / samples), cross_worst, spread(roll_sum, roll_square), spread(yaw_sum, yaw_square) * RADTODEG, heading_worst};
  printf("%s: cross-track rms=%.2fm mean=%.2fm worst=%.2fm roll=+-%.2fdeg yaw rate=+-%.2fdeg/s heading error rms=%.2f worst=%.2f confidence=%.2f\n", scenario.name,
      result.cross_rms, cross_sum / samples, result.cross_worst, result.roll_spread, result.yaw_rate_spread, sqrt(heading_square / samples), heading_worst, double(state.heading_confidence));
  return result;
}

void test_navigation_motor_loop_long_leg_sway() {
  // Logged: a 420 m leg at 8.3 m/s with 1.4-2 m/s receiver speed accuracy
  // banked +-10 degrees and swung the nose +-20 degrees while following carrot
  // corrections. The nose holds the line; the vehicle eases back onto it.
  const leg_sway_t gusts = flight_long_leg({"long leg gusts", 150, true, 0, 2.5, 0.5f, false, 0.35}, 1.5, 0);
  TEST_ASSERT_TRUE_MESSAGE(gusts.cross_worst < 2, "gusts: follows the line");
  TEST_ASSERT_TRUE_MESSAGE(gusts.roll_spread < 2.8, "gusts: banks steadily");
  TEST_ASSERT_TRUE_MESSAGE(gusts.yaw_rate_spread < 1, "gusts: the nose holds the line");
  TEST_ASSERT_TRUE_MESSAGE(gusts.heading_worst < 5, "gusts: heading stays referenced");

  const leg_sway_t wander = flight_long_leg({"long leg gusts wander", 150, true, 0, 2.5, 0.5f, false, 0.35}, 1.5, 3);
  TEST_ASSERT_TRUE_MESSAGE(wander.cross_worst < 6, "wander: follows the line");
  TEST_ASSERT_TRUE_MESSAGE(wander.roll_spread < 3.3, "wander: does not bank after the wander");
  TEST_ASSERT_TRUE_MESSAGE(wander.yaw_rate_spread < 1, "wander: the nose holds the line");

  const leg_sway_t poor = flight_long_leg({"long leg poor gps", 150, true, 0, 2.5, 0.5f, false, 0.35}, 1.5, 0, 0, 3);
  TEST_ASSERT_TRUE_MESSAGE(poor.cross_worst < 4, "poor gps: follows the line");
  TEST_ASSERT_TRUE_MESSAGE(poor.roll_spread < 5, "poor gps: banks less than the velocity errors ask");
  TEST_ASSERT_TRUE_MESSAGE(poor.yaw_rate_spread < 2, "poor gps: the nose holds the line");
  TEST_ASSERT_TRUE_MESSAGE(poor.heading_worst < 8, "poor gps: heading stays referenced");

  const leg_sway_t biased = flight_long_leg({"long leg poor gps bias wander", 150, true, 0, 2.5, 0.5f, false, 0.35}, 1.5, 5, 1.0, 3);
  TEST_ASSERT_TRUE_MESSAGE(biased.cross_worst < 12, "biased: stays near the line");
  TEST_ASSERT_TRUE_MESSAGE(biased.roll_spread < 6, "biased: banks less than the velocity errors ask");
  TEST_ASSERT_TRUE_MESSAGE(biased.yaw_rate_spread < 2.2, "biased: the nose holds the line");
  TEST_ASSERT_TRUE_MESSAGE(biased.heading_worst < 13, "biased: the course offset keeps heading referenced");

  // Cruise along a course cannot reveal a steady yaw drift: the velocity loop
  // keeps the track whichever way the nose points. The line still holds.
  const leg_sway_t drift = flight_long_leg({"long leg gyro drift", 150, true, 0, 2.5, 0.5f, false, 0.35}, 1.5, 0, 0, 0, 0.5);
  TEST_ASSERT_TRUE_MESSAGE(drift.cross_worst < 2, "gyro drift: follows the line");
}

// Ground start through a mission TAKEOFF to the first waypoint at cruise
// meters, ending in a LAND.
static void flight_takeoff_mission(flight_t &flight, int16_t cruise = 10) {
  flight.run(3000);
  flight.check(!flags.arm_state && state.gps_health.lock && flags.altitude_valid, "ground initialization");
  mission = {.count = 3, .end_action = MISSION_END_HOLD};
  mission.waypoints[0] = flight_waypoint(1, 1, 8, MISSION_WAYPOINT_TAKEOFF);
  mission.waypoints[1] = flight_waypoint(60, 20, cruise, MISSION_WAYPOINT_STOP);
  mission.waypoints[2] = flight_waypoint(40, 50, 0, MISSION_WAYPOINT_LAND);
  flight.arm = true;
  flight.run(300);
  flight.check(flags.arm_state && flags.home_valid, "arming and home capture");

  // The takeoff climbs where the craft stands: only at its waypoint.
  const mission_waypoint_t takeoff = mission.waypoints[0];
  mission.waypoints[0] = flight_waypoint(20, 0, 8, MISSION_WAYPOINT_TAKEOFF);
  flight.mission_switch = true;
  flight.run(500);
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override, "no takeoff away from its waypoint");
  flight.mission_switch = false;
  flight.run(100);
  mission.waypoints[0] = takeoff;

  flight.mission_switch = true;
  flight.run(500);
  flight.check(state.nav_state == NAV_STATE_TAKEOFF_READY && state.nav_target == NAV_TARGET_MISSION, "takeoff waits for the throttle stick");
  flight.check(state.throttle == 0 && flight.truth.position[2] >= 0, "motors stay stopped on the ground");
  flight.throttle = 0.5f;
}

void test_navigation_motor_loop_takeoff_and_land() {
  const scenario_t scenarios[] = {
      {"takeoff/land", 100, true, 1.0, -0.5},
      {"takeoff/land in ground effect", 100, true, 1.0, -0.5, 0.5f, false, 0, 0, 4},
  };
  for (const auto &scenario : scenarios) {
  flight_t flight(scenario);
  flight_takeoff_mission(flight);

  bool lifted = false, landing = false;
  double climb_top = 0, touchdown_speed = -1, flight_error = 0, landing_error = 0;
  unsigned i = 0;
  for (; i < 150000 && flags.arm_state; i++) {
    flight.step();
    const double height = -flight.truth.position[2];
    double &altitude_error = landing ? landing_error : flight_error;
    if (flags.altitude_valid)
      altitude_error = fmax(altitude_error, fabs(double(state.altitude) - height));
    lifted = lifted || height > 0.5;
    if (state.mission_index == 0 && lifted)
      climb_top = fmax(climb_top, height);
    landing = landing || state.nav_state == NAV_STATE_LAND;
    if (landing && touchdown_speed < 0 && height < 0.01)
      touchdown_speed = flight.truth.velocity[2];
    if (flags.arm_state && !landing)
      flight.check(state.nav_target == NAV_TARGET_MISSION, "mission flies until the landing");
  }
  const double north = flight.truth.position[0], east = flight.truth.position[1];
  printf("%s: climb top=%.2fm touchdown=%.2fm/s disarmed after %.1fs at (%.2f,%.2f) altitude error=%.2fm, landing %.2fm\n",
      flight.scenario.name, climb_top, touchdown_speed, i * 1e-3, north, east, flight_error, landing_error);
  flight.check(flight_error < 1, "altitude estimate within a meter from takeoff until the landing");
  flight.check(lifted && fabs(climb_top - 8) < 1.5, "takeoff climbs in place to its altitude");
  flight.check(landing && !flags.arm_state, "touchdown disarms");
  flight.check(touchdown_speed >= 0 && touchdown_speed < 0.8, "slow final descent");
  flight.check(hypot(north - 40, east - 50) < 3, "lands on the LAND waypoint");

  // The raised arm switch does not arm again.
  flight.throttle = 0;
  flight.run(500);
  flight.check(!flags.arm_state, "re-arming needs the arm switch cycled");
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override, "navigation released after disarm");
  }
}

// A barometer in the craft's own wash wanders and lags through the descent.
// That is neither the ground nor a stop: the landing keeps descending, slows
// for the ground and touches down softly.
void test_navigation_motor_loop_land_with_disturbed_barometer() {
  const scenario_t scenarios[] = {
      {.name = "land, barometer wanders 0.5m", .gps_delay_ms = 100, .gps_jitter = true, .baro_noise = 0.5, .baro_lag = 0.2},
      {.name = "land, barometer wanders 1m", .gps_delay_ms = 100, .gps_jitter = true, .baro_noise = 1.0, .baro_lag = 0.2},
      {.name = "land, barometer wanders 1m over wash", .gps_delay_ms = 100, .gps_jitter = true, .baro_noise = 1.0, .ground_dip = 4, .baro_lag = 0.3},
  };
  for (const auto &scenario : scenarios) {
    flight_t flight(scenario);
    flight_takeoff_mission(flight, 20);

    bool landing = false;
    double touchdown_speed = -1, landing_error = 0, slowest = 10, stalled = 0, longest_stall = 0;
    unsigned i = 0, landing_start = 0;
    for (; i < 200000 && flags.arm_state; i++) {
      flight.step();
      const double height = -flight.truth.position[2];
      if (!landing && state.nav_state == NAV_STATE_LAND) {
        landing = true;
        landing_start = i;
      }
      if (!landing)
        continue;
      if (touchdown_speed < 0 && height < 0.01)
        touchdown_speed = flight.truth.velocity[2];
      if (touchdown_speed >= 0 || i - landing_start < 3000)
        continue;
      // Descending, clear of the ground.
      landing_error = fmax(landing_error, fabs(double(state.altitude) - height));
      slowest = fmin(slowest, flight.truth.velocity[2]);
      stalled = flight.truth.velocity[2] < 0.15 ? stalled + DT : 0;
      longest_stall = fmax(longest_stall, stalled);
    }
    printf("%s: touchdown=%.2fm/s slowest descent=%.2fm/s longest stall=%.2fs altitude error=%.2fm disarmed after %.1fs\n",
        flight.scenario.name, touchdown_speed, slowest, longest_stall, landing_error, i * 1e-3);
    flight.check(landing && !flags.arm_state, "touchdown disarms");
    flight.check(touchdown_speed >= 0 && touchdown_speed < 1.0, "soft touchdown");
    flight.check(longest_stall < 0.5, "the descent does not stop in the air");
    // No worse than the barometer itself: three standard deviations and its lag.
    flight.check(landing_error < 3 * scenario.baro_noise + 0.5, "altitude estimate follows the descent");
  }
}

void test_navigation_motor_loop_takeoff_stick_abort() {
  flight_t flight({"takeoff abort", 100, true});
  flight_takeoff_mission(flight);
  for (unsigned i = 0; i < 20000 && -flight.truth.position[2] < 4; i++) flight.step();
  flight.check(state.nav_state == NAV_STATE_TAKEOFF, "climbing out of the takeoff");

  // Roll hands control back from the climb, at the raised throttle stick.
  const double height = -flight.truth.position[2];
  flight.roll = 0.3f;
  flight.run(100);
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override && flags.arm_state, "stick takes control back");
  flight.roll = 0;
  double lowest = height;
  for (unsigned i = 0; i < 3000; i++) {
    flight.pilot_height(height);
    flight.step();
    lowest = fmin(lowest, -flight.truth.position[2]);
  }
  printf("%s: handback at %.2fm, lowest %.2fm\n", flight.scenario.name, height, lowest);
  flight.check(lowest > height - 1.5, "handback does not drop the craft");

  // A takeoff runs once per arm: the mission switch cycled in the air climbs
  // in place to the takeoff altitude and continues the route.
  flight.mission_switch = false;
  flight.run(100);
  flight.mission_switch = true;
  flight.run(100);
  flight.check(state.nav_target == NAV_TARGET_MISSION && state.nav_state != NAV_STATE_TAKEOFF_READY &&
                   state.nav_state != NAV_STATE_TAKEOFF_SPINUP && state.nav_state != NAV_STATE_TAKEOFF,
               "the restarted mission climbs in place instead of taking off again");
  for (unsigned i = 0; i < 20000 && state.mission_index == 0; i++) flight.step();
  flight.check(state.mission_index == 1, "continues to the first waypoint");
}

void test_navigation_motor_loop_takeoff_rth_switch_cancels() {
  flight_t flight({"takeoff cancel", 100, true});
  flight_takeoff_mission(flight);
  flight.throttle = 0;
  // The held RTH switch cancels the waiting takeoff and does not lift off itself.
  flight.rth = true;
  flight.run(1000);
  flight.check(state.nav_state < NAV_STATE_CLIMB && !flags.controls_override, "the RTH switch cancels the takeoff");
  // Handed back to the pilot's lowered throttle stick.
  flight.check(state.throttle < 0.05f && flight.truth.position[2] >= 0, "stays on the ground");
  flight.rth = false;
  flight.mission_switch = false;
  flight.run(100);
  flight.check(state.nav_state == NAV_STATE_INACTIVE, "releasing the switches clears the cancel");
}

void test_navigation_motor_loop_takeoff_from_a_slope() {
  // Resting tilted, angle mode reads the slope as an attitude error. Waiting
  // armed and spinning up on the ground must not integrate it.
  flight_t flight({"sloped takeoff", 100, true});
  flight.truth.ground_tilt = 8 * M_PI / 180;
  flight_takeoff_mission(flight);
  flight.throttle = 0;
  flight.run(2000);
  flight.check(state.nav_state == NAV_STATE_TAKEOFF_READY, "waiting for the throttle stick");
  flight.throttle = 0.5f;
  double worst_iterm = 0;
  for (unsigned i = 0; i < 20000 && state.nav_state != NAV_STATE_TAKEOFF; i++) {
    flight.step();
    worst_iterm = fmax(worst_iterm, fmax(fabs(state.pid_i_term.roll), fabs(state.pid_i_term.pitch)));
  }
  printf("%s: worst I-term before lift-off %.3f\n", flight.scenario.name, worst_iterm);
  flight.check(state.nav_state == NAV_STATE_TAKEOFF, "lifts off");
  flight.check(worst_iterm < 0.01, "no I-term before lift-off");
  for (unsigned i = 0; i < 20000 && state.mission_index == 0; i++) flight.step();
  flight.check(state.mission_index == 1, "climbs out to the first waypoint");
}

void test_navigation_motor_loop_takeoff_spinup_cancels() {
  // Spinning up on the ground, an RTH request, a lost sensor, the mission
  // switch turned off or a lost link stops the motors instead of climbing
  // home, jumping to the raised throttle stick or lifting off without a pilot.
  static const char *const names[] = {"spin-up rth", "spin-up gps loss", "spin-up switch off", "spin-up link loss"};
  for (unsigned cause = 0; cause < 4; cause++) {
    flight_t flight({names[cause], 100, true});
    flight_takeoff_mission(flight);
    flight.run(300);
    flight.check(state.nav_state == NAV_STATE_TAKEOFF_SPINUP && state.throttle > 0 && flight.truth.position[2] >= 0, "spinning up on the ground");
    if (cause == 0)
      flight.rth = true;
    else if (cause == 1)
      flight.gps_available = false;
    else if (cause == 2)
      flight.mission_switch = false;
    else
      flight.rc_available = false;
    for (unsigned i = 0; i < 3000 && flags.arm_state; i++) flight.step();
    flight.check(!flags.arm_state && state.nav_state < NAV_STATE_CLIMB, "the takeoff ends disarmed");
    flight.check(flight.truth.position[2] > -0.1, "never left the ground");
  }
}

void test_navigation_motor_loop_land_through_gps_loss() {
  flight_t flight({"land gps loss", 100, true});
  flight_takeoff_mission(flight);
  for (unsigned i = 0; i < 150000 && state.nav_state != NAV_STATE_LAND; i++) flight.step();
  flight.check(state.nav_state == NAV_STATE_LAND && -flight.truth.position[2] > 5, "landing from height");

  // The descent needs only the barometer: it lands level where it is.
  flight.gps_available = false;
  unsigned i = 0;
  for (; i < 60000 && flags.arm_state; i++) {
    flight.step();
    if (flags.arm_state)
      flight.check(state.nav_state == NAV_STATE_LAND, "the landing continues without GPS");
  }
  printf("%s: disarmed %.1fs after the loss, %.2fm off the waypoint\n", flight.scenario.name, i * 1e-3,
      hypot(flight.truth.position[0] - 40, flight.truth.position[1] - 50));
  flight.check(!flags.arm_state && flight.truth.position[2] > -0.05, "touchdown disarms");
}

// As flown: the LAND ground entered tens of meters too high starts the final
// descent far up, where the barometer rising for a few seconds holds the
// altitude still. Winding the trim down for that, the accelerometer shows
// the craft falling with its thrust, and the trim comes straight back.
void test_navigation_motor_loop_land_stall_aloft() {
  flight_t flight({"land, descent stalls aloft", 100, true});
  flight_takeoff_mission(flight, 30);
  mission.waypoints[2].altitude = 20;
  for (unsigned i = 0; i < 150000 && state.nav_state != NAV_STATE_LAND; i++) flight.step();
  for (unsigned i = 0; i < 60000 && -flight.truth.position[2] > 23; i++) flight.step();
  flight.check(state.nav_state == NAV_STATE_LAND && -flight.truth.position[2] > 20, "final descent from height");

  double fastest = 0;
  for (unsigned i = 0; i < 12000 && flags.arm_state; i++) {
    if (i < 4000)
      flight.baro_drift += 0.75 * DT;
    flight.step();
    fastest = fmax(fastest, flight.truth.velocity[2]);
  }
  printf("%s: fastest descent=%.2fm/s at %.1fm\n", flight.scenario.name, fastest, -flight.truth.position[2]);
  flight.check(flags.arm_state && state.nav_state == NAV_STATE_LAND, "the landing continues");
  flight.check(fastest < 1.5, "no plunge while the altitude holds still in the air");
}

// As flown: GPS altitude 10 m off drags the estimate low, and a wash that
// builds from a meter up keeps the barometer sinking after touchdown, so the
// altitude shows a descent going on. The accelerometer shows the ground
// carrying the craft once the trim winds down: no hop on hover throttle, and
// a prompt disarm.
void test_navigation_motor_loop_land_in_strong_wash() {
  struct {
    const char *name;
    double wash_height;
    int16_t ground;
  } const cases[] = {
      {"land, strong wash from 0.5m", 0.5, 0},
      {"land, strong wash from 1m", 1.0, 0},
      {"land, strong wash from 1m, ground entered 20m high", 1.0, 20},
  };
  for (const auto &test : cases) {
    flight_t flight({.name = test.name, .gps_delay_ms = 100, .gps_jitter = true, .configured_hover = 0.9f, .baro_noise = 0.3, .ground_dip = 6, .baro_lag = 0.2, .wash_height = test.wash_height});
    flight_takeoff_mission(flight, 30);
    mission.waypoints[2].altitude = test.ground;
    bool landing = false, down = false;
    double top = 0;
    unsigned touchdown = 0, hops = 0, i = 0;
    for (; i < 200000 && flags.arm_state; i++) {
      if (!landing && -flight.truth.position[2] > 5)
        flight.gps_height_error = fmax(flight.gps_height_error - 0.5 * DT, -12);
      flight.step();
      landing = landing || state.nav_state == NAV_STATE_LAND;
      const double height = -flight.truth.position[2];
      if (landing && !down && height < 0.01) {
        down = true;
        if (!touchdown)
          touchdown = i;
      } else if (down && height > 0.05) {
        down = false;
        hops++;
      }
      if (touchdown)
        top = fmax(top, height);
    }
    printf("%s: disarmed %.1fs after touchdown, %u hops to %.2fm\n", test.name, (i - touchdown) * 1e-3, hops, top);
    flight.check(landing && touchdown && !flags.arm_state, "touchdown disarms");
    flight.check(hops == 0, "stays on the ground");
    flight.check(i - touchdown < 5000, "disarms soon after touchdown");
  }
}

void test_navigation_motor_loop_land_reposition() {
  flight_t flight({"land reposition", 100, true});
  flight_takeoff_mission(flight);
  for (unsigned i = 0; i < 150000 && state.nav_state != NAV_STATE_LAND; i++) flight.step();
  for (unsigned i = 0; i < 3000; i++) flight.step();
  flight.check(state.nav_state == NAV_STATE_LAND && -flight.truth.position[2] > 4, "landing from height");

  // Forward stick, 1.2 m/s for 3 s, moves the landing point along the nose.
  const double heading = atan2(flight.truth.rotation[1][0], flight.truth.rotation[0][0]);
  const double start_north = flight.truth.position[0], start_east = flight.truth.position[1];
  flight.pitch = 0.6f;
  flight.run(3000);
  flight.pitch = 0;
  flight.check(state.nav_state == NAV_STATE_LAND, "the sticks do not end the landing");
  unsigned i = 0;
  for (; i < 60000 && flags.arm_state; i++) flight.step();
  const double north = flight.truth.position[0] - start_north, east = flight.truth.position[1] - start_east;
  const double along = north * cos(heading) + east * sin(heading);
  printf("%s: landed %.2fm along the nose, %.2fm across\n", flight.scenario.name, along,
      fabs(east * cos(heading) - north * sin(heading)));
  flight.check(!flags.arm_state && flight.truth.position[2] > -0.05, "touchdown disarms");
  flight.check(along > 2 && fabs(east * cos(heading) - north * sin(heading)) < 1, "lands where the sticks moved it");
}

void test_navigation_motor_loop_land_on_slope() {
  // An accelerometer reading low must not take the slope for a fall once the
  // trim winds down.
  struct {
    const char *name;
    double accel_scale;
  } const cases[] = {
      {"slope landing", 1.0},
      {"slope landing, accelerometer 8% low", 0.92},
  };
  for (const auto &test : cases) {
    flight_t flight({test.name, 100, true});
    flight_takeoff_mission(flight);
    for (unsigned i = 0; i < 20000 && -flight.truth.position[2] < 2; i++) flight.step();
    flight.check(state.nav_state == NAV_STATE_TAKEOFF, "climbing out of the takeoff");
    // The landing ground is steeper than the land detector's level check.
    flight.truth.ground_tilt = 35 * M_PI / 180;

    bool landing = false;
    unsigned i = 0, touchdown = 0;
    for (; i < 150000 && flags.arm_state; i++) {
      flight.step();
      if (!landing && state.nav_state == NAV_STATE_LAND) {
        landing = true;
        flight.truth.accel_scale = test.accel_scale;
      }
      if (landing && !touchdown && -flight.truth.position[2] < 0.01)
        touchdown = i;
    }
    printf("%s: disarmed %.1fs after touchdown, tilt %.1f deg\n", test.name, (i - touchdown) * 1e-3,
        double(state.attitude.roll) * 180 / M_PI);
    flight.check(landing && touchdown && !flags.arm_state, "touchdown on a slope disarms");
    // The estimated vertical speed and roll take seconds to settle on the slope.
    flight.check(i - touchdown < 15000, "disarms soon after touchdown");
  }
}

void test_navigation_motor_loop_gps_glitch() {
  // Multipath moves the reported position 25 m for 4 s while the craft holds
  // home; the reported velocity stays right. Navigation must not fly to it.
  flight_t flight({"gps glitch", 100, true, 1.0, -0.5});
  flight.depart();
  flight.start_return();
  flight.finish_return();
  double excursion = 0;
  for (unsigned i = 0; i < 40000; i++) {
    flight.gps_offset[0] = i < 4000 ? 25 : 0;
    flight.step();
    flight.check(state.nav_state >= NAV_STATE_CLIMB && flags.arm_state, "RTH survives the glitch");
    excursion = fmax(excursion, hypot(flight.truth.position[0], flight.truth.position[1]));
  }
  printf("%s: excursion=%.2fm home error=%.2fm\n", flight.scenario.name, excursion,
      hypot(flight.truth.position[0], flight.truth.position[1]));
  flight.check(excursion < 5, "a GPS glitch does not move the craft");
  flight.check(state.nav_state == NAV_STATE_HOLD && hypot(flight.truth.position[0], flight.truth.position[1]) < 3, "holds home again");
}

void test_navigation_motor_loop_gps_stall() {
  // As logged on 2026-11-02: accelerating toward a target, the receiver keeps
  // reporting the fix it stalled at for 4 s, then catches up at once.
  flight_t flight({"gps stall", 100, true});
  flight.depart();
  flight.mission_switch = true;
  flight.run(100);
  nav_command_t command = {.type = NAV_COMMAND_HOLD, .id = 1};
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "HOLD accepted");
  flight.run(15000);
  const double to[2] = {flight.truth.position[0] + 120, flight.truth.position[1]};
  command = {.type = NAV_COMMAND_GOTO, .id = 2};
  command.waypoint = {.coord = {.lon = int32_t(lround(to[1] * 1e7 / 111194.93)), .lat = int32_t(lround(to[0] * 1e7 / 111194.93))},
                      .altitude = int16_t(lroundf(state.altitude)), .speed = 80}; // 8 m/s
  flight.check(nav_command_apply(&command) == NAV_RESULT_OK, "GOTO accepted");
  for (unsigned i = 0; i < 20000 && hypot(flight.truth.velocity[0], flight.truth.velocity[1]) < 2; i++)
    flight.step();

  double top_speed = 0, overshoot = 0;
  unsigned arrived = 0;
  for (unsigned i = 0; i < 60000; i++) {
    flight.gps_frozen = i < 4000;
    flight.step();
    flight.check(state.nav_state >= NAV_STATE_CLIMB && flags.arm_state, "navigation survives the stall");
    top_speed = fmax(top_speed, hypot(flight.truth.velocity[0], flight.truth.velocity[1]));
    overshoot = fmax(overshoot, flight.truth.position[0] - to[0]);
    if (!arrived && hypot(flight.truth.position[0] - to[0], flight.truth.position[1] - to[1]) < 1 &&
        hypot(flight.truth.velocity[0], flight.truth.velocity[1]) < 0.3)
      arrived = i;
  }
  printf("%s: top speed=%.2fm/s overshoot=%.2fm arrived after %.1fs\n", flight.scenario.name, top_speed, overshoot, arrived * 1e-3);
  flight.check(top_speed < 11, "a stalled GPS does not run away with the speed");
  flight.check(overshoot < 5, "nor overshoot the target far");
  flight.check(arrived, "reaches the target once GPS catches up");
}

void test_navigation_motor_loop_baro_drift() {
  // Hovering at home, warming electronics make the barometer read 6 m high
  // over ten minutes, while GPS altitude wanders 1.5 m.
  flight_t flight({"baro drift", 100, true});
  flight.depart();
  flight.start_return();
  flight.finish_return();
  double worst = 0;
  for (unsigned i = 0; i < 600000; i++) {
    const double t = i * DT;
    flight.baro_drift = 6 * (1 - exp(-t / 200));
    flight.gps_height_error = 1.5 * sin(2 * M_PI * t / 100);
    flight.step();
    if (i >= 540000)
      worst = fmax(worst, fabs(-flight.truth.position[2] - flight.return_height));
  }
  printf("%s: worst altitude error over the last minute=%.2fm\n", flight.scenario.name, worst);
  flight.check(worst < 2.5, "GPS altitude corrects barometer drift");
}

void test_navigation_motor_loop_gps_altitude_off() {
  // As flown: within a minute of takeoff GPS altitude reads 12 m below its
  // home reference, while the barometer is right. That much disagreement is
  // not barometer drift, and the altitude stays on the barometer.
  flight_t flight({"GPS altitude off", 100, true});
  flight.depart();
  flight.start_return();
  flight.finish_return();
  double worst = 0;
  for (unsigned i = 0; i < 180000; i++) {
    flight.gps_height_error = fmax(flight.gps_height_error - 0.3 * DT, -12);
    flight.step();
    worst = fmax(worst, fabs(double(state.altitude) + flight.truth.position[2]));
  }
  printf("%s: worst altitude error=%.2fm\n", flight.scenario.name, worst);
  flight.check(worst < 1.5, "a GPS altitude far off does not move the altitude");
}

void test_navigation_motor_loop_home_altitude_averaged() {
  // GPS altitude reads 4 m high for the few seconds around arming after half
  // a minute on the bench. Home altitude, which the barometer drift
  // correction measures from, must not take that error.
  flight_t flight({"home altitude", 100, true});
  flight.run(30000);
  flight.gps_height_error = 4;
  flight.run(3000);
  flight.arm = true;
  flight.run(300);
  flight.check(flags.arm_state && flags.home_valid, "arming and home capture");
  flight.gps_height_error = 0;
  double worst = 0;
  for (unsigned i = 0; i < 240000; i++) {
    flight.pilot_height(8);
    flight.step();
    if (i >= 210000)
      worst = fmax(worst, fabs(double(state.altitude) + flight.truth.position[2]));
  }
  printf("%s: worst altitude error over the last 30 s=%.2fm\n", flight.scenario.name, worst);
  flight.check(worst < 1.5, "a GPS altitude error at arming does not become barometer drift");
}

void test_navigation_motor_loop_home_after_arming() {
  // Armed before GPS has a fix: home latches at the first valid fix while
  // still on the ground, but never once airborne, away from launch.
  flight_t flight({"home after arming", 100, true});
  flight.gps_available = false;
  flight.run(3000);
  flight.arm = true;
  flight.run(300);
  flight.check(flags.arm_state && !flags.home_valid, "no home without GPS");
  flight.gps_available = true;
  flight.run(3000);
  flight.check(flags.gps_valid && flags.home_valid, "home at the first valid fix on the ground");
  flight.check(hypot(double(state.home_distance), 0) < 2, "home is the launch point");

  flight_t airborne({"home not latched airborne", 100, true});
  airborne.gps_available = false;
  airborne.run(3000);
  airborne.arm = true;
  airborne.run(300);
  for (unsigned i = 0; i < 3000; i++) {
    airborne.pilot_height(5);
    airborne.step();
  }
  airborne.check(flags.in_air, "airborne");
  airborne.gps_available = true;
  for (unsigned i = 0; i < 3000; i++) {
    airborne.pilot_height(5);
    airborne.step();
  }
  airborne.check(flags.gps_valid && !flags.home_valid, "no home latched in the air");
}

// Failsafe RTH until it hovers at home.
static void flight_failsafe_returns(flight_t &flight) {
  double farthest = 0, fastest = 0;
  const double speed = hypot(flight.truth.velocity[0], flight.truth.velocity[1]);
  unsigned i = 0;
  for (; i < 120000 && state.nav_state != NAV_STATE_HOLD; i++) {
    flight.step();
    flight.check(flags.arm_state, "stays armed");
    farthest = fmax(farthest, hypot(flight.truth.position[0], flight.truth.position[1]));
    fastest = fmax(fastest, hypot(flight.truth.velocity[0], flight.truth.velocity[1]));
  }
  flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state == NAV_STATE_HOLD, "failsafe RTH reaches home");
  flight.run(15000);
  const double error = hypot(flight.truth.position[0], flight.truth.position[1]);
  printf("%s: home after %.1fs error=%.2fm farthest=%.1fm top speed=%.2fm/s\n", flight.scenario.name, i * 1e-3, error, farthest, fastest);
  flight.check(fastest < fmax(speed + 1, 8), "does not run away on the way");
  flight.check(error < 3, "holds home");
}

void test_navigation_motor_loop_failsafe_waits_out_gps_loss() {
  // GPS loses its lock before the link does: failsafe holds level until it returns.
  static const unsigned outages[] = {3000, 8000};
  for (const unsigned outage : outages) {
    flight_t flight({"failsafe gps loss", 100, true, 1.0, -0.5});
    flight.depart();
    flight.gps_available = false;
    for (unsigned i = 0; i < 2000; i++) {
      flight.pilot_height(8);
      flight.step();
    }
    flight.check(!flags.gps_usable, "GPS is out");
    const double height = -flight.truth.position[2];
    flight.rc_available = false;
    for (unsigned i = 0; i < outage; i++) {
      flight.step();
      flight.check(flags.arm_state && state.nav_state < NAV_STATE_CLIMB, "holds while GPS is out");
      flight.check(fabs(-flight.truth.position[2] - height) < 2, "holds the altitude");
    }
    flight.gps_available = true;
    flight.run(500);
    flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state >= NAV_STATE_CLIMB, "returns once GPS is back");
    flight_failsafe_returns(flight);
  }

  // Never back: the outputs drop.
  flight_t flight({"failsafe gps gone", 100, true});
  flight.depart();
  flight.gps_available = false;
  flight.run(1000);
  flight.rc_available = false;
  unsigned i = 0;
  for (; i < 20000 && flags.arm_state; i++) flight.step();
  flight.check(i > 10000 && i < 10500, "gives up on GPS after the wait");
}

void test_navigation_motor_loop_failsafe_rth_on_distrusted_gps() {
  // As flown on 2026-12-14: the position wanders tens of meters off what the
  // velocity carries, and the link is lost while navigation distrusts GPS.
  flight_t flight({"failsafe gps distrusted", 100, true, 1.0, -0.5});
  flight.depart();
  flight.gps_accuracy = 6;
  for (unsigned i = 0; i < 5000 && flags.gps_valid; i++) {
    flight.gps_offset[0] += 8 * DT;
    flight.pilot_height(8);
    flight.step();
  }
  flight.check(!flags.gps_valid && flags.gps_usable, "GPS is distrusted but usable");
  flight.rc_available = false;
  flight.run(500);
  flight.check(!flags.gps_valid && state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state >= NAV_STATE_CLIMB,
      "failsafe RTH starts on it");
  flight.gps_offset[0] = 0;
  flight.gps_accuracy = 0.5;
  flight_failsafe_returns(flight);
}

void test_navigation_motor_loop_failsafe_rth_gps_stall() {
  // Returning, the receiver keeps reporting the fix it froze at for 6 s: the
  // return holds level instead of flying on the stale speed.
  flight_t flight({"failsafe rth gps stall", 100, true});
  flight.depart();
  flight.rc_available = false;
  for (unsigned i = 0; i < 40000 && state.nav_state != NAV_STATE_NAVIGATE; i++) flight.step();
  flight.run(2000);
  flight.check(state.nav_state == NAV_STATE_NAVIGATE, "flying home");
  flight.gps_frozen = true;
  double fastest = 0;
  for (unsigned i = 0; i < 6000; i++) {
    flight.step();
    flight.check(flags.arm_state && state.nav_state >= NAV_STATE_CLIMB, "the return survives the stall");
    fastest = fmax(fastest, hypot(flight.truth.velocity[0], flight.truth.velocity[1]));
  }
  flight.gps_frozen = false;
  printf("%s: top speed stalled=%.2fm/s\n", flight.scenario.name, fastest);
  flight.check(fastest < 11, "a stalled GPS does not run away with the speed");
  flight_failsafe_returns(flight);
}

void test_navigation_motor_loop_failsafe_rth_after_turn() {
  // As flown on 2026-12-14: a long fast turn tilts the attitude estimate, whose
  // phantom acceleration then costs GPS its trust. Losing the link at any
  // point after it still returns.
  static const unsigned losses[] = {0, 2000, 5000};
  for (const unsigned after : losses) {
    flight_t flight({"failsafe after turn", 100, true});
    flight.envelope = 400;
    flight.depart();
    flight.pitch = 0.8f;
    flight.roll = 0.5f;
    flight.yaw = 0.25f;
    double trust = 1, tilt_error = 0;
    for (unsigned i = 0; i < 12000 + after; i++) {
      if (i == 12000) flight.roll = flight.yaw = 0;
      flight.pilot_height(8);
      flight.step();
      trust = fmin(trust, double(state.gps_trust));
      const double up = state.GEstG.roll * flight.truth.rotation[2][1] + state.GEstG.pitch * flight.truth.rotation[2][0] + state.GEstG.yaw * flight.truth.rotation[2][2];
      tilt_error = fmax(tilt_error, acos(fmin(1, up)) * 180 / M_PI);
    }
    printf("%s: lowest trust=%.2f now %.2f valid=%u error=%.1fm attitude off %.1f deg\n", flight.scenario.name, trust,
        double(state.gps_trust), unsigned(flags.gps_valid), double(state.gps_position_error), tilt_error);
    flight.rc_available = false;
    flight.run(500);
    flight.check(state.failsafe_owner == FAILSAFE_OWNER_RTH && state.nav_state >= NAV_STATE_CLIMB, "failsafe RTH starts");
    flight_failsafe_returns(flight);
  }
}

// Difference between the strongest and weakest motor for a roll demand.
static float mixer_roll_spread(float cell_voltage) {
  state.vbat_sag_filtered = cell_voltage;
  motor_mixer_calc();
  float min = state.output[0];
  float max = state.output[0];
  for (unsigned i = 1; i < MULTI_MOTOR_COUNT; i++) {
    min = fminf(min, state.output[i]);
    max = fmaxf(max, state.output[i]);
  }
  return max - min;
}

void test_motor_voltage_compensation() {
  profile_set_defaults(&profile);
  for (unsigned i = 0; i < MULTI_MOTOR_COUNT; i++) {
    target.outputs[profile.outputs[i].target_output] = {.pin = static_cast<gpio_pins_t>(PIN_A0 + i), .caps = OUTPUT_CAP_DSHOT};
  }
  output_masks_update();
  flags.in_air = 0;
  state.lipo_cell_count = 1;
  state.throttle = 0.5f;
  state.pidoutput = {{0.1f, 0.0f, 0.0f}};

  profile.voltage.pid_voltage_compensation = PID_VOLTAGE_COMPENSATION_ACTIVE;
  const float reference = mixer_roll_spread(3.85f);
  TEST_ASSERT_TRUE(reference > 0.0f);
  // The PID output scales with the reference over the loaded cell voltage,
  // attenuating on a fresh pack and boosting on a sagged one.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.85f / 4.2f, mixer_roll_spread(4.2f) / reference);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.85f / 3.3f, mixer_roll_spread(3.3f) / reference);
  // A reading outside the cell range moves it no further.
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.85f / 2.9f, mixer_roll_spread(0.0f) / reference);

  // Li-ion applies the tune lower in its working range and follows it further down.
  profile.voltage.chemistry = BATTERY_CHEMISTRY_LIION;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer_roll_spread(3.5f) / reference);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.5f / 4.2f, mixer_roll_spread(4.2f) / reference);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.5f / 2.65f, mixer_roll_spread(0.0f) / reference);
  profile.voltage.chemistry = BATTERY_CHEMISTRY_LIHV;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer_roll_spread(3.95f) / reference);
  profile.voltage.chemistry = BATTERY_CHEMISTRY_LIPO;

  profile.voltage.pid_voltage_compensation = PID_VOLTAGE_COMPENSATION_NONE;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, mixer_roll_spread(3.3f) / reference);
}
