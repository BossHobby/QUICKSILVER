#include "config/feature.h"

#ifdef USE_SIM

// Flies a simulated airframe through a scenario with the real firmware code,
// as fast as the computer allows and the same way every time. Flight and the
// IO services run in one loop at 1 kHz on a virtual clock; FreeRTOS never
// starts, so threads, timing and drivers are not covered.
//
// script/sitl.py describes the scenarios, converts them with the craft and
// mission they name, and runs this:
//
//   program --scenario <cbor> --airframe <cbor> [--profile <cbor>]
//     [--mission <cbor>] [--log <file>]
//
// With --replay <samples> instead of a scenario it feeds the sensors and
// sticks of a recorded flight through the firmware and compares what that
// computes with the recording ("fc replay"). Nothing it commands moves the
// aircraft, so outputs drift from the recorded ones wherever they would have
// changed the flight. A recording starts at arming: the craft is taken to have
// rested in its first attitude before, with the gyro offset it then shows.
// --fit <json> goes on to fit the simulated wing to the flight.
//
// Exits 0 when every expectation held, 1 when one or the flight itself failed
// and 2 for invalid input.
//
// With neither, the firmware runs live as on a board: FreeRTOS, its threads and
// the computer's clock, and the configurator's websocket in place of USB. The
// craft rests where it starts with the sticks neutral and disarmed. Settings
// last until the program ends; a reboot restarts the firmware with them.

#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <vector>

#include "control/control.h"
#include "control/imu.h"
#include "control/mission.h"
#include "control/navigation.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/sixaxis.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/target.h"
#include "core/tasks.h"
#include "driver/adc.h"
#include "driver/baro/baro.h"
#include "driver/motor.h"
#include "driver/serial.h"
#include "driver/servo.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "io/blackbox_device.h"
#include "io/gps.h"
#include "io/simulator.h"
#include "rx/rx.h"
#include "sim/craft.h"
#include "sim/sensors.h"
#include "sim/wing_fit.h"
#include "util/mutex.h"
#include "util/util.h"

extern float simulator_motor_values[MOTOR_PIN_MAX];
extern serial_port_t serial_gps;
extern uint16_t adc_set_raw_value(adc_chan_t chan, uint16_t value);
extern void simulator_rx_test_frame(const uint16_t *channels);
extern void baro_test_sample(float altitude, uint32_t timestamp_ms);

static constexpr unsigned GPS_DELAY_MS = 120;
static constexpr unsigned HISTORY = 256;
static constexpr unsigned FIRST_AUX_CHANNEL = 4;

static constexpr struct {
  const char *name;
  aux_function_t function;
} switches[] = {
    {"arm", AUX_ARMING},
    {"level", AUX_LEVELMODE},
    {"rth", AUX_RETURN_TO_HOME},
    {"mission", AUX_MISSION},
#ifdef VEHICLE_WING
    {"acro", AUX_ACROMODE},
    {"autolaunch", AUX_AUTOLAUNCH},
    {"autotrim", AUX_AUTOTRIM},
    {"loiter", AUX_LOITER},
    {"cruise", AUX_CRUISE},
#else
    {"poshold", AUX_POSHOLD},
    {"race", AUX_RACEMODE},
    {"horizon", AUX_HORIZON},
#endif
};
static constexpr unsigned SWITCH_COUNT = sizeof(switches) / sizeof(switches[0]);
static_assert(FIRST_AUX_CHANNEL + SWITCH_COUNT <= RX_CHANNEL_MAX);

#ifdef VEHICLE_WING
static constexpr unsigned AUTOTRIM_SWITCH = 6;
static_assert(switches[AUTOTRIM_SWITCH].function == AUX_AUTOTRIM);
static constexpr double HAND_HEIGHT = 1.5; // meters
static wing_t craft{{}}; // from the airframe file
static constexpr auto &airframe_parameters = wing_parameters;
static std::vector<wing_track_t> track;
static bool held = true, throwing;
static double hand_acceleration[3], hand_rates[3];
static double hold_pitch; // degrees nose-up, lying level until picked up
static double throw_up, throw_forward, throw_ms, throw_swing; // g, g, ms, deg/s nose-down
static unsigned motor_delay_ms, release_tick;
#else
static constexpr double HAND_HEIGHT = 0;
static multirotor_t craft{{}}; // from the airframe file
static constexpr auto &airframe_parameters = multirotor_parameters;
static double pilot_height = -1;
#endif

static struct {
  double roll, pitch, yaw, throttle;
  bool on[SWITCH_COUNT];
  bool gps = true, rx = true;
} pilot;

// One millisecond of a recording, as "fc replay" writes it.
struct sample_t {
  int32_t gyro[3], accel[3]; // 1e-4 rad/s and g
  int32_t rx[4];             // 1e-4, roll, pitch, yaw, throttle
  int32_t aux, status;       // blackbox aux and state words
  int32_t lat, lon;          // 1e-7 degrees
  int32_t altitude;          // 0.1 m
  int32_t gps_velocity[3];   // 1e-4 m/s north, east, down
  int32_t gps_status, satellites, h_acc, s_acc, trust; // as blackbox_gps_fix_t
  int32_t attitude[3];       // 0.1 degrees
  int32_t velocity[3];       // 1e-4 m/s north, east, up; VALUE_MISSING before it was logged
  int32_t setpoint[4], output[MOTOR_PIN_MAX]; // 1e-4
  // From the navigation debug values, VALUE_MISSING without them.
  int32_t baro;        // 0.1 m
  int32_t heading_acc; // 0.1 degrees, negative unknown
  int32_t gap;         // frames are missing: when GPS changed here is unknown
};
static constexpr int32_t VALUE_MISSING = INT32_MIN;
static std::vector<sample_t> recording;
static const sample_t *replayed; // the sample being played, null in a scenario
static unsigned gps_interval_ms;
static vec3_t replay_turn; // rad/s added to the recorded gyro

static struct {
  double lowest, highest, slowest, bank, nose_down;
  double north, east, wander;
} extremes;

static double cell_voltage = 4.0;
static double origin_lat, origin_lon;
static double steady_wind[2], gust, gust_state[3];
static vec3_t gyro_bias;
static sim_fix_t history[HISTORY];
static unsigned tick, gps_count;
static bool booted, crashed;

static double height() { return -craft.position[2]; }
static double bank_deg() { return atan2(craft.rotation[2][1], craft.rotation[2][2]) * 180 / M_PI; }
static double pitch_deg() { return -asin(fmax(-1, fmin(1, craft.rotation[2][0]))) * 180 / M_PI; }

static double airspeed() {
  double squares = 0;
  for (unsigned i = 0; i < 3; i++) squares += (craft.velocity[i] - craft.wind[i]) * (craft.velocity[i] - craft.wind[i]);
  return sqrt(squares);
}

static void mark() {
  extremes = {.lowest = height(), .highest = height(), .slowest = airspeed(), .bank = 0, .nose_down = 0, .north = craft.position[0], .east = craft.position[1], .wander = 0};
}

static bool sim_value(const char *name, double &value) {
  const struct {
    const char *name;
    double value;
  } values[] = {
      // True state of the airframe, meters, m/s and degrees.
      {"time", tick * SIM_DT},
      {"height", height()},
      {"distance", hypot(craft.position[0], craft.position[1])},
      {"north", craft.position[0]},
      {"east", craft.position[1]},
      {"airspeed", airspeed()},
      {"climb", -craft.velocity[2]},
      {"roll", bank_deg()},
      {"pitch", pitch_deg()},
      {"lowest", extremes.lowest},
      {"highest", extremes.highest},
      {"slowest", extremes.slowest},
      {"bank", extremes.bank},
      {"nose_down", extremes.nose_down},
      {"wander", extremes.wander}, // farthest from where it was marked
      // What the firmware makes of it.
      {"armed", double(flags.arm_state)},
      {"in_air", double(flags.in_air)},
      {"failsafe", double(flags.failsafe)},
      {"gps_valid", double(flags.gps_valid)},
      {"gyro_uncalibrated", double(flags.gyro_uncalibrated)},
      {"arming_disabled", double(flags.arming_disabled_flags)},
      {"waypoint", double(state.mission_index)},
      {"height_error", double(state.altitude) + HAND_HEIGHT - height()},
      {"heading_error", remainder(double(state.heading) - craft.heading() * 180 / M_PI, 360)},
      {"roll_error", double(state.attitude.roll) * 180 / M_PI - bank_deg()},
      {"pitch_error", -double(state.attitude.pitch) * 180 / M_PI - pitch_deg()},
#ifdef VEHICLE_WING
      {"nav", double(state.wing_nav_state)},
      {"launch", double(state.wing_launch_state)},
      {"airspeed_error", double(state.airspeed) - airspeed()},
      {"impact", craft.impact_speed},
#else
      {"nav", double(state.nav_state)},
#endif
  };
  for (const auto &entry : values) {
    if (strcmp(entry.name, name) == 0) {
      value = entry.value;
      return true;
    }
  }
  return false;
}

// The scenario drives switches directly, so they move off the channels the
// profile maps them to; sticks keep the default order and range. The board's
// mounting, ports and voltage sensing belong to hardware this one replaces.
static void adapt_profile() {
  static profile_t defaults;
  profile_set_defaults(&defaults);
  memcpy(profile.receiver.role_map, defaults.receiver.role_map, sizeof(profile.receiver.role_map));
  for (auto &aux : profile.receiver.aux) aux = {RX_CHANNEL_OFF, 0, 0};
  for (unsigned i = 0; i < SWITCH_COUNT; i++)
    profile.receiver.aux[switches[i].function] = {static_cast<rx_channel_t>(FIRST_AUX_CHANNEL + i), AUX_VALUE_MID, AUX_VALUE_MAX};
  profile.receiver.aux[AUX_PREARM] = {RX_CHANNEL_ON, 0, 0};
  profile.receiver.aux[AUX_IDLE_UP] = {RX_CHANNEL_ON, 0, 0};
  profile.receiver.aux[AUX_BLACKBOX] = {RX_CHANNEL_ON, 0, 0};
  profile.motor.gyro_orientation = 0;
  profile.voltage.vbat_scale = defaults.voltage.vbat_scale;
  profile.serial = {};
  profile.serial.gps = SERIAL_PORT1;
#ifdef VEHICLE_WING
  profile.wing.airspeed_sensor = defaults.wing.airspeed_sensor;
#endif
  profile.blackbox.field_flags = (1U << BBOX_FIELD_MAX) - 1;
  profile.blackbox.sample_rate_hz = 1000;

  target = {};
  for (const auto &output : profile.outputs) {
    if (output.protocol == OUTPUT_PROTOCOL_NONE || output.target_output >= MOTOR_PIN_MAX) continue;
    target.outputs[output.target_output].pin = static_cast<gpio_pins_t>(PIN_A0 + output.target_output);
    target.outputs[output.target_output].caps = OUTPUT_CAP_DSHOT | OUTPUT_CAP_BRUSHED | OUTPUT_CAP_PWM;
  }
  output_masks_update();
}

static void sample_imu() {
  vec3_t gyro, accel;
  if (replayed) {
    for (unsigned i = 0; i < 3; i++) {
      gyro.axis[i] = replayed->gyro[i] * 1e-4f + replay_turn.axis[i];
      accel.axis[i] = replayed->accel[i] * 1e-4f;
    }
  } else {
    craft.imu_sample(gyro, accel);
  }
  sim_gyro_set(gyro, accel);
}

// Firmware builds make every constant a float, which 1e7 is exact in.
static double degrees(int32_t coordinate) {
  return double(coordinate) / 1e7;
}

static void place_craft() {
  if (origin_lat == 0 && origin_lon == 0 && mission.count > 0) {
    origin_lat = degrees(mission.waypoints[0].coord.lat);
    origin_lon = degrees(mission.waypoints[0].coord.lon);
  }
#ifdef VEHICLE_MULTI
  craft.set_attitude(0, 0, 35 * M_PI / 180);
#else
  craft.set_attitude(0, 0, 0);
#endif
  craft.position[2] = -HAND_HEIGHT;
  sample_imu();
}

// Receiver detection and configuration are not simulated.
static void start_gps() {
  gps_status.state = GPS_RUNNING;
  gps_status.version = 0x000A0000U;
  ring_buffer_clear(serial_gps.rx_buffer);
  ring_buffer_clear(serial_gps.tx_buffer);
}

static void boot() {
  if (booted) return;
  booted = true;
  place_craft();
  profile_mutex_init();
  adapt_profile();
  flags.on_ground = 1;
  // Nothing can count the cells; only the voltage of one matters to control.
  state.lipo_cell_count = profile.voltage.lipo_cell_count ? profile.voltage.lipo_cell_count : 1;
  state.looptime_autodetect = SIM_DT * 1e6;
  state.looptime_us = SIM_DT * 1e6;
  state.looptime = SIM_DT;
  state.looptime_inverse = 1 / SIM_DT;

  // Same order as flight_init().
  time_sitl_polling(true);
  motor_init();
  motor_set_all(MOTOR_OFF);
  servo_init();
  baro_init();
  nav_init();
  sixaxis_init();
  pid_init();
  control_filter_update(false);
  sixaxis_gyro_boot_cal();
  rx_init();
  gps_init();
  blackbox_init();
  imu_init();
  time_sitl_polling(false);

  start_gps();
  mark();
}

static uint16_t stick_channel(double value) {
  return lround(fmax(0, fmin(1, (value + 1) / 2)) * AUX_VALUE_MAX);
}

// Solutions reach the firmware as their velocity changes in the recording, or
// after the usual interval when a resting receiver repeats itself.
static void replay_gps() {
  static int32_t last[3];
  static unsigned last_tick;
  const unsigned age = tick - last_tick;
  if (replayed->gap) {
    memcpy(last, replayed->gps_velocity, sizeof(last));
    last_tick = tick;
    return;
  }
  if (memcmp(last, replayed->gps_velocity, sizeof(last)) == 0 && age < gps_interval_ms * 3 / 2) return;
  memcpy(last, replayed->gps_velocity, sizeof(last));
  last_tick = tick;
  const double speed = hypot(last[0], last[1]) * 1e-4;
  const double heading_acc = replayed->heading_acc >= 0 ? replayed->heading_acc * 0.1 : atan2(replayed->s_acc * 0.01, speed) * 180 / M_PI;
  const sim_solution_t solution = {
      .lat = replayed->lat,
      .lon = replayed->lon,
      .height = replayed->altitude * 100,
      .h_acc = replayed->h_acc * 10,
      .v_acc = replayed->h_acc * 15,
      .vn = last[0] / 10,
      .ve = last[1] / 10,
      .vd = last[2] / 10,
      .s_acc = replayed->s_acc * 10,
      .heading_acc = int32_t(heading_acc * 1e5),
      .satellites = uint8_t(replayed->satellites),
      .lock = (replayed->gps_status & BBOX_GPS_LOCK) != 0,
  };
  sim_nav_pvt_t packet;
  sim_nav_pvt(packet, solution, time_millis());
  ring_buffer_write_multi(serial_gps.rx_buffer, packet, sizeof(packet));
}

static void simulate_gps() {
  history[tick % HISTORY] = {craft.position[0], craft.position[1], height(), craft.velocity[0], craft.velocity[1], craft.velocity[2], origin_lat, origin_lon};
  if (pilot.gps && tick % 100 == 0) {
    sim_nav_pvt_t packet;
    sim_nav_pvt(packet, history[tick < GPS_DELAY_MS ? 0 : (tick - GPS_DELAY_MS) % HISTORY], time_millis(), gps_count++, 0.1);
    ring_buffer_write_multi(serial_gps.rx_buffer, packet, sizeof(packet));
  }
}

static void simulate_rx() {
  if (!pilot.rx || tick % 10 != 0) return;
  uint16_t channels[RX_CHANNEL_MAX] = {};
  channels[0] = stick_channel(pilot.roll);
  channels[1] = stick_channel(pilot.pitch);
  channels[2] = stick_channel(pilot.throttle * 2 - 1);
  channels[3] = stick_channel(pilot.yaw);
  for (unsigned i = 0; i < SWITCH_COUNT; i++) channels[FIRST_AUX_CHANNEL + i] = pilot.on[i] ? AUX_VALUE_MAX : 0;
  flags.rx_ready = 1; // Native transport has no RF detection handshake.
  rx_lqi_got_packet();
  simulator_rx_test_frame(channels);
}

static void simulate_baro() {
  if (tick % 20 != 0) return;
  // Without debug values a recording only has the altitude estimate.
  const double recorded = replayed ? (replayed->baro == VALUE_MISSING ? replayed->altitude : replayed->baro) * 0.1 : 0;
  const double measured = replayed ? recorded : height() + 0.05 * sim_noise(tick / 20, 2);
  baro_test_sample(measured, time_millis());
}

static void step_io() {
  if (replayed) replay_gps();
  else simulate_gps();
  if (tick % 10 == 0) {
    ring_buffer_clear(serial_gps.tx_buffer);
    serial_gps.tx_done = true;
    gps_task();
  }
  simulate_rx();
  simulate_baro();
  rx_lqi_update(100);
  rx_update();
}

static float throttle_output(const profile_output_t &output) {
  if (output.protocol == OUTPUT_PROTOCOL_NONE || output.target_output >= MOTOR_PIN_MAX) return MOTOR_OFF;
  const float value = simulator_motor_values[output.target_output];
  return output.protocol == OUTPUT_PROTOCOL_PWM ? (value + 1) / 2 : value;
}

#ifdef VEHICLE_WING
static constexpr uint8_t AXIS_SOURCES[3] = {OUTPUT_SOURCE_ROLL, OUTPUT_SOURCE_PITCH, OUTPUT_SOURCE_YAW};

// Resolves the active profile's outputs into what the simulated wing takes.
// Values are by profile output: throttles 0..1, surfaces the servo position
// -1..1 after trim and inversion. Each axis is what the mixer would have to
// command for these positions, so the profile's servo directions count as
// right: a surface that moves the wrong way does not show.
static void wing_controls(const float values[MOTOR_PIN_MAX], float &throttle, double controls[3]) {
  unsigned motors = 0;
  double squares[3] = {};
  throttle = 0;
  controls[0] = controls[1] = controls[2] = 0;
  for (unsigned i = 0; i < MOTOR_PIN_MAX; i++) {
    const profile_output_t &output = profile.outputs[i];
    if (output.protocol == OUTPUT_PROTOCOL_NONE || output.target_output >= MOTOR_PIN_MAX) continue;
    if (output_masks.motors & (1U << i)) {
      throttle += values[i];
      motors++;
      continue;
    }
    for (const auto &rule : profile.mixer) {
      if (rule.output_index != i) continue;
      const double weight = rule.weight / 100.0 * (output.invert ? -1 : 1);
      for (unsigned axis = 0; axis < 3; axis++) {
        if (rule.source != AXIS_SOURCES[axis]) continue;
        controls[axis] += weight * double(values[i]);
        squares[axis] += weight * weight;
      }
    }
  }
  if (motors) throttle /= float(motors);
  for (unsigned axis = 0; axis < 3; axis++)
    if (squares[axis] > 0) controls[axis] /= squares[axis];
}
#endif

static void step_craft() {
#ifdef VEHICLE_WING
  float values[MOTOR_PIN_MAX] = {}, throttle;
  double controls[3];
  for (unsigned i = 0; i < MOTOR_PIN_MAX; i++) {
    const auto &output = profile.outputs[i];
    if (output.protocol == OUTPUT_PROTOCOL_NONE || output.target_output >= MOTOR_PIN_MAX) continue;
    values[i] = (output_masks.motors & (1U << i)) ? throttle_output(output) : simulator_motor_values[output.target_output];
  }
  wing_controls(values, throttle, controls);
  if (motor_delay_ms && (held || tick - release_tick < motor_delay_ms))
    throttle = fminf(throttle, profile.wing.autolaunch.idle_throttle);
  if (held && !throwing) hand_rates[1] = fmax(-1.5, fmin(1.5, 3 * (hold_pitch - pitch_deg()) * M_PI / 180));
  if (held) craft.step_held(hand_acceleration, hand_rates, throttle, controls);
  else craft.step(throttle, controls);
  // Touching down wings-level at a walking pace of descent is a landing.
  if (craft.impact_speed > 3) crashed = true;
#else
  float motors[4];
  for (unsigned i = 0; i < 4; i++) motors[i] = throttle_output(profile.outputs[i]);
  const bool falling = craft.position[2] < 0;
  const double descent = craft.velocity[2];
  craft.step(motors);
  if (falling && craft.position[2] >= 0 && descent > 3) crashed = true;
#endif
}

static void step_wind() {
  for (unsigned axis = 0; axis < 3; axis++) {
    // Turbulence wanders over a second. Uniform noise has a variance of 1/3;
    // this gain gives the filtered wind a standard deviation of gust.
    gust_state[axis] += SIM_DT * (sqrt(3 * 2 / SIM_DT) * gust * sim_noise(tick, 30 + axis) - gust_state[axis]);
    craft.wind[axis] = (axis < 2 ? steady_wind[axis] : 0) + gust_state[axis];
  }
}

static void run_firmware() {
  state.vbat_cell_avg = state.vbat_compensated_cell_avg = cell_voltage;
  state.vbat = state.vbat_filtered = state.vbat_sag_filtered = state.vbat_compensated = cell_voltage * state.lipo_cell_count;
  step_io();
  sample_imu();
  sixaxis_read();
  imu_calc();
  rx_process();
  control();
  blackbox_capture();
  TickType_t wait = 0;
  for (unsigned pass = 0; pass < 4 && wait == 0; pass++) blackbox_update(wait);
  nav_update();
  state.loop_counter++;
  state.uptime_ms++;
  if (flags.arm_state) state.armtime_ms++;
}

static bool step() {
  boot();
  time_test_advance_us(SIM_DT * 1e6);
#ifdef VEHICLE_MULTI
  if (pilot_height >= 0) {
    const double acceleration = fmax(-3, fmin(3, 1.5 * (pilot_height - height()) + 2 * craft.velocity[2]));
    const double motor = sqrt(craft.airframe.mass * (SIM_GRAVITY + acceleration) / (4 * craft.airframe.max_thrust * fmax(0.5, craft.rotation[2][2])));
    const double idle = 0.0001 + double(profile.motor.digital_idle) * 0.01;
    pilot.throttle = fmax(0, (motor - idle) / (1 - idle));
  }
#endif
  step_wind();
  run_firmware();
  step_craft();
  tick++;

  extremes.lowest = fmin(extremes.lowest, height());
  extremes.highest = fmax(extremes.highest, height());
  extremes.slowest = fmin(extremes.slowest, airspeed());
  extremes.bank = fmax(extremes.bank, fabs(bank_deg()));
  extremes.nose_down = fmax(extremes.nose_down, -pitch_deg());
  extremes.wander = fmax(extremes.wander, hypot(craft.position[0] - extremes.north, craft.position[1] - extremes.east));
  return !crashed;
}

// Live, from Flight: moves the craft up to the present. The IO thread takes
// GPS and receiver frames from here as from their interrupts.
static void step_live() {
  static uint32_t last_us;
  if (!booted) {
    booted = true;
    start_gps();
    last_us = time_micros();
  }
  for (; time_micros() - last_us >= SIM_DT * 1e6; last_us += SIM_DT * 1e6) {
    simulate_gps();
    if (tick % 10 == 0) {
      ring_buffer_clear(serial_gps.tx_buffer);
      serial_gps.tx_done = true;
      xTaskNotify(threads[THREAD_IO].handle, IO_WORK_GPS, eSetBits);
    }
    simulate_rx();
    simulate_baro();
    rx_lqi_update(100);
    step_wind();
    step_craft();
    tick++;
  }
  sample_imu();
}

static bool run(double seconds) {
  for (unsigned i = 0; i < seconds / SIM_DT; i++)
    if (!step()) return false;
  return true;
}

#ifdef VEHICLE_WING
// The hand pushes at a steady acceleration; the nose swings over from 40% of
// the throw, reaching the given rate as the hand lets go.
static bool throw_wing(unsigned delay_ms) {
  motor_delay_ms = delay_ms;
  throwing = true;
  for (unsigned i = 0; i < throw_ms; i++) {
    hand_acceleration[0] = throw_forward * SIM_GRAVITY;
    hand_acceleration[2] = -throw_up * SIM_GRAVITY;
    hand_rates[1] = -throw_swing * M_PI / 180 * fmax(0, (i - 0.4 * throw_ms) / (0.6 * throw_ms));
    if (!step()) return false;
  }
  held = false;
  release_tick = tick;
  mark();
  return true;
}
#endif

enum result_t { RESULT_OK, RESULT_FAILED, RESULT_INVALID };

// One action of a scenario: [step, action, name, bound, value, timeout].
struct action_t {
  uint32_t step;
  char action[16], name[24], bound[8];
  float value, timeout;
};

static bool decode_string(cbor_value_t *dec, char *out, size_t capacity) {
  const uint8_t *text = nullptr;
  uint32_t size = 0;
  if (cbor_decode_tstr(dec, &text, &size) < CBOR_OK || size >= capacity) return false;
  if (size) memcpy(out, text, size);
  out[size] = 0;
  return true;
}

static bool decode_action(cbor_value_t *dec, action_t &action) {
  cbor_container_t array;
  return cbor_decode_array(dec, &array) >= CBOR_OK && cbor_decode_array_size(dec, &array) == 6 &&
         cbor_decode_uint32_t(dec, &action.step) >= CBOR_OK &&
         decode_string(dec, action.action, sizeof(action.action)) &&
         decode_string(dec, action.name, sizeof(action.name)) &&
         decode_string(dec, action.bound, sizeof(action.bound)) &&
         cbor_decode_float(dec, &action.value) >= CBOR_OK &&
         cbor_decode_float(dec, &action.timeout) >= CBOR_OK;
}

static bool within(double value, const action_t &action) {
  if (strcmp(action.bound, "min") == 0) return value >= action.value;
  if (strcmp(action.bound, "max") == 0) return value <= action.value;
  return value == action.value;
}

static result_t set(const char *name, float value) {
  for (unsigned i = 0; i < SWITCH_COUNT; i++)
    if (strcmp(name, switches[i].name) == 0) return pilot.on[i] = value != 0, RESULT_OK;
  if (strcmp(name, "gps") == 0) return pilot.gps = value != 0, RESULT_OK;
  if (strcmp(name, "rx") == 0) return pilot.rx = value != 0, RESULT_OK;

  const struct {
    const char *name;
    double *value;
  } inputs[] = {
      {"roll", &pilot.roll},
      {"pitch", &pilot.pitch},
      {"yaw", &pilot.yaw},
      {"throttle", &pilot.throttle},
      {"wind_north", &steady_wind[0]},
      {"wind_east", &steady_wind[1]},
      {"gust", &gust},
      {"cell_voltage", &cell_voltage},
#ifdef VEHICLE_WING
      {"hold_pitch", &hold_pitch},
      {"throw_up", &throw_up},
      {"throw_forward", &throw_forward},
      {"throw_ms", &throw_ms},
      {"throw_swing", &throw_swing},
#else
      {"climb_to", &pilot_height},
#endif
  };
#ifdef VEHICLE_MULTI
  if (strcmp(name, "throttle") == 0) pilot_height = -1;
#endif
  for (const auto &input : inputs)
    if (strcmp(name, input.name) == 0) return *input.value = value, RESULT_OK;

  static const char *const biases[] = {"gyro_bias_roll", "gyro_bias_pitch", "gyro_bias_yaw"};
  for (unsigned axis = 0; axis < 3; axis++) {
    if (strcmp(name, biases[axis]) != 0) continue;
    gyro_bias.axis[axis] = value;
    sim_gyro_set_bias(gyro_bias);
    return RESULT_OK;
  }
  return RESULT_INVALID;
}

static result_t execute(const action_t &action) {
  if (strcmp(action.action, "set") == 0) return set(action.name, action.value);
  if (strcmp(action.action, "boot") == 0) return boot(), RESULT_OK;
  if (strcmp(action.action, "mark") == 0) return mark(), RESULT_OK;
  if (strcmp(action.action, "wait") == 0) return run(action.value) ? RESULT_OK : RESULT_FAILED;
#ifdef VEHICLE_WING
  if (strcmp(action.action, "throw") == 0) return throw_wing(action.value) ? RESULT_OK : RESULT_FAILED;
#endif

  const bool until = strcmp(action.action, "until") == 0;
  double value;
  if ((!until && strcmp(action.action, "expect") != 0) || !sim_value(action.name, value)) return RESULT_INVALID;
  const unsigned start = tick;
  while (until && !within(value, action) && tick - start < action.timeout / SIM_DT) {
    if (!step()) return RESULT_FAILED;
    sim_value(action.name, value);
  }
  const bool passed = within(value, action);
  printf("%8.2fs  %s  step %u: %s %s %g, is %.2f\n", tick * SIM_DT, passed ? "ok  " : "FAIL", action.step, action.name, action.bound, action.value, value);
  return passed ? RESULT_OK : RESULT_FAILED;
}

// Difference between what the firmware computes now and the recording.
struct comparison_t {
  const char *name, *unit;
  double squares, worst, worst_time;
  unsigned count;

  void add(double replayed_value, double recorded_value, bool angle, double time) {
    double miss = replayed_value - recorded_value;
    if (angle) miss = remainder(miss, 360);
    squares += miss * miss;
    count++;
    if (fabs(miss) <= fabs(worst)) return;
    worst = miss;
    worst_time = time;
  }
};

static void replay_pilot() {
  pilot.roll = replayed->rx[0] * 1e-4;
  pilot.pitch = replayed->rx[1] * 1e-4;
  pilot.yaw = replayed->rx[2] * 1e-4;
  pilot.throttle = replayed->rx[3] * 1e-4;
  for (unsigned i = 0; i < SWITCH_COUNT; i++) pilot.on[i] = (replayed->aux >> switches[i].function) & 1;
  pilot.rx = !(replayed->status & BBOX_STATE_RX_LOST);
#ifdef VEHICLE_WING
  pilot.on[AUTOTRIM_SWITCH] = false;
#endif
}

static void replay_tick() {
  time_test_advance_us(SIM_DT * 1e6);
  run_firmware();
  tick++;
}

// GPS course sets the heading once, at the first chance. A recording that
// never jumps took off with that done, as after a walk to the launch.
static bool recorded_heading_was_set() {
  for (size_t i = 1; i < recording.size(); i++) {
    const double yaw = remainder((recording[i].attitude[2] - recording[i - 1].attitude[2]) * 0.1, 360);
    if (abs(recording[i].attitude[1]) < 600 && fabs(yaw) > 5) return false;
  }
  return true;
}

// Ends armed in the recording's first attitude and heading.
static bool replay_rest() {
  static constexpr unsigned REST_SAMPLES = 200;
  static sample_t rest;
  rest = recording.front();
  double gyro[3] = {}, spread = 0, accel[3] = {};
  const unsigned count = MIN(REST_SAMPLES, (unsigned)recording.size());
  for (unsigned i = 0; i < count; i++) {
    for (unsigned axis = 0; axis < 3; axis++) {
      gyro[axis] += double(recording[i].gyro[axis]) / count;
      accel[axis] += double(recording[i].accel[axis]) / count;
    }
  }
  for (unsigned i = 0; i < count; i++)
    for (unsigned axis = 0; axis < 3; axis++) spread = fmax(spread, fabs(recording[i].gyro[axis] - gyro[axis]));
  // Boot calibration sees a still gyro; an offset the recording shows at rest
  // is one that calibration left.
  const bool still = spread < 350; // 2 deg/s
  for (unsigned axis = 0; axis < 3; axis++) {
    rest.gyro[axis] = 0;
    rest.accel[axis] = lround(accel[axis]);
  }
  memset(rest.gps_velocity, 0, sizeof(rest.gps_velocity));
  rest.gap = 0;
  replayed = &rest;
  boot();
  sim_gyro_set_noise(false);
  for (unsigned axis = 0; axis < 3 && still; axis++) rest.gyro[axis] = lround(gyro[axis]);
  if (still) printf("at rest before arming, gyro offset %.1f %.1f %.1f deg/s\n", gyro[0] * 1e-4 * RADTODEG, gyro[1] * 1e-4 * RADTODEG, gyro[2] * 1e-4 * RADTODEG);
  else printf("moving when armed, no gyro offset assumed\n");

  // The switches are where the recording starts, but for arming.
  replay_pilot();
  pilot.on[0] = false;
  pilot.throttle = 0;

  // Turn about the vertical to the recorded heading, then rest.
  const vec3_t turn_axis = {{rest.accel[1] * 1e-4f, -rest.accel[0] * 1e-4f, rest.accel[2] * 1e-4f}};
  const bool heading_set = recorded_heading_was_set();
  for (unsigned i = 0; i < 25000; i++) {
    const double error = remainder(rest.attitude[2] * 0.1 - double(state.attitude.yaw) * RADTODEG, 360) * DEGTORAD;
    replay_turn = turn_axis * float(i < 8000 ? fmax(-1, fmin(1, 2 * error)) : 0);
    if (heading_set && i >= 8000) imu_observe_heading(error, SIM_DT);
    replay_tick();
  }
  pilot.on[0] = true; // arm
  for (unsigned i = 0; i < 1000 && !flags.arm_state; i++) replay_tick();
  if (!flags.arm_state) fprintf(stderr, "error: the firmware refused to arm, disabled flags 0x%x\n", unsigned(flags.arming_disabled_flags));
  return flags.arm_state;
}

static unsigned recorded_gps_interval() {
  std::vector<unsigned> intervals;
  size_t last = 0;
  for (size_t i = 1; i < recording.size(); i++) {
    if (memcmp(recording[i].gps_velocity, recording[i - 1].gps_velocity, sizeof(recording[i].gps_velocity)) == 0) continue;
    if (last) intervals.push_back(i - last);
    last = i;
  }
  if (intervals.empty()) return 100;
  std::sort(intervals.begin(), intervals.end());
  return MAX(intervals[intervals.size() / 2], 20U);
}

#ifdef VEHICLE_WING
// Autotrim averages what held the aircraft steady, which the replayed
// commands are not. Its switch stays off and the trims follow the recording:
// the mean surface positions over the capture, applied when it applied them.
static void replay_autotrim(size_t index) {
  static constexpr size_t CAPTURE_MS = 2000;
  static size_t captured_at;
  const auto recorded_state = [](size_t i) { return (recording[i].status >> BBOX_STATE_WING_AUTOTRIM_SHIFT) & 7; };
  if (index == 0) return;
  const int now = recorded_state(index), before = recorded_state(index - 1);
  if (before == WING_AUTOTRIM_ACTIVE && now != before) captured_at = index;
  if (now != WING_AUTOTRIM_SAVE_PENDING || now == before || captured_at < CAPTURE_MS) return;
  for (unsigned i = 0; i < MOTOR_PIN_MAX; i++) {
    profile_output_t &output = profile.outputs[i];
    if (output.protocol == OUTPUT_PROTOCOL_NONE || (output_masks.motors & (1U << i))) continue;
    double sum = 0;
    for (size_t at = captured_at - CAPTURE_MS; at < captured_at; at++) sum += double(output_apply_config(&output, recording[at].output[i] * 1e-4f));
    output.trim = lround(1000 * sum / CAPTURE_MS);
  }
}

static void record_track() {
  const sample_t &sample = *replayed;
  float values[MOTOR_PIN_MAX] = {}, throttle;
  double controls[3];
  for (unsigned i = 0; i < MOTOR_PIN_MAX; i++) {
    const float output = sample.output[i] * 1e-4f;
    values[i] = (output_masks.motors & (1U << i)) ? constrain(output, 0.0f, 1.0f) : output_apply_config(&profile.outputs[i], output);
  }
  wing_controls(values, throttle, controls);
  track.push_back({
      .throttle = throttle,
      .controls = {float(controls[0]), float(controls[1]), float(controls[2])},
      .roll = state.attitude.roll,
      .pitch = -state.attitude.pitch,
      .yaw = state.attitude.yaw,
      .rates = {state.gyro.roll, -state.gyro.pitch, state.gyro.yaw},
      .velocity = {state.velocity.north, state.velocity.east, -state.velocity.up},
      .height = state.altitude,
      .wind = {state.wind_speed.axis[0], state.wind_speed.axis[1]},
      .armed = flags.arm_state != 0,
      .wind_valid = flags.wind_valid != 0,
      .usable = flags.arm_state && flags.in_air && flags.gps_valid && flags.wind_valid && state.airspeed > 0.5f * profile.navigation.cruise_speed,
  });
}
#endif

static bool replay() {
  gps_interval_ms = recorded_gps_interval();
  if (recording.front().status & BBOX_STATE_IN_AIR)
    printf("the recording starts in the air: expect wrong estimates until GPS settles them\n");
  bool flew_mission = false;
  for (const sample_t &sample : recording) flew_mission |= ((sample.status >> BBOX_STATE_NAV_TARGET_SHIFT) & 3) == NAV_TARGET_MISSION;
  if (flew_mission && !mission.count)
    printf("this flight flew a mission, which a recording lacks: name it with --mission, or navigation stays out of it\n");
  if (!replay_rest()) return false;

  std::vector<comparison_t> comparisons;
  int16_t trims[MOTOR_PIN_MAX];
  for (unsigned i = 0; i < MOTOR_PIN_MAX; i++) trims[i] = profile.outputs[i].trim;
  unsigned armed = 0, recorded_valid = 0, replayed_valid = 0, other_nav = 0;
  replay_turn = {};
  for (size_t i = 0; i < recording.size(); i++) {
    replayed = &recording[i];
    replay_pilot();
    replay_tick();
#ifdef VEHICLE_WING
    replay_autotrim(i);
    record_track();
#endif
    if (!flags.arm_state) continue;
    const sample_t &s = *replayed;
    const double time = i * SIM_DT;
    const bool has_velocity = s.velocity[0] != VALUE_MISSING;
    const struct {
      const char *name, *unit;
      double replayed, recorded;
      bool angle = false, known = true;
    } values[] = {
        {"roll", "deg", state.attitude.roll * RADTODEG, s.attitude[0] * 0.1, true},
        {"pitch", "deg", state.attitude.pitch * RADTODEG, s.attitude[1] * 0.1, true},
        {"yaw", "deg", state.attitude.yaw * RADTODEG, s.attitude[2] * 0.1, true},
        {"altitude", "m", state.altitude, s.altitude * 0.1},
        {"velocity north", "m/s", state.velocity.north, s.velocity[0] * 1e-4, false, has_velocity},
        {"velocity east", "m/s", state.velocity.east, s.velocity[1] * 1e-4, false, has_velocity},
        {"velocity up", "m/s", state.velocity.up, s.velocity[2] * 1e-4, false, has_velocity},
        {"gps trust", "%", state.gps_trust * 100, double(s.trust)},
        {"setpoint roll", "deg/s", state.setpoint.roll * RADTODEG, s.setpoint[0] * 1e-4 * RADTODEG},
        {"setpoint pitch", "deg/s", state.setpoint.pitch * RADTODEG, s.setpoint[1] * 1e-4 * RADTODEG},
        {"setpoint yaw", "deg/s", state.setpoint.yaw * RADTODEG, s.setpoint[2] * 1e-4 * RADTODEG},
        {"setpoint throttle", "%", state.throttle * 100, s.setpoint[3] * 1e-2},
    };
    comparisons.resize(sizeof(values) / sizeof(values[0]));
    for (size_t c = 0; c < comparisons.size(); c++) {
      comparisons[c].name = values[c].name;
      comparisons[c].unit = values[c].unit;
      if (values[c].known) comparisons[c].add(values[c].replayed, values[c].recorded, values[c].angle, time);
    }
    armed++;
    recorded_valid += (s.gps_status & BBOX_GPS_VALID) != 0;
    replayed_valid += flags.gps_valid;
#ifdef VEHICLE_WING
    other_nav += ((s.status >> BBOX_STATE_WING_NAV_SHIFT) & 15) != int32_t(state.wing_nav_state);
#else
    other_nav += ((s.status >> BBOX_STATE_NAV_SHIFT) & 15) != int32_t(state.nav_state);
#endif
  }
  if (!armed) return false;

  printf("replayed less recorded     rms   worst at\n");
  for (const auto &c : comparisons) {
    if (c.count) printf("  %-18s %8.2f %8.2f %.2fs %s\n", c.name, sqrt(c.squares / c.count), c.worst, c.worst_time, c.unit);
    else printf("  %-18s not in this recording\n", c.name);
  }
  printf("gps valid: recorded %.1f%%, replayed %.1f%% of %.0f s armed\n", 100.0 * recorded_valid / armed, 100.0 * replayed_valid / armed, armed * SIM_DT);
  printf("navigation state differs %.1f%% of the time\n", 100.0 * other_nav / armed);
  for (unsigned i = 0; i < MOTOR_PIN_MAX; i++)
    if (profile.outputs[i].trim != trims[i]) printf("autotrim moved output %u from %d to %d\n", i, trims[i], profile.outputs[i].trim);
  return true;
}

static bool read_recording(const char *path) {
  FILE *file = fopen(path, "rb");
  if (!file) return false;
  fseek(file, 0, SEEK_END);
  recording.resize(ftell(file) / sizeof(sample_t));
  rewind(file);
  const bool whole = !recording.empty() && fread(recording.data(), sizeof(sample_t), recording.size(), file) == recording.size();
  fclose(file);
  return whole;
}

// Takes every parameter of this vehicle's airframes and no other, so that none
// silently comes from another craft.
static bool decode_airframe(cbor_value_t *dec) {
  static constexpr unsigned COUNT = sizeof(airframe_parameters) / sizeof(airframe_parameters[0]);
  bool given[COUNT] = {};
  cbor_container_t map;
  if (cbor_decode_map(dec, &map) < CBOR_OK) return false;
  for (uint32_t i = 0; i < cbor_decode_map_size(dec, &map); i++) {
    char name[24];
    float value;
    if (!decode_string(dec, name, sizeof(name)) || cbor_decode_float(dec, &value) < CBOR_OK) return false;
    unsigned index = 0;
    while (index < COUNT && strcmp(airframe_parameters[index].name, name) != 0) index++;
    if (index == COUNT) {
      fprintf(stderr, "error: this vehicle's airframe has no \"%s\"\n", name);
      return false;
    }
    craft.airframe.*airframe_parameters[index].value = double(value);
    given[index] = true;
  }
  for (unsigned i = 0; i < COUNT; i++) {
    if (given[i]) continue;
    fprintf(stderr, "error: the airframe lacks \"%s\"\n", airframe_parameters[i].name);
    return false;
  }
  return true;
}

#ifdef VEHICLE_WING
static bool write_airframe(const char *path) {
  FILE *file = fopen(path, "w");
  if (!file) return false;
  fprintf(file, "{\n  \"format\": \"quicksilver-airframe\",\n  \"version\": 1,\n  \"vehicle\": \"wing\",\n  \"parameters\": {");
  const char *separator = "\n";
  for (const auto &parameter : airframe_parameters) {
    fprintf(file, "%s    \"%s\": %.5g", separator, parameter.name, craft.airframe.*parameter.value);
    separator = ",\n";
  }
  fprintf(file, "\n  }\n}\n");
  return fclose(file) == 0;
}
#endif

static bool read_file(const char *path, uint8_t *data, size_t capacity, size_t &size) {
  FILE *file = fopen(path, "rb");
  if (!file) return false;
  size = fread(data, 1, capacity, file);
  const bool whole = feof(file) && !ferror(file);
  fclose(file);
  return whole;
}

// The recording as the configurator's blackbox command replies with it, after a
// 256 byte header: its directory entry, the protocol version, then zeros.
static bool write_log(FILE *out) {
  // Finish the recording without stepping the airframe any further.
  flags.arm_state = 0;
  blackbox_capture();
  for (unsigned pass = 0; pass < 10000; pass++) {
    TickType_t wait;
    blackbox_update(wait);
  }
  if (blackbox_device_header.file_num == 0) return false;
  const uint32_t index = blackbox_device_header.file_num - 1;
  const blackbox_device_file_t &file = blackbox_device_header.files[index];

  uint8_t header[256] = {};
  cbor_value_t enc;
  cbor_encoder_init(&enc, header, sizeof(header));
  if (cbor_encode_blackbox_device_file_t(&enc, &file) < CBOR_OK) return false;
  if (cbor_encode_uint32_t(&enc, &target_info.quic_protocol_version) < CBOR_OK) return false;
  fwrite(header, 1, sizeof(header), out);
  uint8_t buffer[4096];
  for (uint32_t offset = 0; offset < file.size; offset += sizeof(buffer)) {
    const uint32_t size = MIN((uint32_t)sizeof(buffer), file.size - offset);
    blackbox_device_read(index, offset, buffer, size);
    fwrite(buffer, 1, size, out);
  }
  return ferror(out) == 0;
}

static int fail(const char *message, const char *detail) {
  fprintf(stderr, "error: %s%s\n", message, detail);
  return 2;
}

// Native flash and blackbox storage are files in the working directory.
static char storage[] = "/tmp/quicksilver-sitl-XXXXXX";
static int launch_directory = -1;

static bool enter_storage() {
  launch_directory = open(".", O_RDONLY);
  return launch_directory >= 0 && mkdtemp(storage) && chdir(storage) == 0;
}

static void leave_storage() {
  unlink("flash.bin");
  unlink("blackbox.bin");
  fchdir(launch_directory); // where relative paths given start
  rmdir(storage);
}

// False when a log was asked for and not written.
static bool finish(FILE *log) {
  bool written = true;
  if (log) {
    written = booted && write_log(log);
    written = fclose(log) == 0 && written;
    if (!written) fail("no log recorded", "");
  }
  leave_storage();
  return written;
}

static constexpr int LIVE_RESTART = 64; // exit status of a firmware that reset

static void restart_live() {
  fflush(stdout);
  _exit(LIVE_RESTART);
}

static void set_up_board() {
  adapt_profile();
  // The board: what adapt_profile() gave it, a GPS port and a battery.
  strcpy((char *)target.name, "sitl");
  strcpy((char *)target.manufacturer, "sim");
#ifdef VEHICLE_WING
  target.vehicles = VEHICLE_TYPE_WING;
#else
  target.vehicles = VEHICLE_TYPE_MULTI;
#endif
  target.serial_ports[SERIAL_PORT1] = {.index = 1, .rx = PIN_B7, .tx = PIN_B6};
  target.vbat = PIN_C0;
}

static void connect_battery() {
  static constexpr double ADC_FULL_VOLTAGE = 36.3; // at the default scale
  const unsigned cells = profile.voltage.lipo_cell_count ? profile.voltage.lipo_cell_count : 4;
  adc_set_raw_value(ADC_CHAN_VBAT, lround(cells * cell_voltage / ADC_FULL_VOLTAGE * 4095));
}

static int run_live(bool restarted) {
  place_craft();
  if (restarted) {
    flash_load();
  } else {
    set_up_board();
    flash_save(&target);
  }
  connect_battery();

  time_init();
  simulator_step = step_live;
  simulator_reset = restart_live;
  printf("%s\n", restarted ? "restarted" : "live, configurator at ws://localhost:3000/websocket");
  fflush(stdout);
  thread_start(THREAD_FLIGHT);
  vTaskStartScheduler();
  return 1;
}

static void ignore_signal(int) {}

// The firmware runs in a child process, so that a reset starts it from nothing
// but its storage.
static int fly_live() {
  if (!enter_storage()) return fail("cannot create storage", "");
  signal(SIGCHLD, ignore_signal); // without a handler it may never be pending
  sigset_t signals, previous;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  sigaddset(&signals, SIGCHLD);
  sigprocmask(SIG_BLOCK, &signals, &previous);

  int received, status;
  bool restarted = false;
  do {
    const pid_t firmware = fork();
    if (firmware == 0) {
      signal(SIGCHLD, SIG_DFL);
      sigprocmask(SIG_SETMASK, &previous, nullptr);
      _exit(run_live(restarted));
    }
    if (firmware < 0) {
      leave_storage();
      return fail("cannot start the firmware", "");
    }
    sigwait(&signals, &received);
    if (received != SIGCHLD) kill(firmware, SIGKILL);
    waitpid(firmware, &status, 0);
    restarted = true;
  } while (received == SIGCHLD && WIFEXITED(status) && WEXITSTATUS(status) == LIVE_RESTART);
  leave_storage();
  return received == SIGCHLD ? fail("the firmware ended", "") : 0;
}

int main(int argc, char **argv) {
  target_info_init();
  profile_set_defaults(&profile);
  FILE *log = nullptr;
  static uint8_t input[65536], scenario[262144];
  size_t scenario_size = 0;
  const char *fit_path = nullptr;
  bool has_airframe = false;
  for (int i = 1; i + 1 < argc; i += 2) {
    const char *path = argv[i + 1];
    if (strcmp(argv[i], "--log") == 0) {
      log = fopen(path, "wb");
      if (!log) return fail("cannot write ", path);
      continue;
    }
    if (strcmp(argv[i], "--replay") == 0) {
      if (!read_recording(path)) return fail("cannot read ", path);
      continue;
    }
    if (strcmp(argv[i], "--fit") == 0) {
      fit_path = path;
      continue;
    }
    if (strcmp(argv[i], "--scenario") == 0) {
      if (!read_file(path, scenario, sizeof(scenario), scenario_size)) return fail("cannot read ", path);
      continue;
    }
    size_t size;
    if (!read_file(path, input, sizeof(input), size)) return fail("cannot read ", path);
    cbor_value_t dec;
    cbor_decoder_init(&dec, input, size);
    if (strcmp(argv[i], "--profile") == 0) {
      if (cbor_decode_profile_t(&dec, &profile) < CBOR_OK) return fail("cannot decode ", path);
    } else if (strcmp(argv[i], "--mission") == 0) {
      if (cbor_decode_mission_t(&dec, &mission) < CBOR_OK || !mission_valid(&mission)) return fail("invalid mission ", path);
    } else if (strcmp(argv[i], "--airframe") == 0) {
      if (!decode_airframe(&dec)) return fail("cannot use the airframe", "");
      has_airframe = true;
    } else {
      return fail("unknown option ", argv[i]);
    }
  }
  if (fit_path && !has_airframe) return fail("a fit starts from an --airframe: take the one most like this craft", "");
  if (!recording.empty()) {
    if (!enter_storage()) return fail("cannot create storage", "");
    const bool replayed_all = replay();
    const bool log_written = finish(log);
#ifdef VEHICLE_WING
    if (replayed_all && fit_path) {
      if (!wing_fit(track, craft.airframe)) return fail("too little steady flight with GPS and wind to fit", "");
      if (!write_airframe(fit_path)) return fail("cannot write ", fit_path);
    }
#else
    if (fit_path) return fail("only wings can be fitted", "");
#endif
    fflush(stdout);
    _exit(!log_written ? 2 : replayed_all ? 0 : 1); // The blackbox thread exists but never runs.
  }
  if (!has_airframe) return fail("no --airframe", "");
  if (!scenario_size) return fly_live();

  // [[latitude, longitude] of the launch in 1e-7 degrees, action...]
  cbor_value_t dec;
  cbor_container_t actions, origin;
  int32_t lat, lon;
  cbor_decoder_init(&dec, scenario, scenario_size);
  if (cbor_decode_array(&dec, &actions) < CBOR_OK || cbor_decode_array(&dec, &origin) < CBOR_OK ||
      cbor_decode_int32_t(&dec, &lat) < CBOR_OK || cbor_decode_int32_t(&dec, &lon) < CBOR_OK)
    return fail("cannot decode the scenario", "");
  origin_lat = degrees(lat);
  origin_lon = degrees(lon);

  if (!enter_storage()) return fail("cannot create storage", "");

  int result = 0;
  const uint32_t count = cbor_decode_array_size(&dec, &actions);
  for (uint32_t i = 1; i < count && !crashed; i++) {
    action_t action = {};
    const result_t outcome = decode_action(&dec, action) ? execute(action) : RESULT_INVALID;
    if (outcome == RESULT_INVALID) {
      fprintf(stderr, "error: step %u: cannot %s \"%s\"\n", action.step, action.action, action.name);
      result = 2;
      break;
    }
    if (outcome == RESULT_FAILED) result = 1;
    if (crashed)
      printf("%8.2fs  FAIL  step %u: crashed %.0f m north, %.0f m east\n", tick * SIM_DT, action.step, craft.position[0], craft.position[1]);
  }
  if (!finish(log)) result = 2;
  printf("%8.2fs  %s\n", tick * SIM_DT, result == 0 ? "passed" : "failed");
  fflush(stdout);
  _exit(result); // The blackbox thread exists but never runs.
}

#endif
