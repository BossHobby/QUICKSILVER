#include "sim/sensors.h"

#include <math.h>

#include "config/feature.h"
#include "driver/gyro/gyro.h"
#include "io/gps.h"
#include "util/util.h"

static void put_u32(uint8_t *bytes, int32_t value) {
  const uint32_t bits = static_cast<uint32_t>(value);
  for (unsigned i = 0; i < 4; i++) bytes[i] = bits >> (8 * i);
}

double sim_noise(unsigned sample, unsigned axis) {
  uint32_t x = sample * 2654435761U + axis * 40503U;
  x ^= x >> 15;
  x *= 2246822519U;
  x ^= x >> 13;
  return x / 2147483647.5 - 1;
}

void sim_nav_pvt(sim_nav_pvt_t &packet, const sim_solution_t &solution, uint32_t time_ms) {
  for (uint8_t &byte : packet) byte = 0;
  const uint8_t header[] = {0xb5, 0x62, 1, 7, 92, 0};
  for (unsigned i = 0; i < sizeof(header); i++) packet[i] = header[i];
  uint8_t *p = packet + sizeof(header);
  put_u32(p, time_ms);
  p[20] = solution.lock ? GPS_FIX_3D : GPS_FIX_NONE;
  p[21] = solution.lock;
  p[23] = solution.satellites;
  put_u32(p + 24, solution.lon);
  put_u32(p + 28, solution.lat);
  put_u32(p + 36, solution.height);
  put_u32(p + 40, solution.h_acc);
  put_u32(p + 44, solution.v_acc);
  put_u32(p + 48, solution.vn);
  put_u32(p + 52, solution.ve);
  put_u32(p + 56, solution.vd);
  put_u32(p + 60, lround(hypot(solution.vn, solution.ve)));
  double course = atan2(solution.ve, solution.vn) * 180 / M_PI;
  if (course < 0) course += 360;
  put_u32(p + 64, lround(course * 100000));
  put_u32(p + 68, solution.s_acc);
  put_u32(p + 72, solution.heading_acc);
  for (unsigned i = 2; i < 98; i++) {
    packet[98] += packet[i];
    packet[99] += packet[98];
  }
}

void sim_nav_pvt(sim_nav_pvt_t &packet, const sim_fix_t &fix, uint32_t time_ms, unsigned sample, double velocity_noise, double accuracy, double speed_accuracy) {
  // Uniform noise of this amplitude has a standard deviation of amplitude / sqrt(3).
  const double noise = 0.06 * sin(sample * 1.7);
  const double vn = fix.vn + noise + velocity_noise * sim_noise(sample, 0);
  const double ve = fix.ve - noise + velocity_noise * sim_noise(sample, 1);
  // The receiver's course uncertainty follows its speed uncertainty.
  const double heading_accuracy = fmin(180, fmax(2, atan2(speed_accuracy, hypot(vn, ve)) * 180 / M_PI));
  const sim_solution_t solution = {
      .lat = int32_t(lround((fix.origin_lat + fix.north / 111194.93) * 1e7)),
      .lon = int32_t(lround((fix.origin_lon + fix.east / (111194.93 * cos(fix.origin_lat * M_PI / 180))) * 1e7)),
      .height = int32_t(lround(fix.height * 1000)),
      .h_acc = int32_t(lround(accuracy * 1000)),
      .v_acc = 800,
      .vn = int32_t(lround(vn * 1000)),
      .ve = int32_t(lround(ve * 1000)),
      .vd = int32_t(lround(fix.vd * 1000)),
      .s_acc = int32_t(lround(speed_accuracy * 1000)),
      .heading_acc = int32_t(lround(heading_accuracy * 100000)),
      .satellites = 12,
      .lock = true,
  };
  sim_nav_pvt(packet, solution, time_ms);
}

#ifdef USE_SIM

// Sensor counts as sixaxis_read() expects them.
static constexpr float GYRO_COUNTS = 65536.0f / 4000.0f * RADTODEG;
static constexpr float ACCEL_COUNTS = 2048.0f;
static constexpr float GYRO_NOISE = 0.1f * DEGTORAD;
static constexpr float ACCEL_NOISE = 0.01f; // g

static vec3_t rates, force, bias;
static unsigned samples;
static bool gyro_noise = true;

void sim_gyro_set(const vec3_t &gyro, const vec3_t &accel) {
  rates = gyro;
  force = accel;
}

void sim_gyro_set_bias(const vec3_t &value) {
  bias = value * DEGTORAD;
}

void sim_gyro_set_noise(bool enabled) {
  gyro_noise = enabled;
}

gyro_types_t gyro_init() { return GYRO_TYPE_ICM42688P; }
float gyro_update_period() { return 1000.0f; }
void gyro_calibrate() {}

// Flight reads every sample itself.
bool gyro_sample_start(TaskHandle_t) { return false; }
gyro_sampling_pause_t::gyro_sampling_pause_t() {}
gyro_sampling_pause_t::~gyro_sampling_pause_t() {}

gyro_data_t gyro_read() {
  gyro_data_t data = {.temp = 25.0f};
  vec3_t gyro = rates + bias;
  vec3_t accel = force;
  for (unsigned axis = 0; gyro_noise && axis < 3; axis++) {
    gyro.axis[axis] += GYRO_NOISE * sim_noise(samples, 10 + axis);
    accel.axis[axis] += ACCEL_NOISE * sim_noise(samples, 20 + axis);
  }
  samples++;
  data.gyro = vec3_t{{gyro.roll, -gyro.pitch, -gyro.yaw}} * GYRO_COUNTS;
  data.accel = vec3_t{{accel.pitch, accel.roll, accel.yaw}} * ACCEL_COUNTS;
  return data;
}

#endif
