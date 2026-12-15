#pragma once

#include <stdint.h>

#include "util/vector.h"

// Meters and m/s from the origin, degrees; 0 N 0 E by default.
struct sim_fix_t {
  double north, east, height, vn, ve, vd;
  double origin_lat = 0, origin_lon = 0;
};

// A receiver solution: degrees * 1e7, mm, mm/s and degrees * 1e5.
struct sim_solution_t {
  int32_t lat, lon, height, h_acc, v_acc, vn, ve, vd, s_acc, heading_acc;
  uint8_t satellites;
  bool lock;
};

typedef uint8_t sim_nav_pvt_t[100];

// Deterministic pseudo-random sequence, uniform in [-1, 1].
double sim_noise(unsigned sample, unsigned axis);

// A complete UBX NAV-PVT frame.
void sim_nav_pvt(sim_nav_pvt_t &packet, const sim_solution_t &solution, uint32_t time_ms);
// The frame of a 3D fix reporting the given horizontal (m) and speed (m/s)
// accuracy, and the course accuracy that follows from the latter. The
// velocity carries 0.06 m/s of sinusoidal error plus uniform noise of the
// given amplitude (m/s).
void sim_nav_pvt(sim_nav_pvt_t &packet, const sim_fix_t &fix, uint32_t time_ms, unsigned sample, double velocity_noise, double accuracy = 0.5, double speed_accuracy = 0.1);

// The sensor behind gyro_read() in sitl builds (USE_SIM): rates (rad/s) and specific
// force (g) in the firmware's axes. It is mounted unrotated, with the bias
// (deg/s) and noise added that a real one shows.
void sim_gyro_set(const vec3_t &gyro, const vec3_t &accel);
void sim_gyro_set_bias(const vec3_t &bias);
void sim_gyro_set_noise(bool enabled);
