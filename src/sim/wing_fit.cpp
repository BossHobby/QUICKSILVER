#include "sim/wing_fit.h"

#include "config/feature.h"

#ifdef USE_SIM

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>

static constexpr unsigned WINDOW_MS = 1500;
static constexpr unsigned SAMPLE_MS = 50;
static constexpr unsigned WINDOW_COUNT = 160;
static constexpr unsigned WINDOW_MIN = 20;
static constexpr unsigned ITERATIONS = 15;
static constexpr unsigned CHANNELS = 7;
static constexpr unsigned WINDOW_RESIDUALS = WINDOW_MS / SAMPLE_MS * CHANNELS;

// Misses that weigh the same, and what their channel is shown in.
static const struct {
  const char *name;
  double weight, scale;
} channels[CHANNELS] = {
    {"roll rate deg/s", 10 * M_PI / 180, 180 / M_PI},
    {"pitch rate deg/s", 10 * M_PI / 180, 180 / M_PI},
    {"yaw rate deg/s", 10 * M_PI / 180, 180 / M_PI},
    {"roll deg", 5 * M_PI / 180, 180 / M_PI},
    {"pitch deg", 5 * M_PI / 180, 180 / M_PI},
    {"height m", 0.5, 1},
    {"airspeed m/s", 1, 1},
};

// Parameters flights constrain. The rest keep their starting values: thrust
// against speed trades off with drag, and the motor's lag with the servos'.
// Offsets and cross couplings may change sign, so their step is absolute.
static const struct {
  double wing_airframe_t::*value;
  double step; // 0 scales with the starting value and keeps its sign
} fitted[] = {
#define FIT(name, step) {&wing_airframe_t::name, step}
    FIT(lift_slope, 0), FIT(stall_angle, 0), FIT(drag_zero, 0), FIT(drag_induced, 0),
    FIT(side_slip, 0), FIT(roll_damping, 0), FIT(roll_aileron, 0), FIT(roll_slip, 0.05),
    FIT(roll_zero, 0.05), FIT(pitch_damping, 0), FIT(pitch_elevator, 0), FIT(pitch_lift, 0),
    FIT(pitch_zero, 0.02), FIT(yaw_damping, 0), FIT(yaw_slip, 0), FIT(yaw_aileron, 0.02),
    FIT(yaw_rudder, 0.02), FIT(thrust_linear, 0), FIT(thrust_square, 0), FIT(thrust_roll, 0.5),
    FIT(thrust_pitch, 0.5), FIT(propwash, 0), FIT(servo_lag, 0),
#undef FIT
};
static constexpr unsigned FITTED = sizeof(fitted) / sizeof(fitted[0]);

// Windows from the motor starting up, and how often each counts.
static constexpr unsigned LAUNCH_WINDOWS = 4;
static constexpr unsigned LAUNCH_STEP_MS = 300;
static constexpr double LAUNCH_WEIGHT = 5;
static constexpr float LAUNCH_THROTTLE = 0.3f;

struct window_t {
  const wing_track_t *track;
  double weight;
};
typedef std::vector<window_t> windows_t;

static double airspeed_of(const wing_track_t &point) {
  return sqrt(pow(point.velocity[0] - point.wind[0], 2) + pow(point.velocity[1] - point.wind[1], 2) + pow(point.velocity[2], 2));
}

// Model less log, in channel weights, every SAMPLE_MS.
static void fly_window(const wing_airframe_t &airframe, const wing_track_t *track, double *residuals) {
  wing_t wing(airframe);
  wing.set_attitude(track->roll, track->pitch, track->yaw);
  wing.position[2] = -1e6; // far from the ground
  for (unsigned i = 0; i < 3; i++) {
    wing.velocity[i] = track->velocity[i];
    wing.omega[i] = track->rates[i];
    wing.surface[i] = track->controls[i];
  }
  wing.wind[0] = track->wind[0];
  wing.wind[1] = track->wind[1];
  wing.motor = fmax(0, track->throttle);

  for (unsigned i = 0; i < WINDOW_MS; i++) {
    const double controls[3] = {track[i].controls[0], track[i].controls[1], track[i].controls[2]};
    wing.step(track[i].throttle, controls);
    if ((i + 1) % SAMPLE_MS) continue;
    const double misses[CHANNELS] = {
        wing.omega[0] - track[i].rates[0],
        wing.omega[1] - track[i].rates[1],
        wing.omega[2] - track[i].rates[2],
        remainder(atan2(wing.rotation[2][1], wing.rotation[2][2]) - track[i].roll, 2 * M_PI),
        -asin(fmax(-1, fmin(1, wing.rotation[2][0]))) - track[i].pitch,
        -wing.position[2] - 1e6 - (track[i].height - track->height),
        wing.airspeed - airspeed_of(track[i]),
    };
    // A rolled-over window is as wrong as it gets; keep it finite.
    for (unsigned c = 0; c < CHANNELS; c++)
      *residuals++ = misses[c] > -1e3 && misses[c] < 1e3 ? misses[c] / channels[c].weight : 1e3;
  }
}

static wing_airframe_t moved(const wing_airframe_t &start, const double z[FITTED]) {
  wing_airframe_t airframe = start;
  for (unsigned i = 0; i < FITTED; i++) {
    const double from = start.*fitted[i].value;
    airframe.*fitted[i].value = fitted[i].step > 0 ? from + z[i] * fitted[i].step : from * exp(z[i]);
  }
  return airframe;
}

// Squared misses, each window counted less the further off it is, so the few
// that gusts or a wrong estimate spoil do not steer the fit.
static double cost_of(const wing_airframe_t &start, const double z[FITTED], const windows_t &windows) {
  const wing_airframe_t airframe = moved(start, z);
  double cost = 0;
  for (const window_t &window : windows) {
    double residuals[WINDOW_RESIDUALS], squares = 0;
    fly_window(airframe, window.track, residuals);
    for (double r : residuals) squares += r * r;
    cost += window.weight * log1p(squares / WINDOW_RESIDUALS);
  }
  // A weak pull to the start holds what the flight does not show.
  for (unsigned i = 0; i < FITTED; i++) cost += 0.05 * z[i] * z[i];
  return cost;
}

static bool solve(double a[FITTED][FITTED + 1], double x[FITTED]) {
  for (unsigned column = 0; column < FITTED; column++) {
    unsigned pivot = column;
    for (unsigned row = column + 1; row < FITTED; row++)
      if (fabs(a[row][column]) > fabs(a[pivot][column])) pivot = row;
    if (fabs(a[pivot][column]) < 1e-12) return false;
    for (unsigned i = 0; i <= FITTED; i++) std::swap(a[column][i], a[pivot][i]);
    for (unsigned row = column + 1; row < FITTED; row++) {
      const double factor = a[row][column] / a[column][column];
      for (unsigned i = column; i <= FITTED; i++) a[row][i] -= factor * a[column][i];
    }
  }
  for (int row = FITTED - 1; row >= 0; row--) {
    x[row] = a[row][FITTED];
    for (unsigned i = row + 1; i < FITTED; i++) x[row] -= a[row][i] * x[i];
    x[row] /= a[row][row];
  }
  return true;
}

// Median over the windows of each channel's rms miss.
static void report(const char *title, const wing_airframe_t &airframe, const windows_t &windows) {
  if (windows.empty()) return;
  printf("  %-26s", title);
  std::vector<double> rms[CHANNELS];
  for (const window_t &window : windows) {
    double residuals[WINDOW_RESIDUALS], squares[CHANNELS] = {};
    fly_window(airframe, window.track, residuals);
    for (unsigned i = 0; i < WINDOW_RESIDUALS; i++) squares[i % CHANNELS] += residuals[i] * residuals[i];
    for (unsigned c = 0; c < CHANNELS; c++)
      rms[c].push_back(sqrt(squares[c] * CHANNELS / WINDOW_RESIDUALS) * channels[c].weight * channels[c].scale);
  }
  for (auto &values : rms) {
    std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
    printf(" %16.2f", values[values.size() / 2]);
  }
  printf("\n");
}

static void choose_windows(const std::vector<wing_track_t> &track, windows_t &fit, windows_t &check) {
  std::vector<std::pair<double, const wing_track_t *>> candidates;
  for (size_t start = 0; start + WINDOW_MS <= track.size(); start += WINDOW_MS) {
    float low[3] = {1e9f, 1e9f, 1e9f}, high[3] = {-1e9f, -1e9f, -1e9f};
    bool usable = true;
    for (unsigned i = 0; i < WINDOW_MS && usable; i++) {
      const wing_track_t &point = track[start + i];
      usable = point.usable;
      const float values[3] = {point.rates[0], point.rates[1], 2 * point.throttle};
      for (unsigned axis = 0; axis < 3; axis++) {
        low[axis] = fminf(low[axis], values[axis]);
        high[axis] = fmaxf(high[axis], values[axis]);
      }
    }
    if (usable) candidates.push_back({high[0] - low[0] + high[1] - low[1] + high[2] - low[2], &track[start]});
  }
  std::sort(candidates.rbegin(), candidates.rend());
  for (size_t i = 0; i < candidates.size() && i < WINDOW_COUNT; i++) (i % 2 ? check : fit).push_back({candidates[i].second, 1});
}

// The wind estimate only comes with the first turns; until then the wing flew
// in the first one.
static void choose_launch(std::vector<wing_track_t> &track, windows_t &launch) {
  size_t start = 0, wind = 0;
  while (start < track.size() && !(track[start].armed && track[start].throttle > LAUNCH_THROTTLE)) start++;
  while (wind < track.size() && !track[wind].wind_valid) wind++;
  if (wind == track.size() || start + (LAUNCH_WINDOWS - 1) * LAUNCH_STEP_MS + WINDOW_MS > track.size()) return;
  for (size_t i = 0; i < wind; i++) {
    track[i].wind[0] = track[wind].wind[0];
    track[i].wind[1] = track[wind].wind[1];
  }
  for (unsigned i = 0; i < LAUNCH_WINDOWS; i++) launch.push_back({&track[start + i * LAUNCH_STEP_MS], LAUNCH_WEIGHT});
}

bool wing_fit(std::vector<wing_track_t> track, wing_airframe_t &airframe) {
  windows_t fit, check, launch;
  choose_windows(track, fit, check);
  if (fit.size() + check.size() < WINDOW_MIN) return false;
  choose_launch(track, launch);
  const windows_t cruise = fit;
  fit.insert(fit.end(), launch.begin(), launch.end());

  const wing_airframe_t start = airframe;
  double z[FITTED] = {}, damping = 1e-2;
  double cost = cost_of(start, z, fit);
  for (unsigned iteration = 0; iteration < ITERATIONS; iteration++) {
    static constexpr double DELTA = 0.02;
    double normal[FITTED][FITTED] = {}, gradient[FITTED] = {};
    wing_airframe_t nudged[FITTED];
    for (unsigned p = 0; p < FITTED; p++) {
      double at[FITTED];
      memcpy(at, z, sizeof(at));
      at[p] += DELTA;
      nudged[p] = moved(start, at);
    }
    for (const window_t &window : fit) {
      static double base[WINDOW_RESIDUALS], slopes[FITTED][WINDOW_RESIDUALS];
      double squares = 0;
      fly_window(moved(start, z), window.track, base);
      for (double r : base) squares += r * r;
      const double weight = window.weight / (WINDOW_RESIDUALS + squares);
      for (unsigned p = 0; p < FITTED; p++) {
        fly_window(nudged[p], window.track, slopes[p]);
        for (unsigned i = 0; i < WINDOW_RESIDUALS; i++) slopes[p][i] = (slopes[p][i] - base[i]) / DELTA;
      }
      for (unsigned p = 0; p < FITTED; p++) {
        for (unsigned i = 0; i < WINDOW_RESIDUALS; i++) gradient[p] += weight * slopes[p][i] * base[i];
        for (unsigned q = 0; q < FITTED; q++)
          for (unsigned i = 0; i < WINDOW_RESIDUALS; i++) normal[p][q] += weight * slopes[p][i] * slopes[q][i];
      }
    }

    double improvement = 0;
    for (unsigned attempt = 0; attempt < 6 && improvement <= 0; attempt++) {
      double system[FITTED][FITTED + 1], change[FITTED], next[FITTED];
      for (unsigned p = 0; p < FITTED; p++) {
        for (unsigned q = 0; q < FITTED; q++) system[p][q] = normal[p][q];
        system[p][p] += 0.05 + damping * (normal[p][p] + 0.05);
        system[p][FITTED] = -gradient[p] - 0.05 * z[p];
      }
      if (solve(system, change)) {
        for (unsigned p = 0; p < FITTED; p++) next[p] = z[p] + fmax(-0.7, fmin(0.7, change[p]));
        improvement = cost - cost_of(start, next, fit);
      }
      if (improvement > 0) memcpy(z, next, sizeof(z));
      damping *= improvement > 0 ? 0.3 : 5;
    }
    if (improvement <= 0) break;
    cost -= improvement;
    if (improvement < 1e-4 * cost) break;
  }
  airframe = moved(start, z);

  printf("kept from the starting airframe:");
  for (const auto &parameter : wing_parameters) {
    bool fits = false;
    for (const auto &entry : fitted) fits |= entry.value == parameter.value;
    if (!fits) printf(" %s", parameter.name);
  }
  printf("\n");
  printf("%zu windows of %.1f s fitted, %zu kept out. Median rms miss:\n  %-26s", cruise.size(), WINDOW_MS * 1e-3, check.size(), "");
  for (const auto &channel : channels) printf(" %16s", channel.name);
  printf("\n");
  report("fitted, before", start, cruise);
  report("fitted, after", airframe, cruise);
  report("launch (fitted), before", start, launch);
  report("launch (fitted), after", airframe, launch);
  report("kept out, before", start, check);
  report("kept out, after", airframe, check);
  return true;
}

#endif
