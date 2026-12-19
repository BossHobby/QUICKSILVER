#pragma once

#include <vector>

#include "sim/craft.h"

// One millisecond of a replayed flight: what was commanded and how the wing
// moved, in the units and signs of wing_t.
struct wing_track_t {
  float throttle;
  float controls[3];
  float roll, pitch, yaw;    // rad, pitch positive nose-up
  float rates[3];            // rad/s
  float velocity[3], height; // m/s north, east, down; m
  float wind[2];             // m/s
  bool armed;
  bool wind_valid;
  bool usable; // flying, with the estimates above valid
};

// Fits the airframe so that 1.5 s of commands from a logged state end where
// the log does. Takes the liveliest windows of the flight and keeps every
// other one out to report how the result does on data it has not seen. The
// launch joins the fit with extra weight: only it shows the wing slow, with
// the propeller doing most of the work.
// Returns false when the flight has too few usable windows.
bool wing_fit(std::vector<wing_track_t> track, wing_airframe_t &airframe);
