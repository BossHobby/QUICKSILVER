#pragma once

#include <stdint.h>

#include "control/control.h"
#include "control/mission.h"
#include "util/util.h"

constexpr float EARTH_RADIUS = 6371000.0f; // meters
constexpr float METERS_PER_DEGREE_LAT = EARTH_RADIUS * M_PI_F / 180.0f;
constexpr uint32_t NAV_GPS_STALE_MS = 500;
constexpr uint8_t NAV_COMMAND_MISSION_RESUME = 0xFF; // nav_command_t.index: resume where the mission left off
constexpr uint8_t NAV_COMMAND_ITEMS_MAX = 3;         // waypoints per MISSION_ITEMS, as many as fit a CRSF frame

// Ground station commands, delivered by the QUIC_RT link. Guided commands need
// the pilot to grant guided flight with the mission switch; mission edits only
// change the stored route and are accepted at any time.
typedef enum {
  NAV_COMMAND_GOTO,           // fly to waypoint, then hold there
  NAV_COMMAND_HOLD,           // hold the current position and altitude
  NAV_COMMAND_SET_ALT,        // change the guided target altitude
  NAV_COMMAND_RTH,            // return home; the mission switch still ends it
  NAV_COMMAND_MISSION,        // fly the stored mission from index
  NAV_COMMAND_MISSION_ITEMS,  // stage waypoints from index into the next mission
  NAV_COMMAND_MISSION_COMMIT, // replace the stored mission with the staged one
  NAV_COMMAND_MAX,
} nav_command_type_t;

typedef enum {
  NAV_RESULT_OK,
  NAV_RESULT_NO_AUTHORITY, // mission switch off, failsafe, RTH switch, disarmed or not airborne
  NAV_RESULT_INVALID,      // waypoint out of limits, or no guided target to change
  NAV_RESULT_TOO_FAR,      // beyond MISSION_START_MAX_DISTANCE of the vehicle
  NAV_RESULT_NO_MISSION,   // no stored waypoint at the requested index, or an empty commit of the flown mission
  NAV_RESULT_UNSUPPORTED,  // the vehicle has no guided flight
  NAV_RESULT_MISMATCH,     // the staged mission does not match the commit CRC; stage it again
} nav_command_result_t;

typedef struct {
  uint8_t type; // nav_command_type_t
  uint8_t id;   // chosen by the ground station; a repeated id is acknowledged, not applied again
  mission_waypoint_t waypoint; // GOTO; SET_ALT uses only altitude
  uint8_t index;               // MISSION: waypoint, or NAV_COMMAND_MISSION_RESUME; MISSION_ITEMS: first staged waypoint; MISSION_COMMIT: waypoint count
  uint8_t item_count;          // MISSION_ITEMS: 1 to NAV_COMMAND_ITEMS_MAX
  uint8_t end_action;          // MISSION_COMMIT: mission_end_action_t
  uint16_t crc;                // MISSION_COMMIT: mission_crc() of the mission the ground station intends
  const mission_t *mission;    // MISSION_COMMIT: the checked mission to swap in, valid until the command is completed
  mission_waypoint_t items[NAV_COMMAND_ITEMS_MAX]; // MISSION_ITEMS
} nav_command_t;

// Mission progress and the leg flown to the current target, owned by vehicle
// navigation in Flight, which starts it over on disarm.
typedef struct {
  uint8_t index;          // active mission waypoint, kept while other modes interrupt the mission
  bool complete;          // the last waypoint was reached; the mission starts over from the first
  bool returning;         // returning home for the mission switch, after MISSION_END_RTH or a ground station RTH; turning it off ends the return
  gps_coord_t leg_origin; // where the leg to the current target started; its line runs from here
  // A leg flown on from the previous waypoint to one with an arc follows a
  // circle instead of the line. Any other leg is straight: arc_radius is zero.
  vec2_t arc_center; // meters from leg_origin
  float arc_radius;  // meters
  float arc_sweep;   // radians round the center from leg_origin to the target, positive clockwise
  // Radians the vehicle has flown round the center from leg_origin, followed
  // from pass to pass: its bearing from the center alone cannot tell before
  // the origin from past the target on the part of the circle the arc leaves out.
  float arc_flown;
  float arc_altitude_flown; // arc_flown where the altitude change toward the target started
  gps_coord_t altitude_origin; // where the altitude change toward the target started
  float leg_altitude;          // meters above launch at altitude_origin
  mission_waypoint_t guided; // ground station target flown as NAV_TARGET_GUIDED
} nav_route_t;

extern nav_route_t nav_route;

// Local displacement in meters; GPS coordinates are signed degrees * 1e7.
vec2_t nav_position_delta(gps_coord_t start, gps_coord_t end);

// The target lies within radius meters of the vehicle.
bool nav_within(gps_coord_t target, float radius);
// Altitude target at the vehicle's progress along the leg from origin to
// target: origin_altitude at its start, changing evenly to target_altitude.
// rate receives the target's change in m/s at the ground velocity.
float nav_leg_altitude(gps_coord_t origin, float origin_altitude, gps_coord_t target, float target_altitude, float *rate);
// Where the vehicle is on the leg to the current target: the line from
// leg_origin, or its arc.
typedef struct {
  vec2_t tangent;  // unit direction of the leg at its point closest to the vehicle; zero for a leg without length
  vec2_t cross;    // meters from the vehicle to that point
  float left;      // meters of the leg from that point to the target, negative past it
  float curvature; // 1/m the leg turns at, positive clockwise; zero on a line
} nav_leg_position_t;

// Pure query of where the vehicle is on the leg to the current target, using
// nav_route.arc_flown as last updated by nav_update_target().
nav_leg_position_t nav_leg_position();

// The turn at the active mission waypoint onto the leg to the one after it.
typedef struct {
  vec2_t in;    // unit direction the leg arrives on; zero for a leg shorter than a meter
  vec2_t out;   // unit direction the next leg leaves on; zero likewise
  float length; // meters of the next leg, round its arc
  float radius; // meters of the next leg's arc; zero for a line
} nav_corner_t;

// Only with a waypoint after the active one.
nav_corner_t nav_route_corner();
// nav_leg_altitude() for the leg to the current target, along its arc if it
// has one.
float nav_route_altitude(float target_altitude, float *rate);
// The waypoint a mission (re)start flies to.
uint8_t nav_route_resume();
// Start the leg to the current target here, as a straight line.
void nav_route_start_leg();
// Change altitude evenly from here over the rest of the leg, keeping its line.
void nav_route_restart_altitude();
// Fly on to the next waypoint, along its arc if it has one; the leg's altitude
// changes from the one reached. A TAKEOFF climbed where the craft lifted off:
// its leg runs straight from the current position.
void nav_route_next();
// The guided target, the active mission waypoint, or home.
gps_coord_t nav_target_coord();
// Publish nav_target_position, nav_target_* and mission_index for nav_target_coord().
void nav_update_target();
// A command's target is within limits and, for a mission, stored and in
// range; a mission resume becomes the resume waypoint. Vehicles check their
// authority first.
nav_command_result_t nav_command_check(nav_command_t *cmd);
// Vehicle navigation applies a ground station command in Flight, before its update.
nav_command_result_t nav_command_apply(nav_command_t *cmd);
// Replace the stored mission with a valid one. Not flying it, a mission
// resumes at its waypoint only if that waypoint is unchanged, otherwise from
// the first. While flying it, the active
// waypoint keeps its index, clamped to the new last waypoint; retarget reports
// that it changed and must be flown anew; locked refuses that. Rejecting
// leaves the stored mission.
nav_command_result_t nav_route_replace(const mission_t *updated, bool flying, bool locked, bool *retarget);
// Vehicle navigation, in Flight: nav_route_replace() for what it flies.
nav_command_result_t nav_mission_replace(const mission_t *updated);

void nav_init();
void nav_update();
