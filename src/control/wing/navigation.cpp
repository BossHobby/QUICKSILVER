#include "control/wing/navigation.h"

#include <float.h>
#include <math.h>

#include "control/control.h"
#include "control/mission.h"
#include "control/navigation.h"
#include "control/wing/airspeed.h"
#include "core/profile.h"
#include "driver/time.h"
#include "io/blackbox.h"
#include "rx/rx.h"
#include "util/util.h"

// Lateral guidance.
static constexpr float L1_PERIOD = 15.0f; // seconds, response period
static constexpr float L1_DAMPING = 0.75f;
static constexpr float LOITER_CENTER_MIN_SPEED = 3.0f; // m/s, slower GPS course does not orient the circle
static constexpr float FALLBACK_BANK = 20.0f * DEGTORAD; // circling without a position to steer by
// degrees; caps sustained navigation bank for stall margin and airframe load.
static constexpr float MAX_BANK_LIMIT = 45.0f;

// How fast the commands move to their targets.
static constexpr float BANK_SLEW_RATE = 45.0f * DEGTORAD;  // rad/s
static constexpr float PITCH_SLEW_RATE = 20.0f * DEGTORAD; // rad/s
static constexpr float THROTTLE_SLEW_RATE = 0.5f;          // per second

// Altitude hold.
static constexpr float ALT_POSITION_KP = 0.5f;        // m/s climb per meter of altitude error
static constexpr float ALT_MAX_CLIMB_RATE = 3.0f;     // m/s
static constexpr float ALT_MAX_SINK_RATE = 2.0f;      // m/s
static constexpr float ALT_RATE_KP = 3.0f * DEGTORAD; // climb angle per m/s of climb-rate error
static constexpr float ALT_RATE_KI = 1.0f * DEGTORAD; // climb angle per m of accumulated climb-rate error
static constexpr float ALT_MAX_DIVE_ANGLE = 15.0f * DEGTORAD;

// Airspeed hold.
static constexpr float AIRSPEED_THROTTLE_KI = 0.005f; // throttle per second for each m/s below the cruise speed
static constexpr float AIRSPEED_THROTTLE_MAX = 0.2f;  // most throttle it adds
static constexpr float CLIMB_THROTTLE_FADE = 0.25f;   // share of the cruise speed above it that ends the climb feed-forward

// Cruise.
static constexpr uint32_t CRUISE_LOCK_DELAY_MS = 500; // centered roll and yaw before the course locks, as in ArduPlane
static constexpr float CRUISE_STICK_CENTER = 0.05f;   // filtered stick magnitude treated as centered
static constexpr float CRUISE_LOOKAHEAD = 1000.0f;    // meters along the locked track, as in ArduPlane

// Missions.
// A wing cannot stop on a waypoint: advance within the turn radius at the
// navigation bank, bounded for slow GPS speed and shallow bank settings.
static constexpr float MISSION_ARRIVAL_MIN_BANK = 10.0f * DEGTORAD;
static constexpr float MISSION_ARRIVAL_MIN_RADIUS = 10.0f;  // meters
static constexpr float MISSION_ARRIVAL_MAX_RADIUS = 100.0f; // meters
// As on a multirotor, a leg that does not continue flight on the route
// climbs in place to a target higher than this first, until this close to it.
static constexpr float MISSION_CLIMB_MARGIN = 3.0f; // meters

// Returns, GPS loss and the ground.
static constexpr uint32_t RTH_HEADING_TIMEOUT_MS = 10000;     // IMU-heading return after GPS loss
static constexpr float DESCEND_GLIDE_ANGLE = 5.0f * DEGTORAD; // nose-down during an unpowered failsafe glide
static constexpr uint32_t DESCEND_LATCH_MS = 2000;            // GPS recovery before this resumes the return
// Wind can hold the ground speed or the height above launch below what shows
// flight for a while, but not both: with a GPS lock and an aided altitude
// neither for LANDED_TIME_MS, the wing rests on the ground. A wing still in
// ridge lift looks the same as one on a hill, so above launch height it flies.
static constexpr uint32_t LANDED_TIME_MS = 3000;

typedef enum {
  NAV_REQUEST_NONE,
  NAV_REQUEST_LOITER,
  NAV_REQUEST_RTH,
  NAV_REQUEST_FAILSAFE,
  NAV_REQUEST_CRUISE,
  NAV_REQUEST_MISSION,
} nav_request_t;

// What the mission request flies. A new request resumes nav_route at the
// active waypoint unless the mission finished, and checks it anew. A ground
// station target in nav_route.guided replaces the route until a mission command
// or a new request; nav_route.returning covers the returns of both.
typedef enum {
  ROUTE_UNCHECKED,       // checked until the stored route can be flown
  ROUTE_FLYING,          // nav_route.complete circles its last waypoint
  ROUTE_CLIMBING,        // circling where the leg starts until the active waypoint's altitude is reached
  ROUTE_TAKEOFF,         // climbing along the launch track to the TAKEOFF waypoint's altitude
  ROUTE_WAITING,         // circling the active waypoint for its hold time
  ROUTE_GUIDED,          // flying to the ground station target
  ROUTE_GUIDED_CLIMBING, // circling where the leg starts until the target's altitude is reached
  ROUTE_GUIDED_ARRIVED,  // circling the ground station target
} route_phase_t;

wing_nav_command_t wing_nav_command;

static struct {
  nav_request_t request;     // previous update's request; a new one latches its own altitude target
  float speed;               // horizontal speed of the estimated velocity, m/s, updated while GPS is usable
  uint32_t flying_ms;        // latest update that showed flight, or had no GPS lock to show a landing
  uint32_t gps_usable_ms;    // latest armed update with flags.gps_usable, which keeps the home bearing current
  uint32_t gps_lost_ms;      // start of the IMU-heading return
  uint32_t descend_ms;       // start of the failsafe glide
  uint32_t waypoint_hold_ms; // start of circling a waypoint for its hold time
  float airspeed_throttle;   // throttle added to regain the cruise airspeed
  bool gps_seen;             // flags.gps_usable was seen since arming
  bool mission_held;         // mission switch on since before navigation was available, other than through a finished launch
  bool mission_requested;    // the switches requested the mission in the latest update
} nav;

static route_phase_t route;

static struct {
  gps_coord_t origin; // GPS position the center is measured from
  vec2_t center;      // circle center relative to origin, meters
} circle;

static struct {
  uint32_t steer_ms;  // latest pass the pilot steered or the course could not lock
  gps_coord_t origin; // GPS position where the course locked
  vec2_t dir;         // unit ground track of the locked course
  bool climbing;      // pitch stick was off center in the previous pass
} cruise;

static struct {
  bool target_valid; // RTH retains its latched target across barometer outages
  bool hold_exact;   // a guided HOLD keeps target where it was given, not the whole meter a waypoint stores
  float target;      // meters above launch
  float integral;    // climb angle, radians; also trims the extra lift a bank needs
} altitude;

static float l1_distance(float speed) {
  return MAX(L1_DAMPING * L1_PERIOD * speed / M_PI_F, 1.0f);
}

// L1 lateral acceleration for the angle nu from the ground track to the
// look-ahead point, clamped to +-90 degrees, as in ArduPlane's AP_L1_Control.
static float l1_lateral_accel(float sin_nu, float speed) {
  return 4.0f * L1_DAMPING * L1_DAMPING * speed * speed / l1_distance(speed) * sin_nu;
}

// sin(nu) with nu clamped to +-90 degrees, from its sine and cosine both scaled
// by length. Beyond 90 degrees nu clamps to the turn side.
static float l1_sin_nu(float sin_scaled, float cos_scaled, float length) {
  return cos_scaled > 0.0f ? sin_scaled / length : copysignf(1.0f, sin_scaled);
}

// L1 waypoint guidance toward a bearing, as in ArduPlane's
// AP_L1_Control::update_waypoint(), for steering on the IMU heading without
// GPS. Course and bearing in radians.
static float waypoint_lateral_accel(float bearing, float course, float speed) {
  const float error = bearing - course;
  return l1_lateral_accel(l1_sin_nu(fastsin(error), fastcos(error), 1.0f), speed);
}

// L1 toward a point lookahead meters ahead of the aircraft along the track
// from origin in the unit direction dir, ending length meters along it, so
// cross-track error is steered out as well as wind drift. Looking at least as
// far ahead as the cross-track error caps the intercept at 45 degrees, as in
// ArduPlane's AP_L1_Control::update_waypoint(). Vector form keeps libm trig
// out of the Flight loop.
static float track_lateral_accel(gps_coord_t origin, vec2_t dir, float length, float lookahead) {
  const vec2_t position = nav_position_delta(origin, state.position);
  const float cross_track = vec2_cross(dir, position); // right positive
  const float ahead = MIN(vec2_dot(position, dir) + MAX(lookahead, fabsf(cross_track)), length);
  const vec2_t los = dir * ahead - position;

  // Cross and dot products of ground velocity and line of sight scale sin(nu)
  // and cos(nu) by both lengths.
  const vec2_t vel = vec3_horizontal(state.velocity);
  const float sin_nu = l1_sin_nu(vec2_cross(vel, los), vec2_dot(vel, los), MAX(nav.speed * vec2_magnitude(los), 1e-3f));

  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 5, (int16_t)constrain(cross_track, -32768.0f, 32767.0f)); // cross-track meters
  return l1_lateral_accel(sin_nu, nav.speed);
}

static float loiter_direction() {
  return profile.navigation.loiter_direction == NAV_LOITER_LEFT ? -1.0f : 1.0f;
}

static void circle_place_ahead() {
  // Offset the center to the turn side of the ground track so the aircraft
  // rolls straight onto the circle instead of first flying out from its center.
  circle.origin = state.position;
  circle.center = {};
  const vec2_t vel = vec3_horizontal(state.velocity);
  const float speed = vec2_magnitude(vel);
  if (speed < LOITER_CENTER_MIN_SPEED)
    return;
  // Velocity rotated 90 degrees clockwise points to the right of the track.
  const vec2_t right = {{-vel.east, vel.north}};
  circle.center = right * (loiter_direction() * profile.navigation.loiter_radius / speed);
}

static void circle_place_at(gps_coord_t center) {
  circle.origin = center;
  circle.center = {};
}

// L1 loiter guidance on the GPS ground track, as in ArduPlane's
// AP_L1_Control::update_loiter(), round a circle of radius meters with the
// aircraft at position from its center; direction is 1 clockwise, -1 counter.
// Returns lateral acceleration in m/s^2, positive to the right.
static float orbit_lateral_accel(vec2_t position, float radius, float direction) {
  const float distance = vec2_magnitude(position);

  const vec2_t vel = vec3_horizontal(state.velocity);
  const float speed = nav.speed;

  // Unit vector from the center to the aircraft.
  vec2_t radial = {{1.0f, 0.0f}};
  if (distance > 0.1f) {
    radial = position * (1.0f / distance);
  } else if (speed > 0.1f) {
    radial = vel * (1.0f / speed);
  }

  const float omega = 2.0f * M_PI_F / L1_PERIOD;

  // Capture: steer the velocity vector toward the center from outside.
  const float cross_velocity = vec2_cross(radial, vel);
  const float inward_velocity = -vec2_dot(radial, vel);
  const float capture = l1_lateral_accel(l1_sin_nu(cross_velocity, inward_velocity, MAX(speed, 1e-3f)), speed);

  // Circle: PD on the radial error plus the centripetal demand of the turn.
  const float radial_error = distance - radius;
  const float tangent_velocity = cross_velocity * direction;
  float correction = radial_error * omega * omega - inward_velocity * 2.0f * L1_DAMPING * omega;
  const float centripetal = tangent_velocity * tangent_velocity / MAX(0.5f * radius, radius + radial_error);
  // Keep the PD term from turning the wrong way when flying the wrong way, or
  // out from inside the circle.
  if (inward_velocity < 0.0f) {
    if (tangent_velocity < 0.0f)
      correction = MAX(correction, 0.0f);
    else if (radial_error < 0.0f)
      correction = MAX(correction, -centripetal);
  }
  const float circle_accel = direction * (correction + centripetal);

  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 5, (int16_t)constrain(distance, 0.0f, 32767.0f)); // meters

  if (radial_error > 0.0f && direction * capture < direction * circle_accel)
    return capture;
  return circle_accel;
}

static float circle_lateral_accel() {
  const vec2_t position = nav_position_delta(circle.origin, state.position) - circle.center;
  return orbit_lateral_accel(position, MAX(profile.navigation.loiter_radius, 1.0f), loiter_direction());
}

// Latches the current ground track; false, keeping the old one, when too
// slow for its course to orient a track.
static bool cruise_lock() {
  const vec2_t vel = vec3_horizontal(state.velocity);
  const float speed = vec2_magnitude(vel);
  if (speed < LOITER_CENTER_MIN_SPEED)
    return false;
  cruise.origin = state.position;
  cruise.dir = vel * (1.0f / speed);
  return true;
}

// The locked track has no end; look CRUISE_LOOKAHEAD along it, as in ArduPlane's CRUISE.
static float cruise_lateral_accel() {
  return track_lateral_accel(cruise.origin, cruise.dir, FLT_MAX, CRUISE_LOOKAHEAD);
}

// Roll or yaw input releases the course, as does losing the GPS track. It
// locks again once both sticks have stayed centered, as in ArduPlane's CRUISE.
static wing_nav_state_t cruise_next_state(uint32_t now_ms) {
  const wing_nav_state_t previous = state.wing_nav_state;
  const bool cruising = previous == WING_NAV_CRUISE_STEER || previous == WING_NAV_CRUISE || previous == WING_NAV_CRUISE_NO_GPS;
  const bool steering = fabsf(state.rx_filtered.roll) > CRUISE_STICK_CENTER || fabsf(state.rx_filtered.yaw) > CRUISE_STICK_CENTER;
  if (!flags.gps_valid) {
    cruise.steer_ms = now_ms;
    return WING_NAV_CRUISE_NO_GPS;
  }
  if (!cruising || steering || nav.speed < LOITER_CENTER_MIN_SPEED) {
    cruise.steer_ms = now_ms;
    return WING_NAV_CRUISE_STEER;
  }
  if (previous == WING_NAV_CRUISE || now_ms - cruise.steer_ms >= CRUISE_LOCK_DELAY_MS)
    return WING_NAV_CRUISE;
  return WING_NAV_CRUISE_STEER;
}

static bool route_guided() {
  return route == ROUTE_GUIDED || route == ROUTE_GUIDED_CLIMBING || route == ROUTE_GUIDED_ARRIVED;
}

static bool route_climbing() {
  return route == ROUTE_CLIMBING || route == ROUTE_GUIDED_CLIMBING;
}

// The stored route has been checked and is being flown.
static bool route_stored() {
  return route == ROUTE_FLYING || route == ROUTE_CLIMBING || route == ROUTE_TAKEOFF || route == ROUTE_WAITING;
}

// The ground station target, or the active waypoint of the stored route.
static const mission_waypoint_t &route_waypoint() {
  return route_guided() ? nav_route.guided : mission.waypoints[nav_route.index];
}

// Circling rather than flying a leg.
static bool route_holding() {
  return route_climbing() || route == ROUTE_WAITING || route == ROUTE_GUIDED_ARRIVED ||
         (route == ROUTE_FLYING && nav_route.complete);
}

// The stored route's active waypoint is its TAKEOFF.
static bool route_takeoff() {
  return route_stored() && mission.waypoints[nav_route.index].type == MISSION_WAYPOINT_TAKEOFF;
}

// Fly to the route target from here, its altitude changing evenly along the
// leg. As on a multirotor, a leg that does not continue flight on the route
// first climbs in place to a higher target, circling where it starts. A
// TAKEOFF waypoint is reached by climbing to its altitude on the track the
// launch left along, as in ArduPlane's NAV_TAKEOFF; held as cruise holds its
// course, it needs the ground speed to lock one, else it circles in place.
static void route_begin_leg(bool guided, bool underway) {
  nav_route_start_leg();
  route = guided ? ROUTE_GUIDED : ROUTE_FLYING;
  if (route_takeoff()) {
    if (cruise_lock()) {
      route = ROUTE_TAKEOFF;
    } else {
      route = ROUTE_CLIMBING;
      circle_place_ahead();
    }
    return;
  }
  if (underway || !flags.altitude_valid || route_waypoint().altitude <= state.altitude + MISSION_CLIMB_MARGIN)
    return;
  route = guided ? ROUTE_GUIDED_CLIMBING : ROUTE_CLIMBING;
  circle_place_ahead();
}

// Track the leg from its origin to the target, as ArduPlane does between
// waypoints, so crosswind does not curve the path away from the planned line.
// An arc is circled like a loiter, at its own radius and direction.
static float mission_lateral_accel() {
  const gps_coord_t target = route_waypoint().coord;
  gps_coord_t origin = nav_route.leg_origin;
  if (nav_route.arc_radius > 0.0f) {
    const vec2_t position = nav_position_delta(origin, state.position) - nav_route.arc_center;
    return orbit_lateral_accel(position, nav_route.arc_radius, copysignf(1.0f, nav_route.arc_sweep));
  }
  vec2_t leg = nav_position_delta(origin, target);
  float length = vec2_magnitude(leg);
  if (length < 1.0f) {
    // Repeated waypoints leave the leg without a direction; fly at the target.
    origin = state.position;
    leg = nav_position_delta(origin, target);
    length = MAX(vec2_magnitude(leg), 1.0f);
  }
  return track_lateral_accel(origin, leg * (1.0f / length), length, l1_distance(nav.speed));
}

// tan(turn / 2) for the turn onto the next leg: a turn of that radius started
// this fraction of it before the waypoint rolls out on the next leg, as in
// ArduPlane's turn_distance(). Turns of 90 degrees or more, and the last PASS
// waypoint, use the whole radius. A STOP waypoint is flown over before the
// turn.
static float nav_mission_turn_scale() {
  if (route_guided())
    return 1.0f;
  if (mission.waypoints[nav_route.index].type == MISSION_WAYPOINT_STOP)
    return 0.0f;
  if (nav_route.index + 1 >= mission.count)
    return 1.0f;
  // The turn is between where this leg arrives and where the next leaves,
  // which an arc on either changes.
  const nav_corner_t corner = nav_route_corner();
  const float dot = vec2_dot(corner.in, corner.out);
  if (dot <= 0.0f)
    return 1.0f;
  return MIN(fabsf(vec2_cross(corner.in, corner.out)) / (1.0f + dot), 1.0f);
}

static bool nav_mission_arrived(float max_bank) {
  const float bank = MAX(max_bank, MISSION_ARRIVAL_MIN_BANK);
  const float turn_radius = MIN(nav.speed * nav.speed * fastcos(bank) / (GRAVITY * fastsin(bank)), MISSION_ARRIVAL_MAX_RADIUS);
  const float radius = MAX(turn_radius * nav_mission_turn_scale(), MISSION_ARRIVAL_MIN_RADIUS);
  const nav_leg_position_t leg = nav_leg_position();
  // The arc left to fly, not the distance: an arc of more than a half circle
  // starts closer to its waypoint than it gets on the way round.
  if (leg.curvature != 0.0f)
    return leg.left <= radius;
  // Or beyond the line through the waypoint square to the leg. Turning toward
  // a point inside the turn circle, or with wind stretching it, can otherwise
  // orbit just outside the arrival radius.
  return state.nav_target_distance <= radius || leg.left < 0.0f;
}

static void nav_mission_advance(float max_bank, uint32_t now_ms) {
  switch (route) {
  case ROUTE_CLIMBING:
  case ROUTE_GUIDED_CLIMBING:
    // Without the barometer the climb cannot be checked; fly the leg.
    if (flags.altitude_valid && state.altitude < route_waypoint().altitude - MISSION_CLIMB_MARGIN)
      return;
    if (route_takeoff()) {
      // Climbed for the TAKEOFF waypoint: on to the next from here.
      route = ROUTE_FLYING;
      break;
    }
    // The leg starts where the climb ends.
    route_begin_leg(route == ROUTE_GUIDED_CLIMBING, true);
    return;
  case ROUTE_TAKEOFF:
    if (!flags.altitude_valid || state.altitude >= route_waypoint().altitude - MISSION_CLIMB_MARGIN) {
      route = ROUTE_FLYING;
      break;
    }
    // A climb too slow to finish within mission range of the waypoint
    // circles where it got to instead.
    if (!nav_within(route_waypoint().coord, MISSION_START_MAX_DISTANCE)) {
      route = ROUTE_CLIMBING;
      circle_place_ahead();
    }
    return;
  case ROUTE_WAITING:
    if (now_ms - nav.waypoint_hold_ms < mission.waypoints[nav_route.index].hold * 1000U)
      return;
    route = ROUTE_FLYING;
    break;
  default:
    if (!nav_mission_arrived(max_bank))
      return;
    if (route == ROUTE_FLYING && mission.waypoints[nav_route.index].hold) {
      // Circle the waypoint for its hold time before flying on.
      route = ROUTE_WAITING;
      nav.waypoint_hold_ms = now_ms;
      return;
    }
    break;
  }
  if (route == ROUTE_GUIDED) {
    route = ROUTE_GUIDED_ARRIVED;
  } else if (nav_route.index + 1 < mission.count) {
    nav_route_next();
    nav_update_target();
  } else {
    nav_route.complete = true;
    nav_route.returning = mission.end_action == MISSION_END_RTH;
  }
}

// Holds the target latched when the barometer first becomes usable for this
// request. target_rate is how fast a moving target changes, m/s, flown ahead
// of the error as in multirotor altitude control. Returns the climb angle in
// radians, positive nose-up; throttle_climb receives the unconstrained climb
// demand for throttle feedforward so airspeed-limited climbs still add power.
static float altitude_climb_angle(nav_request_t request, float entry_target, float target_rate, float dt, float *throttle_climb) {
  if (!flags.altitude_valid) {
    // Loiter and cruise relatch the altitude reached; a return keeps its target.
    if (request == NAV_REQUEST_LOITER || request == NAV_REQUEST_CRUISE)
      altitude.target_valid = false;
    altitude.integral = 0.0f;
    *throttle_climb = 0.0f;
    // Level, or nose-down to recover a low airspeed.
    return MIN(0.0f, wing_airspeed_max_climb());
  }
  if (!altitude.target_valid) {
    altitude.target_valid = true;
    altitude.target = entry_target;
    altitude.integral = 0.0f;
  }

  const float max_climb = wing_airspeed_max_climb();
  const float integral_max = MAX(max_climb, 0.0f);
  const float rate = constrain(ALT_POSITION_KP * (altitude.target - state.altitude) + target_rate, -ALT_MAX_SINK_RATE, ALT_MAX_CLIMB_RATE);
  const float rate_error = rate - state.velocity.up;
  const float proportional = ALT_RATE_KP * rate_error;
  const float integral = altitude.integral + ALT_RATE_KI * rate_error * dt;
  const float angle = proportional + integral;
  // Stop integrating into a saturated climb or dive, including the airspeed
  // ceiling, and keep the trim below a falling ceiling so airspeed recovery
  // does not pop the nose up.
  if ((angle < max_climb || rate_error < 0.0f) && (angle > -ALT_MAX_DIVE_ANGLE || rate_error > 0.0f))
    altitude.integral = constrain(integral, -ALT_MAX_DIVE_ANGLE, integral_max);
  altitude.integral = MIN(altitude.integral, integral_max);

  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 6, (int16_t)constrain((altitude.target - state.altitude) * 10.0f, -32768.0f, 32767.0f)); // dm
  const float demand = proportional + altitude.integral;
  *throttle_climb = constrain(demand, -ALT_MAX_DIVE_ANGLE, WING_MAX_CLIMB_ANGLE);
  return constrain(demand, -ALT_MAX_DIVE_ANGLE, max_climb);
}

// Pitch stick commands a climb rate and releasing it holds the altitude
// reached, as in ArduPlane's FBWB. Without a barometer it commands the climb
// angle directly. Returns the climb angle in radians, positive nose-up.
static float cruise_climb_angle(float dt, float *throttle_climb) {
  // The pitch stick is positive nose-down, like attitude targets.
  const float stick = -state.rx_filtered.pitch;
  const bool climbing = fabsf(stick) > CRUISE_STICK_CENTER;
  if (altitude.target_valid && climbing) {
    // Lead the altitude by the error the position loop turns into this rate.
    const float rate = stick * (stick > 0.0f ? ALT_MAX_CLIMB_RATE : ALT_MAX_SINK_RATE);
    altitude.target = state.altitude + rate / ALT_POSITION_KP;
  } else if (altitude.target_valid && cruise.climbing) {
    altitude.target = state.altitude;
  }
  cruise.climbing = climbing;

  const float hold = altitude_climb_angle(NAV_REQUEST_CRUISE, state.altitude, 0.0f, dt, throttle_climb);
  if (altitude.target_valid)
    return hold;
  const float demand = stick * (stick > 0.0f ? WING_MAX_CLIMB_ANGLE : ALT_MAX_DIVE_ANGLE);
  *throttle_climb = demand;
  return MIN(demand, wing_airspeed_max_climb());
}

// At rest on the ground: before takeoff, or landed and still armed. in_air
// latches on the throttle and holds until disarm, so it cannot tell. Without
// a GPS lock nothing shows a landing; a return then needs a fix anyway, and a
// failsafe without one glides with the motor stopped. Without an aided
// altitude a headwind alone would read as a landing, so nothing shows one
// either.
static bool nav_landed(uint32_t now_ms) {
  const bool flying = !state.gps_health.lock || state.gps_speed >= WING_FLYING_MIN_SPEED ||
                      !flags.altitude_valid || fabsf(state.altitude) > WING_FLYING_MIN_ALTITUDE;
  if (flying)
    nav.flying_ms = now_ms;
  return now_ms - nav.flying_ms >= LANDED_TIME_MS;
}

// What the switches and failsafe request, in priority order. A mission
// request maps onto what the aircraft flies: the route, a return after
// MISSION_END_RTH or without GPS, or a loiter in place until the route can
// be flown.
static nav_request_t nav_request(uint32_t now_ms) {
  // Launch owns attitude and throttle until its climb ends; navigation takes
  // over from there instead of the pilot. It never starts or keeps the motor
  // running on the ground, where a link loss takes the failsafe procedure to
  // a disarm. Failsafe ignores the switches, which hold stale values.
  const bool landed = nav_landed(now_ms);
  const bool launching = flags.wing_launch_available && state.wing_launch_state < WING_LAUNCH_FINISH;
  const bool launched = state.wing_launch_state == WING_LAUNCH_FINISH || state.wing_launch_state == WING_LAUNCH_DONE;
  // As on a multirotor, a mission needs a switch edge in flight: a switch left
  // on through arming and launch does not fly an old route. A launch is set
  // up from arming, so like the other modes its mission switch takes over
  // once the launch finishes; an aborted launch hands back to the pilot.
  const bool mission_switch = rx_aux_on(AUX_MISSION);
  nav_request_t request = NAV_REQUEST_NONE;
  if (!flags.arm_state || !flags.in_air || launching || landed) {
    nav.mission_held = mission_switch;
  } else {
    nav.mission_held = nav.mission_held && mission_switch && !launched;
    // A mission flying through a link loss locks the switches until the pilot
    // unlocks them with the sticks.
    if (state.failsafe_owner == FAILSAFE_OWNER_MISSION)
      request = NAV_REQUEST_MISSION;
    else if (flags.failsafe)
      request = profile.navigation.rth_on_failsafe ? NAV_REQUEST_FAILSAFE : NAV_REQUEST_NONE;
    else if (rx_aux_on(AUX_RETURN_TO_HOME))
      request = NAV_REQUEST_RTH;
    else if (mission_switch && !nav.mission_held)
      request = NAV_REQUEST_MISSION;
    else if (rx_aux_on(AUX_LOITER))
      request = NAV_REQUEST_LOITER;
    else if (rx_aux_on(AUX_CRUISE))
      request = NAV_REQUEST_CRUISE;
  }

  if (!flags.arm_state) {
    nav_route = {};
    nav.gps_seen = false;
  }
  const bool requested = request == NAV_REQUEST_MISSION;
  if (requested && !nav.mission_requested) {
    nav_route.index = nav_route_resume();
    nav_route.complete = false;
    nav_route.returning = false;
    route = ROUTE_UNCHECKED;
  }
  nav.mission_requested = requested;
  if (!requested) {
    // Nothing is flown, so a ground station may clear or replace the mission.
    route = ROUTE_UNCHECKED;
    return request;
  }
  if (nav_route.returning)
    return NAV_REQUEST_RTH;
  if (route == ROUTE_UNCHECKED) {
    // Checked until the route can be flown, so a brief GPS dropout at the
    // switch edge does not leave the aircraft loitering.
    if (mission.count == 0 || !flags.gps_valid || !nav_within(mission.waypoints[nav_route.index].coord, MISSION_START_MAX_DISTANCE))
      return NAV_REQUEST_LOITER;
    route_begin_leg(false, false);
  }
  // Without a trusted position neither can be followed; return, at the RTH
  // altitude, until it recovers.
  return flags.gps_valid ? NAV_REQUEST_MISSION : NAV_REQUEST_RTH;
}

// The request flies home: RTH or failsafe with a home latched.
static bool nav_returning(nav_request_t request) {
  return request != NAV_REQUEST_LOITER && flags.home_valid;
}

// RTH and failsafe fly home on any usable position: far out tens of meters
// hardly turn the bearing, and not returning ends in a glide to the ground.
// Every other request, and either without a home, needs a trusted one.
static bool nav_gps_ok(nav_request_t request) {
  const bool home = (request == NAV_REQUEST_RTH || request == NAV_REQUEST_FAILSAFE) && flags.home_valid;
  return home ? flags.gps_usable : flags.gps_valid;
}

static wing_nav_state_t nav_next_state(nav_request_t request, uint32_t now_ms) {
  if (request == NAV_REQUEST_CRUISE)
    return cruise_next_state(now_ms);
  const wing_nav_state_t previous = state.wing_nav_state;
  // A brief GPS quality dip cannot have landed the aircraft, so recovery
  // resumes the return. After a longer glide the recovered GPS has to show
  // ground speed: the glide may have ended on ground far from launch level,
  // where the motor stays off until the pilot recovers control.
  const bool gps_flying = nav_gps_ok(request) && state.gps_speed >= WING_FLYING_MIN_SPEED;
  if (request == NAV_REQUEST_FAILSAFE && previous == WING_NAV_DESCEND && now_ms - nav.descend_ms >= DESCEND_LATCH_MS && !gps_flying)
    return WING_NAV_DESCEND;
  const bool returning = nav_returning(request);
  if (nav_gps_ok(request)) {
    if (request == NAV_REQUEST_MISSION) {
      if (route == ROUTE_TAKEOFF)
        return WING_NAV_MISSION_TAKEOFF;
      return route_holding() ? WING_NAV_MISSION_HOLD : WING_NAV_MISSION;
    }
    if (returning) {
      if (previous == WING_NAV_RTH_HOME || state.home_distance <= profile.navigation.loiter_radius)
        return WING_NAV_RTH_HOME;
      return WING_NAV_RTH_RETURN;
    }
    // Failsafe without a home descends; a manual RTH without one loiters in place.
    return request == NAV_REQUEST_FAILSAFE ? WING_NAV_DESCEND : WING_NAV_LOITER;
  }

  if (returning && state.heading_confidence >= NAV_MIN_HEADING_CONFIDENCE) {
    // GPS lost while flying home or on a mission heads home on the IMU
    // heading. Already circling home, stay in a bank turn rather than flying
    // straight past it; a recent fix from manual flight, a loiter or cruise
    // uses its remaining time.
    if (previous == WING_NAV_RTH_RETURN ||
        previous == WING_NAV_MISSION || previous == WING_NAV_MISSION_HOLD || previous == WING_NAV_MISSION_TAKEOFF) {
      nav.gps_lost_ms = now_ms;
      return WING_NAV_RTH_HEADING;
    }
    const bool pilot_flown = previous == WING_NAV_INACTIVE || previous == WING_NAV_LOITER ||
                             previous == WING_NAV_CRUISE_STEER || previous == WING_NAV_CRUISE;
    if (pilot_flown && nav.gps_seen && now_ms - nav.gps_usable_ms < RTH_HEADING_TIMEOUT_MS &&
        state.home_distance > profile.navigation.loiter_radius) {
      nav.gps_lost_ms = nav.gps_usable_ms;
      return WING_NAV_RTH_HEADING;
    }
    if (previous == WING_NAV_RTH_HEADING && now_ms - nav.gps_lost_ms < RTH_HEADING_TIMEOUT_MS)
      return WING_NAV_RTH_HEADING;
  }
  // A failsafe return circling home keeps its powered bank turn through a GPS
  // dip, for as long as a return would fly on the IMU heading, before gliding.
  const bool circling = previous == WING_NAV_RTH_HOME || previous == WING_NAV_LOITER_BANK;
  if (circling && nav.gps_seen && now_ms - nav.gps_usable_ms < RTH_HEADING_TIMEOUT_MS)
    return WING_NAV_LOITER_BANK;
  return request == NAV_REQUEST_FAILSAFE ? WING_NAV_DESCEND : WING_NAV_LOITER_BANK;
}

// Placed or latched once on entering a state.
static void nav_enter_state(wing_nav_state_t next, uint32_t now_ms) {
  switch (next) {
  case WING_NAV_LOITER:
    circle_place_ahead();
    break;
  case WING_NAV_RTH_HOME:
    circle_place_at(state.home);
    break;
  case WING_NAV_MISSION_HOLD:
    // A climb circles where its leg starts, placed as it began.
    if (!route_climbing())
      circle_place_at(route_waypoint().coord);
    break;
  case WING_NAV_DESCEND:
    nav.descend_ms = now_ms;
    break;
  case WING_NAV_CRUISE:
    cruise_lock();
    break;
  default:
    break;
  }
}

// Bank for the state's lateral guidance, radians positive right.
static float nav_roll(wing_nav_state_t next) {
  switch (next) {
  case WING_NAV_CRUISE_STEER:
  case WING_NAV_CRUISE_NO_GPS:
    // Wing control applies the pilot's bank; follow it so the lock takes over smoothly.
    return state.attitude.roll;
  case WING_NAV_CRUISE:
  case WING_NAV_MISSION_TAKEOFF:
    return atan2approx_rad(cruise_lateral_accel(), GRAVITY);
  case WING_NAV_LOITER:
  case WING_NAV_RTH_HOME:
  case WING_NAV_MISSION_HOLD:
    return atan2approx_rad(circle_lateral_accel(), GRAVITY);
  case WING_NAV_MISSION:
    return atan2approx_rad(mission_lateral_accel(), GRAVITY);
  case WING_NAV_RTH_RETURN: {
    // Ground velocity against the direction home scales sin(nu) and cos(nu) by both lengths.
    const vec2_t home = nav_position_delta(state.position, state.home);
    const vec2_t vel = vec3_horizontal(state.velocity);
    const float sin_nu = l1_sin_nu(vec2_cross(vel, home), vec2_dot(vel, home), MAX(nav.speed * vec2_magnitude(home), 1e-3f));
    return atan2approx_rad(l1_lateral_accel(sin_nu, nav.speed), GRAVITY);
  }
  case WING_NAV_RTH_HEADING: {
    // Last home bearing and ground speed, steered on the GPS-aided IMU heading.
    const float speed = nav.speed > 0.1f ? nav.speed : MAX(state.airspeed, profile.navigation.cruise_speed);
    return atan2approx_rad(waypoint_lateral_accel(state.home_bearing * DEGTORAD, state.heading * DEGTORAD, speed), GRAVITY);
  }
  default:
    return loiter_direction() * FALLBACK_BANK;
  }
}

// The altitude a pass holds or flies to, once it has latched one the
// barometer can be held to.
static void publish_target_altitude(float end) {
  state.nav_target_altitude = end;
  flags.nav_target_altitude_valid = altitude.target_valid && flags.altitude_valid;
}

// Climb angle in radians, positive nose-up.
static float nav_climb_angle(nav_request_t request, wing_nav_state_t next, float dt, float *throttle_climb) {
  if (next == WING_NAV_DESCEND) {
    // A powered descent cannot detect touchdown with GPS and barometer absent.
    // Glide with the motor stopped; do not demand a sink rate that needs power.
    *throttle_climb = -DESCEND_GLIDE_ANGLE;
    return -DESCEND_GLIDE_ANGLE;
  }
  if (request == NAV_REQUEST_CRUISE) {
    const float angle = cruise_climb_angle(dt, throttle_climb);
    publish_target_altitude(altitude.target);
    return angle;
  }
  if (request == NAV_REQUEST_MISSION) {
    // Circling a waypoint holds its altitude; a leg changes it evenly, from
    // where the barometer first gives this request an altitude, along the
    // line it started on.
    if (!altitude.target_valid && flags.altitude_valid && next == WING_NAV_MISSION)
      nav_route_restart_altitude();
    const mission_waypoint_t &target = route_waypoint();
    float leg_rate = 0.0f;
    const float target_altitude = next == WING_NAV_MISSION
                                      ? nav_route_altitude(target.altitude, &leg_rate)
                                      : target.altitude;
    const bool hold_exact = altitude.hold_exact && route == ROUTE_GUIDED_ARRIVED;
    if (altitude.target_valid && !hold_exact)
      altitude.target = target_altitude;
    const float angle = altitude_climb_angle(request, target_altitude, leg_rate, dt, throttle_climb);
    // A leg's end is the waypoint, not the profile flown along it.
    publish_target_altitude(hold_exact ? altitude.target : target.altitude);
    return angle;
  }
  // Loiter holds the altitude it starts at; a return climbs by rth_altitude first.
  const float angle = altitude_climb_angle(request, state.altitude + (nav_returning(request) ? MAX(profile.navigation.rth_altitude, 0.0f) : 0.0f), 0.0f, dt, throttle_climb);
  publish_target_altitude(altitude.target);
  return angle;
}

// The pilot grants ground station commands with the mission switch, which
// RTH and failsafe requests override, also while a mission continues
// through a link loss.
static bool nav_guided_ready() {
  return nav.mission_requested && flags.gps_valid && !flags.failsafe;
}

nav_command_result_t nav_command_apply(nav_command_t *cmd) {
  if (!nav_guided_ready())
    return NAV_RESULT_NO_AUTHORITY;
  const nav_command_result_t result = nav_command_check(cmd);
  if (result != NAV_RESULT_OK)
    return result;

  // Only a HOLD keeps its exact altitude, until the next command.
  altitude.hold_exact = false;
  switch (cmd->type) {
  case NAV_COMMAND_GOTO: {
    // Flying or circling continues to the target, as a multirotor flying or
    // hovering does; a climb to start a leg starts it anew.
    const bool underway = !route_climbing();
    nav_route.guided = cmd->waypoint;
    nav_route.returning = false;
    route_begin_leg(true, underway);
    break;
  }
  case NAV_COMMAND_HOLD:
    nav_route.guided = {.coord = state.position, .altitude = (int16_t)lroundf(state.altitude)};
    if (flags.altitude_valid) {
      altitude.target = state.altitude;
      altitude.target_valid = true;
      altitude.hold_exact = true;
    }
    route = ROUTE_GUIDED_ARRIVED;
    nav_route.returning = false;
    nav_route_start_leg();
    circle_place_at(nav_route.guided.coord);
    break;
  case NAV_COMMAND_SET_ALT:
    nav_route.guided.altitude = cmd->waypoint.altitude;
    // Change to it evenly over the rest of the leg, still along its line.
    nav_route_restart_altitude();
    break;
  case NAV_COMMAND_RTH:
    // Like the return after a mission, turning the mission switch off ends it.
    route = ROUTE_UNCHECKED;
    nav_route.returning = true;
    break;
  case NAV_COMMAND_MISSION:
    // Checked again, with a new leg origin, on the next update.
    route = ROUTE_UNCHECKED;
    nav_route.index = cmd->index;
    nav_route.complete = false;
    nav_route.returning = false;
    break;
  }
  return NAV_RESULT_OK;
}

nav_command_result_t nav_mission_replace(const mission_t *updated) {
  // A checked route is flown, or resumes without a new check once a GPS
  // dropout ends; a route still to be checked is checked with the new mission.
  bool retarget;
  const bool flying = route_stored();
  const nav_command_result_t result = nav_route_replace(updated, flying, false, &retarget);
  if (result != NAV_RESULT_OK || !retarget)
    return result;
  // A new leg from here, climbing again if it was climbing to start the old
  // one. A completed mission circles its moved waypoint.
  route_begin_leg(false, route != ROUTE_CLIMBING);
  if (nav_route.complete && !nav_route.returning)
    circle_place_at(mission.waypoints[nav_route.index].coord);
  nav_update_target();
  return NAV_RESULT_OK;
}

// Throttle added to regain the cruise airspeed where the climb feed-forward
// does not hold it: another airframe, a battery sagging, or wind shear.
//
// It only ever adds throttle. The airspeed is GPS velocity less an estimated
// wind, and that estimate can be wrong while it claims to be valid: straight
// flight shows it nothing of the wind along the nose, so it lags a wind that
// changes with altitude until the next turn, and a steady sideslip reads as
// wind. Reading high, a hold that also reduced throttle would slow a wing that
// is already slow. Reading low, this costs AIRSPEED_THROTTLE_MAX at most.
// Without a wind estimate there is no airspeed to hold, and the failsafe
// glide has no throttle to add to.
static float airspeed_throttle(wing_nav_state_t next, float dt) {
  const float cruise_speed = profile.navigation.cruise_speed;
  if (!flags.wind_valid || cruise_speed <= 0.0f || next == WING_NAV_DESCEND) {
    nav.airspeed_throttle = 0.0f;
    return 0.0f;
  }
  const float change = AIRSPEED_THROTTLE_KI * (cruise_speed - state.airspeed) * dt;
  nav.airspeed_throttle = constrain(nav.airspeed_throttle + change, 0.0f, AIRSPEED_THROTTLE_MAX);
  return nav.airspeed_throttle;
}

// Throttle fed forward for the climb demand. The demand also carries the pitch
// trim of the altitude loop, and a craft may need less throttle per degree, so
// above the cruise speed a climb's share fades out: the excess speed already
// pays for the climb. It never goes below the cruise throttle, so an airspeed
// reading high cannot starve level flight. A dive's reduction stays whole.
static float climb_throttle(float throttle_climb) {
  const float cruise_speed = profile.navigation.cruise_speed;
  const float throttle = WING_THROTTLE_PER_CLIMB_DEG * throttle_climb * RADTODEG;
  if (throttle <= 0.0f || !flags.wind_valid || cruise_speed <= 0.0f)
    return throttle;
  const float excess = state.airspeed / cruise_speed - 1.0f;
  return throttle * constrain(1.0f - excess / CLIMB_THROTTLE_FADE, 0.0f, 1.0f);
}

void nav_update_wing(float dt) {
  const uint32_t now_ms = time_millis();
  const nav_request_t request = nav_request(now_ms);
  flags.guided_ready = nav_guided_ready();
  if (request != NAV_REQUEST_MISSION)
    state.nav_target = NAV_TARGET_HOME;
  else
    state.nav_target = route_guided() ? NAV_TARGET_GUIDED : NAV_TARGET_MISSION;
  nav_update_target();
  // Each request latches its own altitude target; a mission follows its
  // waypoints. A manual RTH that continues as failsafe RTH keeps its target.
  const bool was_returning = nav.request == NAV_REQUEST_RTH || nav.request == NAV_REQUEST_FAILSAFE;
  const bool is_returning = request == NAV_REQUEST_RTH || request == NAV_REQUEST_FAILSAFE;
  const bool keep_hold = request == NAV_REQUEST_MISSION && altitude.hold_exact && route == ROUTE_GUIDED_ARRIVED;
  if (request != nav.request && !(was_returning && is_returning) && !keep_hold) {
    altitude.target_valid = false;
    altitude.hold_exact = false;
  }
  nav.request = request;
  // Set again by the climb angle of an active pass.
  flags.nav_target_altitude_valid = false;
  if (flags.arm_state && flags.gps_usable) {
    nav.gps_seen = true;
    nav.gps_usable_ms = now_ms;
    nav.speed = vec2_magnitude(vec3_horizontal(state.velocity));
  }
  flags.mission_engaged = false;
  if (request == NAV_REQUEST_NONE) {
    state.wing_nav_state = WING_NAV_INACTIVE;
    blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 4, state.wing_nav_state);
    return;
  }

  const float max_bank = constrain(profile.navigation.max_bank_angle, 0.0f, MAX_BANK_LIMIT) * DEGTORAD;
  const wing_nav_state_t previous = state.wing_nav_state;
  if (previous == WING_NAV_INACTIVE) {
    // Take over from the current attitude and throttle; the slew limits
    // below move them to the navigation targets.
    wing_nav_command.roll = constrain(state.attitude.roll, -max_bank, max_bank);
    wing_nav_command.pitch = state.attitude.pitch;
    wing_nav_command.throttle = state.throttle;
    nav.airspeed_throttle = 0.0f;
  }

  // Circling a guided target or the completed route waits for a new target.
  const bool settled = route == ROUTE_GUIDED_ARRIVED || (route == ROUTE_FLYING && nav_route.complete);
  if (request == NAV_REQUEST_MISSION && flags.gps_valid && !settled)
    nav_mission_advance(max_bank, now_ms);
  const wing_nav_state_t next = nav_next_state(request, now_ms);
  state.wing_nav_state = next;
  // The route, its end action or a ground station return. Losing GPS on it
  // returns on the IMU heading for a while; circling without GPS or without a
  // home is no longer the mission.
  const bool route_flown = route_stored() || nav_route.returning;
  flags.mission_engaged = nav.mission_requested && route_flown && next != WING_NAV_LOITER && next != WING_NAV_LOITER_BANK;
  if (next != previous)
    nav_enter_state(next, now_ms);

  const float roll = constrain(nav_roll(next), -max_bank, max_bank);
  float throttle_climb = 0.0f;
  const float climb_angle = nav_climb_angle(request, next, dt, &throttle_climb);
  wing_nav_command.roll = slew(wing_nav_command.roll, roll, BANK_SLEW_RATE * dt);
  // Attitude pitch targets are positive nose-down. Navigation limits the
  // climb angle at low airspeed while throttle still follows the climb demand.
  wing_nav_command.pitch = slew(wing_nav_command.pitch, -climb_angle, PITCH_SLEW_RATE * dt);
  const float throttle = constrain(profile.navigation.cruise_throttle + climb_throttle(throttle_climb) + airspeed_throttle(next, dt), 0.0f, 1.0f);
  wing_nav_command.throttle = next == WING_NAV_DESCEND ? 0.0f : slew(wing_nav_command.throttle, throttle, THROTTLE_SLEW_RATE * dt);

  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 4, state.wing_nav_state);
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 14, (int16_t)(wing_nav_command.pitch * RADTODEG * 10.0f)); // 0.1 deg
  blackbox_set_debug(BBOX_DEBUG_NAVIGATION, 15, (int16_t)(wing_nav_command.roll * RADTODEG * 10.0f));  // 0.1 deg
}
