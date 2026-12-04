#pragma once

#include <cbor.h>
#include <stdint.h>

#include "control/control.h"

static constexpr uint8_t MISSION_WAYPOINT_MAX = 32;
// A first waypoint farther away than this belongs to a mission planned elsewhere.
static constexpr float MISSION_START_MAX_DISTANCE = 2000.0f; // meters
// A ground takeoff climbs where the vehicle stands, so it starts only this
// close to its TAKEOFF waypoint.
static constexpr float MISSION_TAKEOFF_MAX_DISTANCE = 10.0f; // meters

typedef enum {
  MISSION_END_HOLD, // hold position at the last waypoint
  MISSION_END_RTH,  // return home as if RTH had been requested there
  MISSION_END_MAX,
} __attribute__((__packed__)) mission_end_action_t;

// How a waypoint is flown. A wing flies over a STOP waypoint before turning,
// turns early through a PASS one, launches for a TAKEOFF and accepts no LAND.
typedef enum {
  MISSION_WAYPOINT_STOP,    // brake to a stop on the waypoint, then turn toward the next
  MISSION_WAYPOINT_PASS,    // fly through at a corner speed for the turn onto the next leg; the last flies as STOP
  MISSION_WAYPOINT_TAKEOFF, // first waypoint only: lift off from the ground and climb in place to altitude; a wing launches from it and climbs along its launch track
  MISSION_WAYPOINT_LAND,    // last waypoint only: descend on the waypoint until touchdown, then disarm
  MISSION_WAYPOINT_TYPE_MAX,
} __attribute__((__packed__)) mission_waypoint_type_t;

// Stored, encoded and sent in the same units, so a route round-trips exactly.
typedef struct {
  gps_coord_t coord;
  int16_t altitude; // meters above launch; LAND: height of the ground at the waypoint above launch
  uint8_t speed;    // 0.1 m/s horizontal; zero uses navigation.travel_speed. A wing flies at navigation.cruise_throttle instead.
  uint8_t type;     // mission_waypoint_type_t; guided targets are STOP
  uint8_t hold;     // seconds to stay on a STOP waypoint before flying on; zero on other types
  uint8_t reserved; // zero, so equal waypoints compare equal byte for byte
  int16_t arc;      // degrees the leg from the previous waypoint turns through on a circle, positive clockwise; zero flies the straight line
} mission_waypoint_t;
static_assert(sizeof(mission_waypoint_t) == 16, "waypoints pack without padding");

static constexpr float MISSION_SPEED_SCALE = 0.1f; // m/s per mission_waypoint_t.speed unit
// Slowest set waypoint speed. Multirotor navigation fails a leg that gains
// less than 5 m in 15 s, so slower legs would fail even in still air.
static constexpr float MISSION_SPEED_MIN = 1.0f; // m/s

// The widest arc a leg may turn through. A full circle has no chord to place
// it by, and close to one the radius grows without bound.
static constexpr int16_t MISSION_ARC_LIMIT = 330; // degrees

// Uploaded by USB while disarmed, or replaced by a QUIC_RT commit applied in
// Flight at any time; saved in its own flash block and read by Flight
// navigation. The profile_mutex orders USB with disarmed Flight like profile
// edits; USB rejects uploads while armed.
typedef struct {
  uint8_t count;
  uint8_t end_action; // mission_end_action_t
  mission_waypoint_t waypoints[MISSION_WAYPOINT_MAX];
} mission_t;

extern mission_t mission;

cbor_result_t cbor_encode_mission_t(cbor_value_t *enc, const mission_t *m);
// Decodes into a zeroed mission; rejects more waypoints than fit rather than
// truncating the route. Check mission_valid() before using the result.
cbor_result_t cbor_decode_mission_t(cbor_value_t *dec, mission_t *m);

// Set, in coordinate range, of a type the vehicle flies, at a speed of at
// least MISSION_SPEED_MIN when set, and within its altitude limits above
// launch; a LAND ground height has its own. Only a STOP waypoint holds, and
// an arc is one the vehicle flies.
bool mission_waypoint_valid(const mission_waypoint_t *wp);
// Every waypoint is valid, TAKEOFF only comes first, LAND only last, the
// first waypoint has no leg to curve, and the end action is known. A mission
// ending in LAND ignores its end action.
bool mission_valid(const mission_t *m);
// CRC-16/CCITT-FALSE over count, end_action and each waypoint as QUIC_RT sends
// it: lat, lon (int32), altitude (int16), speed, type and hold (uint8), arc
// (int16), little-endian.
uint16_t mission_crc(const mission_t *m);

// Flight: the mission was replaced over QUIC_RT and is not in flash yet.
void mission_save_later();
// USB: clear a pending save once a ground upload/clear has already saved flash.
void mission_save_clear();
// Ground maintenance, run by the USB thread: save a replaced mission once the
// vehicle is disarmed and still.
void mission_save_update();
