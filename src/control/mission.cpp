#include "control/mission.h"

#include <atomic>
#include <math.h>
#include <string.h>

#include "core/flash.h"
#include "core/profile.h"
#include "core/tasks.h"
#include "util/cbor_helper.h"
#include "util/crc.h"
#include "util/mutex.h"
#include "util/util.h"

static constexpr int32_t MISSION_LAT_LIMIT = 900000000;  // degrees * 1e7
static constexpr int32_t MISSION_LON_LIMIT = 1800000000; // degrees * 1e7
// Meters above launch. Baro drift and uneven ground make lower targets
// unsafe, and a wing has to cruise clear of anything near launch level.
#ifdef VEHICLE_WING
static constexpr int16_t MISSION_ALTITUDE_MIN = 20;
#else
static constexpr int16_t MISSION_ALTITUDE_MIN = 5;
#endif
static constexpr int16_t MISSION_ALTITUDE_MAX = 5000; // launching from a mountain leaves the valley far below
// A LAND waypoint's ground may lie below the launch point.
static constexpr int16_t MISSION_GROUND_ALTITUDE_MIN = -1000;
#ifdef VEHICLE_MULTI
static constexpr uint8_t MISSION_WAYPOINT_TYPES = MISSION_WAYPOINT_TYPE_MAX;
#elif defined(VEHICLE_WING)
// A wing takes off with its launch and lands by hand.
static constexpr uint8_t MISSION_WAYPOINT_TYPES = MISSION_WAYPOINT_LAND;
#else
static constexpr uint8_t MISSION_WAYPOINT_TYPES = MISSION_WAYPOINT_PASS;
#endif
// Degrees a leg may turn through. A rover flies no missions.
#ifdef VEHICLE_ROVER
static constexpr int16_t MISSION_ARC_MAX = 0;
#else
static constexpr int16_t MISSION_ARC_MAX = MISSION_ARC_LIMIT;
#endif
// The speed field's range, reported to the planner.
static constexpr float MISSION_SPEED_MAX = UINT8_MAX * MISSION_SPEED_SCALE; // m/s
static constexpr float MISSION_SAVE_MAX_SPEED = 3.5f; // m/s; faster, a disarmed vehicle may still be flying

mission_t mission;

// Set by Flight after a QUIC_RT commit and cleared by the USB thread while it
// holds profile_mutex, which keeps disarmed Flight from committing meanwhile.
static std::atomic<bool> save_pending{false};

// Waypoints are flat on the wire: {lat, lon, alt, speed, type, hold, arc} in
// their stored units.
static cbor_result_t cbor_encode_mission_waypoint_t(cbor_value_t *enc, const mission_waypoint_t *wp) {
  cbor_result_t res = CBOR_OK;
  CBOR_CHECK_ERROR(res = cbor_encode_map_indefinite(enc));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "lat"));
  CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &wp->coord.lat));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "lon"));
  CBOR_CHECK_ERROR(res = cbor_encode_int32_t(enc, &wp->coord.lon));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "alt"));
  CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &wp->altitude));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "speed"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &wp->speed));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "type"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &wp->type));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "hold"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &wp->hold));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "arc"));
  CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &wp->arc));
  return cbor_encode_end_indefinite(enc);
}

static cbor_result_t cbor_decode_mission_waypoint_t(cbor_value_t *dec, mission_waypoint_t *wp) {
  cbor_result_t res = CBOR_OK;
  cbor_container_t map;
  CBOR_CHECK_ERROR(res = cbor_decode_map(dec, &map));
  for (uint32_t i = 0; i < cbor_decode_map_size(dec, &map); i++) {
    const uint8_t *name;
    uint32_t name_len;
    CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &name, &name_len));
    if (buf_equal_string(name, name_len, "lat")) {
      CBOR_CHECK_ERROR(res = cbor_decode_int32_t(dec, &wp->coord.lat));
    } else if (buf_equal_string(name, name_len, "lon")) {
      CBOR_CHECK_ERROR(res = cbor_decode_int32_t(dec, &wp->coord.lon));
    } else if (buf_equal_string(name, name_len, "alt")) {
      CBOR_CHECK_ERROR(res = cbor_decode_int16_t(dec, &wp->altitude));
    } else if (buf_equal_string(name, name_len, "speed")) {
      CBOR_CHECK_ERROR(res = cbor_decode_uint8_t(dec, &wp->speed));
    } else if (buf_equal_string(name, name_len, "type")) {
      CBOR_CHECK_ERROR(res = cbor_decode_uint8_t(dec, &wp->type));
    } else if (buf_equal_string(name, name_len, "hold")) {
      CBOR_CHECK_ERROR(res = cbor_decode_uint8_t(dec, &wp->hold));
    } else if (buf_equal_string(name, name_len, "arc")) {
      CBOR_CHECK_ERROR(res = cbor_decode_int16_t(dec, &wp->arc));
    } else {
      CBOR_CHECK_ERROR(res = cbor_decode_skip(dec));
    }
  }
  return res;
}

bool mission_waypoint_valid(const mission_waypoint_t *wp) {
  const gps_coord_t coord = wp->coord;
  // 0/0 is the coordinate of an unset waypoint, never a planned one.
  if (coord.lat == 0 && coord.lon == 0)
    return false;
  if (coord.lat < -MISSION_LAT_LIMIT || coord.lat > MISSION_LAT_LIMIT ||
      coord.lon < -MISSION_LON_LIMIT || coord.lon > MISSION_LON_LIMIT)
    return false;
  if (wp->type >= MISSION_WAYPOINT_TYPES)
    return false;
  if (wp->hold && wp->type != MISSION_WAYPOINT_STOP)
    return false;
  if (wp->arc < -MISSION_ARC_MAX || wp->arc > MISSION_ARC_MAX)
    return false;
  if (wp->speed && wp->speed * MISSION_SPEED_SCALE < MISSION_SPEED_MIN - 0.001f)
    return false;
  const int16_t altitude_min = wp->type == MISSION_WAYPOINT_LAND ? MISSION_GROUND_ALTITUDE_MIN : MISSION_ALTITUDE_MIN;
  return wp->altitude >= altitude_min && wp->altitude <= MISSION_ALTITUDE_MAX;
}

bool mission_valid(const mission_t *m) {
  if (m->count > MISSION_WAYPOINT_MAX || m->end_action >= MISSION_END_MAX)
    return false;
  for (uint32_t i = 0; i < m->count; i++) {
    const mission_waypoint_t *wp = &m->waypoints[i];
    if (!mission_waypoint_valid(wp))
      return false;
    // Takeoff starts the route from the ground; landing ends it there.
    if ((wp->type == MISSION_WAYPOINT_TAKEOFF && i != 0) ||
        (wp->type == MISSION_WAYPOINT_LAND && i + 1 != m->count))
      return false;
    // An arc curves the leg from the previous waypoint.
    if (wp->arc && i == 0)
      return false;
  }
  return true;
}

uint16_t mission_crc(const mission_t *m) {
  const uint8_t header[2] = {m->count, m->end_action};
  uint16_t crc = crc16_ccitt_data(0xFFFF, header, sizeof(header));
  for (uint32_t i = 0; i < m->count && i < MISSION_WAYPOINT_MAX; i++) {
    const mission_waypoint_t *wp = &m->waypoints[i];
    uint8_t item[15];
    memcpy(item, &wp->coord.lat, 4);
    memcpy(item + 4, &wp->coord.lon, 4);
    memcpy(item + 8, &wp->altitude, 2);
    item[10] = wp->speed;
    item[11] = wp->type;
    item[12] = wp->hold;
    memcpy(item + 13, &wp->arc, 2);
    crc = crc16_ccitt_data(crc, item, sizeof(item));
  }
  return crc;
}

void mission_save_later() {
  save_pending.store(true, std::memory_order_relaxed);
}

void mission_save_clear() {
  save_pending.store(false, std::memory_order_relaxed);
}

void mission_save_update() {
  if (!save_pending.load(std::memory_order_relaxed))
    return;
  // A disarmed wing may still be gliding, and the save masks interrupts.
  if (state.gps_health.lock && state.gps_speed >= MISSION_SAVE_MAX_SPEED)
    return;
  mutex_guard_t configuration(profile_mutex);
  // Flight may have armed while this thread waited for the lock.
  if (flags.arm_state)
    return;
  flight_reset_runtime();
  flash_save();
  save_pending.store(false, std::memory_order_relaxed);
}

COLD_CODE cbor_result_t cbor_encode_mission_t(cbor_value_t *enc, const mission_t *m) {
  cbor_result_t res = CBOR_OK;
  CBOR_CHECK_ERROR(res = cbor_encode_map_indefinite(enc));

  const uint8_t max_waypoints = MISSION_WAYPOINT_MAX;
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "max_waypoints"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &max_waypoints));

  // Report the limits mission_valid() enforces so the planner never guesses them.
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "min_alt"));
  CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &MISSION_ALTITUDE_MIN));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "max_alt"));
  CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &MISSION_ALTITUDE_MAX));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "min_speed"));
  CBOR_CHECK_ERROR(res = cbor_encode_float(enc, &MISSION_SPEED_MIN));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "max_speed"));
  CBOR_CHECK_ERROR(res = cbor_encode_float(enc, &MISSION_SPEED_MAX));
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "min_ground_alt"));
  CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &MISSION_GROUND_ALTITUDE_MIN));
  // Degrees a leg may turn through either way; zero on a vehicle that flies
  // no arcs.
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "max_arc"));
  CBOR_CHECK_ERROR(res = cbor_encode_int16_t(enc, &MISSION_ARC_MAX));
  // The vehicle accepts the waypoint types below this.
  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "waypoint_types"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &MISSION_WAYPOINT_TYPES));

  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "end_action"));
  CBOR_CHECK_ERROR(res = cbor_encode_uint8_t(enc, &m->end_action));

  CBOR_CHECK_ERROR(res = cbor_encode_str(enc, "waypoints"));
  CBOR_CHECK_ERROR(res = cbor_encode_array(enc, m->count));
  for (uint32_t i = 0; i < m->count; i++) {
    CBOR_CHECK_ERROR(res = cbor_encode_mission_waypoint_t(enc, &m->waypoints[i]));
  }

  return cbor_encode_end_indefinite(enc);
}

COLD_CODE cbor_result_t cbor_decode_mission_t(cbor_value_t *dec, mission_t *m) {
  cbor_result_t res = CBOR_OK;
  cbor_container_t map;
  CBOR_CHECK_ERROR(res = cbor_decode_map(dec, &map));
  for (uint32_t i = 0; i < cbor_decode_map_size(dec, &map); i++) {
    const uint8_t *name;
    uint32_t name_len;
    CBOR_CHECK_ERROR(res = cbor_decode_tstr(dec, &name, &name_len));

    if (buf_equal_string(name, name_len, "end_action")) {
      CBOR_CHECK_ERROR(res = cbor_decode_uint8_t(dec, &m->end_action));
      continue;
    }
    if (buf_equal_string(name, name_len, "waypoints")) {
      cbor_container_t array;
      CBOR_CHECK_ERROR(res = cbor_decode_array(dec, &array));
      const uint32_t count = cbor_decode_array_size(dec, &array);
      // A truncated mission would fly a different route; reject it instead.
      if (count > MISSION_WAYPOINT_MAX)
        return cbor_handle_error(CBOR_ERR_OVERFLOW);
      for (uint32_t j = 0; j < count; j++) {
        CBOR_CHECK_ERROR(res = cbor_decode_mission_waypoint_t(dec, &m->waypoints[j]));
      }
      m->count = count;
      continue;
    }
    // Ignore read-only fields such as max_waypoints and unknown additions.
    CBOR_CHECK_ERROR(res = cbor_decode_skip(dec));
  }
  return res;
}
