#include "status.h"

#include <string.h>

#include "control/control.h"
#include "control/mission.h"
#include "control/navigation.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/osd/osd.h"
#include "driver/time.h"
#include "osd/render.h"

#define LABEL_LEN 22
#define LABEL_MAX_LEN 64
#define SCROLL_PADDING 4
#define SCROLL_INTERVAL_MS 150

typedef enum {
  STATUS_RX_WAIT,
  STATUS_FAILSAFE,
  STATUS_LOOPTIME,
  STATUS_USB_SAFETY,
  STATUS_GYRO_SAFETY,
  STATUS_ARM_SAFETY,
  STATUS_THROTTLE_SAFETY,
  STATUS_ARM,
  STATUS_DISARM,
  STATUS_LOW_BAT,
  STATUS_MOTOR_TEST,
  STATUS_TURTLE,
  STATUS_AUTOLAUNCH,
  STATUS_AUTOTRIM,
  STATUS_RTH,
  STATUS_GPS,
  STATUS_BLACKBOX,
  STATUS_MAX,
} osd_status_entries_t;

typedef enum {
  MODE_HOLD,
  MODE_TEMP,
} osd_status_mode_t;

typedef enum {
  PRINT_IDLE,
  PRINT_START,
  PRINT_WAIT,
  PRINT_CLEAR,
} osd_print_state_t;

typedef struct {
  osd_status_entries_t entry;
  osd_print_state_t state;
  osd_status_mode_t mode;
  uint8_t label[LABEL_MAX_LEN + 1];
  uint8_t label_len;
  uint8_t scroll_offset;
  uint32_t last_scroll_ms;
  bool blink;
} osd_status_t;

static osd_status_t current_status = {
    .entry = STATUS_MAX,
    .state = PRINT_IDLE,
};

const char *default_system_status_labels[STATUS_MAX] = {
    [STATUS_RX_WAIT] = "WAIT FOR RX",
    [STATUS_FAILSAFE] = "**FAILSAFE**",
    [STATUS_LOOPTIME] = "**LOOPTIME**",
    [STATUS_USB_SAFETY] = "USB SAFETY",
    [STATUS_GYRO_SAFETY] = "GYRO: CALIBRATE",
    [STATUS_ARM_SAFETY] = "ARMING SAFETY",
    [STATUS_THROTTLE_SAFETY] = "THROTTLE SAFETY",
    [STATUS_ARM] = "**ARMED**",
    [STATUS_DISARM] = "**DISARMED**",
    [STATUS_LOW_BAT] = "**LOW BATTERY**",
    [STATUS_MOTOR_TEST] = "**MOTOR TEST**",
    [STATUS_TURTLE] = "**TURTLE**",
    [STATUS_AUTOLAUNCH] = "AUTO LAUNCH",
    [STATUS_AUTOTRIM] = "AUTOTRIM",
    [STATUS_RTH] = "RTH",
    [STATUS_GPS] = "GPS",
    [STATUS_BLACKBOX] = "BLACKBOX",
};

const char *guac_system_status_labels[STATUS_MAX] = {
    [STATUS_RX_WAIT] = "RX LOADING",
    [STATUS_FAILSAFE] = "**404 RX NOT FOUND**",
    [STATUS_LOOPTIME] = "**LOOPTIME**",
    [STATUS_USB_SAFETY] = "**USB SAFETY**",
    [STATUS_GYRO_SAFETY] = "**GYRO: CALIBRATE**",
    [STATUS_ARM_SAFETY] = "**ARMING SAFETY**",
    [STATUS_THROTTLE_SAFETY] = "**DANGER ZONE**",
    [STATUS_ARM] = "**HERE WE GO AGAIN**",
    [STATUS_DISARM] = "**GAME OVER**",
    [STATUS_LOW_BAT] = "CONSTRUCT MORE PYLONS",
    [STATUS_MOTOR_TEST] = "**MOTOR TEST**",
    [STATUS_TURTLE] = "\x60THIS SIDE UP\x60",
    [STATUS_AUTOLAUNCH] = "AUTO LAUNCH",
    [STATUS_AUTOTRIM] = "AUTOTRIM",
    [STATUS_RTH] = "RTH",
    [STATUS_GPS] = "GPS",
    [STATUS_BLACKBOX] = "BLACKBOX",
};

// Messages blink to call for attention; routine progress stays steady.
static uint8_t osd_status_attr(osd_element_t *el) {
  return osd_attr(el) | (current_status.blink ? OSD_ATTR_BLINK : 0);
}

static void osd_status_write_label(osd_element_t *el) {
  osd_start(osd_status_attr(el), pos_x(el), pos_y(el));
  if (current_status.label_len <= LABEL_LEN) {
    const uint32_t offset = (LABEL_LEN - current_status.label_len) / 2;
    for (uint32_t i = 0; i < offset; i++) {
      osd_write_char(' ');
    }
    osd_write_data(current_status.label, current_status.label_len);
    for (uint32_t i = offset + current_status.label_len; i < LABEL_LEN; i++) {
      osd_write_char(' ');
    }
    return;
  }

  const uint8_t scroll_len = current_status.label_len + SCROLL_PADDING;
  for (uint32_t i = 0; i < LABEL_LEN; i++) {
    const uint8_t pos = (current_status.scroll_offset + i) % scroll_len;
    osd_write_char(pos < current_status.label_len ? current_status.label[pos] : ' ');
  }
}

static void osd_status_show_text(osd_status_mode_t mode, osd_status_entries_t entry, const char *label, bool blink = true) {
  if (current_status.entry == entry && current_status.mode == mode && current_status.blink == blink && strcmp((const char *)current_status.label, label) == 0) {
    return;
  }

  current_status.entry = entry;
  current_status.blink = blink;
  current_status.state = PRINT_START;
  current_status.mode = mode;
  current_status.scroll_offset = 0;
  current_status.last_scroll_ms = 0;

  const uint32_t len = strlen(label);
  current_status.label_len = len > LABEL_MAX_LEN ? LABEL_MAX_LEN : len;
  memset(current_status.label, 0, sizeof(current_status.label));
  memcpy(current_status.label, label, current_status.label_len);
}

static void osd_status_show(osd_status_mode_t mode, osd_status_entries_t entry) {
  const char **labels = profile.osd.guac_mode ? guac_system_status_labels : default_system_status_labels;
  osd_status_show_text(mode, entry, labels[entry]);
}

#ifndef VEHICLE_ROVER
// Appends " <distance>" to the navigation target and terminates.
static const char *osd_with_distance(const char *text, char *end) {
  *end++ = ' ';
  end = osd_format_distance(end, state.nav_target_distance);
  *end = 0;
  return text;
}

// "GUIDED FLY" and the distance to the ground station target.
static const char *osd_guided_message(const char *action) {
  static char text[LABEL_LEN + 1];
  // Actions are short literals: "GUIDED " and the distance leave 10 characters.
  strcpy(text, "GUIDED ");
  strcpy(text + 7, action);
  return osd_with_distance(text, text + strlen(text));
}

// "WP 3/8 FLY": the active waypoint, counted from one, the mission length and
// the distance to the waypoint.
// Formatted by hand: newlib reentrancy is disabled, so printf stays off the OSD thread.
static const char *osd_mission_message(const char *action) {
  static char text[LABEL_LEN + 1];
  const uint8_t numbers[2] = {(uint8_t)(state.mission_index + 1), mission.count};
  char *p = text;
  *p++ = 'W';
  *p++ = 'P';
  for (uint32_t i = 0; i < 2; i++) {
    *p++ = i ? '/' : ' ';
    if (numbers[i] >= 10)
      *p++ = '0' + numbers[i] / 10;
    *p++ = '0' + numbers[i] % 10;
  }
  *p++ = ' ';
  // Actions are short literals: "WP 32/32 " and the distance leave 8 characters.
  strcpy(p, action);
  return osd_with_distance(text, p + strlen(action));
}

// The mission switch also grants ground station commands without a stored mission.
static const char *osd_no_mission_message() {
  return flags.guided_ready ? "GUIDED: READY" : "MISSION: NONE";
}
#endif

#ifdef VEHICLE_WING
// Messages fit LABEL_LEN so they read without scrolling.
static const char *osd_wing_autolaunch_message(void) {
  // The autolaunch switch, or a mission switch for a TAKEOFF waypoint.
  if (!flags.arm_state || !(rx_aux_on(AUX_AUTOLAUNCH) || flags.wing_launch_available)) {
    return NULL;
  }

  // A finished or aborted launch is announced once; it stays silent until disarm.
  const wing_launch_state_t launch_state = state.wing_launch_state;
  if (launch_state == WING_LAUNCH_DONE || launch_state == WING_LAUNCH_ABORTED) {
    return NULL;
  }
  if (!flags.wing_launch_available) {
    return "LAUNCH: SET BEFORE ARM";
  }
  if (state.rx_filtered.throttle < THROTTLE_SAFETY) {
    return "LAUNCH: RAISE THROTTLE";
  }

  switch (launch_state) {
  case WING_LAUNCH_IDLE:
  case WING_LAUNCH_IDLE_DELAY:
    return "LAUNCH: GET READY";

  case WING_LAUNCH_WAIT:
    return "LAUNCH: THROW";

  case WING_LAUNCH_DETECTED:
  case WING_LAUNCH_MOTOR_DELAY:
    return "LAUNCH: DETECTED";

  case WING_LAUNCH_SPINUP:
  case WING_LAUNCH_ACTIVE:
    return "LAUNCH: STICKS ABORT";

  case WING_LAUNCH_FINISH:
    return "LAUNCH: TAKE CONTROL";

  case WING_LAUNCH_DONE:
  case WING_LAUNCH_ABORTED:
    break;
  }
  return NULL;
}

static const char *osd_wing_autotrim_message(void) {
  if (!rx_aux_on(AUX_AUTOTRIM)) {
    return NULL;
  }

  // Captured and saved trims are announced once.
  const wing_autotrim_state_t autotrim_state = state.wing_autotrim_state;
  if (autotrim_state == WING_AUTOTRIM_SAVE_PENDING || autotrim_state == WING_AUTOTRIM_SAVED) {
    return NULL;
  }
  if (autotrim_state == WING_AUTOTRIM_NO_SURFACE) {
    return "AUTOTRIM: NO SURFACES";
  }
  if (autotrim_state == WING_AUTOTRIM_ACTIVE) {
    return "AUTOTRIM: FLY STRAIGHT";
  }
  if (autotrim_state == WING_AUTOTRIM_CENTER_STICKS) {
    return "AUTOTRIM: CENTER STICKS";
  }
  // Only turning the switch on while armed starts a capture; one already on
  // at arming, or after a failsafe, motor test or disarm, must be cycled.
  return "AUTOTRIM: FLIP IN AIR";
}

static const char *osd_wing_nav_message(void) {
  const bool rth = state.failsafe_owner == FAILSAFE_OWNER_RTH || rx_aux_on(AUX_RETURN_TO_HOME);
  // A mission switch that loiters could not start its route.
  const bool mission_unavailable = !rth && rx_aux_on(AUX_MISSION);
  switch (state.wing_nav_state) {
  case WING_NAV_LOITER:
    if (mission_unavailable)
      return mission.count ? "MISSION: UNAVAILABLE" : osd_no_mission_message();
    return rth ? "RTH: NO HOME" : NULL;
  case WING_NAV_LOITER_BANK:
    if (mission_unavailable)
      return "MISSION: NO GPS";
    return rth ? "RTH: NO GPS" : "LOITER: NO GPS";
  case WING_NAV_MISSION:
    return state.nav_target == NAV_TARGET_GUIDED ? osd_guided_message("FLY") : osd_mission_message("FLY");
  case WING_NAV_MISSION_HOLD:
    return state.nav_target == NAV_TARGET_GUIDED ? osd_guided_message("CIRCLE") : osd_mission_message("CIRCLE");
  case WING_NAV_MISSION_TAKEOFF:
    return osd_mission_message("CLIMB");
  case WING_NAV_RTH_RETURN:
    return "RETURN HOME";
  case WING_NAV_RTH_HOME:
    return "CIRCLE HOME";
  case WING_NAV_RTH_HEADING:
    return "RTH: GPS LOST";
  case WING_NAV_DESCEND:
    return "FS: DESCENDING";
  case WING_NAV_CRUISE_NO_GPS:
    return "CRUISE: NO GPS";
  case WING_NAV_INACTIVE:
    // A TAKEOFF launches at its waypoint, with GPS, from the mission switch
    // set before arming; any other start needs a switch edge in flight,
    // after any launch.
    if (mission_unavailable && !flags.arm_state && !rx_aux_on(AUX_AUTOLAUNCH) &&
        mission.count && mission.waypoints[0].type == MISSION_WAYPOINT_TAKEOFF) {
      if (!flags.gps_valid)
        return "TAKEOFF: NO GPS FIX";
      if (!nav_within(mission.waypoints[0].coord, MISSION_TAKEOFF_MAX_DISTANCE))
        return "TAKEOFF: MOVE TO WP 1";
    }
    if (mission_unavailable && flags.arm_state)
      return mission.count ? "MISSION: TOGGLE IN AIR" : osd_no_mission_message();
    // With GPS, warn until home can latch on arming, and armed without one.
    if (profile.serial.gps != SERIAL_PORT_INVALID) {
      if (flags.arm_state && !flags.home_valid)
        return "NO HOME";
      if (!flags.arm_state && !flags.gps_home_ready)
        return "NO GPS FIX";
    }
    // Wind into the tube, or a stored zero that no longer fits: covered, the
    // sensor then still reads away from it. Flying on the stored zero is allowed.
    return flags.pitot_zero_mismatch ? "PITOT: CHECK ZERO" : NULL;
  default:
    return NULL;
  }
}

// Following the route, returning or circling home is routine progress.
static bool osd_wing_nav_routine(void) {
  switch (state.wing_nav_state) {
  case WING_NAV_MISSION:
  case WING_NAV_MISSION_HOLD:
  case WING_NAV_MISSION_TAKEOFF:
  case WING_NAV_RTH_RETURN:
  case WING_NAV_RTH_HOME:
    return true;
  default:
    return false;
  }
}

// Announce one-shot launch and autotrim results for the default status time.
static const char *osd_wing_result_message(void) {
  static wing_launch_state_t last_launch_state = WING_LAUNCH_IDLE;
  static wing_autotrim_state_t last_autotrim_state = WING_AUTOTRIM_IDLE;

  const wing_launch_state_t launch_state = state.wing_launch_state;
  const wing_autotrim_state_t autotrim_state = state.wing_autotrim_state;
  const bool launch_changed = launch_state != last_launch_state;
  const bool autotrim_changed = autotrim_state != last_autotrim_state;
  last_launch_state = launch_state;
  last_autotrim_state = autotrim_state;

  if (launch_changed && launch_state == WING_LAUNCH_DONE) {
    return "LAUNCH DONE";
  }
  if (launch_changed && launch_state == WING_LAUNCH_ABORTED) {
    return "LAUNCH ABORTED";
  }
  if (autotrim_changed && autotrim_state == WING_AUTOTRIM_SAVE_PENDING) {
    return "AUTOTRIM: DISARM SAVES";
  }
  if (autotrim_changed && autotrim_state == WING_AUTOTRIM_SAVED) {
    return "AUTOTRIM SAVED";
  }
  return NULL;
}
#endif

#ifdef VEHICLE_MULTI
// What a mission or ground station target shows for the phase; the other
// phases read the same as on a return.
static const char *osd_target_action() {
  switch (state.nav_state) {
  case NAV_STATE_CLIMB:
    return "CLIMB";
  case NAV_STATE_TURN:
    return "TURN";
  case NAV_STATE_NAVIGATE:
    return "FLY";
  case NAV_STATE_HOLD:
  case NAV_STATE_BRAKE:
    return "HOLD";
  default:
    return NULL;
  }
}

// The phases of a working return, mission or guided flight are routine
// progress; failures and prompts to the pilot are not.
static bool osd_rth_routine() {
  switch (state.nav_state) {
  case NAV_STATE_CLIMB:
  case NAV_STATE_ACQUIRE_HEADING:
  case NAV_STATE_TURN:
  case NAV_STATE_NAVIGATE:
  case NAV_STATE_HOLD:
  case NAV_STATE_BRAKE:
  case NAV_STATE_TAKEOFF_SPINUP:
  case NAV_STATE_TAKEOFF:
  case NAV_STATE_LAND:
    return true;
  default:
    return false;
  }
}

static const char *osd_rth_message() {
  if (state.nav_state == NAV_STATE_ABORTED) {
    return "ABORTED";
  }

  if (state.nav_target == NAV_TARGET_MISSION) {
    switch (state.nav_state) {
    case NAV_STATE_TAKEOFF_READY:
      return "TAKEOFF: RAISE THR";
    case NAV_STATE_TAKEOFF_SPINUP:
      return "TAKEOFF: SPINUP";
    case NAV_STATE_TAKEOFF:
      return "TAKEOFF: CLIMBING";
    case NAV_STATE_LAND:
      return "LAND: DESCENDING";
    default:
      break;
    }
  }

  const char *action = osd_target_action();
  if (action && state.nav_target == NAV_TARGET_GUIDED)
    return osd_guided_message(action);
  if (action && state.nav_target == NAV_TARGET_MISSION) {
    // The leg to a LAND waypoint is named for the landing it ends in.
    const bool leg = state.nav_state == NAV_STATE_TURN || state.nav_state == NAV_STATE_NAVIGATE;
    if (leg && mission.waypoints[state.mission_index].type == MISSION_WAYPOINT_LAND)
      action = "LAND";
    return osd_mission_message(action);
  }

  switch (state.nav_state) {
  case NAV_STATE_CLIMB:
    return "CLIMB";
  case NAV_STATE_ACQUIRE_HEADING:
    return "ACQUIRING HEADING";
  case NAV_STATE_TURN:
    return "TURN HOME";
  case NAV_STATE_NAVIGATE:
    return "RETURN HOME";
  case NAV_STATE_HOLD:
  case NAV_STATE_BRAKE:
    return "HOLD HOME";
  case NAV_STATE_HEADING_FAILED:
    return "HEADING FAILED";
  case NAV_STATE_NAV_FAILED:
    return "NAV FAILED";
  case NAV_STATE_POSHOLD:
    // Holding shows only in the flight mode; degraded, the sticks fly level.
    if (!flags.gps_valid)
      return "POSHOLD: NO GPS";
    if (state.heading_confidence < NAV_MIN_HEADING_CONFIDENCE)
      return "POSHOLD: NO HEADING";
    return NULL;
  default:
    break;
  }

  if (rx_aux_on(AUX_RETURN_TO_HOME) && flags.arm_state)
    return "RTH: UNAVAILABLE";

  // Arming is always allowed; warn when failsafe RTH will not be available.
  // Disarmed, until GPS is good enough to latch home on arming.
  const bool gps_configured = profile.serial.gps != SERIAL_PORT_INVALID;
  if (profile.navigation.rth_on_failsafe && gps_configured) {
    if (!flags.altitude_valid)
      return "NO BARO";
    if (flags.arm_state && !flags.home_valid)
      return "NO HOME";
    if (!flags.arm_state && !flags.gps_home_ready)
      return "NO GPS FIX";
  }

  // Position hold engages once it can, clear of the ground.
  if (rx_aux_on(AUX_POSHOLD)) {
    if (!flags.gps_valid)
      return "POSHOLD: NO GPS FIX";
    if (!flags.altitude_valid)
      return "POSHOLD: NO BARO";
    return "POSHOLD: TAKE OFF";
  }

  if (rx_aux_on(AUX_MISSION)) {
    if (mission.count == 0) return osd_no_mission_message();
    // Starting needs a switch edge in flight, clear of the ground, or for a
    // takeoff, at its waypoint after arming and before throttling up.
    if (mission.waypoints[0].type == MISSION_WAYPOINT_TAKEOFF && !flags.in_air) {
      // Name what keeps the takeoff from starting; the distance needs a fix.
      if (!flags.gps_valid)
        return "TAKEOFF: NO GPS FIX";
      if (!flags.altitude_valid)
        return "TAKEOFF: NO BARO";
      if (!nav_within(mission.waypoints[0].coord, MISSION_TAKEOFF_MAX_DISTANCE))
        return "TAKEOFF: MOVE TO WP 1";
      if (flags.arm_state)
        return flags.home_valid ? "TAKEOFF: TOGGLE SWITCH" : "TAKEOFF: NO HOME";
    } else if (flags.arm_state) {
      return "MISSION: TOGGLE IN AIR";
    }
  }

  // Without failsafe RTH, warn after the switches, which name what they lack.
  if (gps_configured && flags.arm_state && !flags.home_valid)
    return "NO HOME";
  if (gps_configured && !flags.arm_state && !flags.gps_home_ready)
    return "NO GPS FIX";
  return NULL;
}
#endif

static bool osd_status_print(osd_element_t *el) {
  static uint32_t start_time;

  switch (current_status.state) {
  case PRINT_START:
    osd_status_write_label(el);

    if (current_status.mode == MODE_HOLD) {
      current_status.state = PRINT_IDLE;
    } else {
      current_status.state = PRINT_WAIT;
    }
    start_time = time_millis();
    current_status.last_scroll_ms = start_time;
    return false;

  case PRINT_WAIT:
    if ((time_millis() - start_time) < 1000) {
      return true;
    }
    current_status.state = PRINT_CLEAR;
    return false;

  case PRINT_CLEAR:
    osd_start(osd_status_attr(el), pos_x(el), pos_y(el));
    for (uint32_t i = 0; i < LABEL_LEN; i++) {
      osd_write_char(' ');
    }
    current_status.state = PRINT_IDLE;
    return false;

  case PRINT_IDLE:
    if (current_status.mode == MODE_HOLD && current_status.label_len > LABEL_LEN) {
      const uint32_t now_ms = time_millis();
      if (now_ms - current_status.last_scroll_ms >= SCROLL_INTERVAL_MS) {
        current_status.last_scroll_ms = now_ms;
        current_status.scroll_offset = (current_status.scroll_offset + 1) % (current_status.label_len + SCROLL_PADDING);
        osd_status_write_label(el);
        return false;
      }
    }
    return true;
  }

  return true;
}

void osd_status_reset() {
  current_status.entry = STATUS_MAX;
  current_status.state = PRINT_IDLE;
}

bool osd_status_update(osd_element_t *el) {
  if (!flags.rx_ready) {
    osd_status_show(MODE_HOLD, STATUS_RX_WAIT);
    return osd_status_print(el);
  }

  if (flags.failsafe && flags.rx_ready) {
    // only show failsafe if rx was ready
#ifdef VEHICLE_MULTI
    const char *rth_message = osd_rth_message();
    if (rth_message && (state.failsafe_owner != FAILSAFE_OWNER_NONE || state.nav_state == NAV_STATE_ABORTED)) {
      osd_status_show_text(MODE_HOLD, STATUS_RTH, rth_message);
      return osd_status_print(el);
    }
#endif
#ifdef VEHICLE_WING
    const char *nav_message = osd_wing_nav_message();
    if (nav_message && state.failsafe_owner != FAILSAFE_OWNER_NONE) {
      osd_status_show_text(MODE_HOLD, STATUS_RTH, nav_message);
      return osd_status_print(el);
    }
#endif
    osd_status_show(MODE_HOLD, STATUS_FAILSAFE);
    return osd_status_print(el);
  }

  if (state.looptime_warning && state.looptime_autodetect >= 500.0f) {
    osd_status_show(MODE_HOLD, STATUS_LOOPTIME);
    return osd_status_print(el);
  }

  if (flags.arming_disabled_flags & ARMING_DISABLED_CONFIGURATOR) {
    osd_status_show(MODE_HOLD, STATUS_USB_SAFETY);
    return osd_status_print(el);
  }

  if (flags.arming_disabled_flags & ARMING_DISABLED_GYRO) {
    osd_status_show(MODE_HOLD, STATUS_GYRO_SAFETY);
    return osd_status_print(el);
  }

  if (flags.arming_disabled_flags & ARMING_DISABLED_ARM_SWITCH) {
    osd_status_show(MODE_HOLD, STATUS_ARM_SAFETY);
    return osd_status_print(el);
  }

  if (flags.arming_disabled_flags & ARMING_DISABLED_THROTTLE) {
    osd_status_show(MODE_HOLD, STATUS_THROTTLE_SAFETY);
    return osd_status_print(el);
  }

  {
    static uint8_t last_arm_state = 0;
    if (flags.arm_state != last_arm_state) {
      if (flags.arm_state) {
        osd_status_show(MODE_TEMP, STATUS_ARM);
      } else {
        osd_status_show(MODE_TEMP, STATUS_DISARM);
      }
      last_arm_state = flags.arm_state;
      return osd_status_print(el);
    }
  }

  {
    static uint8_t last_looptime_warning = 0;
    if (state.looptime_warning != last_looptime_warning) {
      const bool reduced = state.looptime_warning > last_looptime_warning;
      last_looptime_warning = state.looptime_warning;
      if (reduced) {
        osd_status_show(MODE_TEMP, STATUS_LOOPTIME);
        current_status.state = PRINT_START; // Restart even if the previous reduction showed the same label.
        return osd_status_print(el);
      }
    }
  }

#ifdef USE_BLACKBOX
  {
    // Once per log, while armed: it ran out of storage, or had none to start.
    static bool last_full = false;
    const bool full = flags.blackbox_full;
    if (full != last_full && (!full || (flags.arm_state && rx_aux_on(AUX_BLACKBOX)))) {
      last_full = full;
      if (full) {
        osd_status_show_text(MODE_TEMP, STATUS_BLACKBOX, "BLACKBOX FULL");
        current_status.state = PRINT_START; // Restart even if the previous log showed the same label.
        return osd_status_print(el);
      }
    }
  }
#endif

  if (flags.lowbatt && state.vbat >= 1.0f) {
    // only show lowbat if we detect some voltage at all
    osd_status_show(MODE_HOLD, STATUS_LOW_BAT);
    return osd_status_print(el);
  }

  // Spoofing can keep a valid-looking fix; critical jamming has lost it.
  // Either outranks navigation phases, which would still trust GPS.
  if (state.gps_health.spoofing >= GPS_SPOOFING_INDICATED) {
    osd_status_show_text(MODE_HOLD, STATUS_GPS, "GPS: SPOOFING");
    return osd_status_print(el);
  }
  if (state.gps_health.jamming == GPS_JAMMING_CRITICAL) {
    osd_status_show_text(MODE_HOLD, STATUS_GPS, "GPS: JAMMED");
    return osd_status_print(el);
  }

#ifdef VEHICLE_WING
  const char *result_message = osd_wing_result_message();
  if (result_message) {
    osd_status_show_text(MODE_TEMP, STATUS_AUTOLAUNCH, result_message);
    return osd_status_print(el);
  }

  const char *autolaunch_message = osd_wing_autolaunch_message();
  if (autolaunch_message) {
    osd_status_show_text(MODE_HOLD, STATUS_AUTOLAUNCH, autolaunch_message);
    return osd_status_print(el);
  }

  const char *autotrim_message = osd_wing_autotrim_message();
  if (autotrim_message) {
    osd_status_show_text(MODE_HOLD, STATUS_AUTOTRIM, autotrim_message);
    return osd_status_print(el);
  }

  const char *nav_message = osd_wing_nav_message();
  if (nav_message) {
    osd_status_show_text(MODE_HOLD, STATUS_RTH, nav_message, !osd_wing_nav_routine());
    return osd_status_print(el);
  }
#endif

#if !defined(VEHICLE_ROVER) && !defined(VEHICLE_WING)
  if (rx_aux_on(AUX_MOTOR_TEST)) {
    osd_status_show(MODE_HOLD, STATUS_MOTOR_TEST);
    return osd_status_print(el);
  }
#endif

  if (flags.turtle) {
    osd_status_show(MODE_HOLD, STATUS_TURTLE);
    return osd_status_print(el);
  }

#ifdef VEHICLE_MULTI
  const char *rth_message = osd_rth_message();
  if (rth_message) {
    osd_status_show_text(MODE_HOLD, STATUS_RTH, rth_message, !osd_rth_routine());
    return osd_status_print(el);
  }
#endif

  // Interference with the fix intact can last a whole flight near a
  // transmitter, so it yields to every navigation message.
  if (state.gps_health.jamming == GPS_JAMMING_WARNING) {
    osd_status_show_text(MODE_HOLD, STATUS_GPS, "GPS: INTERFERENCE");
    return osd_status_print(el);
  }

  if (current_status.mode != MODE_TEMP && current_status.entry != STATUS_MAX) {
    current_status.entry = STATUS_MAX;
    current_status.state = PRINT_CLEAR;
  }
  return osd_status_print(el);
}
