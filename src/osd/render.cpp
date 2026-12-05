#include "osd/render.h"

#include <math.h>
#include <string.h>

#include "control/control.h"
#include "control/gestures.h"
#include "control/pid.h"
#include "control/sixaxis.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/reset.h"
#include "driver/serial.h"
#include "io/blackbox_device.h"
#include "io/led.h"
#include "io/vtx.h"
#include "osd/menu.h"
#include "osd/status.h"
#include "rx/crsf.h"
#include "util/util.h"

#define ICON_RSSI 0x1
#define ICON_LQI 0x7b
#define ICON_ALTITUDE 0x7f
#define ICON_METERS 0xc
#define ICON_KILOMETERS 0x7d
#define ICON_FEET 0xf
#define ICON_MILES 0x7e
#define ICON_CELSIUS 0xe
#define ICON_FAHRENHEIT 0xd
#define ICON_THROTTLE 0x4
#define ICON_VOLT 0x6
#define ICON_MAH 0x7
#define ICON_AMP 0x9a
#define ICON_UP 0x75
#define ICON_DOWN 0x76
#define ICON_GAUGE 0x70
#define ICON_CROSSHAIR_1 0x72
#define ICON_CROSSHAIR_2 0x73
#define ICON_CROSSHAIR_3 0x74
#define ICON_WATT 0x57  // Added watts icon
#define ICON_SAT_L 0x1E
#define ICON_SAT_R 0x1F
#define ICON_KPH 0x9E
#define ICON_MPH 0x9D
#define ICON_MPS 0x9F
#define ICON_FTPS 0x99

#define ROVER_ROLLOVER_WARNING_DEGREES 45
#define ICON_ARROW_SOUTH 0x60
#define ICON_ARROW_EAST 0x64
#define ICON_ARROW_WEST 0x6C
#define ICON_HOME 0x05
// Nine bar glyphs, from the top of the cell to the bottom.
#define ICON_HORIZON_BAR 0x80
#define ICON_HORIZON_RIGHT 0x02
#define ICON_HORIZON_LEFT 0x03
#define ICON_HORIZON_SIDEBAR 0x13
#define ICON_HEADING_N 0x18
#define ICON_HEADING_S 0x19
#define ICON_HEADING_E 0x1A
#define ICON_HEADING_W 0x1B
#define ICON_HEADING_DIVIDED_LINE 0x1C
#define ICON_HEADING_LINE 0x1D
#define ICON_TOTAL_DISTANCE 0x71
#define ICON_ROLL 0x14
#define ICON_PITCH 0x15
#define ICON_FLY_TIME 0x9C
#define ICON_LAT 0x89
#define ICON_LON 0x98
// Seven levels from 0x90 (full) to 0x96 (empty).
#define ICON_BATTERY_EMPTY 0x96

#define HOLD 0
#define TEMP 1
#define OSD_RENDER_PERIOD_US 33333

static constexpr float RSSI_FILTER_HZ = 0.5f;
static constexpr float FEET_PER_METER = 3.28084f;
static constexpr float METERS_PER_MILE = 1609.344f;
static constexpr float KPH_PER_MPS = 3.6f;
static constexpr float MPH_PER_MPS = 2.23694f;

// The horizon spans 9 columns and 9 rows around the element position, each
// row split into the 9 bar glyph steps. Betaflight's pitch scale and sidebars.
// HD widens the line and moves the sidebars out to keep SD's share of the
// screen; the rows, and with them the pitch scale, stay.
static constexpr int8_t HORIZON_HALF_WIDTH_SD = 4;
static constexpr int8_t HORIZON_HALF_WIDTH_HD = 7;
static constexpr int8_t HORIZON_COLS_MAX = 2 * HORIZON_HALF_WIDTH_HD + 1;
static constexpr int8_t HORIZON_HALF_HEIGHT = 4;
static constexpr int32_t HORIZON_ROW_STEPS = 9;
static constexpr int32_t HORIZON_STEPS = (2 * HORIZON_HALF_HEIGHT + 1) * HORIZON_ROW_STEPS;
static constexpr float HORIZON_MAX_PITCH = 20.0f * DEGTORAD;
// Past this the flat bar glyphs no longer join into a line.
static constexpr float HORIZON_MAX_ROLL = 60.0f * DEGTORAD;
static constexpr float HORIZON_STEPS_PER_PITCH = 25.0f / HORIZON_MAX_PITCH;
static constexpr float HORIZON_MAX_OFFSET = HORIZON_MAX_PITCH * HORIZON_STEPS_PER_PITCH;
// SD shows its grid on a 4:3 picture, HD on 16:9; the cell shape follows
// from the rows on screen, which NTSC has fewer of.
static constexpr float SCREEN_ASPECT_SD = 4.0f / 3.0f;
static constexpr float SCREEN_ASPECT_HD = 16.0f / 9.0f;
static constexpr float HORIZON_PITCH_STEP = 10.0f * DEGTORAD;
static constexpr float HORIZON_HOOK_STEPS = 4.0f;
// A stepped line's pitch, nose up positive, beside one of its ends.
static constexpr uint8_t HORIZON_RUNG_LABEL_CELLS = 3;
static constexpr int8_t HORIZON_SIDEBAR_OFFSET_SD = 7;
static constexpr int8_t HORIZON_SIDEBAR_OFFSET_HD = 12;
static constexpr int8_t HORIZON_SIDEBAR_HALF_HEIGHT = 3;
// A sidebar's marks and its trend arrows above and below them.
static constexpr uint8_t HORIZON_SIDEBAR_CELLS = 2 * HORIZON_SIDEBAR_HALF_HEIGHT + 3;
static constexpr float HORIZON_SPEED_PER_ROW = 1.0f;    // m/s
static constexpr float HORIZON_ALTITUDE_PER_ROW = 1.0f; // meters
static constexpr float HORIZON_SPEED_TREND = 0.3f;      // m/s^2
static constexpr float HORIZON_CLIMB_TREND = 0.5f;      // m/s

static constexpr float BATTERY_GAUGE_FULL_CELL = 4.2f; // volts
static constexpr int32_t BATTERY_GAUGE_LEVELS = 6;

// Consumption per distance needs this much distance flown to settle.
static constexpr float EFFICIENCY_MIN_DISTANCE = 100.0f; // meters

// Betaflight's compass bar: a mark every 22.5 degrees from west, wrapping so
// any 9 consecutive marks centred on the heading fit.
static const uint8_t compass_bar[] = {
    ICON_HEADING_W,
    ICON_HEADING_LINE, ICON_HEADING_DIVIDED_LINE, ICON_HEADING_LINE,
    ICON_HEADING_N,
    ICON_HEADING_LINE, ICON_HEADING_DIVIDED_LINE, ICON_HEADING_LINE,
    ICON_HEADING_E,
    ICON_HEADING_LINE, ICON_HEADING_DIVIDED_LINE, ICON_HEADING_LINE,
    ICON_HEADING_S,
    ICON_HEADING_LINE, ICON_HEADING_DIVIDED_LINE, ICON_HEADING_LINE,
    ICON_HEADING_W,
    ICON_HEADING_LINE, ICON_HEADING_DIVIDED_LINE, ICON_HEADING_LINE,
    ICON_HEADING_N,
    ICON_HEADING_LINE, ICON_HEADING_DIVIDED_LINE, ICON_HEADING_LINE,
};
static constexpr uint8_t COMPASS_BAR_WIDTH = 9;

static uint32_t last_render_time;
static filter_t<> rssi_filter;
// A character placed over other elements' cells; zero val while not shown.
typedef struct {
  uint8_t x;
  uint8_t y;
  uint8_t val;
} osd_overlay_t;

static osd_overlay_t horizon_bars[HORIZON_COLS_MAX];
static osd_overlay_t horizon_sidebars[2][HORIZON_SIDEBAR_CELLS];
static osd_overlay_t horizon_markers[2];
static osd_overlay_t horizon_rung_label[HORIZON_RUNG_LABEL_CELLS];
// The last valid position for the coordinates element, kept once GPS is lost.
static gps_coord_t gps_last_position;
static bool gps_position_seen;
static uint8_t blackbox_reset_state = 0;

extern profile_t profile;
extern vtx_status_t vtx_actual;

#ifdef USE_VTX
static profile_vtx_t osd_vtx_profile;
static uint8_t osd_vtx_profile_staged = 0;

static void osd_vtx_stage_reset() {
  osd_vtx_profile_staged = 0;
}

static profile_vtx_t *osd_vtx_stage() {
  if (!osd_vtx_profile_staged) {
    osd_vtx_profile = profile.vtx;
    if (vtx_actual.power_table.levels > 0) {
      osd_vtx_profile.power_table = vtx_actual.power_table;
      if (osd_vtx_profile.power_level >= osd_vtx_profile.power_table.levels) {
        osd_vtx_profile.power_level = static_cast<vtx_power_level_t>(osd_vtx_profile.power_table.levels - 1);
      }
    }
    osd_vtx_profile_staged = 1;
  }
  return &osd_vtx_profile;
}

static void osd_vtx_stage_commit() {
  if (osd_vtx_profile_staged) {
    profile.vtx = osd_vtx_profile;
  }
  osd_vtx_stage_reset();
}
#else
static void osd_vtx_stage_reset() {}
#endif


osd_state_t osd_state = {
    .screen = OSD_SCREEN_REGULAR,
    .screen_history_size = 0,
    .screen_phase = OSD_PHASE_CLEAR,

    .cursor = 0,
    .cursor_history_size = 0,

    .selection = 0,
    .selection_max = 1,
    .selection_increase = 0,
    .selection_decrease = 0,

    .reboot_fc_requested = 0,
};

static const char *osd_element_labels[] = {
    "CALLSIGN",
    "CELL COUNT",
    "VOLTS",
    "TEMP",
    "FLIGHT MODE",
    "RSSI",
    "STOPWATCH",
    "SYSTEM STATUS",
    "THROTTLE",
    "VTX",
    "CURRENT DRAW",
    "CROSSHAIR",
    "CURRENT DRAWN",
    "WATTS",
    "GPS SATS",
    "GPS SPEED",
    "INCLINOMETER",
    "CRSF TX POWER",
    "ALTITUDE",
    "GPS HOME",
    "VARIO",
    "AIRSPEED",
    "WIND",
    "RSSI DBM",
    "SNR",
    "HORIZON",
    "HEADING",
    "DISTANCE FLOWN",
    "EFFICIENCY",
    "GPS COORDINATES",
};
static_assert(sizeof(osd_element_labels) / sizeof(osd_element_labels[0]) == OSD_ELEMENT_MAX, "osd_element_labels must cover every osd element");

static const char *aux_channel_labels[] = {
    "CHANNEL 1  ",
    "CHANNEL 2  ",
    "CHANNEL 3  ",
    "CHANNEL 4  ",
    "CHANNEL 5  ",
    "CHANNEL 6  ",
    "CHANNEL 7  ",
    "CHANNEL 8  ",
    "CHANNEL 9  ",
    "CHANNEL 10 ",
    "CHANNEL 11 ",
    "CHANNEL 12 ",
    "CHANNEL 13 ",
    "CHANNEL 14 ",
    "CHANNEL 15 ",
    "CHANNEL 16 ",
    "ALWAYS OFF ",
    "ALWAYS ON  ",
};

static const char *aux_channel_short_labels[] = {
    "CH1 ",
    "CH2 ",
    "CH3 ",
    "CH4 ",
    "CH5 ",
    "CH6 ",
    "CH7 ",
    "CH8 ",
    "CH9 ",
    "CH10",
    "CH11",
    "CH12",
    "CH13",
    "CH14",
    "CH15",
    "CH16",
    "OFF ",
    "ON  ",
};

static const char *on_off_labels[] = {
    " OFF",
    "  ON",
};

static const char *filter_type_labels[] = {
    "NONE",
    " PT1",
    " PT2",
    " PT3",
};

#pragma GCC diagnostic ignored "-Wmissing-braces"

#ifndef VEHICLE_ROVER
static const vec3_t rate_defaults[RATE_MODE_ACTUAL + 1][3] = {
    {
        {MAX_RATE, MAX_RATE, MAX_RATEYAW},
        {ACRO_EXPO_ROLL, ACRO_EXPO_PITCH, ACRO_EXPO_YAW},
        {ANGLE_EXPO_ROLL, ANGLE_EXPO_PITCH, ANGLE_EXPO_YAW},
    },
    {
        {BF_RC_RATE_ROLL, BF_RC_RATE_PITCH, BF_RC_RATE_YAW},
        {BF_SUPER_RATE_ROLL, BF_SUPER_RATE_PITCH, BF_SUPER_RATE_YAW},
        {BF_EXPO_ROLL, BF_EXPO_PITCH, BF_EXPO_YAW},
    },
    {
        {ACTUAL_CENTER_SENS_ROLL, ACTUAL_CENTER_SENS_PITCH, ACTUAL_CENTER_SENS_YAW},
        {ACTUAL_MAX_RATE_ROLL, ACTUAL_MAX_RATE_PITCH, ACTUAL_MAX_RATE_YAW},
        {ACTUAL_EXPO_ROLL, ACTUAL_EXPO_PITCH, ACTUAL_EXPO_YAW},
    },
};
#endif

#pragma GCC diagnostic pop

uint8_t osd_attr(osd_element_t *el) {
  return el->attribute ? OSD_ATTR_INVERT : OSD_ATTR_TEXT;
}

static osd_profiles_t osd_profile_index() {
  return rx_aux_on(AUX_OSD_PROFILE) ? OSD_PROFILE_2 : OSD_PROFILE_1;
}

static profile_osd_profile_t *osd_profile() {
  return &profile.osd.profiles[osd_profile_index()];
}

static uint32_t *osd_elements() {
  return osd_profile()->elements;
}

static void osd_start_el(osd_element_t *el) {
  osd_start(osd_attr(el), pos_x(el), pos_y(el));
}

static uint8_t aux_value_to_percent(uint16_t value) {
  return (uint32_t)value * 100 / 65535;
}

static uint16_t aux_percent_to_value(uint8_t percent) {
  if (percent >= 100) {
    return 65535;
  }
  return (uint32_t)percent * 65535 / 100;
}

static void osd_menu_select_aux_adjust(int8_t x, int8_t y, const char *text, uint8_t channel_x, uint8_t range_x, aux_function_map_t *map) {
  osd_menu_select(x, y, text);

  if (osd_menu_select_enum(channel_x, y, map->channel, aux_channel_short_labels)) {
    map->channel = static_cast<rx_channel_t>(osd_menu_adjust_int(map->channel, 1, RX_CHANNEL_1, RX_CHANNEL_COUNT - 1));
  }

  int32_t range_min_percent = aux_value_to_percent(map->range_min);
  if (osd_menu_select_int(range_x, y, range_min_percent, 4)) {
    range_min_percent = osd_menu_adjust_int(range_min_percent, 1, 0, 100);
    map->range_min = aux_percent_to_value(range_min_percent);
    if (map->range_min > map->range_max) {
      map->range_max = map->range_min;
    }
  }

  if (osd_menu_label_start(range_x + 4, y)) {
    osd_write_char('-');
  }

  int32_t range_max_percent = aux_value_to_percent(map->range_max);
  if (osd_menu_select_int(range_x + 5, y, range_max_percent, 4)) {
    range_max_percent = osd_menu_adjust_int(range_max_percent, 1, 0, 100);
    map->range_max = aux_percent_to_value(range_max_percent);
    if (map->range_max < map->range_min) {
      map->range_min = map->range_max;
    }
  }

  if (osd_menu_label_start(range_x + 9, y)) {
    osd_write_char('%');
  }
}

static void osd_menu_aux_outputs() {
  osd_menu_select_aux_adjust(4, OSD_AUTO, "VTX PIT MODE", 17, 22, &profile.receiver.aux[AUX_VTX_PIT_MODE]);
  for (uint8_t i = 0; i < PINIO_MAX; i++) {
    if (target.pinio[i].pin == PIN_NONE)
      continue;
    char label[13] = "PINIO 1";
    label[6] += i;
    if (target.pinio[i].label[0] != '\0')
      memcpy(label, target.pinio[i].label, sizeof(label) - 1);
    osd_menu_select_aux_adjust(4, OSD_AUTO, label, 17, 22, &profile.receiver.aux[AUX_PINIO_1 + i]);
  }
}

void osd_display_reset() {
#ifdef USE_VTX
  osd_vtx_stage_reset();
#endif
  blackbox_reset_state = 0;

  osd_status_reset();

  last_render_time = time_micros() - OSD_RENDER_PERIOD_US;

  osd_state.screen = OSD_SCREEN_REGULAR;
  osd_state.screen_phase = OSD_PHASE_CLEAR;
  osd_state.screen_history_size = 0;

  osd_state.cursor = 1;
  osd_state.cursor_history_size = 0;

  osd_state.selection = 0;
  osd_state.selection_max = 1;
}

static void osd_update_screen(osd_screens_t screen) {
#ifdef USE_VTX
  if (osd_state.screen == OSD_SCREEN_VTX && screen != OSD_SCREEN_VTX) {
    osd_vtx_stage_reset();
  }
#endif
  osd_state.screen = screen;
  osd_state.screen_phase = OSD_PHASE_CLEAR;
}

osd_screens_t osd_push_screen_replace(osd_screens_t screen) {
  osd_state.selection = 0;
  osd_state.selection_max = 1;

  osd_update_screen(screen);
  osd_state.cursor = 1;

  return screen;
}

osd_screens_t osd_push_screen(osd_screens_t screen) {
  osd_state.cursor_history[osd_state.cursor_history_size] = osd_state.cursor;
  osd_state.cursor_history_size++;

  osd_state.screen_history[osd_state.screen_history_size] = osd_state.screen;
  osd_state.screen_history_size++;

  return osd_push_screen_replace(screen);
}

osd_screens_t osd_pop_screen() {
  if (osd_state.cursor_history_size) {
    osd_state.cursor = osd_state.cursor_history[osd_state.cursor_history_size - 1];
    osd_state.cursor_history_size--;
  }

  if (osd_state.screen_history_size <= 1) {
    // first history entry is always the REGULAR display
    // clear everything off the screen and reset
    osd_update_screen(OSD_SCREEN_CLEAR);
    return OSD_SCREEN_CLEAR;
  }

  const osd_screens_t screen = osd_state.screen_history[osd_state.screen_history_size - 1];
  osd_update_screen(screen);
  osd_state.screen_history_size--;
  return screen;
}

void osd_handle_input(osd_input_t input) {
  switch (input) {
  default:
    break;

  case OSD_INPUT_UP:
    if (osd_state.selection) {
      osd_state.selection_increase = 1;
    } else {
      if (osd_state.cursor == 1) {
        osd_state.cursor = osd_state.cursor_max - osd_state.cursor_min + 1;
      } else {
        osd_state.cursor--;
      }
      osd_state.screen_phase = OSD_PHASE_REFRESH;
    }
    break;

  case OSD_INPUT_DOWN:
    if (osd_state.selection) {
      osd_state.selection_decrease = 1;
    } else {
      if (osd_state.cursor == (osd_state.cursor_max - osd_state.cursor_min + 1)) {
        osd_state.cursor = 1;
      } else {
        osd_state.cursor++;
      }
      osd_state.screen_phase = OSD_PHASE_REFRESH;
    }
    break;

  case OSD_INPUT_LEFT:
    if (osd_state.selection) {
      osd_state.selection--;
      osd_state.screen_phase = OSD_PHASE_REFRESH;
    } else {
      osd_pop_screen();
    }
    break;

  case OSD_INPUT_RIGHT:
    osd_state.selection++;
    if (osd_state.selection > osd_state.selection_max) {
      osd_state.selection = osd_state.selection_max;
    }
    osd_state.screen_phase = OSD_PHASE_REFRESH;
    break;
  }
}

// A single byte owned by the OSD thread; Flight only reads it.
bool osd_menu_active() {
  return osd_state.screen != OSD_SCREEN_REGULAR && osd_state.screen != OSD_SCREEN_CLEAR;
}

void osd_exit() {
#ifdef USE_VTX
  if (osd_state.screen == OSD_SCREEN_VTX) {
    osd_vtx_stage_reset();
  }
#endif
  blackbox_reset_state = 0;
  osd_state.selection = 0;
  osd_state.cursor = 1;
  osd_state.cursor_history_size = 0;
  osd_state.screen_history_size = 0;
  osd_state.screen_phase = OSD_PHASE_CLEAR;
  osd_state.screen = OSD_SCREEN_CLEAR;
}

void osd_save_exit() {
  const uint8_t reboot_fc_requested = osd_state.reboot_fc_requested;
  osd_state.reboot_fc_requested = 0;

  osd_exit();
  led_flash();
  flash_save();
  flight_reset_runtime();

  if (reboot_fc_requested)
    system_reset();
}

static void osd_handle_gestures() {
  const bool enabled = !flags.arm_state && !flags.in_air && flags.on_ground &&
                       flags.rx_ready && !flags.failsafe && !flags.gestures_disabled;
  const auto command = gestures_detect(state.rx, enabled, osd_menu_active(), time_micros());
  static bool save_bind_only = false;
  if (command == GESTURE_NONE)
    return;

  mutex_guard_t configuration(profile_mutex);
  if (flags.arm_state || flags.in_air || !flags.on_ground)
    return;
  switch (command) {
  case GESTURE_CALIBRATE_SAVE:
    if (!save_bind_only) {
      sixaxis_gyro_cal();
      sixaxis_acc_cal();
    } else {
      led_flash();
      save_bind_only = false;
    }
    flash_save();
    flight_reset_runtime();
    break;
  case GESTURE_RESET_BIND:
    rx_reset_bind();
    save_bind_only = true;
    led_flash();
    break;
  case GESTURE_OPEN_MENU:
    osd_push_screen(OSD_SCREEN_MAIN_MENU);
    led_flash();
    break;
  case GESTURE_RESET_OSD:
    osd_exit();
    break;
  case GESTURE_MENU_UP: osd_handle_input(OSD_INPUT_UP); break;
  case GESTURE_MENU_DOWN: osd_handle_input(OSD_INPUT_DOWN); break;
  case GESTURE_MENU_LEFT: osd_handle_input(OSD_INPUT_LEFT); break;
  case GESTURE_MENU_RIGHT: osd_handle_input(OSD_INPUT_RIGHT); break;
  case GESTURE_NONE: break;
  }
}

static void print_osd_flightmode(osd_element_t *el) {
  const char *flightmode = control_flight_mode_name();
  uint8_t size = 0;
  while (size < 10 && flightmode[size])
    size++;
  const uint8_t padding = (10 - size) / 2;
  osd_start_el(el);
  for (uint8_t i = 0; i < padding; i++)
    osd_write_char(' ');
  osd_write_data((const uint8_t *)flightmode, size);
  for (uint8_t i = padding + size; i < 10; i++)
    osd_write_char(' ');
}

// Elements lead with the glyph that identifies them and end in their unit,
// so the glyphs of elements stacked at the same column line up. Values that
// are identified by their unit alone only carry the trailing unit.
static void print_osd_rssi(osd_element_t *el) {
  float rx_rssi = constrain(state.rx_rssi, 0.0f, 100.0f);

  if (profile.receiver.lqi_source != RX_LQI_SOURCE_DIRECT) {
    if (flags.failsafe) {
      rx_rssi = 0.0f;
    }
    // Every render pass draws each element once.
    rssi_filter.coeff(FILTER_LP_PT1, RSSI_FILTER_HZ, OSD_RENDER_PERIOD_US);
    rx_rssi = rssi_filter.step(rx_rssi);
  } else {
    rssi_filter.pole[0] = rx_rssi;
  }

  osd_start_el(el);
  osd_write_char(ICON_LQI);
  const uint32_t rssi_display = rx_rssi > 0.5f ? (uint32_t)(rx_rssi - 0.5f) : 0;
  if (state.rx_protocol == RX_PROTOCOL_CRSF) {
    osd_write_uint(crsf_stats.rf_mode, 1);
    osd_write_char(':');
    osd_write_uint(rssi_display, 2);
  } else {
    osd_write_uint(rssi_display, 4);
  }
}

static void print_osd_crosshair(osd_element_t *el) {
  osd_start_el(el);
  osd_write_char(ICON_CROSSHAIR_1);
  osd_write_char(ICON_CROSSHAIR_2);
  osd_write_char(ICON_CROSSHAIR_3);
}

static void print_osd_armtime(osd_element_t *el) {
  uint32_t time_s = state.armtime_ms / 1000;

  // Will only display up to 59:59 as realistically no quad will fly that long (currently).
  // Reset to zero at on reaching 1 hr
  while (time_s >= 3600) {
    time_s -= 3600;
  }

  osd_start_el(el);
  osd_write_char(ICON_FLY_TIME);

  const uint32_t minutes = time_s / 60;
  osd_write_uint(minutes / 10, 1);
  osd_write_uint(minutes % 10, 1);

  osd_write_char(':');

  const uint32_t seconds = time_s % 60;
  osd_write_uint(seconds / 10, 1);
  osd_write_uint(seconds % 10, 1);
}

// print the current vtx settings as Band:Channel:Power
static void print_osd_vtx(osd_element_t *el) {
#ifdef USE_VTX
  osd_start_el(el);

  switch (profile.vtx.band) {
  case VTX_BAND_A:
    osd_write_char('A');
    break;
  case VTX_BAND_B:
    osd_write_char('B');
    break;
  case VTX_BAND_E:
    osd_write_char('E');
    break;
  case VTX_BAND_F:
    osd_write_char('F');
    break;
  case VTX_BAND_R:
    osd_write_char('R');
    break;
  case VTX_BAND_L:
    osd_write_char('L');
    break;
  default:
    osd_write_char('M');
    break;
  }

  osd_write_char(':');
  osd_write_char(profile.vtx.channel + 49);
  osd_write_char(':');

  if (profile.vtx.pit_mode == 1) {
    osd_write_char(21); // "pit", probably from Pitch, but we will use it here
  } else {
    if (profile.vtx.power_level == 4)
      osd_write_char(36); // "max"
    else
      osd_write_char(profile.vtx.power_level + 49);
  }
#endif
}

// print the watts (power usage) calculation: voltage * current
static void print_osd_watts(osd_element_t *el) {
  osd_start_el(el);

  // Calculate watts = volts * amps
  // state.vbat_filtered is battery voltage in volts
  // state.ibat_filtered is current in milliamps, so divide by 1000 to get amps
  const float watts = state.vbat_filtered * (state.ibat_filtered / 1000.0f);

  osd_write_float(watts, 4, 1);
  osd_write_char(ICON_WATT);
}

static void print_osd_inclinometer(osd_element_t *el) {
  const int32_t roll = lrintf(state.attitude.roll * RADTODEG);
  const int32_t pitch = lrintf(state.attitude.pitch * RADTODEG);
#ifdef VEHICLE_ROVER
  const bool rollover_warning = fabsf((float)roll) >= ROVER_ROLLOVER_WARNING_DEGREES ||
                                fabsf((float)pitch) >= ROVER_ROLLOVER_WARNING_DEGREES;
#else
  const bool rollover_warning = false;
#endif

  osd_start(osd_attr(el) | (rollover_warning ? OSD_ATTR_BLINK : 0), pos_x(el), pos_y(el));
  osd_write_char(ICON_ROLL);
  osd_write_int(roll, 4);
  osd_write_char(ICON_PITCH);
  osd_write_int(pitch, 4);
}

// Write one character of an element that owns its cells, skipping cells left
// of or above the screen; osd_display_set drops those right and below.
static void osd_write_cell(uint8_t attr, int16_t x, int16_t y, uint8_t val) {
  if (x < 0 || y < 0)
    return;
  osd_start(attr, x, y);
  osd_write_char(val);
}

// Place an overlay character, or hide it with zero. It draws only on a blank
// cell or over its own last character and erases that when it moves, so it
// never covers another element; one that a later element covered stays
// hidden until the cell is blank again.
static void osd_overlay_draw(osd_overlay_t *o, uint8_t attr, int16_t x, int16_t y, uint8_t val) {
  const bool moved = o->val == 0 || val == 0 || o->x != x || o->y != y;
  if (o->val != 0 && moved && osd_read_char(o->x, o->y) == o->val)
    osd_write_cell(OSD_ATTR_TEXT, o->x, o->y, ' ');
  if (val == 0 || x < 0 || y < 0) {
    o->val = 0;
    return;
  }
  const uint8_t current = osd_read_char(x, y);
  if (current != ' ' && (moved || current != o->val)) {
    o->val = 0;
    return;
  }
  osd_write_cell(attr, x, y, val);
  *o = {.x = (uint8_t)x, .y = (uint8_t)y, .val = val};
}

// Scroll a sidebar one row per step of the value, marks every third row moving
// down as the value grows; the arrow above or below shows its trend. A bug
// marks a reference value on its row, pinned to the tape's end beyond it.
static void print_osd_sidebar(osd_overlay_t *cells, uint8_t attr, int16_t x, int16_t center_y, bool valid, float steps, float trend, bool bug_valid, float bug_steps, uint8_t bug) {
  const int32_t phase = valid ? ((int32_t)floorf(steps) % 3 + 3) % 3 : 0;
  // Higher values lie above the centre, rows counting down the screen.
  const int32_t bug_row = valid && bug_valid ? constrain((int32_t)lrintf(steps - bug_steps), -HORIZON_SIDEBAR_HALF_HEIGHT, HORIZON_SIDEBAR_HALF_HEIGHT) : INT32_MAX;
  for (int8_t dy = -HORIZON_SIDEBAR_HALF_HEIGHT; dy <= HORIZON_SIDEBAR_HALF_HEIGHT; dy++) {
    const bool mark = ((dy - phase) % 3 + 3) % 3 == 0;
    const uint8_t val = dy == bug_row ? bug : (mark ? ICON_HORIZON_SIDEBAR : 0);
    osd_overlay_draw(&cells[dy + HORIZON_SIDEBAR_HALF_HEIGHT + 1], attr, x, center_y + dy, val);
  }
  const int16_t top = center_y - HORIZON_SIDEBAR_HALF_HEIGHT - 1;
  const int16_t bottom = center_y + HORIZON_SIDEBAR_HALF_HEIGHT + 1;
  osd_overlay_draw(&cells[0], attr, x, top, valid && trend > 0.0f ? ICON_UP : 0);
  osd_overlay_draw(&cells[HORIZON_SIDEBAR_CELLS - 1], attr, x, bottom, valid && trend < 0.0f ? ICON_DOWN : 0);
}

static void print_osd_horizon_sidebars(osd_element_t *el, int16_t center_x, int16_t center_y, int8_t offset) {
  const uint8_t attr = osd_attr(el);
  // Ground speed from the navigation estimate, its trend from how GPS
  // velocity changes along it; a wing tapes its airspeed instead, which has
  // a value with or without GPS, against the cruise speed. In steady wind
  // the airspeed changes as the ground speed does.
  const float ground_speed = sqrtf(state.velocity.north * state.velocity.north + state.velocity.east * state.velocity.east);
  const float speed_rate = flags.gps_valid && ground_speed > 1.0f ? (state.gps_accel.north * state.velocity.north + state.gps_accel.east * state.velocity.east) / ground_speed : 0.0f;
  const float speed_trend = fabsf(speed_rate) > HORIZON_SPEED_TREND ? speed_rate : 0.0f;
  const float climb_trend = fabsf(state.velocity.up) > HORIZON_CLIMB_TREND ? state.velocity.up : 0.0f;
#ifdef VEHICLE_WING
  const float speed = state.airspeed;
  const bool speed_valid = true;
  const float cruise_speed = profile.navigation.cruise_speed;
  const bool cruise_valid = cruise_speed > 0.0f;
#else
  const float speed = ground_speed;
  const bool speed_valid = flags.gps_valid;
  const float cruise_speed = 0.0f;
  const bool cruise_valid = false;
#endif

  const int16_t left = center_x - offset;
  const int16_t right = center_x + offset;
  print_osd_sidebar(horizon_sidebars[0], attr, left, center_y, speed_valid, speed / HORIZON_SPEED_PER_ROW, speed_trend,
                    cruise_valid, cruise_speed / HORIZON_SPEED_PER_ROW, ICON_ARROW_EAST);
  print_osd_sidebar(horizon_sidebars[1], attr, right, center_y, flags.altitude_valid, state.altitude / HORIZON_ALTITUDE_PER_ROW, climb_trend,
                    flags.nav_target_altitude_valid, state.nav_target_altitude / HORIZON_ALTITUDE_PER_ROW, ICON_ARROW_WEST);
  osd_overlay_draw(&horizon_markers[0], attr, left + 1, center_y, ICON_HORIZON_LEFT);
  osd_overlay_draw(&horizon_markers[1], attr, right - 1, center_y, ICON_HORIZON_RIGHT);
}

// Whether text cells, empty ones skipped, are blank or show this label.
static bool rung_label_fits(const uint8_t *text, int16_t x, int16_t y) {
  for (uint8_t i = 0; i < HORIZON_RUNG_LABEL_CELLS; i++) {
    if (text[i] == 0)
      continue;
    const osd_overlay_t &o = horizon_rung_label[i];
    const uint8_t current = osd_read_char(x + i, y);
    const bool own = o.val != 0 && o.x == x + i && o.y == y && o.val == current;
    if (x + i < 0 || y < 0 || (current != ' ' && !own))
      return false;
  }
  return true;
}

// Whole tens up to 90 degrees, a sign and two digits at most, right of the
// right end or else left of the left end: whichever end is on the box and
// has the cells free of sidebars and other elements. A rolled line can lift
// one end off the box; neither fits on SD's narrow sidebar gap.
static void print_osd_rung_label(osd_element_t *el, int32_t pitch_step, int16_t left_x, int16_t right_x, const int16_t end_y[2]) {
  uint8_t text[HORIZON_RUNG_LABEL_CELLS] = {};
  uint8_t length = 0;
  if (pitch_step != 0) {
    if (pitch_step > 0)
      text[length++] = '-';
    text[length++] = '0' + abs(pitch_step);
    text[length++] = '0';
  }
  int16_t x = -1;
  int16_t y = -1;
  if (length && end_y[1] >= 0 && rung_label_fits(text, right_x + 1, end_y[1])) {
    x = right_x + 1;
    y = end_y[1];
  } else if (length && end_y[0] >= 0 && rung_label_fits(text, left_x - length, end_y[0])) {
    x = left_x - length;
    y = end_y[0];
  }
  for (uint8_t i = 0; i < HORIZON_RUNG_LABEL_CELLS; i++)
    osd_overlay_draw(&horizon_rung_label[i], osd_attr(el), x + i, y, x >= 0 ? text[i] : 0);
}

static void print_osd_horizon(osd_element_t *el) {
  const int16_t center_x = pos_x(el);
  const int16_t center_y = pos_y(el);
  const bool sidebars = el->option == OSD_HORIZON_SIDEBARS || el->option == OSD_HORIZON_STEPS_SIDEBARS;
  const bool steps = el->option == OSD_HORIZON_STEPS || el->option == OSD_HORIZON_STEPS_SIDEBARS;

  const bool hd = osd_is_hd();
  const int8_t half_width = hd ? HORIZON_HALF_WIDTH_HD : HORIZON_HALF_WIDTH_SD;

  if (sidebars) {
    print_osd_horizon_sidebars(el, center_x, center_y, hd ? HORIZON_SIDEBAR_OFFSET_HD : HORIZON_SIDEBAR_OFFSET_SD);
  } else {
    for (auto &side : horizon_sidebars)
      for (auto &cell : side)
        osd_overlay_draw(&cell, 0, 0, 0, 0);
    for (auto &marker : horizon_markers)
      osd_overlay_draw(&marker, 0, 0, 0, 0);
  }

  // Inverted, the line tilts as it would upright and pitch moves it the other
  // way. Past the roll limit it stays at the limit's slope; near knife edge
  // the pitch offset grows until it pins the line to the box edge.
  const float roll = state.attitude.roll;
  const float cos_roll = fastcos(roll);
  float tilt = roll;
  if (tilt > M_PI_F / 2)
    tilt -= M_PI_F;
  else if (tilt < -M_PI_F / 2)
    tilt += M_PI_F;
  tilt = constrain(tilt, -HORIZON_MAX_ROLL, HORIZON_MAX_ROLL);
  // Steps per column for a slope of one: the cell's width over its height.
  const float steps_per_slope = (hd ? SCREEN_ASPECT_HD : SCREEN_ASPECT_SD) * osd_screen.rows / osd_screen.cols * HORIZON_ROW_STEPS;
  const float slope = fastsin(tilt) / fastcos(tilt) * steps_per_slope;

  float pitch = state.attitude.pitch;
  int32_t pitch_step = 0;
  if (steps) {
    pitch_step = (int32_t)(pitch / HORIZON_PITCH_STEP);
    pitch -= pitch_step * HORIZON_PITCH_STEP;
  }
  const float upright = cos_roll < 0.0f ? -1.0f : 1.0f;
  const float pitch_offset = constrain(pitch * HORIZON_STEPS_PER_PITCH / fmaxf(fabsf(cos_roll), 0.1f), -HORIZON_MAX_OFFSET, HORIZON_MAX_OFFSET) * upright;
  // Steps count down the screen. Rolling right raises the right end; pitching
  // nose down (positive) raises the line. The real horizon lies above a line
  // stepped nose down, so its ends hook up.
  const float level = HORIZON_STEPS / 2 - pitch_offset;
  const float hook = pitch_step == 0 ? 0.0f : (pitch_step > 0 ? HORIZON_HOOK_STEPS : -HORIZON_HOOK_STEPS) * upright;

  // Columns past the line's width, left from a wider canvas, are hidden.
  int16_t end_y[2] = {-1, -1}; // left, right
  for (int8_t col = 0; col < HORIZON_COLS_MAX; col++) {
    const int8_t dx = col - HORIZON_HALF_WIDTH_HD;
    const bool end = dx == -half_width || dx == half_width;
    const int32_t step = lrintf(level - slope * dx - (end ? hook : 0.0f));
    const bool visible = abs(dx) <= half_width && step >= 0 && step < HORIZON_STEPS;
    const int16_t y = center_y - HORIZON_HALF_HEIGHT + (visible ? step / HORIZON_ROW_STEPS : 0);
    osd_overlay_draw(&horizon_bars[col], osd_attr(el), center_x + dx, y, visible ? ICON_HORIZON_BAR + step % HORIZON_ROW_STEPS : 0);
    if (visible && end)
      end_y[dx > 0] = y;
  }
  print_osd_rung_label(el, pitch_step, center_x - half_width, center_x + half_width, end_y);
}

// Degrees with seven decimals, the integer part right-aligned in four.
static void print_osd_coordinate(uint8_t icon, int32_t value) {
  osd_write_char(icon);
  const uint32_t magnitude = value < 0 ? -(uint32_t)value : value;
  const uint32_t degrees = magnitude / 10000000;
  const uint32_t fraction = magnitude % 10000000;
  if (value < 0)
    osd_write_str(degrees < 10 ? "  -" : degrees < 100 ? " -" : "-");
  else
    osd_write_str(degrees < 10 ? "   " : degrees < 100 ? "  " : " ");
  osd_write_uint(degrees, degrees < 10 ? 1 : degrees < 100 ? 2 : 3);
  osd_write_char('.');
  for (uint32_t div = 1000000; div > 0; div /= 10)
    osd_write_uint(fraction / div % 10, 1);
}

// The last valid estimate of the position, blinking once GPS is lost.
static void print_osd_gps_coordinates(osd_element_t *el) {
  if (flags.gps_valid) {
    gps_last_position = state.position;
    gps_position_seen = true;
  }
  const uint8_t attr = osd_attr(el) | (gps_position_seen && !flags.gps_valid ? OSD_ATTR_BLINK : 0);
  const bool line = el->option == OSD_COORDINATES_LINE;
  osd_start(attr, pos_x(el), pos_y(el));
  if (!gps_position_seen) {
    osd_write_char(ICON_LAT);
    osd_write_str("    ---     ");
  } else {
    print_osd_coordinate(ICON_LAT, gps_last_position.lat);
  }
  if (line)
    osd_write_char(' ');
  else
    osd_start(attr, pos_x(el), pos_y(el) + 1);
  if (!gps_position_seen) {
    osd_write_char(ICON_LON);
    osd_write_str("    ---     ");
  } else {
    print_osd_coordinate(ICON_LON, gps_last_position.lon);
  }
}

static void print_osd_crsf_tx_power(osd_element_t *el) {
  osd_start_el(el);

  const uint8_t tx_power = crsf_stats.uplink_tx_power;
  if (state.rx_protocol != RX_PROTOCOL_CRSF || tx_power >= CRSF_TX_POWER_MAX) {
    osd_write_char(ICON_RSSI);
    osd_write_str("---MW");
    return;
  }

  osd_write_char(ICON_RSSI);
  const uint16_t tx_power_mw = crsf_tx_power_mw[tx_power];
  if (tx_power_mw < 1000) {
    osd_write_uint(tx_power_mw, 3);
    osd_write_str("MW");
  } else {
    // Padded to the width of the milliwatt form.
    osd_write_float(tx_power_mw / 1000.0f, 4, 1);
    osd_write_char(ICON_WATT);
  }
}

// Receivers report link statistics at their own rate, Crossfire at 10 Hz
// already filtered, and fall silent once the link is lost: the last values
// would otherwise stay on screen.
static bool osd_rx_link_valid() {
  return !flags.failsafe_signal_lost && state.rx_rssi_dbm != 0;
}

// The fonts have no dB glyph, so like Betaflight the RSSI glyph alone marks
// RSSI and SNR; RSSI is always negative and only its magnitude is drawn.
static void print_osd_rssi_dbm(osd_element_t *el) {
  osd_start_el(el);
  osd_write_char(ICON_RSSI);
  if (osd_rx_link_valid())
    osd_write_uint(-state.rx_rssi_dbm, 3);
  else
    osd_write_str("---");
}

static void print_osd_snr(osd_element_t *el) {
  osd_start_el(el);
  osd_write_char(ICON_RSSI);
  if (osd_rx_link_valid())
    osd_write_int(state.rx_snr, 3);
  else
    osd_write_str("---");
}

// Navigation replaces the stick with its own command in state.throttle.
static float osd_throttle() {
#if defined(VEHICLE_WING)
  if (state.wing_nav_state != WING_NAV_INACTIVE ||
      (flags.arm_state && flags.wing_launch_available && state.wing_launch_state < WING_LAUNCH_DONE))
    return state.throttle;
#elif defined(VEHICLE_MULTI)
  if (flags.controls_override && (state.nav_state >= NAV_STATE_CLIMB || flags.failsafe_hold))
    return state.throttle;
#endif
  return state.rx_filtered.throttle;
}

static void print_heading(float heading_deg) {
  // Bearings run clockwise; font arrows run from south toward east and north.
  const uint8_t direction = (uint8_t)((normalize_deg(heading_deg) + 11.25f) / 22.5f) % 16;
  osd_write_char(ICON_ARROW_SOUTH + (24 - direction) % 16);
}

static bool osd_imperial() {
  return profile.osd.units == OSD_UNITS_IMPERIAL;
}

char *osd_format_distance(char *text, float distance) {
  const bool imperial = osd_imperial();
  const float small = distance * (imperial ? FEET_PER_METER : 1.0f);
  const float large = distance / (imperial ? METERS_PER_MILE : 1000.0f);
  if (small >= 999.5f && large < 9.95f) {
    // Tenths of a kilometer or mile up to 9.9.
    const uint32_t tenths = (uint32_t)(large * 10.0f + 0.5f);
    *text++ = '0' + tenths / 10;
    *text++ = '.';
    *text++ = '0' + tenths % 10;
    *text++ = imperial ? ICON_MILES : ICON_KILOMETERS;
    return text;
  }
  // Whole meters or feet up to 999, whole kilometers or miles from 10,
  // right-aligned so the label does not shift as the distance changes.
  const bool far = small >= 999.5f;
  const uint32_t value = (uint32_t)constrain((far ? large : small) + 0.5f, 0.0f, 999.0f);
  *text++ = value >= 100 ? '0' + value / 100 : ' ';
  *text++ = value >= 10 ? '0' + value / 10 % 10 : ' ';
  *text++ = '0' + value % 10;
  if (far)
    *text++ = imperial ? ICON_MILES : ICON_KILOMETERS;
  else
    *text++ = imperial ? ICON_FEET : ICON_METERS;
  return text;
}

// One of seven fill levels from the low battery threshold to a full cell,
// on the sag-compensated cell voltage; it blinks empty once the warning is on.
static void print_osd_battery_gauge(osd_element_t *el) {
  const float low = profile.voltage.vbattlow;
  const float fill = (state.vbat_compensated_cell_avg - low) / (BATTERY_GAUGE_FULL_CELL - low);
  const int32_t level = flags.lowbatt ? 0 : constrain((int32_t)lrintf(fill * BATTERY_GAUGE_LEVELS), 0, BATTERY_GAUGE_LEVELS);
  osd_start(osd_attr(el) | (flags.lowbatt ? OSD_ATTR_BLINK : 0), pos_x(el), pos_y(el));
  osd_write_char(ICON_BATTERY_EMPTY - level);
}

static void print_osd_volts(osd_element_t *el) {
  const bool gauge = el->option & OSD_VOLTS_GAUGE;
  if (gauge)
    print_osd_battery_gauge(el);
  osd_start(osd_attr(el), pos_x(el) + gauge, pos_y(el));

  const uint32_t source = el->option & ~OSD_VOLTS_GAUGE;
  float volts = state.vbat_cell_avg;
  switch (source) {
  case OSD_VOLTS_CELL_COMPENSATED:
    volts = state.vbat_compensated_cell_avg;
    break;
  case OSD_VOLTS_PACK:
    volts = state.vbat_filtered;
    break;
  case OSD_VOLTS_PACK_COMPENSATED:
    volts = state.vbat_compensated;
    break;
  }
  const bool compensated = source == OSD_VOLTS_CELL_COMPENSATED || source == OSD_VOLTS_PACK_COMPENSATED;
  osd_write_float(volts, 4, 1);
  osd_write_char(compensated ? ICON_GAUGE : ICON_VOLT);
}

static void print_osd_temp(const osd_element_t *el) {
  const float celsius = el->option == OSD_TEMP_CPU ? state.cpu_temp : state.gyro_temp;
  if (osd_imperial()) {
    osd_write_int(lrintf(celsius * 1.8f + 32.0f), 4);
    osd_write_char(ICON_FAHRENHEIT);
  } else {
    osd_write_int(lrintf(celsius), 4);
    osd_write_char(ICON_CELSIUS);
  }
}

// Meters with one decimal, or kilometers from 1000 m; whole feet, or miles
// from one mile.
static void print_osd_length(float meters) {
  if (osd_imperial()) {
    if (fabsf(meters) >= METERS_PER_MILE) {
      osd_write_float(meters / METERS_PER_MILE, 5, 1);
      osd_write_char(ICON_MILES);
    } else {
      osd_write_int(lrintf(meters * FEET_PER_METER), 5);
      osd_write_char(ICON_FEET);
    }
    return;
  }
  if (fabsf(meters) >= 1000.0f) {
    osd_write_float(meters / 1000.0f, 5, 1);
    osd_write_char(ICON_KILOMETERS);
  } else {
    osd_write_float(meters, 5, 1);
    osd_write_char(ICON_METERS);
  }
}

static void print_osd_heading(osd_element_t *el) {
  osd_start_el(el);
  // Without a GPS port the IMU publishes no heading.
  const bool valid = profile.serial.gps != SERIAL_PORT_INVALID;
  if (el->option == OSD_HEADING_COMPASS) {
    if (!valid) {
      osd_write_str("   ---   ");
      return;
    }
    const uint8_t direction = (uint8_t)((normalize_deg(state.heading) + 11.25f) / 22.5f) % 16;
    osd_write_data(compass_bar + direction, COMPASS_BAR_WIDTH);
    return;
  }
  if (!valid) {
    osd_write_str(" ---");
    return;
  }
  print_heading(state.heading);
  const uint32_t heading = (uint32_t)lrintf(normalize_deg(state.heading)) % 360;
  osd_write_uint(heading / 100, 1);
  osd_write_uint(heading / 10 % 10, 1);
  osd_write_uint(heading % 10, 1);
}

// The average consumption over the distance flown since power-up.
static void print_osd_efficiency(osd_element_t *el) {
  osd_start_el(el);
  const float distance = state.flight_distance / (osd_imperial() ? METERS_PER_MILE : 1000.0f);
  const float per_distance = state.flight_distance >= EFFICIENCY_MIN_DISTANCE ? state.ibat_drawn / distance : 0.0f;
  if (per_distance > 0.0f && per_distance < 9999.5f)
    osd_write_uint(lrintf(per_distance), 4);
  else
    osd_write_str("----");
  osd_write_char(ICON_MAH);
  osd_write_char('/');
  osd_write_char(osd_imperial() ? ICON_MILES : ICON_KILOMETERS);
}

static uint8_t osd_speed_icon() {
  return osd_imperial() ? ICON_MPH : ICON_KPH;
}

// Whole km/h or mph.
static void print_osd_speed(float speed, uint8_t width) {
  osd_write_int((int32_t)(speed * (osd_imperial() ? MPH_PER_MPS : KPH_PER_MPS)), width);
  osd_write_char(osd_speed_icon());
}

void osd_init() {
  osd_device_init();
  osd_intro();
  osd_update_screen(OSD_SCREEN_CLEAR);
  thread_start(THREAD_OSD);
}

static void osd_display_regular() {
  // Display telemetry uses the latest scalar values. Elements may reflect
  // different Flight passes; no control decision depends on a coherent frame.
  for (uint8_t element = 0; element < OSD_ELEMENT_MAX; element++) {
    osd_element_t *el = (osd_element_t *)(osd_elements() + element);
    if (!el->active) {
      continue;
    }

    switch (element) {
    case OSD_CALLSIGN: {
      osd_start_el(el);
      osd_write_str((const char *)osd_profile()->callsign);
      break;
    }

    case OSD_CELL_COUNT: {
      if (!flags.lowbatt) {
        osd_start_el(el);
      } else {
        osd_start(OSD_ATTR_BLINK | OSD_ATTR_INVERT, pos_x(el), pos_y(el));
      }
      osd_write_uint(state.lipo_cell_count, 1);
      osd_write_char('S');
      break;
    }

    case OSD_VOLTS: {
      print_osd_volts(el);
      break;
    }

    case OSD_TEMP: {
      osd_start_el(el);
      print_osd_temp(el);
      break;
    }

    case OSD_FLIGHT_MODE: {
      print_osd_flightmode(el);
      break;
    }

    case OSD_RSSI: {
      print_osd_rssi(el);
      break;
    }

    case OSD_STOPWATCH: {
      print_osd_armtime(el);
      break;
    }

    case OSD_SYSTEM_STATUS: {
      osd_status_update(el);
      break;
    }

    case OSD_THROTTLE: {
      osd_start_el(el);
      osd_write_char(ICON_THROTTLE);
      const float throttle = osd_throttle() * 100.0f;
      if (profile.osd.guac_mode && throttle > 99.0f) {
        osd_write_str("GUAC");
      } else {
        osd_write_int((int32_t)throttle, 4);
      }
      break;
    }

    case OSD_CROSSHAIR: {
      print_osd_crosshair(el);
      break;
    }
    case OSD_VTX_CHANNEL: {
      print_osd_vtx(el);
      break;
    }

    case OSD_CURRENT_DRAW: {
      osd_start_el(el);
      osd_write_float(state.ibat_filtered / 1000.0f, 4, 2);
      osd_write_char(ICON_AMP);
      break;
    }

    case OSD_CURRENT_DRAWN: {
      osd_start_el(el);
      if (el->option == OSD_CURRENT_DRAWN_WH) {
        osd_write_float(state.energy_drawn, 4, 2);
        osd_write_str("WH");
      } else {
        osd_write_float(state.ibat_drawn, 4, 2);
        osd_write_char(ICON_MAH);
      }
      break;
    }

    case OSD_WATTS: {
      print_osd_watts(el);
      break;
    }

    case OSD_GPS_SATS: {
      // Blinks until GPS is good enough for what it is needed for next:
      // latching home on arming, then navigating.
      const bool ready = flags.arm_state ? flags.gps_valid : flags.gps_home_ready;
      osd_start(osd_attr(el) | (ready ? 0x0 : OSD_ATTR_BLINK), pos_x(el), pos_y(el));
      osd_write_char(ICON_SAT_L);
      osd_write_char(ICON_SAT_R);
      osd_write_int(state.gps_sats, 3);
      break;
    }

    case OSD_GPS_SPEED: {
      // Same field as airspeed and wind so the three stack.
      osd_start_el(el);
      osd_write_char(ICON_GAUGE);
      print_osd_speed(state.gps_speed, 4);
      break;
    }

    case OSD_INCLINOMETER: {
      print_osd_inclinometer(el);
      break;
    }

    case OSD_CRSF_TX_POWER: {
      print_osd_crsf_tx_power(el);
      break;
    }

    case OSD_RSSI_DBM: {
      print_osd_rssi_dbm(el);
      break;
    }

    case OSD_SNR: {
      print_osd_snr(el);
      break;
    }

    case OSD_ALTITUDE: {
      osd_start_el(el);
      osd_write_char(ICON_ALTITUDE);
      print_osd_length(state.altitude);
      break;
    }

    case OSD_GPS_HOME: {
      osd_start_el(el);
      // Bearing and distance hold their last values without a valid fix.
      if (!flags.home_valid || !flags.gps_valid) {
        osd_write_char(ICON_HOME);
        osd_write_str("  ---");
        osd_write_char(' ');
        break;
      }
      if (state.home_distance < 5.f) {
        osd_write_char(ICON_HOME);
      } else {
        print_heading(state.home_bearing - state.heading);
      }
      print_osd_length(state.home_distance);
      break;
    }

    case OSD_VARIO: {
      // The arrow carries the direction.
      osd_start_el(el);
      osd_write_char(state.velocity.up < 0.0f ? ICON_DOWN : ICON_UP);
      if (osd_imperial()) {
        osd_write_float(fabsf(state.velocity.up) * FEET_PER_METER, 5, 1);
        osd_write_char(ICON_FTPS);
      } else {
        osd_write_float(fabsf(state.velocity.up), 5, 1);
        osd_write_char(ICON_MPS);
      }
      break;
    }

    case OSD_WING_AIRSPEED: {
#ifdef VEHICLE_WING
      // Betaflight marks pitot airspeed as its speed glyph followed by A;
      // the sensor's own reading is marked P.
      osd_start_el(el);
      osd_write_char(ICON_GAUGE);
      if (el->option != OSD_AIRSPEED_PITOT) {
        osd_write_char('A');
        print_osd_speed(state.airspeed, 3);
      } else if (flags.pitot_valid) {
        osd_write_char('P');
        print_osd_speed(state.pitot_airspeed, 3);
      } else {
        osd_write_str("P --");
        osd_write_char(osd_speed_icon());
      }
#endif
      break;
    }

    case OSD_HORIZON: {
      print_osd_horizon(el);
      break;
    }

    case OSD_HEADING: {
      print_osd_heading(el);
      break;
    }

    case OSD_FLIGHT_DISTANCE: {
      osd_start_el(el);
      osd_write_char(ICON_TOTAL_DISTANCE);
      print_osd_length(state.flight_distance);
      break;
    }

    case OSD_EFFICIENCY: {
      print_osd_efficiency(el);
      break;
    }

    case OSD_GPS_COORDINATES: {
      print_osd_gps_coordinates(el);
      break;
    }

    case OSD_WIND: {
#ifdef VEHICLE_WING
      // The arrow points where the wind blows to, seen from the nose.
      osd_start_el(el);
      if (!flags.wind_valid) {
        osd_write_str("   --");
        osd_write_char(osd_speed_icon());
        break;
      }
      print_heading(atan2approx_rad(state.wind_speed.east, state.wind_speed.north) * RADTODEG - state.heading);
      print_osd_speed(vec2_magnitude(state.wind_speed), 4);
#endif
      break;
    }
    }
  }

  // Handle no camera signal warning after all elements
  if (!osd_is_hd() && !osd_screen.connected) {
    osd_start(OSD_ATTR_BLINK, 7, 7);
    osd_write_str("NO CAMERA SIGNAL");
  }
}

#ifndef VEHICLE_ROVER
void osd_display_rate_menu() {
  osd_menu_start();

  switch (profile_current_rates()->mode) {
  case RATE_MODE_SILVERWARE:
    osd_menu_header("SILVERWARE RATES");
    break;
  case RATE_MODE_BETAFLIGHT:
    osd_menu_header("BETAFLIGHT RATES");
    break;
  case RATE_MODE_ACTUAL:
    osd_menu_header("ACTUAL RATES");
    break;
  }

  const char *mode_labels[] = {
      "SILVERWARE",
      "BETAFLIGHT",
      "ACTUAL",
  };
  osd_menu_select(2, 3, "MODE");
  if (osd_menu_select_enum(14, 3, profile_current_rates()->mode, mode_labels)) {
    static vec3_t rate_backup[RATE_MODE_ACTUAL + 1][3];
    static bool rate_backup_set[RATE_MODE_ACTUAL + 1];

    const uint8_t current_mode = profile_current_rates()->mode;
    const uint8_t new_mode = osd_menu_adjust_int(current_mode, 1, RATE_MODE_SILVERWARE, RATE_MODE_ACTUAL);

    memcpy(rate_backup[current_mode], profile_current_rates()->rate, 3 * sizeof(vec3_t));
    rate_backup_set[current_mode] = true;

    if (rate_backup_set[new_mode]) {
      memcpy(profile_current_rates()->rate, rate_backup[new_mode], 3 * sizeof(vec3_t));
    } else {
      memcpy(profile_current_rates()->rate, rate_defaults[new_mode], 3 * sizeof(vec3_t));
    }

    profile_current_rates()->mode = (rate_modes_t)new_mode;
    osd_state.screen_phase = OSD_PHASE_CLEAR;
  }

  osd_menu_label(14, 5, "ROLL");
  osd_menu_label(19, 5, "PITCH");
  osd_menu_label(25, 5, "YAW");

  vec3_t *rate = profile_current_rates()->rate;
  switch (profile_current_rates()->mode) {
  case RATE_MODE_SILVERWARE: {
    osd_menu_select(2, 6, "RATE");
    if (osd_menu_select_vec3(13, 6, rate[SILVERWARE_MAX_RATE], 5, 0)) {
      rate[SILVERWARE_MAX_RATE] = osd_menu_adjust_vec3(rate[SILVERWARE_MAX_RATE], 10, 0.0, 1800.0);
    }

    osd_menu_select(2, 7, "ACRO EXPO");
    if (osd_menu_select_vec3(13, 7, rate[SILVERWARE_ACRO_EXPO], 5, 2)) {
      rate[SILVERWARE_ACRO_EXPO] = osd_menu_adjust_vec3(rate[SILVERWARE_ACRO_EXPO], 0.01, 0.0, 0.99);
    }

    osd_menu_select(2, 8, "ANGLE EXPO");
    if (osd_menu_select_vec3(13, 8, rate[SILVERWARE_ANGLE_EXPO], 5, 2)) {
      rate[SILVERWARE_ANGLE_EXPO] = osd_menu_adjust_vec3(rate[SILVERWARE_ANGLE_EXPO], 0.01, 0.0, 0.99);
    }
    break;
  }
  case RATE_MODE_BETAFLIGHT: {
    osd_menu_select(2, 6, "RC RATE");
    if (osd_menu_select_vec3(13, 6, rate[BETAFLIGHT_RC_RATE], 5, 2)) {
      rate[BETAFLIGHT_RC_RATE] = osd_menu_adjust_vec3(rate[BETAFLIGHT_RC_RATE], 0.01, 0.0, 3.0);
    }

    osd_menu_select(2, 7, "SUPER RATE");
    if (osd_menu_select_vec3(13, 7, rate[BETAFLIGHT_SUPER_RATE], 5, 2)) {
      rate[BETAFLIGHT_SUPER_RATE] = osd_menu_adjust_vec3(rate[BETAFLIGHT_SUPER_RATE], 0.01, 0.0, 3.0);
    }

    osd_menu_select(2, 8, "EXPO");
    if (osd_menu_select_vec3(13, 8, rate[BETAFLIGHT_EXPO], 5, 2)) {
      rate[BETAFLIGHT_EXPO] = osd_menu_adjust_vec3(rate[BETAFLIGHT_EXPO], 0.01, 0.0, 0.99);
    }
    break;
  }
  case RATE_MODE_ACTUAL: {
    osd_menu_select(2, 6, "CENTER");
    if (osd_menu_select_vec3(13, 6, rate[ACTUAL_CENTER_SENSITIVITY], 5, 0)) {
      rate[ACTUAL_CENTER_SENSITIVITY] = osd_menu_adjust_vec3(rate[ACTUAL_CENTER_SENSITIVITY], 10, 0.0, 500);
    }

    osd_menu_select(2, 7, "MAX RATE");
    if (osd_menu_select_vec3(13, 7, rate[ACTUAL_MAX_RATE], 5, 0)) {
      rate[ACTUAL_MAX_RATE] = osd_menu_adjust_vec3(rate[ACTUAL_MAX_RATE], 10, 0.0, 1800);
    }

    osd_menu_select(2, 8, "EXPO");
    if (osd_menu_select_vec3(13, 8, rate[ACTUAL_EXPO], 5, 2)) {
      rate[ACTUAL_EXPO] = osd_menu_adjust_vec3(rate[ACTUAL_EXPO], 0.01, 0.0, 0.99);
    }
    break;
  }
  }

  osd_menu_select_save_and_exit(2);
  osd_menu_finish();
}
#endif

TickType_t osd_display() {
  // MSP dispatch owns its command locks. Only ground rendering reads settings
  // that USB may be replacing; airborne telemetry never takes profile_mutex.
  TickType_t wait = portMAX_DELAY;
  const bool ready = osd_is_ready(&wait);
  const bool maintenance = ready && !flags.arm_state && !flags.in_air;
  mutex_guard_t configuration(profile_mutex, maintenance);

  // Close menus before returning for a busy transport. A busy display must not
  // preserve configuration actions across an arming transition.
  if ((flags.arm_state || flags.in_air || (ready && !maintenance)) && osd_menu_active()) {
    while (osd_pop_screen() != OSD_SCREEN_CLEAR)
      ;
  }
  if (!ready) {
    return (target_info.features & FEATURE_OSD) ? 1 : pdMS_TO_TICKS(33);
  }

  // check if the screen changed
  static osd_screen_t screen = {};
  osd_check_screen();
  if (osd_screen.connected != screen.connected || osd_screen.cols != screen.cols || osd_screen.rows != screen.rows) {
    // reset osd state and repaint on the new grid
    screen = osd_screen;
    osd_update_screen(OSD_SCREEN_CLEAR);
    return 1;
  }

  // Drain the previous frame even while waiting for the next render deadline.
  if (!osd_update(&wait)) {
    return 1;
  }

  switch (osd_state.screen) {
  case OSD_SCREEN_CLEAR:
    if (osd_clear_async())
      osd_display_reset();
    break;

  case OSD_SCREEN_REGULAR: {
    static osd_profiles_t last_osd_profile_index = OSD_PROFILE_MAX;
    if (last_osd_profile_index != osd_profile_index()) {
      last_osd_profile_index = osd_profile_index();
      osd_update_screen(OSD_SCREEN_CLEAR);
      break;
    }
    const uint32_t now = time_micros();
    if (now - last_render_time >= OSD_RENDER_PERIOD_US) {
      last_render_time = now;
      osd_display_regular();
    } else {
      const uint32_t remaining_us = OSD_RENDER_PERIOD_US - (now - last_render_time);
      return MAX(1U, MIN(wait, pdMS_TO_TICKS(remaining_us / 1000)));
    }
    break;
  }
#ifdef VEHICLE_ROVER
  case OSD_SCREEN_RATE_PROFILES:
  case OSD_SCREEN_RATES:
  case OSD_SCREEN_THROTTLE_SETTINGS:
  case OSD_SCREEN_LEVEL_MAX_ANGLE:
    osd_update_screen(OSD_SCREEN_MAIN_MENU);
    break;
#endif
  case OSD_SCREEN_MAIN_MENU: {
    osd_menu_start();
    osd_menu_header("MENU");

    osd_menu_scroll_start(7, 2, 7);
    {
#ifdef VEHICLE_ROVER
      osd_menu_select_screen(7, OSD_AUTO, "VTX", OSD_SCREEN_VTX);
      osd_menu_select_screen(7, OSD_AUTO, "ROVER TUNING", OSD_SCREEN_ROVER_TUNING);
      osd_menu_select_screen(7, OSD_AUTO, "FILTERS", OSD_SCREEN_FILTERS);
      osd_menu_select_screen(7, OSD_AUTO, "FLIGHT MODES", OSD_SCREEN_FLIGHT_MODES);
      osd_menu_select_screen(7, OSD_AUTO, "RC LINK", OSD_SCREEN_RC_LINK);
      osd_menu_select_screen(7, OSD_AUTO, "OSD ELEMENTS", OSD_SCREEN_ELEMENTS);
      osd_menu_select_screen(7, OSD_AUTO, "MOTOR SETTINGS", OSD_SCREEN_MOTOR_SETTINGS);
#ifdef USE_BLACKBOX
      osd_menu_select_screen(7, OSD_AUTO, "BLACKBOX", OSD_SCREEN_BLACKBOX);
#endif
#else
      // PAGE 1
      osd_menu_select_screen(7, OSD_AUTO, "VTX", OSD_SCREEN_VTX);
      osd_menu_select_screen(7, OSD_AUTO, "PIDS", OSD_SCREEN_PID_PROFILE);
      osd_menu_select_screen(7, OSD_AUTO, "FILTERS", OSD_SCREEN_FILTERS);
      osd_menu_select_screen(7, OSD_AUTO, "RATES", OSD_SCREEN_RATE_PROFILES);
      osd_menu_select_screen(7, OSD_AUTO, "FLIGHT MODES", OSD_SCREEN_FLIGHT_MODES);
      osd_menu_select_screen(7, OSD_AUTO, "RC LINK", OSD_SCREEN_RC_LINK);
      osd_menu_select_screen(7, OSD_AUTO, "OSD ELEMENTS", OSD_SCREEN_ELEMENTS);

      // PAGE 2
#ifndef VEHICLE_WING
      osd_menu_select_screen(7, OSD_AUTO, "PID MODIFIERS", OSD_SCREEN_PID_MODIFIER);
#endif
      osd_menu_select_screen(7, OSD_AUTO, "LEVEL MODE", OSD_SCREEN_LEVEL_MODE);
      osd_menu_select_screen(7, OSD_AUTO, "MOTOR SETTINGS", OSD_SCREEN_MOTOR_SETTINGS);
      osd_menu_select_screen(7, OSD_AUTO, "THROTTLE SETTINGS", OSD_SCREEN_THROTTLE_SETTINGS);
      osd_menu_select_screen(7, OSD_AUTO, "NAVIGATION", OSD_SCREEN_NAVIGATION);
#ifdef VEHICLE_WING
      osd_menu_select_screen(7, OSD_AUTO, "AUTOLAUNCH", OSD_SCREEN_AUTOLAUNCH);
#endif
      osd_menu_select_screen(7, OSD_AUTO, "LOW BATTERY", OSD_SCREEN_LOWBAT);
#ifdef USE_BLACKBOX
      osd_menu_select_screen(7, OSD_AUTO, "BLACKBOX", OSD_SCREEN_BLACKBOX);
#endif
#endif
    }
    osd_menu_scroll_finish(7);

    osd_menu_select_save_and_exit(7);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_PID_PROFILE:
    osd_menu_start();
    osd_menu_header("PID PROFILES");

    if (profile.pid.pid_profile == PID_PROFILE_1)
      osd_menu_label(7, 3, "ACTIVE: PROFILE 1");
    else
      osd_menu_label(7, 3, "ACTIVE: PROFILE 2");

    if (osd_menu_button(7, 5, "PID PROFILE 1")) {
      profile.pid.pid_profile = PID_PROFILE_1;
      pid_rates_update();
      osd_push_screen(OSD_SCREEN_PID);
    }

    if (osd_menu_button(7, 6, "PID PROFILE 2")) {
      profile.pid.pid_profile = PID_PROFILE_2;
      pid_rates_update();
      osd_push_screen(OSD_SCREEN_PID);
    }

    osd_menu_finish();
    break;

  case OSD_SCREEN_PID: {
    osd_menu_start();

    if (profile.pid.pid_profile == PID_PROFILE_1)
      osd_menu_header("PID PROFILE 1");
    else
      osd_menu_header("PID PROFILE 2");

    osd_menu_label(10, 4, "ROLL");
    osd_menu_label(16, 4, "PITCH");
    osd_menu_label(23, 4, "YAW");

    pid_rate_t *rates = profile_current_pid_rates();

    osd_menu_select(4, 6, "KP");
    if (osd_menu_select_vec3(8, 6, rates->kp, 6, 0)) {
      rates->kp = osd_menu_adjust_vec3(rates->kp, 1, 0.0, 400.0);
      pid_rates_update();
    }

    osd_menu_select(4, 7, "KI");
    if (osd_menu_select_vec3(8, 7, rates->ki, 6, 0)) {
      rates->ki = osd_menu_adjust_vec3(rates->ki, 1, 0.0, 100.0);
      pid_rates_update();
    }

    osd_menu_select(4, 8, "KD");
    if (osd_menu_select_vec3(8, 8, rates->kd, 6, 0)) {
      rates->kd = osd_menu_adjust_vec3(rates->kd, 1, 0.0, 120.0);
      pid_rates_update();
    }

    osd_menu_select(4, 9, "FF");
    if (osd_menu_select_vec3(8, 9, rates->kff, 6, 0)) {
      rates->kff = osd_menu_adjust_vec3(rates->kff, 1, 0.0, 400.0);
      pid_rates_update();
    }

    osd_menu_select_save_and_exit(7);
    osd_menu_finish();
    break;
  }

#ifndef VEHICLE_ROVER
  case OSD_SCREEN_RATE_PROFILES:
    osd_menu_start();
    osd_menu_header("RATE PROFILES");

    if (profile.rate.profile == STICK_RATE_PROFILE_1)
      osd_menu_label(7, 3, "ACTIVE: PROFILE 1");
    else
      osd_menu_label(7, 3, "ACTIVE: PROFILE 2");

    if (osd_menu_button(7, 5, "PROFILE 1")) {
      profile.rate.profile = STICK_RATE_PROFILE_1;
      osd_push_screen(OSD_SCREEN_RATES);
    }

    if (osd_menu_button(7, 6, "PROFILE 2")) {
      profile.rate.profile = STICK_RATE_PROFILE_2;
      osd_push_screen(OSD_SCREEN_RATES);
    }

    osd_menu_finish();
    break;

  case OSD_SCREEN_RATES:
    osd_display_rate_menu();
    break;
#endif

  case OSD_SCREEN_FILTERS:
    osd_menu_start();
    osd_menu_header("FILTERS");

    osd_menu_select_screen(7, 4, "GYRO", OSD_SCREEN_GYRO_FILTER);
#ifndef VEHICLE_ROVER
    osd_menu_select_screen(7, 5, "D-TERM", OSD_SCREEN_DTERM_FILTER);
#endif

    osd_menu_finish();
    break;

  case OSD_SCREEN_GYRO_FILTER: {
    osd_menu_start();
    osd_menu_header("GYRO FILTERS");

    osd_menu_select(4, 4, "PASS 1 TYPE");
    if (osd_menu_select_enum(18, 4, profile.filter.gyro[0].type, filter_type_labels)) {
      profile.filter.gyro[0].type = (filter_type_t)osd_menu_adjust_int(profile.filter.gyro[0].type, 1, 0, FILTER_MAX - 1);
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select(4, 5, "PASS 1 FREQ");
    if (osd_menu_select_float(18, 5, profile.filter.gyro[0].cutoff_freq, 4, 0)) {
      profile.filter.gyro[0].cutoff_freq = osd_menu_adjust_float(profile.filter.gyro[0].cutoff_freq, 10, 50, 500);
      control_filter_update(true);
    }

    osd_menu_select(4, 6, "PASS 2 TYPE");
    if (osd_menu_select_enum(18, 6, profile.filter.gyro[1].type, filter_type_labels)) {
      profile.filter.gyro[1].type = (filter_type_t)osd_menu_adjust_int(profile.filter.gyro[1].type, 1, 0, FILTER_MAX - 1);
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select(4, 7, "PASS 2 FREQ");
    if (osd_menu_select_float(18, 7, profile.filter.gyro[1].cutoff_freq, 4, 0)) {
      profile.filter.gyro[1].cutoff_freq = osd_menu_adjust_float(profile.filter.gyro[1].cutoff_freq, 10, 50, 500);
      control_filter_update(true);
    }

    osd_menu_select(4, 8, "DYNAMIC NOTCH");
    if (osd_menu_select_enum(18, 8, profile.filter.gyro_dynamic_notch_enable, on_off_labels)) {
      profile.filter.gyro_dynamic_notch_enable = osd_menu_adjust_int(profile.filter.gyro_dynamic_notch_enable, 1, 0, 1);
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_DTERM_FILTER: {
    osd_menu_start();
    osd_menu_header("D-TERM FILTERS");

    osd_menu_select(4, 3, "PASS 1 TYPE");
    if (osd_menu_select_enum(18, 3, profile.filter.dterm[0].type, filter_type_labels)) {
      profile.filter.dterm[0].type = (filter_type_t)osd_menu_adjust_int(profile.filter.dterm[0].type, 1, 0, FILTER_MAX - 1);
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select(4, 4, "PASS 1 FREQ");
    if (osd_menu_select_float(18, 4, profile.filter.dterm[0].cutoff_freq, 4, 0)) {
      profile.filter.dterm[0].cutoff_freq = osd_menu_adjust_float(profile.filter.dterm[0].cutoff_freq, 10, 50, 500);
      control_filter_update(true);
    }

    osd_menu_select(4, 5, "PASS 2 TYPE");
    if (osd_menu_select_enum(18, 5, profile.filter.dterm[1].type, filter_type_labels)) {
      profile.filter.dterm[1].type = (filter_type_t)osd_menu_adjust_int(profile.filter.dterm[1].type, 1, 0, FILTER_MAX - 1);
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select(4, 6, "PASS 2 FREQ");
    if (osd_menu_select_float(18, 6, profile.filter.dterm[1].cutoff_freq, 4, 0)) {
      profile.filter.dterm[1].cutoff_freq = osd_menu_adjust_float(profile.filter.dterm[1].cutoff_freq, 10, 50, 500);
      control_filter_update(true);
    }

    osd_menu_select(4, 7, "DYNAMIC TYPE");
    if (osd_menu_select_enum(18, 7, profile.filter.dterm_dynamic_type, filter_type_labels)) {
      profile.filter.dterm_dynamic_type = (filter_type_t)osd_menu_adjust_int(profile.filter.dterm_dynamic_type, 1, 0, FILTER_MAX - 1);
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select(4, 8, "FREQ MIN");
    if (osd_menu_select_float(18, 8, profile.filter.dterm_dynamic_min, 4, 0)) {
      profile.filter.dterm_dynamic_min = osd_menu_adjust_float(profile.filter.dterm_dynamic_min, 10, 50, 500);
      control_filter_update(true);
    }

    osd_menu_select(4, 9, "FREQ MAX");
    if (osd_menu_select_float(18, 9, profile.filter.dterm_dynamic_max, 4, 0)) {
      profile.filter.dterm_dynamic_max = osd_menu_adjust_float(profile.filter.dterm_dynamic_max, 10, 50, 500);
      control_filter_update(true);
    }

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_FLIGHT_MODES: {
    osd_menu_start();
    osd_menu_header("FLIGHT MODES");

    osd_menu_scroll_start(4, 2, 7);
    {
#ifdef VEHICLE_ROVER
      osd_menu_select_aux_adjust(4, OSD_AUTO, "ARMING", 17, 22, &profile.receiver.aux[AUX_ARMING]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "PREARM", 17, 22, &profile.receiver.aux[AUX_PREARM]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "RATE ASSIST", 17, 22, &profile.receiver.aux[AUX_RATE_ASSIST]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "RATE THROTTLE", 17, 22, &profile.receiver.aux[AUX_RATE_THROTTLE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "BUZZER", 17, 22, &profile.receiver.aux[AUX_BUZZER_ENABLE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "BLACKBOX", 17, 22, &profile.receiver.aux[AUX_BLACKBOX]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "OSD PROFILE", 17, 22, &profile.receiver.aux[AUX_OSD_PROFILE]);
#elif defined(VEHICLE_WING)
      osd_menu_select_aux_adjust(4, OSD_AUTO, "ARMING", 17, 22, &profile.receiver.aux[AUX_ARMING]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "PREARM", 17, 22, &profile.receiver.aux[AUX_PREARM]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "ACRO", 17, 22, &profile.receiver.aux[AUX_ACROMODE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "LEVEL", 17, 22, &profile.receiver.aux[AUX_LEVELMODE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "AUTOTRIM", 17, 22, &profile.receiver.aux[AUX_AUTOTRIM]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "AUTOLAUNCH", 17, 22, &profile.receiver.aux[AUX_AUTOLAUNCH]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "LOITER", 17, 22, &profile.receiver.aux[AUX_LOITER]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "CRUISE", 17, 22, &profile.receiver.aux[AUX_CRUISE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "RETURN HOME", 17, 22, &profile.receiver.aux[AUX_RETURN_TO_HOME]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "MISSION", 17, 22, &profile.receiver.aux[AUX_MISSION]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "BUZZER", 17, 22, &profile.receiver.aux[AUX_BUZZER_ENABLE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "BLACKBOX", 17, 22, &profile.receiver.aux[AUX_BLACKBOX]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "OSD PROFILE", 17, 22, &profile.receiver.aux[AUX_OSD_PROFILE]);
#else
      // PAGE 1
      osd_menu_select_aux_adjust(4, OSD_AUTO, "ARMING", 17, 22, &profile.receiver.aux[AUX_ARMING]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "PREARM", 17, 22, &profile.receiver.aux[AUX_PREARM]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "IDLE UP", 17, 22, &profile.receiver.aux[AUX_IDLE_UP]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "LEVELMODE", 17, 22, &profile.receiver.aux[AUX_LEVELMODE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "RACEMODE", 17, 22, &profile.receiver.aux[AUX_RACEMODE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "HORIZON", 17, 22, &profile.receiver.aux[AUX_HORIZON]);

      // PAGE 2
      osd_menu_select_aux_adjust(4, OSD_AUTO, "BUZZER", 17, 22, &profile.receiver.aux[AUX_BUZZER_ENABLE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "TURTLE", 17, 22, &profile.receiver.aux[AUX_TURTLE]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "MOTOR TEST", 17, 22, &profile.receiver.aux[AUX_MOTOR_TEST]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "BLACKBOX", 17, 22, &profile.receiver.aux[AUX_BLACKBOX]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "RETURN HOME", 17, 22, &profile.receiver.aux[AUX_RETURN_TO_HOME]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "MISSION", 17, 22, &profile.receiver.aux[AUX_MISSION]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "POSHOLD", 17, 22, &profile.receiver.aux[AUX_POSHOLD]);
      osd_menu_select_aux_adjust(4, OSD_AUTO, "OSD PROFILE", 17, 22, &profile.receiver.aux[AUX_OSD_PROFILE]);
#endif
      osd_menu_aux_outputs();
    }
    osd_menu_scroll_finish(4);

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_VTX:
#ifdef USE_VTX
    if (vtx_actual.protocol != VTX_PROTOCOL_INVALID) {
      profile_vtx_t *vtx_profile = osd_vtx_stage();
      static const char *power_level_labels[VTX_POWER_LEVEL_MAX];
      static char power_level_labels_terminated[VTX_POWER_LEVEL_MAX][VTX_POWER_LABEL_LEN + 1];
      const uint8_t power_levels = MIN(vtx_actual.power_table.levels, VTX_POWER_LEVEL_MAX);
      for (uint8_t i = 0; i < power_levels; i++) {
        memcpy(power_level_labels_terminated[i], vtx_actual.power_table.labels[i], VTX_POWER_LABEL_LEN);
        power_level_labels_terminated[i][VTX_POWER_LABEL_LEN] = 0;
        power_level_labels[i] = power_level_labels_terminated[i];
      }
      if (power_levels > 0 && vtx_profile->power_level >= power_levels) {
        vtx_profile->power_level = static_cast<vtx_power_level_t>(power_levels - 1);
      }

      osd_menu_start();
      osd_menu_header("VTX CONTROLS");

      const char *band_labels[] = {"A", "B", "E", "F", "R", "L"};
      osd_menu_select_enum_adjust(4, 4, "BAND", 20, (uint8_t *)&vtx_profile->band, band_labels, VTX_BAND_A, VTX_BAND_MAX - 1);

      const char *channel_labels[] = {"1", "2", "3", "4", "5", "6", "7", "8"};
      osd_menu_select_enum_adjust(4, 5, "CHANNEL", 20, (uint8_t *)&vtx_profile->channel, channel_labels, VTX_CHANNEL_1, VTX_CHANNEL_8);
      if (power_levels > 0) {
        osd_menu_select_enum_adjust(4, 6, "POWER LEVEL", 20, (uint8_t *)&vtx_profile->power_level, power_level_labels, VTX_POWER_LEVEL_1, power_levels - 1);
      }

      const char *pit_mode_labels[] = {"OFF", "ON ", "N/A"};
      osd_menu_select(4, 7, "PITMODE");
      if (osd_menu_select_enum(20, 7, vtx_profile->pit_mode, pit_mode_labels) && vtx_profile->pit_mode != VTX_PIT_MODE_NO_SUPPORT) {
        vtx_profile->pit_mode = static_cast<vtx_pit_mode_t>(osd_menu_adjust_int(vtx_profile->pit_mode, 1, VTX_PIT_MODE_OFF, VTX_PIT_MODE_ON));
      }

      if (osd_menu_button(4, OSD_END, "SAVE AND EXIT")) {
        osd_vtx_stage_commit();
        osd_save_exit();
      }
      osd_menu_finish();
    } else
#endif
    {
      osd_vtx_stage_reset();

      osd_menu_start();
      osd_menu_header("VTX CONTROLS");

      osd_menu_label(7, 4, "SMART AUDIO");
      osd_menu_label(7, 5, "NOT CONFIGURED");

      osd_menu_finish();

      if (osd_state.selection) {
        osd_state.selection = 0;
      }
    }
    break;

  case OSD_SCREEN_ELEMENTS:
    osd_menu_start();
    osd_menu_header("OSD ELEMENTS");

    osd_menu_select_screen(7, 4, "ADD OR REMOVE", OSD_SCREEN_ELEMENTS_ADD_REMOVE);
    osd_menu_select_screen(7, 5, "EDIT POSITIONS", OSD_SCREEN_ELEMENTS_POSITION);
    osd_menu_select_screen(7, 6, "EDIT TEXT STYLE", OSD_SCREEN_ELEMENTS_STYLE);
    osd_menu_select_screen(7, 7, "EDIT CALLSIGN", OSD_SCREEN_CALLSIGN);

    osd_menu_finish();
    break;

  case OSD_SCREEN_ELEMENTS_ADD_REMOVE: {
    osd_menu_start();
    osd_menu_header("OSD DISPLAY ITEMS");

    const char *active_labels[] = {
        "INACTIVE",
        "ACTIVE  ",
    };

    osd_menu_scroll_start(4, 2, 7);
    for (uint8_t i = 0; i < OSD_ELEMENT_MAX; i++) {
      osd_element_t *el = (osd_element_t *)(osd_elements() + i);

      osd_menu_select(4, OSD_AUTO, osd_element_labels[i]);
      if (osd_menu_select_enum(20, OSD_AUTO, el->active, active_labels)) {
        el->active = osd_menu_adjust_int(el->active, 1, 0, 1);
      }
    }
    osd_menu_scroll_finish(4);

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_ELEMENTS_POSITION:
    osd_menu_start();

    osd_menu_highlight(1, 1, "OSD POSITIONS");
    osd_menu_label(18, 1, "ADJ X");
    osd_menu_label(24, 1, "ADJ Y");

    osd_menu_scroll_start(3, 2, 7);
    for (uint8_t i = 0; i < OSD_ELEMENT_MAX; i++) {
      osd_element_t *el = (osd_element_t *)(osd_elements() + i);

      osd_menu_select(3, OSD_AUTO, osd_element_labels[i]);
      // Adjust from the drawn position, but only store a change: a position
      // past this canvas stays as saved until the user moves it.
      if (osd_menu_select_int(20, OSD_AUTO, pos_x(el), 3)) {
        const uint8_t x = osd_menu_adjust_int(pos_x(el), 1, 0, osd_screen.cols - 1);
        if (x != pos_x(el)) {
          if (osd_is_hd())
            el->pos_hd_x = x;
          else
            el->pos_sd_x = x;
        }
      }
      if (osd_menu_select_int(26, OSD_AUTO, pos_y(el), 3)) {
        const uint8_t y = osd_menu_adjust_int(pos_y(el), 1, 0, osd_layout_rows() - 1);
        if (y != pos_y(el)) {
          if (osd_is_hd())
            el->pos_hd_y = y;
          else
            el->pos_sd_y = y;
        }
      }
    }
    osd_menu_scroll_finish(3);

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;

  case OSD_SCREEN_ELEMENTS_STYLE: {
    osd_menu_start();
    osd_menu_header("OSD TEXT STYLE");

    const char *attr_labels[] = {
        "NORMAL",
        "INVERT",
    };

    osd_menu_scroll_start(4, 2, 7);
    for (uint8_t i = 0; i < OSD_ELEMENT_MAX; i++) {
      osd_element_t *el = (osd_element_t *)(osd_elements() + i);

      osd_menu_select(4, OSD_AUTO, osd_element_labels[i]);
      if (osd_menu_select_enum(20, OSD_AUTO, el->attribute, attr_labels)) {
        el->attribute = osd_menu_adjust_int(el->attribute, 1, 0, 1);
      }
    }
    osd_menu_scroll_finish(4);

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_CALLSIGN:
    osd_menu_start();
    osd_menu_header("CALLSIGN");

    osd_menu_select(1, 5, "EDIT:");
    if (osd_menu_select_str(8, 5, (char *)osd_profile()->callsign)) {
      osd_menu_adjust_str((char *)osd_profile()->callsign);
    }
    osd_menu_label(8, 6, "-------------------");

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;

  case OSD_SCREEN_LOWBAT:
    osd_menu_start();
    osd_menu_header("LOW BATTERY");

    osd_menu_select(4, 5, "VOLTS/CELL ALERT");
    if (osd_menu_select_float(21, 5, profile.voltage.vbattlow, 4, 1)) {
      profile.voltage.vbattlow = osd_menu_adjust_float(profile.voltage.vbattlow, 0.1, 0, 4.2);
    }

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;

  case OSD_SCREEN_LEVEL_MODE:
    osd_menu_start();
    osd_menu_header("LEVEL MODE");

    osd_menu_select_screen(7, 4, "MAX ANGLE", OSD_SCREEN_LEVEL_MAX_ANGLE);
    osd_menu_select_screen(7, 5, "LEVEL STRENGTH", OSD_SCREEN_LEVEL_STRENGTH);

    osd_menu_finish();
    break;

  case OSD_SCREEN_MOTOR_SETTINGS: {
    osd_menu_start();
    osd_menu_header("MOTOR SETTINGS");

    osd_menu_select(4, 6, "DIGITAL IDLE %");
    if (osd_menu_select_float(22, 6, profile.motor.digital_idle, 4, 1)) {
      profile.motor.digital_idle = osd_menu_adjust_float(profile.motor.digital_idle, 0.1, 0, 25.0);
    }

#ifndef VEHICLE_WING
    osd_menu_select(4, 7, "TURTLE THROTTLE %");
    if (osd_menu_select_float(22, 7, profile.motor.turtle_throttle_percent, 4, 0)) {
      profile.motor.turtle_throttle_percent = osd_menu_adjust_float(profile.motor.turtle_throttle_percent, 1, 0, 100);
    }
#endif

    osd_menu_select(4, 8, "MOTOR LIMIT %");
    if (osd_menu_select_float(22, 8, profile.motor.motor_limit, 4, 0)) {
      profile.motor.motor_limit = osd_menu_adjust_float(profile.motor.motor_limit, 1, 0, 100);
    }

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }

#ifndef VEHICLE_ROVER
  case OSD_SCREEN_THROTTLE_SETTINGS:
    osd_menu_start();
    osd_menu_header("THROTTLE SETTINGS");

    osd_menu_select(4, 5, "THROTTLE MID");
    if (osd_menu_select_float(22, 5, profile.rate.throttle_mid, 4, 2)) {
      profile.rate.throttle_mid = osd_menu_adjust_float(profile.rate.throttle_mid, 0.01, 0, 1);
    }

    osd_menu_select(4, 6, "THROTTLE EXPO");
    if (osd_menu_select_float(22, 6, profile.rate.throttle_expo, 4, 2)) {
      profile.rate.throttle_expo = osd_menu_adjust_float(profile.rate.throttle_expo, 0.01, 0, 1);
    }

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;

  case OSD_SCREEN_NAVIGATION: {
    osd_menu_start();
    osd_menu_header("NAVIGATION");

    profile_navigation_t *nav = &profile.navigation;

    osd_menu_select(2, 3, "RTH ON FAILSAFE");
    if (osd_menu_select_enum(22, 3, nav->rth_on_failsafe, on_off_labels)) {
      nav->rth_on_failsafe = osd_menu_adjust_int(nav->rth_on_failsafe, 1, 0, 1);
    }

    osd_menu_select(2, 4, "MISSION ON FAILSAFE");
    if (osd_menu_select_enum(22, 4, nav->mission_on_failsafe, on_off_labels)) {
      nav->mission_on_failsafe = osd_menu_adjust_int(nav->mission_on_failsafe, 1, 0, 1);
    }

#ifdef VEHICLE_WING
    const char *loiter_direction_labels[] = {
        "RIGHT",
        " LEFT",
    };

    osd_menu_select(2, 5, "RTH CLIMB M");
    if (osd_menu_select_float(21, 5, nav->rth_altitude, 5, 0)) {
      nav->rth_altitude = osd_menu_adjust_float(nav->rth_altitude, 5, 0, 200);
    }

    osd_menu_select(2, 6, "CRUISE THROTTLE");
    if (osd_menu_select_float(21, 6, nav->cruise_throttle, 5, 2)) {
      nav->cruise_throttle = osd_menu_adjust_float(nav->cruise_throttle, 0.01, 0, 1);
    }

    // A starting value; GPS turns refine it in flight.
    osd_menu_select(2, 7, "CRUISE SPEED KM/H");
    const float cruise_speed_kph = nav->cruise_speed * 3.6f;
    if (osd_menu_select_float(21, 7, cruise_speed_kph, 5, 0)) {
      nav->cruise_speed = osd_menu_adjust_float(cruise_speed_kph, 1, 18, 180) / 3.6f;
    }

    osd_menu_select(2, 8, "MAX BANK DEG");
    if (osd_menu_select_float(21, 8, nav->max_bank_angle, 5, 0)) {
      nav->max_bank_angle = osd_menu_adjust_float(nav->max_bank_angle, 1, 0, 40);
    }

    osd_menu_select(2, 9, "LOITER RADIUS M");
    if (osd_menu_select_float(21, 9, nav->loiter_radius, 5, 0)) {
      nav->loiter_radius = osd_menu_adjust_float(nav->loiter_radius, 5, 5, 1000);
    }

    osd_menu_select(2, 10, "LOITER DIRECTION");
    if (osd_menu_select_enum(21, 10, nav->loiter_direction, loiter_direction_labels)) {
      nav->loiter_direction = osd_menu_adjust_int(nav->loiter_direction, 1, NAV_LOITER_RIGHT, NAV_LOITER_LEFT);
    }
#else
    osd_menu_select(2, 5, "RTH CLIMB M");
    if (osd_menu_select_float(21, 5, nav->rth_altitude, 5, 0)) {
      nav->rth_altitude = osd_menu_adjust_float(nav->rth_altitude, 1, 0, 100);
    }

    osd_menu_select(2, 6, "RTH SPEED KM/H");
    const float rth_speed_kph = nav->travel_speed * 3.6f;
    if (osd_menu_select_float(21, 6, rth_speed_kph, 5, 0)) {
      nav->travel_speed = osd_menu_adjust_float(rth_speed_kph, 1, 2, 108) / 3.6f;
    }

    osd_menu_select(2, 7, "THROTTLE MIN");
    if (osd_menu_select_float(21, 7, nav->throttle_min, 5, 2)) {
      nav->throttle_min = osd_menu_adjust_float(nav->throttle_min, 0.01, 0, 1);
    }

    osd_menu_select(2, 8, "THROTTLE HOVER");
    if (osd_menu_select_float(21, 8, nav->throttle_hover, 5, 2)) {
      nav->throttle_hover = osd_menu_adjust_float(nav->throttle_hover, 0.01, 0, 1);
    }

    osd_menu_select(2, 9, "THROTTLE MAX");
    if (osd_menu_select_float(21, 9, nav->throttle_max, 5, 2)) {
      nav->throttle_max = osd_menu_adjust_float(nav->throttle_max, 0.01, 0, 1);
    }
#endif

    osd_menu_select_save_and_exit(2);
    osd_menu_finish();
    break;
  }
#endif

#ifdef VEHICLE_WING
  case OSD_SCREEN_AUTOLAUNCH: {
    osd_menu_start();
    osd_menu_header("AUTOLAUNCH");

    profile_wing_autolaunch_t *launch = &profile.wing.autolaunch;

    osd_menu_scroll_start(2, 2, 7);
    {
      // PAGE 1
      osd_menu_select(2, OSD_AUTO, "ACCEL THRESH G");
      if (osd_menu_select_float(21, OSD_AUTO, launch->accel_threshold, 5, 1)) {
        launch->accel_threshold = osd_menu_adjust_float(launch->accel_threshold, 0.1, 0, 5);
      }

      osd_menu_select(2, OSD_AUTO, "SPEED THRESH M/S");
      if (osd_menu_select_float(21, OSD_AUTO, launch->velocity_threshold, 5, 1)) {
        launch->velocity_threshold = osd_menu_adjust_float(launch->velocity_threshold, 0.5, 0, 50);
      }

      osd_menu_select(2, OSD_AUTO, "DETECT TIME MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->detect_time_ms, 5)) {
        launch->detect_time_ms = osd_menu_adjust_int(launch->detect_time_ms, 10, 0, 1000);
      }

      osd_menu_select(2, OSD_AUTO, "IDLE THROTTLE");
      if (osd_menu_select_float(21, OSD_AUTO, launch->idle_throttle, 5, 2)) {
        launch->idle_throttle = osd_menu_adjust_float(launch->idle_throttle, 0.01, 0, 1);
      }

      osd_menu_select(2, OSD_AUTO, "IDLE DELAY MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->idle_delay_ms, 5)) {
        launch->idle_delay_ms = osd_menu_adjust_int(launch->idle_delay_ms, 50, 0, 10000);
      }

      osd_menu_select(2, OSD_AUTO, "MOTOR DELAY MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->motor_delay_ms, 5)) {
        launch->motor_delay_ms = osd_menu_adjust_int(launch->motor_delay_ms, 50, 0, 5000);
      }

      osd_menu_select(2, OSD_AUTO, "SPINUP MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->spinup_ms, 5)) {
        launch->spinup_ms = osd_menu_adjust_int(launch->spinup_ms, 50, 0, 5000);
      }

      // PAGE 2
      osd_menu_select(2, OSD_AUTO, "LAUNCH THROTTLE");
      if (osd_menu_select_float(21, OSD_AUTO, launch->throttle, 5, 2)) {
        launch->throttle = osd_menu_adjust_float(launch->throttle, 0.01, 0, 1);
      }

      osd_menu_select(2, OSD_AUTO, "LAUNCH PITCH DEG");
      if (osd_menu_select_float(21, OSD_AUTO, launch->pitch_angle, 5, 0)) {
        launch->pitch_angle = osd_menu_adjust_float(launch->pitch_angle, 1, -20, 45);
      }

      osd_menu_select(2, OSD_AUTO, "MIN TIME MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->min_time_ms, 5)) {
        launch->min_time_ms = osd_menu_adjust_int(launch->min_time_ms, 100, 0, 10000);
      }

      osd_menu_select(2, OSD_AUTO, "TIMEOUT MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->timeout_ms, 5)) {
        launch->timeout_ms = osd_menu_adjust_int(launch->timeout_ms, 100, 0, 30000);
      }

      osd_menu_select(2, OSD_AUTO, "MAX ALTITUDE M");
      if (osd_menu_select_float(21, OSD_AUTO, launch->max_altitude, 5, 0)) {
        launch->max_altitude = osd_menu_adjust_float(launch->max_altitude, 1, 0, 200);
      }

      osd_menu_select(2, OSD_AUTO, "STICK DEADBAND");
      if (osd_menu_select_float(21, OSD_AUTO, launch->stick_deadband, 5, 2)) {
        launch->stick_deadband = osd_menu_adjust_float(launch->stick_deadband, 0.01, 0, 0.5);
      }

      osd_menu_select(2, OSD_AUTO, "FINISH RAMP MS");
      if (osd_menu_select_int(21, OSD_AUTO, launch->finish_ms, 5)) {
        launch->finish_ms = osd_menu_adjust_int(launch->finish_ms, 50, 0, 10000);
      }
    }
    osd_menu_scroll_finish(2);

    osd_menu_select_save_and_exit(2);
    osd_menu_finish();
    break;
  }
#endif

#ifdef VEHICLE_ROVER
  case OSD_SCREEN_ROVER_TUNING:
    osd_menu_start();
    osd_menu_header("ROVER TUNING");

    osd_menu_select_screen(6, 4, "STEER PID", OSD_SCREEN_ROVER_PID);
    osd_menu_select_screen(6, 5, "DTERM FILTER", OSD_SCREEN_ROVER_FILTER);
    osd_menu_select_screen(6, 6, "STEERING", OSD_SCREEN_ROVER_STEERING);
    osd_menu_select_screen(6, 7, "THROTTLE SCALE", OSD_SCREEN_ROVER_THROTTLE);

    osd_menu_finish();
    break;

  case OSD_SCREEN_ROVER_PID:
    osd_menu_start();
    osd_menu_header("ROVER STEER PID");

    osd_menu_select(3, 4, "KP");
    if (osd_menu_select_float(20, 4, profile.rover.pid.kp, 5, 2)) {
      profile.rover.pid.kp = osd_menu_adjust_float(profile.rover.pid.kp, 1.0f, 0.0f, 500.0f);
    }

    osd_menu_select(3, 5, "KI");
    if (osd_menu_select_float(20, 5, profile.rover.pid.ki, 5, 2)) {
      profile.rover.pid.ki = osd_menu_adjust_float(profile.rover.pid.ki, 1.0f, 0.0f, 500.0f);
    }

    osd_menu_select(3, 6, "KD");
    if (osd_menu_select_float(20, 6, profile.rover.pid.kd, 5, 2)) {
      profile.rover.pid.kd = osd_menu_adjust_float(profile.rover.pid.kd, 1.0f, 0.0f, 500.0f);
    }

    osd_menu_select_save_and_exit(3);
    osd_menu_finish();
    break;

  case OSD_SCREEN_ROVER_FILTER:
    osd_menu_start();
    osd_menu_header("ROVER DTERM FILT");

    osd_menu_select(3, 5, "TYPE");
    if (osd_menu_select_enum(20, 5, profile.filter.dterm[0].type, filter_type_labels)) {
      profile.filter.dterm[0].type = static_cast<filter_type_t>(osd_menu_adjust_int(profile.filter.dterm[0].type, 1, 0, FILTER_MAX - 1));
      control_filter_update(true);
      osd_state.reboot_fc_requested = 1;
    }

    osd_menu_select(3, 6, "FREQ");
    if (osd_menu_select_float(20, 6, profile.filter.dterm[0].cutoff_freq, 5, 0)) {
      profile.filter.dterm[0].cutoff_freq = osd_menu_adjust_float(profile.filter.dterm[0].cutoff_freq, 5.0f, 0.0f, 500.0f);
      control_filter_update(true);
    }

    osd_menu_select_save_and_exit(3);
    osd_menu_finish();
    break;

  case OSD_SCREEN_ROVER_STEERING:
    osd_menu_start();
    osd_menu_header("ROVER STEERING");

    osd_menu_select(3, 4, "CTR DEADBAND");
    if (osd_menu_select_float(20, 4, profile.rover.center_deadband, 5, 2)) {
      profile.rover.center_deadband = osd_menu_adjust_float(profile.rover.center_deadband, 0.01f, 0.0f, 0.50f);
    }

    osd_menu_select(3, 5, "YAW RATE");
    if (osd_menu_select_float(20, 5, profile.rover.yaw_rate, 5, 0)) {
      profile.rover.yaw_rate = osd_menu_adjust_float(profile.rover.yaw_rate, 5.0f, 0.0f, 720.0f);
    }

    osd_menu_select_save_and_exit(3);
    osd_menu_finish();
    break;

  case OSD_SCREEN_ROVER_THROTTLE:
    osd_menu_start();
    osd_menu_header("ROVER THR SCALE");

    osd_menu_select(3, 5, "BREAKPOINT");
    if (osd_menu_select_float(20, 5, profile.rover.throttle_scale_breakpoint, 5, 2)) {
      profile.rover.throttle_scale_breakpoint = osd_menu_adjust_float(profile.rover.throttle_scale_breakpoint, 0.05f, 0.0f, 1.0f);
    }

    osd_menu_select(3, 6, "FACTOR");
    if (osd_menu_select_float(20, 6, profile.rover.throttle_scale_factor, 5, 2)) {
      profile.rover.throttle_scale_factor = osd_menu_adjust_float(profile.rover.throttle_scale_factor, 0.05f, 0.0f, 1.0f);
    }

    osd_menu_select(3, 7, "REVERSIBLE");
    if (osd_menu_select_enum(20, 7, profile.rover.reversible, on_off_labels)) {
      profile.rover.reversible = osd_menu_adjust_int(profile.rover.reversible, 1, 0, 1);
    }

    osd_menu_select_save_and_exit(3);
    osd_menu_finish();
    break;
#endif

#ifndef VEHICLE_ROVER
  case OSD_SCREEN_LEVEL_MAX_ANGLE:
    osd_menu_start();
    osd_menu_header("LEVEL MODE");

    osd_menu_select(1, 5, "MAX ANGLE DEGREES");
    if (osd_menu_select_float(19, 5, profile.rate.level_max_angle, 5, 1)) {
      profile.rate.level_max_angle = osd_menu_adjust_float(profile.rate.level_max_angle, 1, 0, 85.0);
    }

#ifdef VEHICLE_WING
    osd_menu_select(1, 6, "TURN COORDINATION");
    if (osd_menu_select_enum(20, 6, profile.wing.turn_coordination, on_off_labels)) {
      profile.wing.turn_coordination = osd_menu_adjust_int(profile.wing.turn_coordination, 1, 0, 1);
    }
#endif

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
#endif

  case OSD_SCREEN_LEVEL_STRENGTH:
    osd_menu_start();
    osd_menu_header("LEVEL MODE");

    osd_menu_label(20, 5, "KP");
    osd_menu_label(26, 5, "KD");

    osd_menu_select(1, 6, "SM ANGLE STREN");
    if (osd_menu_select_float(18, 6, profile.pid.small_angle.kp, 6, 2)) {
      profile.pid.small_angle.kp = osd_menu_adjust_float(profile.pid.small_angle.kp, 0.5, 0, 20.0);
    }
    if (osd_menu_select_float(24, 6, profile.pid.small_angle.kd, 6, 2)) {
      profile.pid.small_angle.kd = osd_menu_adjust_float(profile.pid.small_angle.kd, 0.5, 0, 10.0);
    }

    osd_menu_select(1, 7, "LRG ANGLE STREN");
    if (osd_menu_select_float(18, 7, profile.pid.big_angle.kp, 6, 2)) {
      profile.pid.big_angle.kp = osd_menu_adjust_float(profile.pid.big_angle.kp, 0.5, 0, 20.0);
    }
    if (osd_menu_select_float(24, 7, profile.pid.big_angle.kd, 6, 2)) {
      profile.pid.big_angle.kd = osd_menu_adjust_float(profile.pid.big_angle.kd, 0.5, 0, 10.0);
    }

    osd_menu_select_save_and_exit(1);
    osd_menu_finish();
    break;

  case OSD_SCREEN_PID_MODIFIER: {
    osd_menu_start();
    osd_menu_header("PID MODIFIERS");

    const char *modifier_state_labels[] = {
        " NONE ",
        "ACTIVE",
    };

    osd_menu_select_enum_adjust(2, 4, "P-TERM VOLTAGE COMP", 23, (uint8_t *)&profile.voltage.pid_voltage_compensation, modifier_state_labels, 0, 1);
    osd_menu_select_enum_adjust(2, 5, "THROTTLE D ATTENUATE", 23, (uint8_t *)&profile.pid.throttle_dterm_attenuation.tda_active, modifier_state_labels, 0, 1);

    osd_menu_select(2, 6, "TDA BREAKPOINT");
    if (osd_menu_select_float(23, 6, profile.pid.throttle_dterm_attenuation.tda_breakpoint, 4, 1)) {
      profile.pid.throttle_dterm_attenuation.tda_breakpoint = osd_menu_adjust_float(profile.pid.throttle_dterm_attenuation.tda_breakpoint, 0.05, 0, 1);
    }

    osd_menu_select(2, 7, "TDA PERCENT");
    if (osd_menu_select_float(23, 7, profile.pid.throttle_dterm_attenuation.tda_percent, 4, 1)) {
      profile.pid.throttle_dterm_attenuation.tda_percent = osd_menu_adjust_float(profile.pid.throttle_dterm_attenuation.tda_percent, 0.05, 0, 1);
    }

    osd_menu_select_save_and_exit(2);
    osd_menu_finish();
    break;
  }

  case OSD_SCREEN_RC_LINK:
    osd_menu_start();
    osd_menu_header("RC LINK");

    osd_menu_select_screen(7, 4, "STICK CALIBRATION", OSD_SCREEN_STICK_WIZARD);
    osd_menu_select_screen(7, 5, "RSSI SOURCE", OSD_SCREEN_RSSI);

    osd_menu_finish();
    break;

  case OSD_SCREEN_RSSI: {
    osd_menu_start();
    osd_menu_header("RSSI SOURCE");

    const char *rssi_source_labels[] = {
        "PACKET RATE",
        "CHANNEL",
        "DIRECT",
    };

    osd_menu_select_enum_adjust(4, 4, "RSSI FROM", 16, (uint8_t *)&profile.receiver.lqi_source, rssi_source_labels, RX_LQI_SOURCE_PACKET_RATE, RX_LQI_SOURCE_DIRECT);
    if (profile.receiver.lqi_source == RX_LQI_SOURCE_CHANNEL) {
      osd_menu_select_enum_adjust(4, 5, "SELECT AUX", 16, (uint8_t *)&profile.receiver.aux[AUX_RSSI].channel, aux_channel_labels, RX_CHANNEL_1, RX_CHANNEL_16);
    }

    osd_menu_select_save_and_exit(4);
    osd_menu_finish();
    break;
  }
  case OSD_SCREEN_BLACKBOX: {
#ifdef USE_BLACKBOX
    mutex_guard_t guard(blackbox_storage_mutex);

    switch (blackbox_reset_state) {
    default:
    case 0:
      osd_menu_start();
      osd_menu_header("BLACKBOX");

      osd_menu_select_screen(4, 3, "PRESETS", OSD_SCREEN_BLACKBOX_PRESETS);

      if (osd_menu_label_start(4, 5)) {
        osd_write_int(blackbox_device_header.file_num, 3);
        osd_write_str(" FILES");
      }

      if (osd_menu_label_start(4, 6)) {
        const uint32_t usage = blackbox_bounds.total_size > 0
                                   ? (float)(blackbox_device_usage()) / (float)(blackbox_bounds.total_size) * 100
                                   : 0;

        osd_write_int(usage, 3);
        osd_write_str("% USAGE");
      }

      if (osd_menu_button(4, 13, "RESET")) {
        osd_push_screen_replace(OSD_SCREEN_BLACKBOX);
        blackbox_reset_state = 1;
      }
      osd_menu_select_exit(4);
      osd_menu_finish();
      break;

    case 1:
      osd_menu_start();
      osd_menu_header("BLACKBOX");

      osd_menu_label(9, 5, "RESETTING");
      osd_menu_label(9, 7, "PLEASE WAIT");

      if (osd_menu_finish()) {
        osd_push_screen_replace(OSD_SCREEN_BLACKBOX);
        blackbox_reset_state = 2;
      }
      break;

    case 2:
      if (!blackbox_device_ready() || ring_buffer_available(&blackbox_encode_buffer) != 0)
        break;
      blackbox_device_reset();
      osd_push_screen_replace(OSD_SCREEN_BLACKBOX);
      blackbox_reset_state = 0;
      break;
    }
    // Storage ownership can wait for the Blackbox worker as well as erase.
    flight_reset_runtime();
#endif
    break;
  }

  case OSD_SCREEN_BLACKBOX_PRESETS: {
#ifdef USE_BLACKBOX
    osd_menu_start();
    osd_menu_header("BLACKBOX PRESETS");

    // Display currently active preset wrapped in angle brackets
    // as prefacing it with "ACTIVE: " takes too much space
    const char *label = NULL;
    for (uint32_t i = 0; i < blackbox_presets_count; i++) {
      const blackbox_preset_t *preset = &blackbox_presets[i];
      if (blackbox_preset_equals(preset, &profile.blackbox)) {
        label = preset->name_osd;
        break;
      }
    }
    if (osd_menu_label_start(3, 3)) {
      osd_write_char('<');
      if (label) {
        osd_write_str(label);
      } else {
        const uint32_t rate = profile.blackbox.sample_rate_hz;
        osd_write_str("CUSTOM, HZ=");
        osd_write_int(rate, 4);
      }
      osd_write_char('>');
    }

    // Display available presets
    uint32_t y = 5;
    for (uint32_t i = 0; i < blackbox_presets_count; i++, y++) {
      const blackbox_preset_t *preset = &blackbox_presets[i];
      if (osd_menu_button(3, y, preset->name_osd)) {
        blackbox_preset_apply(preset, &profile.blackbox);
        if (osd_menu_finish()) {
          osd_push_screen_replace(OSD_SCREEN_BLACKBOX_PRESETS);
        }
      }
    }

    osd_menu_select_save_and_exit(3);
    osd_menu_finish();
#endif
    break;
  }
  case OSD_SCREEN_STICK_WIZARD:
    osd_menu_start();
    osd_menu_header("STICK CALIBRATION");

    osd_menu_label(9, 5, "LEFT TO EXIT");
    osd_menu_label(9, 7, "RIGHT TO BEGIN");

    if (osd_menu_finish() && osd_state.selection) {
      stick_wizard_start(false);
      osd_push_screen_replace(OSD_SCREEN_STICK_WIZARD_CALIBRATION);
      osd_state.selection = 0;
    }
    break;

  case OSD_SCREEN_STICK_WIZARD_CALIBRATION:
    osd_menu_start();
    osd_menu_header("RECORDING");

    osd_menu_label(9, 5, "MOVE STICKS");
    osd_menu_label(9, 7, "TO EXTENTS");

    if (osd_menu_finish() && state.stick_calibration_wizard == STICK_WIZARD_WAIT_FOR_CONFIRM) {
      osd_push_screen_replace(OSD_SCREEN_STICK_CONFIRM);
    }
    break;

  case OSD_SCREEN_STICK_CONFIRM: // 5 sec to test / confirm calibration
    osd_menu_start();
    osd_menu_header("TESTING CALIBRATION");

    osd_menu_label(6, 5, "MOVE STICKS AGAIN");
    osd_menu_label(9, 7, "TO EXTENTS");

    if (osd_menu_finish() && ((state.stick_calibration_wizard == STICK_WIZARD_SUCCESS) || (state.stick_calibration_wizard == STICK_WIZARD_FAILED))) {
      osd_push_screen_replace(OSD_SCREEN_STICK_RESULT);
    }
    break;

  case OSD_SCREEN_STICK_RESULT: // results of calibration
    osd_menu_start();
    osd_menu_header("STICK CALIBRATION");

    if (state.stick_calibration_wizard == STICK_WIZARD_SUCCESS) {
      osd_menu_label(10, 4, "CALIBRATION");
      osd_menu_label(12, 6, "SUCCESS");
      osd_menu_label(7, 8, "PUSH LEFT TO EXIT");
    }
    if (state.stick_calibration_wizard == STICK_WIZARD_FAILED) {
      osd_menu_label(10, 4, "CALIBRATION");
      osd_menu_label(12, 6, "FAILED");
      osd_menu_label(7, 8, "PUSH LEFT TO EXIT");
    }

    osd_menu_finish();

    if (osd_state.selection > 0) {
      osd_state.selection = 0;
    }
    break;
  }
  return 1;
}

void osd_thread(void *) {
  while (true) {
    osd_handle_gestures();
    TickType_t wait = osd_display();
#ifdef USE_DIGITAL_VTX
    if (serial_displayport.config.port != SERIAL_PORT_INVALID)
      wait = MIN(wait, vtx_update());
#endif
    // Ground gestures/menu service keeps its existing cadence. In flight,
    // transport notifications interrupt the next display deadline.
    if (!flags.arm_state && !flags.in_air)
      wait = 1;
    taskYIELD();
    ulTaskNotifyTake(pdTRUE, MAX(1U, wait));
  }
}
