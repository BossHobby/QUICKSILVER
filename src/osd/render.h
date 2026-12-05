#pragma once

#include <stdint.h>

#include "driver/osd/osd.h"

#define OSD_HISTORY_SIZE 8

typedef enum {
  OSD_SCREEN_CLEAR,
  OSD_SCREEN_MAIN_MENU,
  OSD_SCREEN_REGULAR,

  OSD_SCREEN_PID_PROFILE,
  OSD_SCREEN_PID,
  OSD_SCREEN_FILTERS,
  OSD_SCREEN_RATE_PROFILES,
  OSD_SCREEN_RATES,
  OSD_SCREEN_FLIGHT_MODES,
  OSD_SCREEN_ELEMENTS,
  OSD_SCREEN_VTX,
  OSD_SCREEN_ELEMENTS_ADD_REMOVE,
  OSD_SCREEN_ELEMENTS_POSITION,
  OSD_SCREEN_ELEMENTS_STYLE,
  OSD_SCREEN_CALLSIGN,
  OSD_SCREEN_LOWBAT,
  OSD_SCREEN_LEVEL_MODE,
  OSD_SCREEN_MOTOR_SETTINGS,
  OSD_SCREEN_THROTTLE_SETTINGS,
#ifdef VEHICLE_ROVER
  OSD_SCREEN_ROVER_TUNING,
  OSD_SCREEN_ROVER_PID,
  OSD_SCREEN_ROVER_FILTER,
  OSD_SCREEN_ROVER_STEERING,
  OSD_SCREEN_ROVER_THROTTLE,
#endif
#ifndef VEHICLE_ROVER
  OSD_SCREEN_NAVIGATION,
#endif
#ifdef VEHICLE_WING
  OSD_SCREEN_AUTOLAUNCH,
#endif
  OSD_SCREEN_LEVEL_MAX_ANGLE,
  OSD_SCREEN_LEVEL_STRENGTH,
  OSD_SCREEN_GYRO_FILTER,
  OSD_SCREEN_DTERM_FILTER,
  OSD_SCREEN_PID_MODIFIER,
  OSD_SCREEN_RC_LINK,
  OSD_SCREEN_RSSI,
  OSD_SCREEN_BLACKBOX,
  OSD_SCREEN_BLACKBOX_PRESETS,
  OSD_SCREEN_STICK_WIZARD,
  OSD_SCREEN_STICK_WIZARD_CALIBRATION,
  OSD_SCREEN_STICK_CONFIRM,
  OSD_SCREEN_STICK_RESULT
} osd_screens_t;

typedef enum {
  OSD_INPUT_NONE,
  OSD_INPUT_UP,
  OSD_INPUT_DOWN,
  OSD_INPUT_LEFT,
  OSD_INPUT_RIGHT,
  OSD_INPUT_MAX,
} osd_input_t;

typedef enum {
  OSD_CALLSIGN,
  OSD_CELL_COUNT,
  OSD_VOLTS,
  OSD_TEMP,
  OSD_FLIGHT_MODE,
  OSD_RSSI,
  OSD_STOPWATCH,
  OSD_SYSTEM_STATUS,
  OSD_THROTTLE,
  OSD_VTX_CHANNEL,
  OSD_CURRENT_DRAW,
  OSD_CROSSHAIR,
  OSD_CURRENT_DRAWN,
  OSD_WATTS,
  OSD_GPS_SATS,
  OSD_GPS_SPEED,
  OSD_INCLINOMETER,
  OSD_CRSF_TX_POWER,
  OSD_ALTITUDE,
  OSD_GPS_HOME,
  OSD_VARIO,
  OSD_WING_AIRSPEED,
  OSD_WIND,
  OSD_RSSI_DBM,
  OSD_SNR,
  OSD_HORIZON,
  OSD_HEADING,
  OSD_FLIGHT_DISTANCE,
  OSD_EFFICIENCY,
  OSD_GPS_COORDINATES,

  OSD_ELEMENT_MAX
} osd_elements_t;

typedef struct {
  uint32_t active : 1;
  uint32_t attribute : 1;
  uint32_t pos_sd_x : 5;
  uint32_t pos_sd_y : 5;
  uint32_t pos_hd_x : 8;
  uint32_t pos_hd_y : 8;
  // Element-specific presentation, one of the option enums below; 0 is the
  // default and elements without options ignore it.
  uint32_t option : 4;
} __attribute__((packed)) osd_element_t;

#define ENCODE_OSD_ELEMENT(active, attr, sd_x, sd_y, hd_x, hd_y, option) (((uint32_t)(option) << 28) | (hd_y << 20) | (hd_x << 12) | (sd_y << 7) | (sd_x << 2) | (attr << 1) | active)

// OSD_VOLTS: the display-filtered voltage under load, or the sag-compensated
// estimate the low battery warning uses, per cell or for the whole pack.
// OSD_VOLTS_GAUGE added to any of them puts a battery gauge in front.
typedef enum {
  OSD_VOLTS_CELL,
  OSD_VOLTS_CELL_COMPENSATED,
  OSD_VOLTS_PACK,
  OSD_VOLTS_PACK_COMPENSATED,
  OSD_VOLTS_GAUGE = 4,
} osd_volts_option_t;

// OSD_TEMP: the gyro's or the MCU's temperature.
typedef enum {
  OSD_TEMP_GYRO,
  OSD_TEMP_CPU,
} osd_temp_option_t;

// OSD_WING_AIRSPEED: the airspeed the wing flies on, or the airspeed sensor's
// own reading, on the ground too, to compare with it.
typedef enum {
  OSD_AIRSPEED_FLOWN,
  OSD_AIRSPEED_PITOT,
} osd_airspeed_option_t;

// OSD_CURRENT_DRAWN: the charge drawn since power-up, or the energy.
typedef enum {
  OSD_CURRENT_DRAWN_MAH,
  OSD_CURRENT_DRAWN_WH,
} osd_current_drawn_option_t;

// OSD_HORIZON: the horizon line, optionally between sidebars that scroll with
// speed (left) and altitude (right), and optionally as pitch steps: the line
// re-centred every 10 degrees, its ends hooked toward the real horizon.
typedef enum {
  OSD_HORIZON_LINE,
  OSD_HORIZON_SIDEBARS,
  OSD_HORIZON_STEPS,
  OSD_HORIZON_STEPS_SIDEBARS,
} osd_horizon_option_t;

// OSD_HEADING: degrees after an arrow pointing the heading with north up, or
// Betaflight's compass bar, 90 degrees either side of the heading.
typedef enum {
  OSD_HEADING_DEGREES,
  OSD_HEADING_COMPASS,
} osd_heading_option_t;

// OSD_GPS_COORDINATES: latitude above longitude, or both on one line.
typedef enum {
  OSD_COORDINATES_ROWS,
  OSD_COORDINATES_LINE,
} osd_coordinates_option_t;

// Clamp at draw time so a smaller canvas never rewrites the stored layout.
#define pos_x(el) MIN((uint32_t)(osd_is_hd() ? el->pos_hd_x : el->pos_sd_x), (uint32_t)(osd_screen.cols - 1))
#define pos_y(el) MIN((uint32_t)(osd_is_hd() ? el->pos_hd_y : el->pos_sd_y), (uint32_t)(osd_layout_rows() - 1))

typedef enum {
  OSD_PHASE_CLEAR,
  OSD_PHASE_REFRESH,
  OSD_PHASE_RENDER,
  OSD_PHASE_IDLE,
} osd_screen_phase_t;

typedef struct {
  osd_screens_t screen;
  osd_screens_t screen_history[OSD_HISTORY_SIZE];
  uint8_t screen_history_size;
  osd_screen_phase_t screen_phase;

  uint8_t cursor;
  uint8_t cursor_history[OSD_HISTORY_SIZE];
  uint8_t cursor_history_size;
  uint8_t cursor_min;
  uint8_t cursor_max;

  uint8_t selection;
  uint8_t selection_max;
  uint8_t selection_increase;
  uint8_t selection_decrease;

  uint8_t reboot_fc_requested;
} osd_state_t;

extern osd_state_t osd_state;

void osd_init();
// Service one bounded display pass and return its next deadline in ticks.
TickType_t osd_display();
void osd_thread(void *);
void osd_display_reset();

uint8_t osd_attr(osd_element_t *el);
// Write distance in meters, or kilometers from 1000, as four characters for a
// status label. Returns the end of the written text, unterminated.
char *osd_format_distance(char *text, float distance);

osd_screens_t osd_push_screen(osd_screens_t screen);
osd_screens_t osd_push_screen_replace(osd_screens_t screen);
osd_screens_t osd_pop_screen();

void osd_handle_input(osd_input_t input);
// True while a menu screen is open; menus only open and stay open on the ground.
bool osd_menu_active();

void osd_exit();
void osd_save_exit();
