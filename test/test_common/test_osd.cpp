#include <string.h>
#include <unity.h>

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include "control/control.h"
#include "control/mission.h"
#include "core/profile.h"
#include "core/tasks.h"
#include "driver/time.h"
#include "driver/osd/osd.h"
#include "io/msp.h"
#include "io/simulator.h"
#include "io/quic.h"
#include "osd/render.h"
#include "osd/status.h"

extern void simulator_osd_test_reset(bool reject);
extern uint32_t simulator_osd_test_push_count();
extern uint8_t simulator_osd_test_char(uint8_t x, uint8_t y);

static uint8_t msp_reply_direction;
static uint16_t msp_reply_size;

void test_osd_aux_output_menu_is_reachable() {
  const auto saved_target = target;
  const auto saved_profile = profile;
  const auto saved_flags = flags;
  flags = {};
  target = {};
  target.pinio[0] = {.pin = PIN_B0, .label = "VTX POWER"};
  target.pinio[1] = {.pin = PIN_B1, .label = "CAMERA"};
  profile_set_defaults(&profile);
  osd_device_init();
  osd_display_reset();
  simulator_osd_test_reset(false);
  for (unsigned i = 0; i < 64; i++) {
    time_test_advance_us(1000);
    osd_display();
  }
  osd_push_screen(OSD_SCREEN_MAIN_MENU);
  for (unsigned i = 0; i < 64; i++) osd_display();
#ifdef VEHICLE_ROVER
  const uint8_t flight_modes_cursor = 4;
#else
  const uint8_t flight_modes_cursor = 5;
#endif
  for (uint8_t cursor = 1; cursor < flight_modes_cursor; cursor++)
    osd_handle_input(OSD_INPUT_DOWN);
  osd_handle_input(OSD_INPUT_RIGHT);
  for (unsigned i = 0; i < 64; i++) osd_display();
  TEST_ASSERT_EQUAL(OSD_SCREEN_FLIGHT_MODES, osd_state.screen);

  bool pit_mode = false, power = false, camera = false;
  for (uint8_t cursor = 1; cursor <= osd_state.cursor_max; cursor++) {
    osd_state.cursor = cursor;
    osd_state.screen_phase = OSD_PHASE_CLEAR;
    for (unsigned i = 0; i < 64; i++) osd_display();
    for (uint8_t y = 0; y < SIMULATOR_OSD_ROWS; y++) {
      char row[SIMULATOR_OSD_COLS + 1] = {};
      for (uint8_t x = 0; x < SIMULATOR_OSD_COLS; x++)
        row[x] = simulator_osd_test_char(x, y);
      pit_mode |= strstr(row, "VTX PIT MODE") != nullptr;
      power |= strstr(row, "VTX POWER") != nullptr;
      camera |= strstr(row, "CAMERA") != nullptr;
    }
  }
  TEST_ASSERT_TRUE(pit_mode);
  TEST_ASSERT_TRUE(power);
  TEST_ASSERT_TRUE(camera);
  osd_clear();
  osd_display_reset();
  target = saved_target;
  profile = saved_profile;
  flags = saved_flags;
}

void test_osd_merges_short_gaps_and_retries() {
  osd_device_init();
  osd_clear();
  osd_start(OSD_ATTR_TEXT, 0, 0);
  osd_write_str("1.2");
  while (!osd_update()) {}
  osd_start(OSD_ATTR_TEXT, 0, 0);
  osd_write_str("3.4");

  simulator_osd_test_reset(true);
  TEST_ASSERT_FALSE(osd_update());
  TEST_ASSERT_EQUAL_UINT32(1, simulator_osd_test_push_count());
  TEST_ASSERT_EQUAL_UINT8('1', simulator_osd_test_char(0, 0));
  simulator_osd_test_reset(false);
  TEST_ASSERT_FALSE(osd_update());
  TEST_ASSERT_EQUAL_UINT32(1, simulator_osd_test_push_count());
  TEST_ASSERT_EQUAL_UINT8('3', simulator_osd_test_char(0, 0));
  TEST_ASSERT_EQUAL_UINT8('.', simulator_osd_test_char(1, 0));
  TEST_ASSERT_EQUAL_UINT8('4', simulator_osd_test_char(2, 0));
  while (!osd_update()) {}

  // An unchanged cell with different attributes must still split strings.
  osd_start(OSD_ATTR_INVERT, 1, 0);
  osd_write_char('.');
  while (!osd_update()) {}
  osd_start(OSD_ATTR_TEXT, 0, 0);
  osd_write_char('5');
  osd_start(OSD_ATTR_TEXT, 2, 0);
  osd_write_char('6');
  simulator_osd_test_reset(false);
  while (!osd_update()) {}
  TEST_ASSERT_EQUAL_UINT32(2, simulator_osd_test_push_count());

  // Ten unchanged characters cost at least another DisplayPort header.
  osd_clear();
  osd_start(OSD_ATTR_TEXT, 0, 0);
  osd_write_char('A');
  osd_start(OSD_ATTR_TEXT, 11, 0);
  osd_write_char('B');
  simulator_osd_test_reset(false);
  while (!osd_update()) {}
  TEST_ASSERT_EQUAL_UINT32(2, simulator_osd_test_push_count());
  osd_clear();
}

void test_osd_transfer_is_bounded_and_retries() {
  osd_device_init();
  osd_clear();
  osd_start(OSD_ATTR_TEXT, 0, 0);
  osd_write_str("AB");
  osd_start(OSD_ATTR_INVERT, 2, 0);
  osd_write_str("CD");
  osd_start(OSD_ATTR_TEXT, 0, 1);
  osd_write_str("EF");

  simulator_osd_test_reset(true);
  TEST_ASSERT_FALSE(osd_update());
  TEST_ASSERT_EQUAL_UINT32(1, simulator_osd_test_push_count());
  TEST_ASSERT_EQUAL_UINT8(' ', simulator_osd_test_char(0, 0));
  simulator_osd_test_reset(false);
  if (xSemaphoreTake(profile_mutex, 0) != pdTRUE) _exit(9);
  // One pass hands the device every string it can take, then flushes.
  TEST_ASSERT_FALSE(osd_update());
  TEST_ASSERT_EQUAL_UINT32(3, simulator_osd_test_push_count());
  TEST_ASSERT_EQUAL_UINT8('A', simulator_osd_test_char(0, 0));
  TEST_ASSERT_EQUAL_UINT8('D', simulator_osd_test_char(3, 0));
  TEST_ASSERT_EQUAL_UINT8('F', simulator_osd_test_char(1, 1));
  TEST_ASSERT_TRUE(osd_update());

  // Clearing a partial transfer must restart at the first row.
  osd_start(OSD_ATTR_TEXT, 0, 5);
  osd_write_str("G");
  TEST_ASSERT_FALSE(osd_update());
  osd_clear();
  osd_start(OSD_ATTR_TEXT, 0, 0);
  osd_write_str("H");
  TEST_ASSERT_FALSE(osd_update());
  TEST_ASSERT_EQUAL_UINT8('H', simulator_osd_test_char(0, 0));
  osd_clear();
}

void test_osd_render_completes_before_transfer() {
  const auto saved_osd = profile.osd;
  for (auto &p : profile.osd.profiles) {
    memset(p.elements, 0, sizeof(p.elements));
    p.elements[OSD_CALLSIGN] = ENCODE_OSD_ELEMENT(1, 0, 0, 0, 0, 0, 0);
    p.elements[OSD_CELL_COUNT] = ENCODE_OSD_ELEMENT(1, 0, 0, 1, 0, 1, 0);
    strcpy((char *)p.callsign, "TEST");
  }
  osd_device_init();
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);
  // Allow system/profile detection and screen clearing to finish.
  for (uint32_t i = 0; i < 40; i++) {
    time_test_advance_us(1000);
    osd_display();
  }
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);
  const uint8_t saved_cell_count = state.lipo_cell_count;
  state.lipo_cell_count = 4;
  osd_display(); // Render both elements in one pass before any transfer.
  TEST_ASSERT_EQUAL_UINT32(0, simulator_osd_test_push_count());
  state.lipo_cell_count = 9;
  for (unsigned i = 0; i < 8; i++) osd_display();
  TEST_ASSERT_EQUAL_UINT8('T', simulator_osd_test_char(0, 0));
  TEST_ASSERT_EQUAL_UINT8('4', simulator_osd_test_char(0, 1));
  TEST_ASSERT_EQUAL_UINT32(pdMS_TO_TICKS(33), osd_display());

  time_test_advance_us(33332);
  for (unsigned i = 0; i < 8; i++) osd_display();
  TEST_ASSERT_EQUAL_UINT8('4', simulator_osd_test_char(0, 1));
  TEST_ASSERT_EQUAL_UINT32(1, osd_display());
  time_test_advance_us(1);
  for (unsigned i = 0; i < 8; i++) osd_display();
  TEST_ASSERT_EQUAL_UINT8('9', simulator_osd_test_char(0, 1));
  // A render deadline spanning the microsecond wrap still permits sleeping.
  time_test_set_us(UINT32_MAX - 10000);
  osd_display_reset();
  for (unsigned i = 0; i < 8; i++) osd_display();
  TEST_ASSERT_EQUAL_UINT32(pdMS_TO_TICKS(33), osd_display());
  time_test_advance_us(20000);
  TEST_ASSERT_EQUAL_UINT32(pdMS_TO_TICKS(13), osd_display());
  state.lipo_cell_count = saved_cell_count;
  osd_clear();
  osd_display_reset();
  profile.osd = saved_osd;
}

static void assert_status_label(const char *label, bool visible) {
  for (uint32_t i = 0; i < 64; i++) {
    if (osd_update())
      break;
  }
  char row[51] = {};
  for (uint8_t x = 0; x < 50; x++)
    row[x] = simulator_osd_test_char(x, 0);
  TEST_ASSERT_EQUAL_MESSAGE(visible, strstr(row, label) != nullptr, row);
}

static void assert_looptime_label(bool visible) {
  assert_status_label("LOOPTIME", visible);
}

void test_osd_looptime_warning_is_temporary_until_2khz() {
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_guac = profile.osd.guac_mode;
  flags = {};
  flags.rx_ready = 1;
  state = {};
  state.looptime_autodetect = 125;
  profile.osd.guac_mode = false;
  osd_element_t el = {};
  osd_device_init();
  osd_clear();
  osd_status_reset();
  simulator_osd_test_reset(false);
  osd_status_update(&el);
  osd_status_update(&el);

  state.looptime_warning = 1;
  state.looptime_autodetect = 250;
  osd_status_update(&el);
  assert_looptime_label(true);
  time_test_advance_us(1001000);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_looptime_label(false);
  for (unsigned i = 0; i < 10; i++)
    osd_status_update(&el);
  assert_looptime_label(false);

  // A new scheduler session can show the same temporary warning again.
  state.looptime_warning = 0;
  state.looptime_autodetect = 125;
  osd_status_update(&el);
  state.looptime_warning = 1;
  state.looptime_autodetect = 250;
  osd_status_update(&el);
  assert_looptime_label(true);

  // Promote an active temporary warning to a persistent one at 2 kHz.
  state.looptime_warning = 2;
  state.looptime_autodetect = 500;
  osd_status_update(&el);
  time_test_advance_us(2000000);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_looptime_label(true);

  state = saved_state;
  flags = saved_flags;
  profile.osd.guac_mode = saved_guac;
  osd_clear();
  osd_status_reset();
}

void test_osd_mission_status_names_the_waypoint() {
#ifndef VEHICLE_ROVER
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_mission = mission;
  flags = {};
  flags.rx_ready = 1;
  flags.arm_state = 1;
  state = {};
  mission = {.count = 12};
  state.nav_target = NAV_TARGET_MISSION;
  state.mission_index = 9;
#ifdef VEHICLE_WING
  state.wing_nav_state = WING_NAV_MISSION;
#else
  state.nav_state = NAV_STATE_CLIMB;
  state.nav_state = NAV_STATE_NAVIGATE;
#endif
  osd_element_t el = {};
  osd_device_init();
  osd_clear();
  osd_status_reset();
  simulator_osd_test_reset(false);
  // Let the arming announcement expire.
  osd_status_update(&el);
  time_test_advance_us(1001000);
  osd_status_update(&el);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_status_label("WP 10/12 FLY", true);

  // Each arrival rewrites the label.
  state.mission_index = 10;
  osd_status_update(&el);
  assert_status_label("WP 11/12 FLY", true);

  // The distance to the waypoint, right-aligned.
  state.nav_target_distance = 85.4f;
  osd_status_update(&el);
  assert_status_label("WP 11/12 FLY  85\x0c", true);
  state.nav_target_distance = 2460;
  osd_status_update(&el);
  assert_status_label("WP 11/12 FLY 2.5\x7d", true);
  state.nav_target_distance = 15200;
  osd_status_update(&el);
  assert_status_label("WP 11/12 FLY  15\x7d", true);

#ifdef VEHICLE_MULTI
  // Takeoff and landing name their phase and what the craft does.
  state.mission_index = 11;
  mission.waypoints[11].type = MISSION_WAYPOINT_LAND;
  osd_status_update(&el);
  assert_status_label("WP 12/12 LAND", true);
  state.nav_state = NAV_STATE_LAND;
  osd_status_update(&el);
  assert_status_label("LAND: DESCENDING", true);
  state.mission_index = 0;
  state.nav_state = NAV_STATE_TAKEOFF_SPINUP;
  osd_status_update(&el);
  assert_status_label("TAKEOFF: SPINUP", true);
  state.nav_state = NAV_STATE_TAKEOFF;
  osd_status_update(&el);
  assert_status_label("TAKEOFF: CLIMBING", true);
  // The heading run after it reads as in any other navigation.
  state.nav_state = NAV_STATE_ACQUIRE_HEADING;
  osd_status_update(&el);
  assert_status_label("ACQUIRING HEADING", true);

  // Failsafe RTH readiness outranks the hint to toggle the mission switch.
  const auto saved_navigation = profile.navigation;
  const auto saved_gps = profile.serial.gps;
  profile.navigation.rth_on_failsafe = true;
  profile.serial.gps = SERIAL_PORT1;
  state = {};
  state.aux_active = 1U << AUX_MISSION;
  osd_status_update(&el);
  assert_status_label("NO BARO", true);

  // A ground takeoff names what keeps it from starting, a missing fix first.
  profile.navigation.rth_on_failsafe = false;
  mission.waypoints[0] = {.coord = {.lon = 1, .lat = 1}, .altitude = 10, .type = MISSION_WAYPOINT_TAKEOFF};
  flags.gps_valid = false;
  osd_status_update(&el);
  assert_status_label("TAKEOFF: NO GPS FIX", true);
  flags.gps_valid = true;
  flags.altitude_valid = true;
  state.position = {.lon = 1, .lat = 1};
  osd_status_update(&el);
  assert_status_label("TAKEOFF: NO HOME", true); // armed since the start of the test
  flags.home_valid = true;
  osd_status_update(&el);
  assert_status_label("TAKEOFF: TOGGLE SWITCH", true);
  state.position = {.lon = 0, .lat = 2000};
  osd_status_update(&el);
  assert_status_label("TAKEOFF: MOVE TO WP 1", true);
  flags.gps_valid = false;
  flags.home_valid = false;
  profile.navigation = saved_navigation;
  profile.serial.gps = saved_gps;
#endif

  state = saved_state;
  flags = saved_flags;
  mission = saved_mission;
  osd_clear();
  osd_status_reset();
#endif
}

// With GPS, the status warns until home can latch, and armed without one,
// whether or not failsafe returns home.
void test_osd_warns_without_home() {
#ifndef VEHICLE_ROVER
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_navigation = profile.navigation;
  const auto saved_gps = profile.serial.gps;
  profile.navigation.rth_on_failsafe = false;
  profile.serial.gps = SERIAL_PORT1;
  flags = {};
  flags.rx_ready = 1;
  flags.altitude_valid = 1;
  flags.gps_valid = 1; // navigation could use it, home could not latch yet
  state = {};
  osd_element_t el = {};
  osd_device_init();
  osd_clear();
  osd_status_reset();
  simulator_osd_test_reset(false);
  // Let any arming announcement expire.
  osd_status_update(&el);
  time_test_advance_us(1001000);
  osd_status_update(&el);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_status_label("NO GPS FIX", true);
  flags.gps_home_ready = 1;
  osd_status_update(&el);
  assert_status_label("NO GPS FIX", false);

  // Armed without home, past the arming announcement.
  flags.gps_home_ready = 0;
  flags.arm_state = 1;
  osd_status_update(&el);
  time_test_advance_us(1001000);
  osd_status_update(&el);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_status_label("NO HOME", true);
  flags.home_valid = 1;
  osd_status_update(&el);
  assert_status_label("NO HOME", false);

  profile.navigation = saved_navigation;
  profile.serial.gps = saved_gps;
  state = saved_state;
  flags = saved_flags;
  osd_clear();
  osd_status_reset();
#endif
}

void test_osd_renders_latest_telemetry() {
  const auto saved_osd = profile.osd;
  const auto saved_state = state;
  const auto saved_flags = flags;
  flags = {};
  state = {};
  for (auto &p : profile.osd.profiles) {
    memset(p.elements, 0, sizeof(p.elements));
    p.elements[OSD_CELL_COUNT] = ENCODE_OSD_ELEMENT(1, 0, 0, 0, 0, 0, 0);
  }
  osd_device_init();
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);
  state.lipo_cell_count = 4;
  for (unsigned i = 0; i < 40; i++) {
    time_test_advance_us(1000);
    osd_display();
  }
  TEST_ASSERT_EQUAL_UINT8('4', simulator_osd_test_char(0, 0));
  state.lipo_cell_count = 9;
  for (unsigned i = 0; i < 40; i++) {
    time_test_advance_us(1000);
    osd_display();
  }
  TEST_ASSERT_EQUAL_UINT8('9', simulator_osd_test_char(0, 0));
  state = saved_state;
  flags = saved_flags;
  profile.osd = saved_osd;
  osd_clear();
  osd_display_reset();
}

static void render_rx_link_row(char *row, uint8_t size) {
  for (unsigned i = 0; i < 40; i++) {
    time_test_advance_us(1000);
    osd_display();
  }
  for (uint8_t x = 0; x < size - 1; x++)
    row[x] = simulator_osd_test_char(x, 0);
  row[size - 1] = 0;
}

void test_osd_rx_link_shows_rssi_dbm_and_snr() {
  const auto saved_osd = profile.osd;
  const auto saved_state = state;
  const auto saved_flags = flags;
  flags = {};
  state = {};
  for (auto &p : profile.osd.profiles) {
    memset(p.elements, 0, sizeof(p.elements));
    p.elements[OSD_RSSI_DBM] = ENCODE_OSD_ELEMENT(1, 0, 0, 0, 0, 0, 0);
    p.elements[OSD_SNR] = ENCODE_OSD_ELEMENT(1, 0, 10, 0, 10, 0, 0);
  }
  osd_device_init();
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);

  // Nothing reported yet.
  char row[17];
  render_rx_link_row(row, sizeof(row));
  TEST_ASSERT_EQUAL_STRING("\x01---      \x01---  ", row);

  state.rx_rssi_dbm = -98;
  state.rx_snr = -7;
  render_rx_link_row(row, sizeof(row));
  TEST_ASSERT_EQUAL_STRING("\x01 98      \x01 -7  ", row);

  state.rx_rssi_dbm = -112;
  state.rx_snr = 12;
  render_rx_link_row(row, sizeof(row));
  TEST_ASSERT_EQUAL_STRING("\x01" "112      \x01 12  ", row);

  // The receiver's last report goes stale once the link is lost.
  flags.failsafe_signal_lost = 1;
  render_rx_link_row(row, sizeof(row));
  TEST_ASSERT_EQUAL_STRING("\x01---      \x01---  ", row);

  state = saved_state;
  flags = saved_flags;
  profile.osd = saved_osd;
  osd_clear();
  osd_display_reset();
}

static void render_osd_passes() {
  for (unsigned i = 0; i < 40; i++) {
    time_test_advance_us(1000);
    osd_display();
  }
}

// The column's bar glyph step counted from the top of the horizon box, or -1.
static int32_t horizon_step(uint8_t center_x, uint8_t center_y, int8_t dx) {
  int32_t found = -1;
  for (int8_t dy = -4; dy <= 4; dy++) {
    const uint8_t c = simulator_osd_test_char(center_x + dx, center_y + dy);
    if (c >= 0x80 && c <= 0x88) {
      TEST_ASSERT_EQUAL_MESSAGE(-1, found, "one bar per column");
      found = (dy + 4) * 9 + (c - 0x80);
    }
  }
  return found;
}

void test_osd_horizon_follows_attitude() {
  const auto saved_osd = profile.osd;
  const auto saved_state = state;
  const auto saved_flags = flags;
  flags = {};
  state = {};
  constexpr uint8_t cx = 20, cy = 8;
  for (auto &p : profile.osd.profiles) {
    memset(p.elements, 0, sizeof(p.elements));
    p.elements[OSD_HORIZON] = ENCODE_OSD_ELEMENT(1, 0, 15, 7, cx, cy, OSD_HORIZON_LINE);
  }
  osd_device_init();
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);

  // Level: the middle glyph across the middle row, 15 columns on the
  // simulator's HD screen.
  render_osd_passes();
  for (int8_t dx = -7; dx <= 7; dx++)
    TEST_ASSERT_EQUAL(40, horizon_step(cx, cy, dx));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx - 8, cy));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 8, cy));

  // Nose down raises the line; the old row is erased.
  state.attitude.pitch = 10.0f * DEGTORAD;
  render_osd_passes();
  const int32_t raised = horizon_step(cx, cy, 0);
  TEST_ASSERT_TRUE(raised < 40 - 9);
  for (int8_t dx = -7; dx <= 7; dx++)
    TEST_ASSERT_EQUAL(raised, horizon_step(cx, cy, dx));

  // Rolling right raises the right end, symmetric about the middle.
  state.attitude.pitch = 0.0f;
  state.attitude.roll = 30.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_EQUAL(40, horizon_step(cx, cy, 0));
  TEST_ASSERT_TRUE(horizon_step(cx, cy, 4) < horizon_step(cx, cy, 1));
  TEST_ASSERT_EQUAL(80 - horizon_step(cx, cy, 4), horizon_step(cx, cy, -4));

  // Past the pitch limit the line stays at the edge of the box.
  state.attitude.roll = 0.0f;
  state.attitude.pitch = -60.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_EQUAL(65, horizon_step(cx, cy, 0));

  // Past Betaflight's 40 degrees the line keeps following the roll.
  state.attitude.pitch = 0.0f;
  state.attitude.roll = 50.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_TRUE(horizon_step(cx, cy, 4) < 15);

  // Inverted, the line lies level and pitch moves it the other way.
  state.attitude.roll = M_PI_F;
  render_osd_passes();
  TEST_ASSERT_EQUAL(40, horizon_step(cx, cy, -4));
  TEST_ASSERT_EQUAL(40, horizon_step(cx, cy, 4));
  state.attitude.pitch = 5.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_TRUE(horizon_step(cx, cy, 0) > 40);

  // Pitch steps: 25 degrees nose down draws the 5 degree remainder, the ends
  // hooked up toward the real horizon.
  state.attitude.roll = 0.0f;
  state.attitude.pitch = 25.0f * DEGTORAD;
  for (auto &p : profile.osd.profiles)
    p.elements[OSD_HORIZON] = ENCODE_OSD_ELEMENT(1, 0, 15, 7, cx, cy, OSD_HORIZON_STEPS);
  render_osd_passes();
  TEST_ASSERT_EQUAL(34, horizon_step(cx, cy, 0));
  TEST_ASSERT_EQUAL(34, horizon_step(cx, cy, -6));
  TEST_ASSERT_EQUAL(30, horizon_step(cx, cy, -7));
  TEST_ASSERT_EQUAL(30, horizon_step(cx, cy, 7));
  // On HD the rung's pitch, nose up positive, follows the right end.
  TEST_ASSERT_EQUAL('-', simulator_osd_test_char(cx + 8, cy - 1));
  TEST_ASSERT_EQUAL('2', simulator_osd_test_char(cx + 9, cy - 1));
  TEST_ASSERT_EQUAL('0', simulator_osd_test_char(cx + 10, cy - 1));
  state.attitude.pitch = -35.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_EQUAL(46, horizon_step(cx, cy, 0));
  TEST_ASSERT_EQUAL(50, horizon_step(cx, cy, 7));
  TEST_ASSERT_EQUAL('3', simulator_osd_test_char(cx + 8, cy + 1));
  TEST_ASSERT_EQUAL('0', simulator_osd_test_char(cx + 9, cy + 1));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 10, cy + 1));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 8, cy - 1));
  // Within 10 degrees there is no rung to label.
  state.attitude.pitch = 5.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 8, cy + 1));
  // Rolled until the right end leaves the box, the label moves to the left
  // end, hugging it.
  state.attitude.pitch = 25.0f * DEGTORAD;
  state.attitude.roll = 50.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_EQUAL(-1, horizon_step(cx, cy, 7));
  TEST_ASSERT_EQUAL('-', simulator_osd_test_char(cx - 10, cy + 4));
  TEST_ASSERT_EQUAL('2', simulator_osd_test_char(cx - 9, cy + 4));
  TEST_ASSERT_EQUAL('0', simulator_osd_test_char(cx - 8, cy + 4));
  state.attitude.roll = 0.0f;
  // Another element on the right end's cells sends it left too.
  for (auto &p : profile.osd.profiles)
    p.elements[OSD_CROSSHAIR] = ENCODE_OSD_ELEMENT(1, 0, 14, 7, cx + 9, cy - 1, 0);
  osd_clear();
  render_osd_passes();
  TEST_ASSERT_EQUAL('-', simulator_osd_test_char(cx - 10, cy - 1));
  TEST_ASSERT_EQUAL('0', simulator_osd_test_char(cx - 8, cy - 1));
  TEST_ASSERT_EQUAL(0x72, simulator_osd_test_char(cx + 9, cy - 1));
  TEST_ASSERT_NOT_EQUAL('-', simulator_osd_test_char(cx + 8, cy - 1));
  for (auto &p : profile.osd.profiles)
    p.elements[OSD_CROSSHAIR] = 0;
  osd_clear();

  // Sidebars: a mark every third row, scrolling down a row per meter climbed,
  // the arrow above while climbing.
  state.attitude.pitch = 0.0f;
  flags.altitude_valid = 1;
  for (auto &p : profile.osd.profiles)
    p.elements[OSD_HORIZON] = ENCODE_OSD_ELEMENT(1, 0, 15, 7, cx, cy, OSD_HORIZON_SIDEBARS);
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x13, simulator_osd_test_char(cx - 12, cy - 3));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx - 12, cy - 2));
  TEST_ASSERT_EQUAL(0x13, simulator_osd_test_char(cx + 12, cy));
  TEST_ASSERT_EQUAL(0x03, simulator_osd_test_char(cx - 11, cy));
  TEST_ASSERT_EQUAL(0x02, simulator_osd_test_char(cx + 11, cy));
  state.altitude = 1.2f;
  state.velocity.up = 1.0f;
  render_osd_passes();
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 12, cy));
  TEST_ASSERT_EQUAL(0x13, simulator_osd_test_char(cx + 12, cy + 1));
  TEST_ASSERT_EQUAL(0x75, simulator_osd_test_char(cx + 12, cy - 4));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 12, cy + 4));
#ifndef VEHICLE_WING
  // Without GPS the ground speed side stands still.
  TEST_ASSERT_EQUAL(0x13, simulator_osd_test_char(cx - 12, cy));
#endif
  // The tapes carry no values beside them.
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx + 14, cy));

  // The navigation target altitude marks its row, 2 m above; pinned to the
  // tape's top end from further away.
  flags.nav_target_altitude_valid = 1;
  state.nav_target_altitude = 3.2f;
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x6C, simulator_osd_test_char(cx + 12, cy - 2));
  state.nav_target_altitude = 50.0f;
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x6C, simulator_osd_test_char(cx + 12, cy - 3));
  TEST_ASSERT_NOT_EQUAL(0x6C, simulator_osd_test_char(cx + 12, cy - 2));
  flags.nav_target_altitude_valid = 0;
  render_osd_passes();
  TEST_ASSERT_NOT_EQUAL(0x6C, simulator_osd_test_char(cx + 12, cy - 3));

#ifdef VEHICLE_WING
  // A wing tapes its airspeed with the cruise speed marked, 2 m/s faster.
  const float saved_cruise = profile.navigation.cruise_speed;
  profile.navigation.cruise_speed = 17.0f;
  state.airspeed = 15.0f;
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x64, simulator_osd_test_char(cx - 12, cy - 2));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx - 14, cy));
  profile.navigation.cruise_speed = saved_cruise;
  state.airspeed = 0.0f;
#endif

  // The line leaves other elements' cells alone, and erases only its own.
  for (auto &p : profile.osd.profiles) {
    p.elements[OSD_CROSSHAIR] = ENCODE_OSD_ELEMENT(1, 0, 14, 7, cx - 1, cy, 0);
    p.elements[OSD_HORIZON] = ENCODE_OSD_ELEMENT(1, 0, 15, 7, cx, cy, OSD_HORIZON_LINE);
  }
  osd_clear();
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x72, simulator_osd_test_char(cx - 1, cy));
  TEST_ASSERT_EQUAL(0x73, simulator_osd_test_char(cx, cy));
  TEST_ASSERT_EQUAL(0x84, simulator_osd_test_char(cx - 2, cy));
  TEST_ASSERT_EQUAL(0x84, simulator_osd_test_char(cx + 2, cy));
  // Sidebars switched off are erased.
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx - 11, cy));
  state.attitude.pitch = 10.0f * DEGTORAD;
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x73, simulator_osd_test_char(cx, cy));
  TEST_ASSERT_EQUAL(' ', simulator_osd_test_char(cx - 2, cy));

  state = saved_state;
  flags = saved_flags;
  profile.osd = saved_osd;
  osd_clear();
  osd_display_reset();
}

static void show_element(osd_elements_t element, uint32_t option, uint8_t x, uint8_t y) {
  for (auto &p : profile.osd.profiles) {
    memset(p.elements, 0, sizeof(p.elements));
    p.elements[element] = ENCODE_OSD_ELEMENT(1, 0, x, y, x, y, option);
  }
  osd_clear();
}

static void read_osd_row(char *row, uint8_t x, uint8_t y, uint8_t size) {
  for (uint8_t i = 0; i < size - 1; i++)
    row[i] = simulator_osd_test_char(x + i, y);
  row[size - 1] = 0;
}

void test_osd_symbol_elements() {
  const auto saved_osd = profile.osd;
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_voltage = profile.voltage;
  flags = {};
  state = {};
  osd_device_init();
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);
  char row[16];

  // Roll and pitch glyphs, wide enough for a full turn.
  state.attitude.roll = -170.0f * DEGTORAD;
  state.attitude.pitch = 12.0f * DEGTORAD;
  show_element(OSD_INCLINOMETER, 0, 0, 0);
  render_osd_passes();
  read_osd_row(row, 0, 0, 11);
  TEST_ASSERT_EQUAL_STRING("\x14-170\x15  12", row);

  // The volts gauge fills from the warning threshold to a full cell, on the
  // compensated cell voltage whatever the number shows.
  profile.voltage.vbattlow = 3.3f;
  state.vbat_compensated_cell_avg = 4.2f;
  state.vbat_filtered = 16.4f;
  show_element(OSD_VOLTS, OSD_VOLTS_PACK | OSD_VOLTS_GAUGE, 0, 0);
  render_osd_passes();
  read_osd_row(row, 0, 0, 7);
  TEST_ASSERT_EQUAL_STRING("\x90" "16.4\x06", row);
  state.vbat_compensated_cell_avg = 3.75f;
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x93, simulator_osd_test_char(0, 0));
  flags.lowbatt = 1;
  render_osd_passes();
  TEST_ASSERT_EQUAL(0x96, simulator_osd_test_char(0, 0));
  flags.lowbatt = 0;

  // Coordinates wait for a valid position and keep the last one after.
  show_element(OSD_GPS_COORDINATES, OSD_COORDINATES_ROWS, 0, 0);
  render_osd_passes();
  read_osd_row(row, 0, 0, 14);
  TEST_ASSERT_EQUAL_STRING("\x89    ---     ", row);
  state.position = {.lon = -1227654321, .lat = 471234567};
  flags.gps_valid = 1;
  render_osd_passes();
  flags.gps_valid = 0;
  state.position = {};
  render_osd_passes();
  read_osd_row(row, 0, 0, 14);
  TEST_ASSERT_EQUAL_STRING("\x89  47.1234567", row);
  read_osd_row(row, 0, 1, 14);
  TEST_ASSERT_EQUAL_STRING("\x98-122.7654321", row);

  profile.voltage = saved_voltage;
  state = saved_state;
  flags = saved_flags;
  profile.osd = saved_osd;
  osd_clear();
  osd_display_reset();
}

void test_osd_element_options_and_units() {
  const auto saved_osd = profile.osd;
  const auto saved_state = state;
  const auto saved_flags = flags;
  flags = {};
  state = {};
  state.lipo_cell_count = 4;
  state.vbat_filtered = 15.2f;
  state.vbat_cell_avg = 3.8f;
  state.vbat_compensated = 16.4f;
  state.vbat_compensated_cell_avg = 4.1f;
  osd_device_init();
  osd_clear();
  osd_display_reset();
  simulator_osd_test_reset(false);

  const auto show = [](osd_elements_t element, uint32_t option) {
    for (auto &p : profile.osd.profiles) {
      memset(p.elements, 0, sizeof(p.elements));
      p.elements[element] = ENCODE_OSD_ELEMENT(1, 0, 0, 0, 0, 0, option);
    }
    osd_clear();
  };
  char row[8];

  // Filtered per-cell voltage is the default.
  show(OSD_VOLTS, OSD_VOLTS_CELL);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING(" 3.8\x06", row);
  show(OSD_VOLTS, OSD_VOLTS_CELL_COMPENSATED);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING(" 4.1\x70", row);
  show(OSD_VOLTS, OSD_VOLTS_PACK);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING("15.2\x06", row);
  show(OSD_VOLTS, OSD_VOLTS_PACK_COMPENSATED);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING("16.4\x70", row);

  state.gyro_temp = 40.0f;
  state.cpu_temp = 55.0f;
  show(OSD_TEMP, OSD_TEMP_GYRO);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING("  40\x0e", row);
  show(OSD_TEMP, OSD_TEMP_CPU);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING("  55\x0e", row);

  state.altitude = 12.3f;
  show(OSD_ALTITUDE, 0);
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x7f 12.3\x0c", row);
  state.altitude = -1.5f;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x7f -1.5\x0c", row);
  state.altitude = -12.5f;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x7f-12.5\x0c", row);
  // Past a kilometer the larger unit takes over.
  state.altitude = 2000.0f;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x7f  2.0\x7d", row);

  // Imperial units apply to every element and to status distances.
  profile.osd.units = OSD_UNITS_IMPERIAL;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x7f  1.2\x7e", row);
  state.altitude = 12.3f;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x7f   40\x0f", row);

  show(OSD_TEMP, OSD_TEMP_GYRO);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING(" 104\x0d", row);

  state.gps_speed = 10.0f;
  show(OSD_GPS_SPEED, 0);
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("\x70  22\x9d", row);
  profile.osd.units = OSD_UNITS_METRIC;
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("\x70  36\x9e", row);

#ifdef VEHICLE_WING
  state.airspeed = 15.0f;
  state.pitot_airspeed = 12.5f;
  show(OSD_WING_AIRSPEED, OSD_AIRSPEED_FLOWN);
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("\x70" "A 54\x9e", row);
  // The sensor's reading shows only while its samples are fresh.
  show(OSD_WING_AIRSPEED, OSD_AIRSPEED_PITOT);
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("\x70P --\x9e", row);
  flags.pitot_valid = 1;
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("\x70P 45\x9e", row);
#endif

  char distance[5] = {};
  osd_format_distance(distance, 250.0f);
  TEST_ASSERT_EQUAL_STRING("250\x0c", distance);
  osd_format_distance(distance, 1500.0f);
  TEST_ASSERT_EQUAL_STRING("1.5\x7d", distance);
  profile.osd.units = OSD_UNITS_IMPERIAL;
  osd_format_distance(distance, 250.0f);
  TEST_ASSERT_EQUAL_STRING("820\x0f", distance);
  osd_format_distance(distance, 1500.0f);
  TEST_ASSERT_EQUAL_STRING("0.9\x7e", distance);
  osd_format_distance(distance, 20000.0f);
  TEST_ASSERT_EQUAL_STRING(" 12\x7e", distance);

  // Heading needs a GPS port; north up, the arrow points the heading.
  const auto saved_gps = profile.serial.gps;
  profile.serial.gps = SERIAL_PORT_INVALID;
  state.heading = 87.0f;
  show(OSD_HEADING, OSD_HEADING_DEGREES);
  render_rx_link_row(row, 5);
  TEST_ASSERT_EQUAL_STRING(" ---", row);
  profile.serial.gps = SERIAL_PORT1;
  render_rx_link_row(row, 5);
  TEST_ASSERT_EQUAL_STRING("\x64" "087", row);
  state.heading = 359.8f;
  render_rx_link_row(row, 5);
  TEST_ASSERT_EQUAL_STRING("\x68" "000", row);
  // The compass bar centres the heading's mark, west to east facing north.
  char bar[10];
  show(OSD_HEADING, OSD_HEADING_COMPASS);
  render_rx_link_row(bar, sizeof(bar));
  TEST_ASSERT_EQUAL_STRING("\x1b\x1d\x1c\x1d\x18\x1d\x1c\x1d\x1a", bar);
  state.heading = 180.0f;
  render_rx_link_row(bar, sizeof(bar));
  TEST_ASSERT_EQUAL_STRING("\x1a\x1d\x1c\x1d\x19\x1d\x1c\x1d\x1b", bar);
  profile.serial.gps = saved_gps;

  profile.osd.units = OSD_UNITS_METRIC;
  state.flight_distance = 1500.0f;
  state.ibat_drawn = 600.0f;
  state.energy_drawn = 9.5f;
  show(OSD_FLIGHT_DISTANCE, 0);
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("\x71  1.5\x7d", row);
  show(OSD_EFFICIENCY, 0);
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING(" 400\x07/\x7d", row);
  // Too short a distance to divide by.
  state.flight_distance = 50.0f;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING("----\x07/\x7d", row);
  // Per mile in imperial units.
  profile.osd.units = OSD_UNITS_IMPERIAL;
  state.flight_distance = 1609.344f;
  render_rx_link_row(row, 8);
  TEST_ASSERT_EQUAL_STRING(" 600\x07/\x7e", row);
  // Current drawn in mAh by default, or the energy in Wh.
  show(OSD_CURRENT_DRAWN, OSD_CURRENT_DRAWN_MAH);
  render_rx_link_row(row, 6);
  TEST_ASSERT_EQUAL_STRING(" 600\x07", row);
  show(OSD_CURRENT_DRAWN, OSD_CURRENT_DRAWN_WH);
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("9.50WH", row);
  state.energy_drawn = 14.85f;
  render_rx_link_row(row, 7);
  TEST_ASSERT_EQUAL_STRING("14.8WH", row);

  state = saved_state;
  flags = saved_flags;
  profile.osd = saved_osd;
  osd_clear();
  osd_display_reset();
}

static void osd_test_flight(void *) {
  flags = {};
  state = {};
  for (auto &p : profile.osd.profiles) {
    memset(p.elements, 0, sizeof(p.elements));
    p.elements[OSD_CELL_COUNT] = ENCODE_OSD_ELEMENT(1, 0, 0, 0, 0, 0, 0);
  }
  state.lipo_cell_count = 4;
  profile_mutex_init();
  osd_init();

  // OSD can wait for configuration ownership across the arming transition.
  if (xSemaphoreTake(profile_mutex, 0) != pdTRUE) _exit(1);
  osd_push_screen(OSD_SCREEN_MAIN_MENU);
  simulator_osd_test_reset(true);
  vTaskDelay(2);
  if (osd_state.screen != OSD_SCREEN_MAIN_MENU) _exit(2);
  flags.arm_state = 1;
  threads_update();
  xSemaphoreGive(profile_mutex);
  vTaskDelay(4);
  if (osd_state.screen != OSD_SCREEN_CLEAR && osd_state.screen != OSD_SCREEN_REGULAR) _exit(4);

  // Rendering still progresses while armed; a stalled transfer didn't strand
  // the menu or suspend the worker.
  simulator_osd_test_reset(false);
  for (unsigned i = 0; i < 80; i++) {
    vTaskDelay(1);
  }
  if (simulator_osd_test_push_count() == 0) _exit(5);
  if (osd_state.screen != OSD_SCREEN_CLEAR && osd_state.screen != OSD_SCREEN_REGULAR) _exit(3);
  if (eTaskGetState(threads[THREAD_OSD].handle) == eSuspended) _exit(6);
  xSemaphoreGive(profile_mutex);

  {
    mutex_guard_t configuration(profile_mutex);
    flags.arm_state = 0;
    threads_update();
    osd_push_screen(OSD_SCREEN_MAIN_MENU);
  }
  vTaskDelay(5);
  if (osd_state.screen != OSD_SCREEN_MAIN_MENU) _exit(7);
  _exit(0);
}

void test_osd_worker_serializes_configuration_and_keeps_rendering_armed() {
  const pid_t child = fork();
  TEST_ASSERT_TRUE(child >= 0);
  if (child == 0) {
    threads[THREAD_FLIGHT].entry = osd_test_flight;
    thread_start(THREAD_FLIGHT);
    vTaskStartScheduler();
    _exit(8);
  }
  int status;
  for (unsigned i = 0; i < 2000; i++) {
    if (waitpid(child, &status, WNOHANG) == child) {
      TEST_ASSERT_TRUE(WIFEXITED(status));
      TEST_ASSERT_EQUAL_INT(0, WEXITSTATUS(status));
      return;
    }
    usleep(1000);
  }
  kill(child, SIGKILL);
  waitpid(child, &status, 0);
  TEST_FAIL_MESSAGE("OSD worker or configuration transition stalled");
}

static void capture_msp_reply(msp_magic_t, uint8_t direction, uint16_t, const uint8_t *, uint16_t size) {
  msp_reply_direction = direction;
  msp_reply_size = size;
}

static void osd_msp_request(uint8_t command, const uint8_t *payload, uint8_t size, bool fault_mode = false) {
  uint8_t buffer[64];
  msp_t msp = {
      .buffer = buffer,
      .buffer_size = sizeof(buffer),
      .send = capture_msp_reply,
      .device = MSP_DEVICE_VTX,
  };
  msp_reply_direction = 0;
  const uint8_t header[] = {'$', 'M', '<', size, command};
  for (uint8_t byte : header) msp_process_serial(&msp, byte, fault_mode);
  uint8_t checksum = size ^ command;
  for (uint8_t i = 0; i < size; i++) {
    msp_process_serial(&msp, payload[i], fault_mode);
    checksum ^= payload[i];
  }
  TEST_ASSERT_EQUAL(MSP_SUCCESS, msp_process_serial(&msp, checksum, fault_mode));
}

static volatile uint8_t maintenance_stage;
static uint32_t quic_reply_count;

static void capture_quic_reply(uint8_t *, uint32_t, void *) {
  quic_reply_count++;
}

static void maintenance_test_worker(void *) {
  osd_msp_request(MSP_ANALOG, nullptr, 0);
  if (msp_reply_direction != '>') _exit(1);
  maintenance_stage = 1;
  uint16_t motors[MOTOR_PIN_MAX] = {};
  for (auto &motor : motors) motor = 1500;
  osd_msp_request(MSP_SET_MOTOR, (const uint8_t *)motors, sizeof(motors));
  if (msp_reply_direction != '!' || motor_test.active) _exit(2);
  maintenance_stage = 2;
  for (;;) vTaskDelay(1);
}

static void maintenance_test_flight(void *) {
  flags = {};
  motor_test.active = 0;
  profile_mutex_init();
  if (xSemaphoreTake(profile_mutex, 0) != pdTRUE) _exit(3);

  // Receiving an incomplete USB command must not wait on configuration.
  quic_t quic = {.send = capture_quic_reply};
  uint8_t request[] = {QUIC_MAGIC, QUIC_CMD_GET, 0, 1, QUIC_VAL_INFO};
  if (quic_process(&quic, request, sizeof(request) - 1)) _exit(4);
  if (quic_reply_count != 0) _exit(5);

  // Fault USB explicitly bypasses locks, even if the stopped task owned one.
  if (!quic_process(&quic, request, sizeof(request), true) || quic_reply_count != 1) _exit(6);
  uint16_t motors[MOTOR_PIN_MAX] = {};
  for (auto &motor : motors) motor = 1500;
  osd_msp_request(MSP_SET_MOTOR, (const uint8_t *)motors, sizeof(motors), true);
  if (msp_reply_direction != '>' || !motor_test.active) _exit(7);
  motor_test.active = 0;

  thread_start(THREAD_IO);
  vTaskDelay(3);
  if (maintenance_stage != 1) _exit(8);
  flags.arm_state = 1;
  xSemaphoreGive(profile_mutex);
  vTaskDelay(3);
  if (maintenance_stage != 2 || motor_test.active) _exit(9);
  _exit(0);
}

void test_msp_maintenance_rechecks_arming_after_configuration_wait() {
  const pid_t child = fork();
  TEST_ASSERT_TRUE(child >= 0);
  if (child == 0) {
    threads[THREAD_FLIGHT].entry = maintenance_test_flight;
    threads[THREAD_IO].entry = maintenance_test_worker;
    thread_start(THREAD_FLIGHT);
    vTaskStartScheduler();
    _exit(10);
  }
  int status;
  for (unsigned i = 0; i < 2000; i++) {
    if (waitpid(child, &status, WNOHANG) == child) {
      TEST_ASSERT_TRUE(WIFEXITED(status));
      TEST_ASSERT_EQUAL_INT(0, WEXITSTATUS(status));
      return;
    }
    usleep(1000);
  }
  kill(child, SIGKILL);
  waitpid(child, &status, 0);
  TEST_FAIL_MESSAGE("MSP maintenance or fault USB blocked on configuration");
}

void test_osd_msp_keeps_telemetry_but_rejects_airborne_maintenance() {
  const auto saved_flags = flags;
  const auto saved_motor_test = motor_test;
  uint16_t motors[MOTOR_PIN_MAX];
  for (auto &motor : motors) motor = 1500;
  const uint8_t calibration[] = {QUIC_MAGIC, QUIC_CMD_CAL_IMU, 0, 0};
  for (unsigned armed = 0; armed < 2; armed++) {
    flags = {};
    flags.arm_state = armed;
    flags.in_air = !armed;
    motor_test.active = 0;
    osd_msp_request(MSP_SET_MOTOR, (const uint8_t *)motors, sizeof(motors));
    TEST_ASSERT_EQUAL_UINT8('!', msp_reply_direction);
    TEST_ASSERT_FALSE(motor_test.active);
    const uint32_t before = time_micros();
    osd_msp_request(251, calibration, sizeof(calibration)); // Removed QUIC tunnel.
    TEST_ASSERT_EQUAL_UINT8('!', msp_reply_direction);
    TEST_ASSERT_EQUAL_UINT32(before, time_micros());
    osd_msp_request(MSP_ANALOG, nullptr, 0);
    TEST_ASSERT_EQUAL_UINT8('>', msp_reply_direction);
    TEST_ASSERT_EQUAL_UINT16(9, msp_reply_size);
  }
  flags = {};
  const uint32_t before = time_micros();
  osd_msp_request(251, calibration, sizeof(calibration));
  TEST_ASSERT_EQUAL_UINT8('!', msp_reply_direction);
  TEST_ASSERT_EQUAL_UINT32(before, time_micros());
  osd_msp_request(MSP_SET_MOTOR, (const uint8_t *)motors, sizeof(motors));
  TEST_ASSERT_EQUAL_UINT8('>', msp_reply_direction);
  TEST_ASSERT_TRUE(motor_test.active);
  flags = saved_flags;
  motor_test = saved_motor_test;
}

void test_osd_blackbox_notice_once_per_log() {
#ifdef USE_BLACKBOX
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_guac = profile.osd.guac_mode;
  flags = {};
  flags.rx_ready = 1;
  flags.arm_state = 1;
  state = {};
  state.aux_active = 1U << AUX_BLACKBOX;
  profile.osd.guac_mode = false;
  osd_element_t el = {};
  osd_device_init();
  osd_clear();
  osd_status_reset();
  simulator_osd_test_reset(false);
  // Let the arming announcement expire.
  osd_status_update(&el);
  time_test_advance_us(1001000);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_status_label("BLACKBOX", false);

  flags.blackbox_full = 1;
  osd_status_update(&el);
  assert_status_label("BLACKBOX FULL", true);
  time_test_advance_us(1001000);
  osd_status_update(&el);
  osd_status_update(&el);
  assert_status_label("BLACKBOX", false);
  // Shown once per log.
  for (unsigned i = 0; i < 4; i++)
    osd_status_update(&el);
  assert_status_label("BLACKBOX", false);

  // The next log to run out shows it again.
  flags.blackbox_full = 0;
  osd_status_update(&el);
  flags.blackbox_full = 1;
  osd_status_update(&el);
  assert_status_label("BLACKBOX FULL", true);

  state = saved_state;
  flags = saved_flags;
  profile.osd.guac_mode = saved_guac;
  osd_clear();
  osd_status_reset();
#endif
}
