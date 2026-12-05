#include "rx/stick_wizard.h"

#include <atomic>

#include "control/control.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "driver/time.h"
#include "io/led.h"
#include "util/mutex.h"
#include "util/util.h"

#define OSD_TIMEOUT_MILLIS 5000
#define USB_TIMEOUT_MILLIS 20000
static uint32_t wizard_timeout = OSD_TIMEOUT_MILLIS;
static std::atomic<bool> save_pending{false};
static_assert(std::atomic<bool>::is_always_lock_free);

//{max, min}
static float test_buffer[RX_ROLE_MAX][2];

static float role_raw_value(uint8_t role) {
  const rx_role_map_t *map = &profile.receiver.role_map[role];
  if (map->channel >= RX_CHANNEL_MAX) {
    return 0.0f;
  }
  return (float)state.rx_channels[map->channel] / (float)AUX_VALUE_MAX * 2.0f - 1.0f;
}

/*stick calibration wizard sequence notes
1. user selects start stick calibration sequence
2. From time 0s to time 5s - user is instructed to move sticks to all extents
3. From time 5s to time 10s - user is instructed to move sticks to all extents again so that they can be tested
4. If sticks test +/- 1% perfect - calibration passes and profile with scaling data saves.  wizard_phase enum will hold results that indicate STICK_WIZARD_CONFIRMED or STICK_WIZARD_TIMEOUT after the sequence.
*/
static void stick_wizard_capture() {
  for (uint8_t i = 0; i < RX_ROLE_MAX; i++) {
    const float value = role_raw_value(i);
    if (value > profile.receiver.role_map[i].max)
      profile.receiver.role_map[i].max = value;
    if (value < profile.receiver.role_map[i].min)
      profile.receiver.role_map[i].min = value;
  }
#ifndef VEHICLE_ROVER
  // Throttle is not spring-centered on multirotors or wings; keep its midpoint
  // halfway between the captured endpoints so idle maps to 0.0 instead of 0.5.
  profile.receiver.role_map[RX_ROLE_THROTTLE].center =
      0.5f * (profile.receiver.role_map[RX_ROLE_THROTTLE].min + profile.receiver.role_map[RX_ROLE_THROTTLE].max);
#endif
}

static void stick_wizard_reset_scale() {
  for (uint8_t i = 0; i < RX_ROLE_MAX; i++) {
    profile.receiver.role_map[i].min = -1.0f;
    profile.receiver.role_map[i].center = 0.0f;
    profile.receiver.role_map[i].max = 1.0f;
  }
}

static void stick_wizard_temp_scale() {
  for (uint8_t i = 0; i < RX_ROLE_MAX; i++) {
    profile.receiver.role_map[i].min = 1.0f;
    profile.receiver.role_map[i].center = role_raw_value(i);
    profile.receiver.role_map[i].max = -1.0f;
  }
}

static void stick_wizard_reset_test_buffer() {
  for (uint8_t i = 0; i < RX_ROLE_MAX; i++) {
    test_buffer[i][0] = -1.0f;
    test_buffer[i][1] = 1.0f;
  }
}

static bool stick_wizard_check_for_perfect_sticks() {
  // listen for the max stick values and update buffer
  for (uint8_t i = 0; i < RX_ROLE_MAX; i++) {
    const float value = role_raw_value(i);
    if (value > test_buffer[i][0])
      test_buffer[i][0] = value;
    if (value < test_buffer[i][1])
      test_buffer[i][1] = value;
  }

  // test the "4 corners key"
  uint8_t sum = 0;
  for (uint8_t i = 0; i < RX_ROLE_MAX; i++) {
    if (test_buffer[i][0] > 0.8f)
      sum += 1; // test the max
    if (test_buffer[i][1] < -0.8f)
      sum += 1; // test the min
  }

  if (sum == RX_ROLE_MAX * 2) {
    return true;
  }
  return false;
}

COLD_CODE static void rx_stick_calibration_wizard() {
  static uint32_t wizard_start_millis;

  if (flags.arm_state || flags.in_air) {
    stick_wizard_reset_scale();
    save_pending.store(false, std::memory_order_relaxed);
    flags.gestures_disabled = 0;
    state.stick_calibration_wizard = STICK_WIZARD_FAILED;
    return;
  }

  // take appropriate action based on the wizard phase
  switch (state.stick_calibration_wizard) {
  case STICK_WIZARD_INACTIVE:
  case STICK_WIZARD_SUCCESS:
  case STICK_WIZARD_FAILED:
    // idle. do nothing
    break;

  case STICK_WIZARD_START:
    wizard_start_millis = time_millis();
    flags.gestures_disabled = 1;

    stick_wizard_temp_scale();
    stick_wizard_reset_test_buffer();

    state.stick_calibration_wizard = STICK_WIZARD_CAPTURE_STICKS;
    break;

  case STICK_WIZARD_CAPTURE_STICKS:
    stick_wizard_capture();

    if (time_millis() - wizard_start_millis > wizard_timeout) {
      wizard_start_millis = time_millis();
      state.stick_calibration_wizard = STICK_WIZARD_WAIT_FOR_CONFIRM;
    }

    break;

  case STICK_WIZARD_WAIT_FOR_CONFIRM:
    if (stick_wizard_check_for_perfect_sticks()) {
      flags.gestures_disabled = 0;
      state.stick_calibration_wizard = STICK_WIZARD_CONFIRMED;
      save_pending.store(true, std::memory_order_relaxed);
    } else if (time_millis() - wizard_start_millis > wizard_timeout) {
      wizard_start_millis = time_millis();
      state.stick_calibration_wizard = STICK_WIZARD_TIMEOUT;
    }
    break;

  case STICK_WIZARD_CONFIRMED:
    // Ground maintenance persists the captured scaling and marks completion.
    break;

  case STICK_WIZARD_TIMEOUT:
    stick_wizard_reset_scale();
    save_pending.store(false, std::memory_order_relaxed);

    flags.gestures_disabled = 0;
    state.stick_calibration_wizard = STICK_WIZARD_FAILED;
    break;
  }
}

void rx_apply_stick_scale() {
  if (state.stick_calibration_wizard >= STICK_WIZARD_START) {
    rx_stick_calibration_wizard();
  }
}

void stick_wizard_start(bool from_usb) {
  if (flags.arm_state || flags.in_air)
    return;
  save_pending.store(false, std::memory_order_relaxed);
  wizard_timeout = from_usb ? USB_TIMEOUT_MILLIS : OSD_TIMEOUT_MILLIS;
  state.stick_calibration_wizard = STICK_WIZARD_START;
}

COLD_CODE void stick_wizard_save_update() {
  if (!save_pending.load(std::memory_order_relaxed))
    return;
  mutex_guard_t configuration(profile_mutex);
  if (flags.arm_state || flags.in_air || !save_pending.load(std::memory_order_relaxed))
    return;
  led_flash();
  flight_reset_runtime();
  flash_save();
  state.stick_calibration_wizard = STICK_WIZARD_SUCCESS;
  save_pending.store(false, std::memory_order_relaxed);
}
