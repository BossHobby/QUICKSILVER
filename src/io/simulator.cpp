#include "io/simulator.h"

#ifdef SIMULATOR

#include <atomic>
#include <string.h>

#include "control/control.h"
#include "core/tasks.h"

float simulator_motor_values[MOTOR_PIN_MAX];
void (*simulator_step)();
void (*simulator_reset)();

static uint8_t osd[SIMULATOR_OSD_COLS * SIMULATOR_OSD_ROWS];

static std::atomic<bool> rc_updated = false;

// Feed tests may run before the IO worker exists; only wake it once started.
static void simulator_rx_notify() {
  if (threads[THREAD_IO].handle != nullptr) {
    xTaskNotify(threads[THREAD_IO].handle, IO_WORK_RX, eSetBits);
  }
}

void simulator_update() {
  if (simulator_step)
    simulator_step();
}

bool simulator_rx_check() {
  return rc_updated.exchange(false);
}

bool simulator_osd_is_ready() {
  return true;
}

void simulator_osd_intro() {
  simulator_osd_clear_async();

  uint8_t buffer[24];
  for (uint8_t row = 0; row < 4; row++) {
    uint8_t start = 160 + row * 24;
    for (uint8_t i = 0; i < 24; i++) {
      buffer[i] = start + i;
    }
    simulator_osd_push_string(OSD_ATTR_TEXT, (SIMULATOR_OSD_COLS / 2) - 12, (SIMULATOR_OSD_ROWS / 2) - 2 + row, buffer, 24);
  }

  simulator_update();
}

bool simulator_osd_clear_async() {
  memset(osd, ' ', sizeof(osd));
  return 1;
}

uint32_t simulator_osd_can_fit() {
  return 255;
}

void simulator_rx_test_frame(const uint16_t *channels) {
  memcpy(rx_channels, channels, sizeof(rx_channels));
  rc_updated = true;
  simulator_rx_notify();
}

#ifdef PIO_UNIT_TESTING
static uint32_t osd_test_pushes;
static bool osd_test_reject;
void simulator_osd_test_reset(bool reject) {
  osd_test_pushes = 0;
  osd_test_reject = reject;
}
uint32_t simulator_osd_test_push_count() { return osd_test_pushes; }
uint8_t simulator_osd_test_char(uint8_t x, uint8_t y) { return osd[y * SIMULATOR_OSD_COLS + x]; }
#endif

bool simulator_osd_push_string(uint8_t attr, uint8_t x, uint8_t y, const uint8_t *data, uint8_t size) {
#ifdef PIO_UNIT_TESTING
  osd_test_pushes++;
  if (osd_test_reject)
    return false;
#endif
  for (uint32_t i = 0; i < size; i++) {
    osd[y * SIMULATOR_OSD_COLS + x + i] = data[i];
  }
  return true;
}

bool simulator_osd_flush() {
  return true;
}
#else

void simulator_update() {}

#endif
