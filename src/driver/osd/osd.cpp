#include "driver/osd/osd.h"

#include <math.h>
#include <string.h>
#include <strings.h>

#include "core/profile.h"
#include "core/tasks.h"
#include "driver/osd/displayport.h"
#include "driver/osd/max7456.h"
#include "driver/osd/video_osd.h"
#include "io/simulator.h"
#include "util/cbor_helper.h"
#include "util/util.h"

#define MAX_DISPLAY_SIZE (HD_COLS_MAX * HD_ROWS_MAX)

static osd_segment_t osd_seg;
static osd_device_t osd_device = OSD_DEVICE_NONE;

static osd_char_t display[MAX_DISPLAY_SIZE];
static uint64_t display_dirty_rows[HD_ROWS_MAX];
static bool display_has_dirty = false;
static uint8_t display_row;

osd_screen_t osd_screen = {
    .connected = 0,
    .cols = DISPLAYPORT_COLS,
    .rows = DISPLAYPORT_ROWS,
};

// Half the soft blink period: 2 Hz, as Betaflight blinks.
#define BLINK_HALF_PERIOD_MS 250

static bool blink_phase = false;

// MAX7456 blinks in hardware; the others redraw blinking characters.
static bool osd_soft_blink() {
  return osd_device == OSD_DEVICE_DISPLAYPORT || osd_device == OSD_DEVICE_VIDEO;
}

void osd_device_init() {
#ifdef USE_DIGITAL_VTX
  if (profile.serial.digital_vtx != SERIAL_PORT_INVALID) {
    target_set_feature(FEATURE_OSD);
    osd_device = OSD_DEVICE_DISPLAYPORT;
    displayport_init();
  }
#endif
#ifdef USE_MAX7456
  else if (target_spi_device_valid(&target.osd) && max7456_init()) {
    target_set_feature(FEATURE_OSD);
    osd_device = OSD_DEVICE_MAX7456;
    osd_screen.cols = MAX7456_COLS;
    osd_screen.rows = MAX7456_ROWS;
  } else
#endif
#ifdef USE_VIDEO_OSD
  if (target_video_osd_valid(&target.video_osd) && video_osd_init()) {
    target_set_feature(FEATURE_OSD);
    osd_device = OSD_DEVICE_VIDEO;
    osd_screen.cols = SD_COLS;
    osd_screen.rows = SD_ROWS;
  } else
#endif
#ifdef SIMULATOR
  {
    target_set_feature(FEATURE_OSD);
    osd_device = OSD_DEVICE_SIMULATOR;
    osd_screen.cols = SIMULATOR_OSD_COLS;
    osd_screen.rows = SIMULATOR_OSD_ROWS;
  }
#else
  {
    target_reset_feature(FEATURE_OSD);
  }
#endif
}

void osd_intro() {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    max7456_intro();
    break;
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    video_osd_intro();
    break;
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    displayport_intro();
    break;
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    simulator_osd_intro();
    break;
#endif
  default:
    break;
  }
}

void osd_clear() {
  while (!osd_clear_async())
    ;
}

static bool osd_device_clear_async() {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    if (!max7456_clear_async()) {
      return false;
    }
    break;
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    if (!video_osd_clear_async()) {
      return false;
    }
    break;
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    if (!displayport_clear_async()) {
      return false;
    }
    break;
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    if (!simulator_osd_clear_async()) {
      return false;
    }
    break;
#endif
  default:
    break;
  }

  return true;
}

static bool osd_mark_dirty() {
  static uint8_t state = 0;

  switch (state) {
  case 0:
    if (!osd_device_clear_async()) {
      return false;
    }
    state++;
    // FALLTHROUGH

  default: {
    // Process rows to mark non-space characters as dirty
    osd_char_t *ptr = display;
    for (uint8_t row = 0; row < osd_screen.rows; row++) {
      uint64_t dirty_mask = 0;
      for (uint8_t col = 0; col < osd_screen.cols; col++, ptr++) {
        if (ptr->val != ' ') {
          dirty_mask |= (1ULL << col);
        }
      }
      display_dirty_rows[row] = dirty_mask;
      if (dirty_mask) {
        display_has_dirty = true;
      }
    }
    state = 0;
    return true;
  }
  }
}

static bool osd_mark_blink_dirty() {
  osd_char_t *ptr = display;
  for (uint8_t row = 0; row < osd_screen.rows; row++) {
    uint64_t blink_mask = 0;
    for (uint8_t col = 0; col < osd_screen.cols; col++, ptr++) {
      if ((ptr->attr & OSD_ATTR_BLINK) && ptr->val != ' ') {
        blink_mask |= (1ULL << col);
      }
    }
    if (blink_mask) {
      display_dirty_rows[row] |= blink_mask;
      display_has_dirty = true;
    }
  }
  return true;
}

bool osd_clear_async() {
  static uint8_t state = 0;

  switch (state) {
  case 0:
    for (uint32_t i = 0; i < (MAX_DISPLAY_SIZE / 2); i++) {
      ((uint32_t *)display)[i] = ((0x20 << 16) | 0x20);
    }
    display_row = 0;
    memset(display_dirty_rows, 0, sizeof(display_dirty_rows));
    display_has_dirty = false;
    state++;
    return false;

  default:
    if (!osd_device_clear_async()) {
      return false;
    }
    state = 0;
    return true;
  }
}

// The buffer cell for a layout position, or NULL off the screen.
static osd_char_t *osd_display_cell(uint8_t x, uint8_t &y) {
  if (x >= osd_screen.cols || y >= osd_layout_rows()) {
    return NULL;
  }

  // NTSC has fewer lines; move the bottom of the SD layout up. Folding in the
  // buffer keeps it in sync with the screen where two layout rows share a line.
  if (osd_screen.rows < osd_layout_rows() && y > 12) {
    y = y - 2 < osd_screen.rows ? y - 2 : osd_screen.rows - 1;
  }

  return &display[y * osd_screen.cols + x];
}

static void osd_display_set(uint8_t x, uint8_t y, uint8_t attr, uint8_t val) {
  osd_char_t *const c = osd_display_cell(x, y);
  if (c == NULL) {
    return;
  }
  if (c->val == val && c->attr == attr) {
    return;
  }

  c->attr = attr;
  c->val = val;

  display_dirty_rows[y] |= (1ULL << x);
  display_has_dirty = true;
}

uint8_t osd_read_char(uint8_t x, uint8_t y) {
  const osd_char_t *const c = osd_display_cell(x, y);
  return c == NULL ? 0 : c->val;
}

void osd_display_refresh() {
  for (uint8_t y = 0; y < osd_screen.rows; y++) {
    for (uint8_t x = 0; x < osd_screen.cols; x++) {
      osd_display_set(x, y, 0, ' ');
    }
  }
}

static void osd_set_canvas(uint8_t cols, uint8_t rows) {
  if (cols == osd_screen.cols && rows == osd_screen.rows) {
    return;
  }

  // The buffer is laid out by the old width; drop it and let the caller's
  // screen clear repaint everything on the new grid.
  osd_screen.cols = cols;
  osd_screen.rows = rows;
  for (uint32_t i = 0; i < MAX_DISPLAY_SIZE; i++) {
    display[i] = {' ', 0};
  }
  memset(display_dirty_rows, 0, sizeof(display_dirty_rows));
  display_has_dirty = false;
  display_row = 0;
}

void osd_check_screen() {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456: {
    // the chip idles in NTSC mode without a camera
    const uint8_t rows = max7456_check_rows();
    osd_screen.connected = rows != 0;
    osd_set_canvas(SD_COLS, rows ? rows : SD_ROWS_NTSC);
    break;
  }
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO: {
    // Without a camera the generated sync free-runs a PAL frame.
    const uint8_t rows = video_osd_check_rows();
    osd_screen.connected = rows != 0;
    osd_set_canvas(SD_COLS, rows ? rows : SD_ROWS);
    break;
  }
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    osd_screen.connected = displayport_status.connected;
    osd_set_canvas(displayport_status.cols, displayport_status.rows);
    break;
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    osd_screen.connected = 1;
    osd_set_canvas(SIMULATOR_OSD_COLS, SIMULATOR_OSD_ROWS);
    break;
#endif
  default:
    break;
  }
}

void osd_start(uint8_t attr, uint8_t x, uint8_t y) {
  osd_seg.attr = attr;
  osd_seg.x = x;
  osd_seg.y = y;
  osd_seg.offset = 0;
}

void osd_write_char(const char val) {
  osd_display_set(osd_seg.x + osd_seg.offset, osd_seg.y, osd_seg.attr, val);
  osd_seg.offset += 1;
}

void osd_write_data(const uint8_t *buffer, uint8_t size) {
  for (uint8_t i = 0; i < size; i++)
    osd_write_char(buffer[i]);
}

static uint32_t osd_can_fit() {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    return max7456_can_fit();
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    return video_osd_can_fit();
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    return displayport_can_fit();
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    return simulator_osd_can_fit();
#endif
  default:
    return false;
  }
}

static bool osd_push_string(uint8_t attr, uint8_t x, uint8_t y, const uint8_t *data, uint8_t size) {
  if (size == 0) {
    return true;
  }

  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    return max7456_push_string(attr, x, y, data, size);
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    return video_osd_push_string(attr, x, y, data, size);
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    return displayport_push_string(attr, x, y, data, size);
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    return simulator_osd_push_string(attr, x, y, data, size);
#endif
  default:
    return false;
  }
}

static bool osd_flush() {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    return max7456_flush();
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    return video_osd_flush();
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    return displayport_flush();
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    return simulator_osd_flush();
#endif
  default:
    return false;
  }
}

typedef enum {
  DISPLAY_DONE,    // everything sent and flushed
  DISPLAY_PUSHED,  // sent a string, or flushed with rows marked meanwhile
  DISPLAY_BLOCKED, // the device cannot take more yet
} osd_display_result_t;

static osd_display_result_t osd_update_display() {
  static uint8_t string[HD_COLS_MAX];

  if (!display_has_dirty) {
    display_row = 0;
    return DISPLAY_DONE;
  }

  while (display_row < osd_screen.rows && display_dirty_rows[display_row] == 0) {
    display_row++;
  }
  if (display_row >= osd_screen.rows) {
    if (!osd_flush())
      return DISPLAY_BLOCKED;
    display_row = 0;
    // A blink edge during the transfer can mark rows the scan already passed.
    for (uint8_t row = 0; row < osd_screen.rows; row++) {
      if (display_dirty_rows[row])
        return DISPLAY_PUSHED;
    }
    display_has_dirty = false;
    return DISPLAY_DONE;
  }

  const uint32_t max_chars = MIN(osd_can_fit(), sizeof(string));
  if (max_chars == 0)
    return DISPLAY_BLOCKED;

  const osd_char_t *row_start = &display[display_row * osd_screen.cols];
  uint64_t dirty_mask = display_dirty_rows[display_row];
  uint8_t col = __builtin_ctzll(dirty_mask);
  const uint8_t start = col;
  const uint8_t attr = row_start[col].attr;
  const bool do_blink = osd_soft_blink() && (attr & OSD_ATTR_BLINK) && !blink_phase;
  uint8_t size = 0;

  // A new string costs 8 bytes on MAX7456 (2 bytes per character), or 10
  // on DisplayPort. Bridge only cheaper gaps, without crossing attributes.
  const uint8_t max_gap = osd_device == OSD_DEVICE_MAX7456 ? 3 : 9;
  while (col < osd_screen.cols && size < max_chars && row_start[col].attr == attr) {
    if (!(dirty_mask & (1ULL << col))) {
      if (!dirty_mask)
        break;
      const uint8_t next = __builtin_ctzll(dirty_mask);
      const uint32_t gap = next - col;
      if (gap > max_gap || size + gap >= max_chars)
        break;
      bool same_attr = true;
      for (uint8_t x = col; x <= next; x++) {
        if (row_start[x].attr != attr) {
          same_attr = false;
          break;
        }
      }
      if (!same_attr)
        break;
      while (col < next) {
        string[size++] = do_blink ? ' ' : row_start[col].val;
        col++;
      }
    }
    string[size++] = do_blink ? ' ' : row_start[col].val;
    dirty_mask &= ~(1ULL << col);
    col++;
  }

  // Leave every character dirty on failure so the whole string can be retried.
  if (!osd_push_string(attr, start, display_row, string, size))
    return DISPLAY_BLOCKED;

  display_dirty_rows[display_row] = dirty_mask;
  return DISPLAY_PUSHED;
}

void osd_notify_from_isr(void *) {
  const TaskHandle_t handle = threads[THREAD_OSD].handle;
  if (handle == nullptr)
    return; // Intro transfers run before OSD starts.
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(handle, &wake);
  portYIELD_FROM_ISR(wake);
}

bool osd_is_ready(TickType_t *wait) {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    return max7456_is_ready();
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    return video_osd_is_ready();
#endif
#ifdef USE_DIGITAL_VTX
  case OSD_DEVICE_DISPLAYPORT:
    return displayport_is_ready(wait);
#endif
#ifdef SIMULATOR
  case OSD_DEVICE_SIMULATOR:
    return simulator_osd_is_ready();
#endif
  default:
    return false;
  }
}

bool osd_update(TickType_t *wait) {
  if (osd_soft_blink()) {
    // The phase follows the clock rather than the last toggle, and flips even
    // while a transfer is pending, so edges stay evenly spaced however long
    // the transfers between them take.
    const uint32_t now = time_millis();
    const bool phase = (now / BLINK_HALF_PERIOD_MS) & 1;
    if (phase != blink_phase) {
      blink_phase = phase;
      osd_mark_blink_dirty();
    }
    if (wait) {
      *wait = MIN(*wait, pdMS_TO_TICKS(BLINK_HALF_PERIOD_MS - now % BLINK_HALF_PERIOD_MS));
    }
  }

  if (display_has_dirty) {
    // Hand the device all it can take on every wake, so its transfer never
    // idles waiting for the next pass of this thread.
    while (osd_update_display() == DISPLAY_PUSHED)
      ;
    return false;
  }

  // Periodic refresh for displayport devices
  bool can_render = true;

  // DisplayPort receivers can drop state; repaint everything periodically.
  if (osd_device == OSD_DEVICE_DISPLAYPORT) {
    const uint32_t now = time_millis();

    static uint32_t last_redraw = 0;
    if (now - last_redraw > 5000) {
      if (osd_mark_dirty()) {
        last_redraw = now;
        can_render = false;
      }
    }
    if (wait) {
      *wait = MIN(*wait, pdMS_TO_TICKS(5001 - MIN(now - last_redraw, 5001U)));
    }
  }

  return can_render;
}

void osd_read_character(uint8_t addr, uint8_t *out, const uint8_t size) {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    return max7456_read_character(addr, out, size);
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    return video_osd_read_character(addr, out, size);
#endif
  default:
    memset(out, 0, size);
    break;
  }
}

void osd_write_character(uint8_t addr, const uint8_t *in, const uint8_t size) {
  switch (osd_device) {
#ifdef USE_MAX7456
  case OSD_DEVICE_MAX7456:
    return max7456_write_character(addr, in, size);
#endif
#ifdef USE_VIDEO_OSD
  case OSD_DEVICE_VIDEO:
    return video_osd_write_character(addr, in, size);
#endif
  default:
    break;
  }
}

void osd_write_str(const char *buffer) {
  osd_write_data((const uint8_t *)buffer, strlen(buffer));
}

void osd_write_uint(uint32_t val, uint8_t width) {
  uint8_t buf[width];

  for (uint8_t i = 0; i < width; i++) {
    if (val != 0 || i == 0) {
      buf[width - i - 1] = '0' + (val % 10);
      val /= 10;
    } else {
      buf[width - i - 1] = ' ';
    }
  }

  osd_write_data(buf, width);
}

void osd_write_int(int32_t val, uint8_t width) {
  if (val >= 0) {
    osd_write_uint(val, width);
    return;
  }

  uint8_t actual_width = 0;
  uint8_t buf[width];

  val = -val;

  for (uint8_t i = 0; i < width; i++) {
    if (val != 0) {
      buf[width - i - 1] = '0' + (val % 10);
      val /= 10;
      actual_width++;
    } else {
      buf[width - i - 1] = ' ';
    }
  }

  // The sign takes the column left of the digits; when it has none, the
  // value is cut to its low digits.
  if (actual_width < width) {
    buf[width - actual_width - 1] = '-';
  }

  osd_write_data(buf, width);
}

void osd_write_float(float val, uint8_t width, uint8_t precision) {
  if (width == 0) {
    return;
  }
  if (!isfinite(val)) {
    val = 0.0f;
  }
  const float abs_val = fabsf(val);

  // Reserve columns for the decimal point, integer digits, and minus sign.
  uint8_t reserved = val < 0.0f ? 2 : 1;
  uint32_t value = (uint32_t)abs_val;
  do {
    value /= 10;
    reserved++;
  } while (value);
  if (reserved > width) {
    precision = 0;
  } else {
    precision = constrain(width - reserved, 0, precision);
  }

  uint8_t buf[32];
  uint8_t actual_width = 0;
  value = (uint32_t)(abs_val * ipow(10, precision));
  for (uint8_t i = 0; i < precision; i++) {
    buf[width - i - 1] = '0' + (value % 10);
    value /= 10;
    actual_width++;
  }
  if (precision > 0) {
    buf[width - precision - 1] = '.';
    actual_width++;
  }

  const uint8_t start = actual_width;
  for (uint8_t i = start; i < width; i++) {
    if (value != 0 || i == start) {
      buf[width - i - 1] = '0' + (value % 10);
      value /= 10;
      actual_width++;
    } else {
      buf[width - i - 1] = ' ';
    }
  }

  if (val < 0.0f && actual_width < width) {
    buf[width - actual_width - 1] = '-';
  }

  osd_write_data(buf, width);
}

#define MEMBER CBOR_ENCODE_MEMBER
#define START_STRUCT CBOR_START_STRUCT_ENCODER
#define END_STRUCT CBOR_END_STRUCT_ENCODER
OSD_SCREEN_MEMBERS
#undef MEMBER
#undef START_STRUCT
#undef END_STRUCT
