#include "blackbox_device_sdcard.h"

#ifdef USE_BLACKBOX

#include <FreeRTOS.h>
#include <string.h>
#include <task.h>

#include "core/project.h"
#include "driver/blackbox/sdcard.h"

#define FLUSH_INTERVAL 8
#define FILES_SECTOR_OFFSET 1
#define PAGE_SIZE SDCARD_PAGE_SIZE

static_assert(sizeof(blackbox_device_header_t) <= PAGE_SIZE, "the directory is written as a single block");

typedef enum {
  STATE_DETECT,
  STATE_IDLE,

  STATE_START_WRITE,
  STATE_FILL_WRITE_BUFFER,
  STATE_CONTINUE_WRITE,
  STATE_FINISH_WRITE,

  STATE_READ_HEADER,

  STATE_ERASE_HEADER,
  STATE_WRITE_HEADER,
} sdcard_device_state_t;

static sdcard_device_state_t state = STATE_DETECT;
static bool flush_pending = false;
static uint32_t write_count = 0;

void blackbox_device_sdcard_init() {
  sdcard_init();

  state = STATE_DETECT;
  flush_pending = false;
  write_count = 0;
}

bool blackbox_device_sdcard_update(TickType_t &wait) {
  static uint32_t offset = 0;
  static uint32_t write_size = PAGE_SIZE;

  const sdcard_status_t sdcard_status = sdcard_update(&wait);
  if (sdcard_status == SDCARD_ERROR) {
    return false;
  }

sdcard_do_more:
  switch (state) {
  case STATE_DETECT: {
    if (sdcard_status != SDCARD_IDLE)
      return false;
    state = STATE_READ_HEADER;
    wait = 0;
    sdcard_get_bounds(&blackbox_bounds);
    blackbox_bounds.use_4byte_addresses = false;
    return false;
  }

  case STATE_READ_HEADER: {
    if (sdcard_read_pages(blackbox_write_buffer, 0, 1)) {
      memcpy((uint8_t *)&blackbox_device_header, blackbox_write_buffer, sizeof(blackbox_device_header_t));

      if (blackbox_device_header.magic != BLACKBOX_HEADER_MAGIC ||
          blackbox_device_header.file_num > BLACKBOX_DEVICE_MAX_FILES) {
        blackbox_device_header.magic = BLACKBOX_HEADER_MAGIC;
        blackbox_device_header.file_num = 0;

        state = STATE_ERASE_HEADER;
        wait = 0;
        return false;
      }

      state = STATE_IDLE;
      goto sdcard_do_more;
    }
    return false;
  }

  case STATE_IDLE: {
    const uint32_t to_write = ring_buffer_available(&blackbox_encode_buffer);
    if (to_write >= PAGE_SIZE) {
      state = STATE_START_WRITE;
      goto sdcard_do_more;
    }
    if (flush_pending && to_write > 0) {
      state = STATE_START_WRITE;
      goto sdcard_do_more;
    }
    if (flush_pending) {
      state = STATE_ERASE_HEADER;
      flush_pending = false;
      goto sdcard_do_more;
    }
    wait = portMAX_DELAY;
    break;
  }

  case STATE_START_WRITE: {
    const uint32_t byte_offset = blackbox_current_file()->start + blackbox_current_file()->size;
    if (byte_offset >= blackbox_bounds.total_size) {
      if (flush_pending) {
        // Match flash: discard unwritable bytes before committing the directory.
        ring_buffer_clear(&blackbox_encode_buffer);
      }
      state = flush_pending ? STATE_ERASE_HEADER : STATE_IDLE;
      flush_pending = false;
      wait = state == STATE_IDLE ? portMAX_DELAY : 0;
      break;
    }

    offset = byte_offset / PAGE_SIZE;
    if (sdcard_write_pages_start(offset, FLUSH_INTERVAL)) {
      write_count = 0;
      state = STATE_FILL_WRITE_BUFFER;
    }
    break;
  }

  case STATE_FILL_WRITE_BUFFER: {
    const uint32_t to_write = ring_buffer_available(&blackbox_encode_buffer);
    const uint32_t byte_offset = blackbox_current_file()->start + blackbox_current_file()->size;
    if (byte_offset >= blackbox_bounds.total_size) {
      state = STATE_FINISH_WRITE;
      goto sdcard_do_more;
    }

    write_size = MIN(PAGE_SIZE, blackbox_bounds.total_size - byte_offset);
    if (to_write < PAGE_SIZE) {
      if (!flush_pending) {
        wait = portMAX_DELAY;
        break;
      }
      if (to_write == 0) {
        state = STATE_FINISH_WRITE;
        goto sdcard_do_more;
      }
      write_size = MIN(write_size, to_write);
    }

    if (ring_buffer_read_multi(&blackbox_encode_buffer, blackbox_write_buffer, write_size) != write_size) {
      break;
    }
    if (write_size < PAGE_SIZE) {
      memset(blackbox_write_buffer + write_size, 0, PAGE_SIZE - write_size);
    }
    state = STATE_CONTINUE_WRITE;
    wait = 0;
    break;
  }

  case STATE_CONTINUE_WRITE: {
    if (sdcard_write_pages_continue(blackbox_write_buffer)) {
      blackbox_current_file()->size += write_size;

      write_count++;
      if (write_count == FLUSH_INTERVAL) {
        state = STATE_FINISH_WRITE;
      } else {
        state = STATE_FILL_WRITE_BUFFER;
      }
      wait = 0;
    }
    break;
  }

  case STATE_FINISH_WRITE: {
    if (sdcard_write_pages_finish()) {
      write_count = 0;
      state = STATE_IDLE;
      wait = 0;
    }
    break;
  }

  case STATE_ERASE_HEADER: {
    memcpy(blackbox_write_buffer, (uint8_t *)&blackbox_device_header, sizeof(blackbox_device_header_t));
    state = STATE_WRITE_HEADER;
    wait = 0;
    return false;
  }

  case STATE_WRITE_HEADER: {
    if (sdcard_write_page(blackbox_write_buffer, 0)) {
      flush_pending = false;
      state = STATE_IDLE;
      wait = 0;
    }
    return false;
  }
  }

  return true;
}

void blackbox_device_sdcard_reset() {
  state = STATE_ERASE_HEADER;
  flush_pending = false;
  write_count = 0;
}

uint32_t blackbox_device_sdcard_usage() {
  if (blackbox_device_header.file_num == 0) {
    return FILES_SECTOR_OFFSET * PAGE_SIZE;
  }
  return blackbox_current_file()->start + blackbox_current_file()->size;
}

void blackbox_device_sdcard_stop() {
  flush_pending = true;
}

void blackbox_device_sdcard_start() {
  // Commit the directory only after flushing the completed recording.
  state = STATE_IDLE;
  flush_pending = false;
  write_count = 0;
}

bool blackbox_device_sdcard_ready() {
  return state == STATE_IDLE && !flush_pending;
}

bool blackbox_device_sdcard_write(const uint8_t *buffer, const uint16_t size) {
  if (size > ring_buffer_free(&blackbox_encode_buffer)) {
    return false;
  }

  return ring_buffer_write_multi(&blackbox_encode_buffer, buffer, size) == size;
}

void blackbox_device_sdcard_read(const uint32_t file_index, const uint32_t offset, uint8_t *buffer, const uint32_t size) {
  if (file_index >= blackbox_device_header.file_num || file_index >= BLACKBOX_DEVICE_MAX_FILES) {
    return;
  }
  const blackbox_device_file_t *file = &blackbox_device_header.files[file_index];

  const uint32_t sector_offset = (file->start + offset) / PAGE_SIZE;
  const uint32_t sectors = size / PAGE_SIZE + (size % PAGE_SIZE ? 1 : 0);

  const uint32_t start = time_millis();
  while (time_millis() - start < 1000) {
    if (sdcard_update() == SDCARD_ERROR)
      break;
    if (sdcard_read_pages(buffer, sector_offset, sectors)) {
      break;
    }
    taskYIELD();
  }
}

blackbox_device_vtable_t blackbox_device_sdcard = {
    .init = blackbox_device_sdcard_init,
    .update = blackbox_device_sdcard_update,
    .reset = blackbox_device_sdcard_reset,

    .start = blackbox_device_sdcard_start,
    .stop = blackbox_device_sdcard_stop,

    .usage = blackbox_device_sdcard_usage,
    .ready = blackbox_device_sdcard_ready,

    .read = blackbox_device_sdcard_read,
    .write = blackbox_device_sdcard_write,
};

#endif
