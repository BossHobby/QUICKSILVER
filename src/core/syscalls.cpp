#include <sys/types.h>

#include <FreeRTOS.h>
#include <task.h>

#ifndef SIMULATOR

extern uint8_t _heap_start;
extern uint8_t _heap_end;

// newlib calls these around malloc/free from precompiled code only; without
// __used__ LTO drops them and links newlib's empty stubs. Every allocation
// happens after the scheduler starts.
extern "C" __attribute__((__used__)) void __malloc_lock(struct _reent *) {
  vTaskSuspendAll();
}

extern "C" __attribute__((__used__)) void __malloc_unlock(struct _reent *) {
  xTaskResumeAll();
}

extern "C" __attribute__((__used__)) void *_sbrk(ptrdiff_t incr) {
  static uint8_t *heap_end = &_heap_end;

  const uint8_t *prev_heap_end = heap_end;
  if ((heap_end + incr > &_heap_start)) {
    return (void *)-1;
  }
  heap_end += incr;

  return (void *)prev_heap_end;
}

#endif
