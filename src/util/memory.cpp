#include <stddef.h>
#include <stdint.h>

// newlib-nano copies and clears one byte at a time, which the Flight loop and
// Blackbox notice. These move words once both pointers are aligned and never
// make an unaligned access, so they are safe on DMA memory. The RP2350 SDK
// brings its own.
#if !defined(SIMULATOR) && !defined(RP2350)

// Keeps GCC from turning the loops back into calls to themselves.
#define MEMORY_FUNCTION extern "C" __attribute__((used, optimize("no-tree-loop-distribute-patterns")))

MEMORY_FUNCTION void *memset(void *dest, int value, size_t size) {
  uint8_t *dst = (uint8_t *)dest;
  while (size && ((uintptr_t)dst & 3U)) {
    *dst++ = value;
    size--;
  }
  const uint32_t word = (uint8_t)value * 0x01010101U;
#pragma GCC unroll 4
  for (; size >= 4; size -= 4, dst += 4)
    *(uint32_t *)dst = word;
#pragma GCC unroll 1
  while (size--)
    *dst++ = value;
  return dest;
}

MEMORY_FUNCTION void *memcpy(void *__restrict dest, const void *__restrict source, size_t size) {
  uint8_t *dst = (uint8_t *)dest;
  const uint8_t *src = (const uint8_t *)source;
  if ((((uintptr_t)dst ^ (uintptr_t)src) & 3U) == 0) {
    while (size && ((uintptr_t)dst & 3U)) {
      *dst++ = *src++;
      size--;
    }
#pragma GCC unroll 4
    for (; size >= 4; size -= 4, dst += 4, src += 4)
      *(uint32_t *)dst = *(const uint32_t *)src;
  }
#pragma GCC unroll 1
  while (size--)
    *dst++ = *src++;
  return dest;
}

#endif
