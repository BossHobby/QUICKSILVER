#pragma once

#include <stdint.h>

// The set bits of a mask, lowest first: for (const uint32_t i : set_bits(mask)).
template <typename T>
struct set_bits_t {
  T mask;

  uint32_t operator*() const {
    return sizeof(T) > sizeof(uint32_t) ? __builtin_ctzll(mask) : __builtin_ctz(mask);
  }
  set_bits_t &operator++() {
    mask &= mask - 1;
    return *this;
  }
  bool operator!=(const set_bits_t &other) const { return mask != other.mask; }
  set_bits_t begin() const { return *this; }
  set_bits_t end() const { return {0}; }
};

template <typename T>
static inline auto set_bits(T mask) {
  return set_bits_t<decltype(mask | 0U)>{mask};
}
