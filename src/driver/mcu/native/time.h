#pragma once

uint32_t time_cycles();
uint32_t time_micros();
uint32_t time_millis();

// Moves the live clock on, first thing in every tick.
void time_native_tick();
