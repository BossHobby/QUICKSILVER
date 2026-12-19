#pragma once

#include "driver/osd/osd.h"

static constexpr uint8_t SIMULATOR_OSD_COLS = 50;
static constexpr uint8_t SIMULATOR_OSD_ROWS = 18;

// Moves the simulated craft up to the present at the start of a Flight pass.
// Set before the scheduler starts; without it nothing feeds the sensors.
extern void (*simulator_step)();
void simulator_update();
// Restarts the simulated board. Without it a reset does nothing.
extern void (*simulator_reset)();

bool simulator_rx_check();

void simulator_osd_init();
bool simulator_osd_is_ready();
void simulator_osd_intro();

bool simulator_osd_clear_async();

uint32_t simulator_osd_can_fit();
bool simulator_osd_push_string(uint8_t attr, uint8_t x, uint8_t y, const uint8_t *data, uint8_t size);
bool simulator_osd_flush();