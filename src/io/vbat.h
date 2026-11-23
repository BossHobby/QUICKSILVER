#pragma once

#include <FreeRTOS.h>

#include "core/profile.h"

// Per-cell voltages of a battery chemistry.
struct battery_cell_t {
  // Divides the pack voltage into a cell count. Above a fully charged cell, so
  // a full pack never counts an extra cell, and as close to it as calibration
  // allows, so a discharged pack keeps its last cell for as long as possible.
  float detect_max;
  // Cell voltage at which the PID output applies as tuned: the middle of the
  // loaded working range.
  float comp_reference;
  // Lowest cell voltage the PID compensation follows, capping the boost near
  // 1.33; below it a wrong reading cannot move the gains further.
  float comp_min;
};

static constexpr battery_cell_t BATTERY_CELLS[BATTERY_CHEMISTRY_MAX] = {
    // LiPo keeps the HV divisor: 1S HV packs commonly fly on the default.
    [BATTERY_CHEMISTRY_LIPO] = {.detect_max = 4.4f, .comp_reference = 3.85f, .comp_min = 2.9f},
    [BATTERY_CHEMISTRY_LIHV] = {.detect_max = 4.4f, .comp_reference = 3.95f, .comp_min = 3.0f},
    // Li-ion charges to 4.2 V and works down to lower loaded voltages.
    [BATTERY_CHEMISTRY_LIION] = {.detect_max = 4.25f, .comp_reference = 3.5f, .comp_min = 2.65f},
};

// The configured chemistry's cell voltages; an out of range setting reads as LiPo.
static inline const battery_cell_t &vbat_cell() {
  extern profile_t profile;
  const uint8_t chemistry = profile.voltage.chemistry;
  return BATTERY_CELLS[chemistry < BATTERY_CHEMISTRY_MAX ? chemistry : BATTERY_CHEMISTRY_LIPO];
}

void vbat_init();
// Runs the measurement pass when due and reports the next service deadline in
// ticks; portMAX_DELAY is never returned (fixed cadence).
TickType_t vbat_calc();
