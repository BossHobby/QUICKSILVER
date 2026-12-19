#include "driver/reset.h"

#include "core/project.h"
#include "io/simulator.h"

uint8_t system_reset_failloop = 0;

void system_reset() {
#ifdef SIMULATOR
  if (simulator_reset)
    simulator_reset();
#else
  NVIC_SystemReset();
#endif
}
