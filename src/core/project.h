#pragma once

#include "config/config.h"
#include "config/feature.h"

#include "driver/mcu/system.h"

#include "core/target.h"

// Fast RAM always holds the Flight stack (FAST_STACK). Data (FAST_RAM) joins it
// only with USE_FAST_DATA: G4 needs the room in its small CCM for code, and its
// other SRAM has no wait states either.
#ifdef USE_FAST_RAM
#define FAST_STACK __attribute__((section(".fast_ram"), aligned(4)))
#else
#define FAST_STACK
#endif

#ifdef USE_FAST_DATA
#define FAST_RAM FAST_STACK
#else
#define FAST_RAM
#endif

// Code that never runs in normal flight: configuration, maintenance, bench
// tests, turtle and failsafe handling. Kept out of line and optimized for size
// on every MCU, so it does not dilute the Flight loop's code; callers treat
// the branch as unlikely. Where only part of flash runs at full speed, it is
// placed in the slow part.
#ifdef USE_SLOW_FLASH
#define COLD_CODE __attribute__((section(".slow_flash"), cold, noinline))
#else
#define COLD_CODE __attribute__((cold, noinline))
#endif

// Code that runs every Flight pass. With USE_FAST_CODE it executes from
// zero-wait RAM: ITCM on F7, CCM on G4. Code inlined into a caller outside it
// runs from the caller's section, so tag the callers too. Work the loop only
// does sometimes goes in an untagged noinline function instead.
// RP2350 runs all code except COLD_CODE from SRAM.
#ifdef USE_FAST_CODE
#define HOT_CODE __attribute__((section(".fast_code")))
#else
#define HOT_CODE __attribute__((hot))
#endif

// HOT_CODE for the drivers and interrupts every Flight pass runs. Only G4 has
// the fast RAM for them: they would overflow the 16 KiB ITCM on F7.
#ifdef STM32G4
#define HOT_DRIVER_CODE HOT_CODE
#else
#define HOT_DRIVER_CODE
#endif

#if defined(USE_DMA_RAM) || defined(STM32F7)
// On H7 these live in D2 SRAM (uncached via MPU); on F7 the linker places
// them first in .bss inside uncached DTCM. The .bss prefix keeps the section
// NOBITS so it is zero-initialized and costs no flash.
#define DMA_RAM __attribute__((section(".bss.dma_ram"), aligned(32)))
#else
#define DMA_RAM
#endif
