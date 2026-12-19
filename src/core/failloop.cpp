#include "core/failloop.h"

#include <FreeRTOS.h>
#include <task.h>

#include "control/control.h"
#include "core/project.h"
#include "driver/motor.h"
#include "driver/reset.h"
#include "driver/time.h"
#include "driver/usb.h"
#include "io/led.h"
#include "io/usb_configurator.h"

const char *failloop_string(failloop_t val) {
  switch (val) {
  case FAILLOOP_LOW_BATTERY:
    return "low battery at powerup - unused";
  case FAILLOOP_RADIO:
    return "radio chip not found";
  case FAILLOOP_GYRO:
    return "gyro not found";
  case FAILLOOP_FAULT:
    return "clock, intterrupts, systick";
  case FAILLOOP_LOOPTIME:
    return "loop time issue";
  case FAILLOOP_DMA:
    return "dma error";
  case FAILLOOP_SPI:
    return "spi error";
  case FAILLOOP_VEHICLE:
    return "vehicle type not supported by target";
  case FAILLOOP_OUTPUT:
    return "invalid servo PWM rate";
  case FAILLOOP_NO_TARGET:
    return "no target configured - connect configurator and load target";
  default:
    return "unknown error";
  }
}

void failloop(failloop_t val) {
#ifndef SIMULATOR
  // Interrupt and fault handlers run on the main stack, which is only sized
  // for interrupts, and mask the USB and SysTick interrupts this loop needs.
  // Reset instead; Flight enters the loop on its own stack after usb_init().
  if (__get_IPSR() != 0)
    system_reset_to_failloop(val);
#endif

  // Callers from the flash write path reach here with interrupts masked;
  // the blink pattern and USB fault log need SysTick and USB interrupts.
  __enable_irq();

  // A fatal worker error must prevent Flight from publishing further outputs.
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    vTaskSuspendAll();

  uint32_t blink_counter = 0;
  uint32_t blink_start = time_millis();

  while (1) {
    motor_set_all(MOTOR_OFF);

    state.failloop = val;

#ifdef SIMULATOR
    usb_drv_update(); // A websocket has no interrupts to report connections.
#endif
    if (flags.usb_active) {
      usb_configurator(true); // No task can release a mutex in fault mode.
    }

    if ((time_millis() - blink_start) >= 1000) {
      usb_quic_logf("failloop %s (%d)", failloop_string(val), val);
    }

    if (blink_counter < val) {
      if ((time_millis() - blink_start) < 500) {
        led_on(LEDALL);
      } else if ((time_millis() - blink_start) < 1000) {
        led_off(LEDALL);
      } else if ((time_millis() - blink_start) >= 1000) {
        blink_counter++;
        blink_start = time_millis();
      }
    } else if ((time_millis() - blink_start) >= 1000) {
      blink_counter = 0;
      blink_start = time_millis();
    }

    time_delay_us(100);
  }
}

void handle_fault() {
#if defined(RESET_ON_FAULT)
  system_reset_to_bootloader();
#endif

  failloop(FAILLOOP_FAULT);
}

extern "C" {
void HardFault_Handler() {
  handle_fault();
}
void MemManage_Handler() {
  handle_fault();
}
void BusFault_Handler() {
  handle_fault();
}
void UsageFault_Handler() {
  handle_fault();
}
void Default_Handler() {
  handle_fault();
}
}
