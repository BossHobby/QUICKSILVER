#include "io/led.h"

#include "control/control.h"
#include "core/project.h"
#include "driver/gpio.h"
#include "driver/time.h"
#include "util/util.h"

#define LED_FLASH -1

static int32_t blink_count = 0;

void led_init() {
  gpio_config_t init;
  init.mode = GPIO_OUTPUT;
  init.output = GPIO_PUSHPULL;
  init.pull = GPIO_NO_PULL;
  init.drive = GPIO_DRIVE_HIGH;

  for (uint8_t i = 0; i < LED_MAX; i++) {
    const target_led_t led = target.leds[i];
    if (led.pin == PIN_NONE) {
      continue;
    }

    gpio_pin_init(led.pin, init);
    if (led.invert) {
      gpio_pin_set(led.pin);
    } else {
      gpio_pin_reset(led.pin);
    }
  }
}

void led_on(uint8_t val) {
  for (uint8_t i = 0; i < LED_MAX; i++) {
    if ((val & (i + 1)) == 0) {
      continue;
    }

    const target_led_t led = target.leds[i];
    if (led.pin == PIN_NONE) {
      continue;
    }

    if (led.invert) {
      gpio_pin_reset(led.pin);
    } else {
      gpio_pin_set(led.pin);
    }
  }
}

void led_off(uint8_t val) {
  for (uint8_t i = 0; i < LED_MAX; i++) {
    if ((val & (i + 1)) == 0) {
      continue;
    }

    const target_led_t led = target.leds[i];
    if (led.pin == PIN_NONE) {
      continue;
    }

    if (led.invert) {
      gpio_pin_set(led.pin);
    } else {
      gpio_pin_reset(led.pin);
    }
  }
}

// delta- sigma first order modulator.
void led_pwm(float desired_brightness, float looptime) {
  static uint32_t last_time = 0;
  const uint32_t time = time_micros();
  const uint32_t ledtime = time - last_time;
  last_time = time;

  static float ds_integrator = 0;
  ds_integrator = constrain(ds_integrator, -2, 2);

  static float last_brightness = 0;
  ds_integrator += (desired_brightness - last_brightness) * ledtime * (1.0f / looptime);

  if (ds_integrator > 0.49f) {
    led_on(LEDALL);
    last_brightness = 1.0f;
  } else {
    led_off(LEDALL);
    last_brightness = 0;
  }
}

// duty 0-31
static void led_flash_duty(uint32_t period_ms, uint8_t duty) {
  const uint32_t period = period_ms * 1000;
  const uint32_t divider = (period * duty) >> 5;
  if (time_micros() % period > divider) {
    led_on(LEDALL);
  } else {
    led_off(LEDALL);
  }
}

void led_flash() {
  blink_count = LED_FLASH;
}

void led_blink(uint8_t count) {
  blink_count = count;
}

#define LED_UPDATE_PERIOD_US 10000

TickType_t led_update() {
  static uint32_t last_update_us = 0;
  const uint32_t now = time_micros();
  if (now - last_update_us < LED_UPDATE_PERIOD_US) {
    return pdMS_TO_TICKS((LED_UPDATE_PERIOD_US - (now - last_update_us) + 999) / 1000);
  }
  last_update_us = now;

  const TickType_t deadline = pdMS_TO_TICKS(LED_UPDATE_PERIOD_US / 1000);

  if (flags.lowbatt) {
    led_flash_duty(500, 16);
    return deadline;
  }

  if (flags.rx_mode == RXMODE_BIND) {
    led_flash_duty(100, 24);
    return deadline;
  }

  if (flags.failsafe) {
    led_flash_duty(500, 30);
    return deadline;
  }

  if (flags.arm_request && flags.arming_disabled_flags != ARMING_DISABLED_NONE) {
    led_flash_duty(100, 8);
    return deadline;
  }

  static uint32_t last_time = 0;

  if (blink_count == LED_FLASH) {
    if (!last_time)
      last_time = time_micros();
    if (time_micros() - last_time > 500000) {
      blink_count = 0;
      last_time = 0;
    }
    led_flash_duty(100, 8);
    return deadline;
  }

  if (blink_count) {
    uint32_t time = time_micros();
    if (!last_time) {
      last_time = time;
      led_off(LEDALL);
    }
    if (time - last_time > 500000) {
      blink_count--;
      last_time = 0;
    }
    if (time - last_time > 250000) {
      led_on(LEDALL);
    }
    return deadline;
  }

  if (LED_BRIGHTNESS != 15)
    led_pwm(LED_BRIGHTNESS, state.looptime_autodetect);
  else
    led_on(LEDALL);

  return deadline;
}
