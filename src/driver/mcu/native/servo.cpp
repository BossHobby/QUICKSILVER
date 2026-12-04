#include "driver/servo.h"

#include "core/profile.h"
#include "core/project.h"

#ifdef USE_SERVO

static bool servo_active[MOTOR_PIN_MAX];

void servo_pwm_write(const float *values) {
#ifdef SIMULATOR
  extern float simulator_motor_values[MOTOR_PIN_MAX];
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++) {
    if (servo_active[i])
      simulator_motor_values[i] = values[i];
  }
#else
  (void)values;
#endif
}

void servo_pwm_init(const gpio_pins_t *pins, uint16_t pwm_hz, const float *values) {
  (void)pwm_hz;
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++)
    servo_active[i] = pins[i] != PIN_NONE;
  servo_pwm_write(values);
}

void servo_pwm_stop() {
  for (uint32_t i = 0; i < MOTOR_PIN_MAX; i++)
    servo_active[i] = false;
}

#endif
