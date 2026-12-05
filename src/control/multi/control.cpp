#include "control/multi/control.h"

#include <math.h>
#include <stdint.h>

#include "control/angle_pid.h"
#include "control/control.h"
#include "control/multi/motor.h"
#include "control/multi/turtle_mode.h"
#include "control/output.h"
#include "control/pid.h"
#include "control/rates.h"
#include "core/profile.h"
#include "driver/motor.h"
#include "driver/time.h"
#include "util/util.h"

#ifndef IDLE_THR
#define IDLE_THR .001f // just enough to override motor stop at 0 throttle
#endif

// Blend from automatic to pilot throttle so a low stick cannot drop the craft
// the instant control is handed back.
static constexpr uint32_t THROTTLE_HANDBACK_TIME_US = 500000U;

static struct {
  bool automatic; // previous throttle came from navigation
  bool active;
  float from;
  uint32_t start_us;
} handback;

static bool control_navigation_active(void) {
  return flags.controls_override && (state.nav_state >= NAV_STATE_CLIMB || flags.failsafe_hold);
}

static void control_flight_mode() {
  const vec3_t rates = input_rates_calc();

  if (control_navigation_active()) {
    // Navigation always flies self-level, whatever the flight mode switches say.
    // It turns at nav_yaw_rate; position hold passes the pilot's yaw stick
    // through rx_override.yaw, flown at the pilot's rates.
    state.angle_error = input_stick_vector(state.rx_filtered.axis);
    const float yaw_rate = state.nav_yaw_rate + rates.yaw;

    const vec3_t yaw_error = {
        .roll = state.GEstG.pitch * yaw_rate,
        .pitch = -state.GEstG.roll * yaw_rate,
        .yaw = state.GEstG.yaw * yaw_rate,
    };

    for (uint32_t i = 0; i < 3; i++) {
      state.setpoint.axis[i] = angle_pid(i) + yaw_error.axis[i];
      state.error.axis[i] = state.setpoint.axis[i] - state.gyro.axis[i];
    }
    return;
  }

  if (rx_aux_on(AUX_LEVELMODE)) {
    state.angle_error = input_stick_vector(state.rx_filtered.axis);

    const vec3_t yaw_error = {
        .roll = state.GEstG.pitch * rates.yaw,
        .pitch = -state.GEstG.roll * rates.yaw,
        .yaw = state.GEstG.yaw * rates.yaw,
    };

    if (rx_aux_on(AUX_RACEMODE) && !rx_aux_on(AUX_HORIZON)) {
      if (state.GEstG.yaw < 0) {
        state.setpoint.roll = rates.roll;
        state.setpoint.pitch = rates.pitch;

        state.error.roll = rates.roll - state.gyro.roll;
        state.error.pitch = rates.pitch - state.gyro.pitch;
      } else {
        state.setpoint.roll = angle_pid(0) + yaw_error.axis[0];
        state.error.roll = state.setpoint.roll - state.gyro.roll;

        state.setpoint.pitch = rates.pitch;
        state.error.pitch = rates.pitch - state.gyro.pitch;
      }
      state.setpoint.yaw = rates.yaw;
      state.error.yaw = yaw_error.axis[2] - state.gyro.yaw;

    } else if (rx_aux_on(AUX_RACEMODE) && rx_aux_on(AUX_HORIZON)) {
      float inclinationRoll = state.attitude.roll * RADTODEG;
      float inclinationPitch = state.attitude.pitch * RADTODEG;
      float inclinationMax;
      if (fabsf(inclinationRoll) >= fabsf(inclinationPitch)) {
        inclinationMax = fabsf(inclinationRoll);
      } else {
        inclinationMax = fabsf(inclinationPitch);
      }
      float angleFade;
      if (inclinationMax <= HORIZON_ANGLE_TRANSITION) {
        angleFade = inclinationMax / HORIZON_ANGLE_TRANSITION;
      } else {
        angleFade = 1;
      }
      float stickFade;
      float deflection = fabsf(state.rx_filtered.roll);
      if (deflection <= HORIZON_STICK_TRANSITION) {
        stickFade = deflection / HORIZON_STICK_TRANSITION;
      } else {
        stickFade = 1;
      }
      float fade = (stickFade * (1 - HORIZON_SLIDER)) + (HORIZON_SLIDER * angleFade);

      if (state.GEstG.yaw < 0) {
        state.setpoint.roll = rates.roll;
        state.setpoint.pitch = rates.pitch;
        state.error.roll = rates.roll - state.gyro.roll;
        state.error.pitch = rates.pitch - state.gyro.pitch;
      } else {
        state.setpoint.roll = (angle_pid(0) + yaw_error.axis[0]) * (1.0f - fade) + fade * (rates.roll);
        state.error.roll = state.setpoint.roll - state.gyro.roll;
        state.setpoint.pitch = rates.pitch;
        state.error.pitch = rates.pitch - state.gyro.pitch;
      }

      state.setpoint.yaw = rates.yaw;
      state.error.yaw = yaw_error.axis[2] - state.gyro.yaw;

    } else if (!rx_aux_on(AUX_RACEMODE) && rx_aux_on(AUX_HORIZON)) {
      for (int i = 0; i <= 1; i++) {
        float inclinationRoll = state.attitude.roll * RADTODEG;
        float inclinationPitch = state.attitude.pitch * RADTODEG;
        float inclinationMax;
        if (fabsf(inclinationRoll) >= fabsf(inclinationPitch)) {
          inclinationMax = fabsf(inclinationRoll);
        } else {
          inclinationMax = fabsf(inclinationPitch);
        }
        float angleFade;
        if (inclinationMax <= HORIZON_ANGLE_TRANSITION) {
          angleFade = inclinationMax / HORIZON_ANGLE_TRANSITION;
        } else {
          angleFade = 1;
        }
        float stickFade;
        float deflection = fabsf(state.rx_filtered.axis[i]);
        if (deflection <= HORIZON_STICK_TRANSITION) {
          stickFade = deflection / HORIZON_STICK_TRANSITION;
        } else {
          stickFade = 1;
        }
        float fade = (stickFade * (1 - HORIZON_SLIDER)) + (HORIZON_SLIDER * angleFade);

        if (state.GEstG.yaw < 0) {
          state.setpoint.axis[i] = rates.axis[i];
          state.error.axis[i] = rates.axis[i] - state.gyro.axis[i];
        } else {
          state.setpoint.axis[i] = (angle_pid(i) + yaw_error.axis[i]) * (1.0f - fade) + fade * (rates.axis[i]);
          state.error.axis[i] = state.setpoint.axis[i] - state.gyro.axis[i];
        }
      }
      state.setpoint.yaw = rates.yaw;
      state.error.yaw = yaw_error.axis[2] - state.gyro.yaw;

    } else {
      for (uint32_t i = 0; i < 3; i++) {
        state.setpoint.axis[i] = angle_pid(i) + yaw_error.axis[i];
        state.error.axis[i] = state.setpoint.axis[i] - state.gyro.axis[i];
      }
    }
  } else {
    state.setpoint.roll = rates.roll;
    state.setpoint.pitch = rates.pitch;
    state.setpoint.yaw = rates.yaw;

    state.error.roll = state.setpoint.roll - state.gyro.roll;
    state.error.pitch = state.setpoint.pitch - state.gyro.pitch;
    state.error.yaw = state.setpoint.yaw - state.gyro.yaw;
  }
}

bool control_failsafe_active() {
  return flags.failsafe_outputs_blocked;
}

motor_test_t motor_test = {
    .active = 0,
    .value = {MOTOR_OFF, MOTOR_OFF, MOTOR_OFF, MOTOR_OFF},
};

static float control_pilot_throttle(void) {
  if (!rx_aux_on(AUX_IDLE_UP)) {
    if (state.rx_filtered.throttle < 0.05f) {
      return 0.0f;
    }
    return (input_throttle_calc(state.rx_filtered.throttle) - 0.05f) * 1.05623158f;
  }
  if (flags.controls_override) {
    return state.rx_filtered.throttle;
  }
  return (float)IDLE_THR + input_throttle_calc(state.rx_filtered.throttle) * (1.0f - (float)IDLE_THR);
}

static float control_throttle_input(void) {
  if (control_navigation_active()) {
    handback.automatic = true;
    handback.active = false;
    handback.from = state.rx_override.throttle;
    return state.rx_override.throttle;
  }
  if (handback.automatic) {
    handback.automatic = false;
    handback.active = true;
    handback.start_us = time_micros();
  }
  if (state.failsafe_phase == FAILSAFE_PHASE_STAGE1_GUARD) {
    // Keep the PID/mixer path running while waiting for RX recovery or RTH.
    handback.active = false;
    return IDLE_THR;
  }

  const float pilot = control_pilot_throttle();
  if (handback.active) {
    const uint32_t elapsed_us = time_micros() - handback.start_us;
    if (elapsed_us >= THROTTLE_HANDBACK_TIME_US) {
      handback.active = false;
    } else {
      const float remaining = 1.0f - (float)elapsed_us / THROTTLE_HANDBACK_TIME_US;
      return pilot + (handback.from - pilot) * remaining;
    }
  }
  return pilot;
}

HOT_CODE void control() {
  if (rx_aux_on(AUX_TURTLE) && !rx_aux_on(AUX_MOTOR_TEST)) {
    turtle_mode_start();
  } else {
    turtle_mode_cancel();
  }

  turtle_mode_update();

  bool motortest_usb = false;
  if (flags.usb_active && motor_test.active) {
    flags.arm_state = 1;
    flags.on_ground = 0;
    flags.motortest_override = 1;
    flags.controls_override = 0;
    motortest_usb = true;
  } else if (flags.arm_state && rx_aux_on(AUX_MOTOR_TEST)) {
    flags.motortest_override = 1;
    flags.controls_override = 0;
  } else if (!flags.turtle) {
    flags.motortest_override = 0;
  }

  control_failsafe_update();
  if (flags.controls_override) {
    state.rx_filtered = state.rx_override;
  }

  control_flight_mode();
  pid_calc();
  control_update_arming();

  if (flags.arm_state == 0) {
    state.throttle = 0.0f;
    flags.in_air = 0;
    handback = {};
  } else {
    state.throttle = control_throttle_input();

    if ((state.rx_filtered.throttle > THROTTLE_SAFETY) && (flags.in_air == 0)) {
      flags.in_air = 1;
    }
  }

  if (flags.motortest_override) {
    motor_test_calc(motortest_usb);
#ifndef NOMOTORS
    output_activate_count(MULTI_MOTOR_COUNT);
    output_finalize_motor_values();
    output_write_values();
#endif
  } else if (!flags.arm_state || control_failsafe_active() || (state.throttle < 0.001f)) {
    flags.on_ground = 1;
    state.throttle = 0.0f;
    state.thrsum = 0.0f;
    motor_set_all(MOTOR_OFF);
  } else {
    flags.on_ground = 0;

    // There is no throttle boost: the old one high-passed the throttle with
    // coefficients fixed for a 1 kHz loop, so at 4-8 kHz its corner sat at
    // 64-128 Hz, above what the motors follow. A replacement would add
    // gain * (throttle - PT1(throttle)) here, with a corner near 15 Hz derived
    // from the loop time, as Betaflight does.
    motor_mixer_calc();
#ifndef NOMOTORS
    output_finalize_motor_values();
    output_write_values();
#endif
  }

#ifdef MOTOR_BEEPS
  // Airborne failsafe RTH still needs motor updates past the beeper timeout.
  if (flags.on_ground &&
      ((flags.usb_active == 0 && flags.rx_ready && flags.failsafe && (time_millis() - state.failsafe_time_ms) > MOTOR_BEEPS_TIMEOUT) || rx_aux_on(AUX_BUZZER_ENABLE))) {
    motor_beep();
  } else
#endif
  {
    motor_update();
  }
}

#ifdef PIO_UNIT_TESTING
void control_test_flight_mode(void) { control_flight_mode(); }
float control_test_throttle_input(void) { return control_throttle_input(); }
#endif
