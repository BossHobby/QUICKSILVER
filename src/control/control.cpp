#include "control/control.h"

#include <math.h>
#include <stdint.h>

#include "control/imu.h"
#include "control/pid.h"
#include "control/sixaxis.h"
#include "core/project.h"
#include "driver/motor.h"
#include "driver/time.h"
#include "util/cbor_helper.h"

FAST_RAM control_flags_t flags = {
    .arm_state = 0,

    .in_air = 0,
    .on_ground = 1,

    .failsafe = 1,
    .failsafe_outputs_blocked = 1,
    .controls_override = 0,
    .motortest_override = 0,

    .failsafe_signal_lost = 1,
    .lowbatt = 1,

    .rx_mode = RXMODE_BIND,
    .rx_ready = 0,

    .usb_active = 0,
    .arming_disabled_flags = ARMING_DISABLED_ARM_SWITCH,
};

FAST_RAM control_state_t state = {
    .loop_counter = 0,
    .lipo_cell_count = 1,
    .vbat_compensated = 4.2f,
    .stick_calibration_wizard = STICK_WIZARD_INACTIVE,
    .GEstG = {.axis = {0, 0, ACC_1G}},
    .failsafe_phase = FAILSAFE_PHASE_IDLE,
    .failsafe_time_ms = 0,
};

#define MEMBER CBOR_ENCODE_MEMBER
#define STR_MEMBER CBOR_ENCODE_STR_MEMBER
#define ARRAY_MEMBER CBOR_ENCODE_ARRAY_MEMBER
#define STR_ARRAY_MEMBER CBOR_ENCODE_STR_ARRAY_MEMBER
#define START_STRUCT CBOR_START_STRUCT_ENCODER
#define END_STRUCT CBOR_END_STRUCT_ENCODER

GPS_COORD_MEMBERS
STATE_MEMBERS

#undef START_STRUCT
#undef END_STRUCT

#undef MEMBER
#undef STR_MEMBER
#undef ARRAY_MEMBER
#undef STR_ARRAY_MEMBER

static uint32_t failsafe_phase_start_us = 0;
static bool failsafe_rearm_allows_prearm_hold = false;
// Set by Flight navigation, consumed by the next arming update in Flight.
static bool disarm_requested = false;

// Stick deflection the pilot must give to take control back from navigation
// that flew through a link loss.
static constexpr float FAILSAFE_STICK_THRESHOLD = 0.3f;

// Navigation flying through a link loss hands back once the link has been
// stable for FAILSAFE_RECOVERY_TIME_US and the pilot moves a stick.
typedef struct {
  bool recovering;
  uint32_t recovered_us; // start of the stable link
} failsafe_recovery_t;

static struct {
  failsafe_recovery_t recovery;
  bool handed_over; // the mission ended during the loss, which the failsafe procedure takes from here
  uint32_t handover_us;
} failsafe_mission;

#ifdef VEHICLE_MULTI
// Throttle must have been low this long before a link loss to treat the
// vehicle as landed; a landed vehicle keeps the idle-then-disarm procedure.
#define FAILSAFE_THROTTLE_LOW_TIME_US 10000000U
// Navigation and the failsafe hold fly self-level, so a tilt beyond this held
// for the crash time means the vehicle is down; they would otherwise run its
// motors on.
#define FAILSAFE_CRASH_MIN_TILT 0.34f // cos(70 degrees)
#define FAILSAFE_CRASH_TIME_US 1000000U
// Stage 1 lasts this long instead while RTH only waits for GPS. A lost fix may
// return within seconds, and RTH underway waits as long for it.
static constexpr uint32_t FAILSAFE_GPS_WAIT_TIME_US = 10000000;

static uint32_t failsafe_throttle_up_us = 0;
static uint32_t failsafe_upright_us = 0; // last time navigation owning a loss, or the failsafe hold, was not tilted beyond the crash limit
#endif
#if defined(VEHICLE_MULTI) || defined(VEHICLE_WING)
static failsafe_recovery_t failsafe_rth_recovery;
#endif

void control_filter_update(bool reset) {
  sixaxis_filter_update(reset);
  pid_filter_update(reset);
  imu_filter_update();
}

const char *control_flight_mode_name(void) {
#ifdef VEHICLE_ROVER
  if (rx_aux_on(AUX_RATE_THROTTLE))
    return "RATE THR";
  if (rx_aux_on(AUX_RATE_ASSIST))
    return "RATE ASST";
  return "MANUAL";
#elif defined(VEHICLE_WING)
  if (state.failsafe_owner == FAILSAFE_OWNER_MISSION)
    return "FS MISSION";
  if (state.failsafe_owner == FAILSAFE_OWNER_RTH)
    return state.wing_nav_state == WING_NAV_DESCEND ? "FS DESCEND" : "FS RTH";
  if (state.failsafe_phase == FAILSAFE_PHASE_STAGE1_GUARD)
    return "FS LEVEL";
  if (flags.arm_state && flags.wing_launch_available && state.wing_launch_state < WING_LAUNCH_DONE)
    return "LAUNCH";
  if (state.nav_target == NAV_TARGET_MISSION)
    return "MISSION";
  if (state.nav_target == NAV_TARGET_GUIDED)
    return "GUIDED";
  switch (state.wing_nav_state) {
  case WING_NAV_LOITER:
  case WING_NAV_LOITER_BANK:
    return rx_aux_on(AUX_RETURN_TO_HOME) ? "RTH" : "LOITER";
  case WING_NAV_RTH_RETURN:
  case WING_NAV_RTH_HOME:
  case WING_NAV_RTH_HEADING:
    return "RTH";
  case WING_NAV_CRUISE_STEER:
  case WING_NAV_CRUISE:
  case WING_NAV_CRUISE_NO_GPS:
    return "CRUISE";
  default:
    break;
  }
  if (rx_aux_on(AUX_LEVELMODE))
    return "LEVEL";
  if (rx_aux_on(AUX_ACROMODE))
    return "ACRO";
  return "MANUAL";
#else
  if (state.failsafe_owner == FAILSAFE_OWNER_MISSION)
    return "FS MISSION";
  if (state.failsafe_owner == FAILSAFE_OWNER_RTH)
    return "FS RTH";
  if (flags.failsafe_hold)
    return "FS HOLD";
  if (state.nav_state == NAV_STATE_POSHOLD)
    return "POSHOLD";
  if (state.nav_target == NAV_TARGET_MISSION)
    return "MISSION";
  if (state.nav_target == NAV_TARGET_GUIDED)
    return "GUIDED";
  if (state.nav_state >= NAV_STATE_CLIMB || rx_aux_on(AUX_RETURN_TO_HOME))
    return "RTH";
  if (!rx_aux_on(AUX_LEVELMODE))
    return "ACRO";
  if (rx_aux_on(AUX_RACEMODE) && rx_aux_on(AUX_HORIZON))
    return "RM HORIZON";
  if (!rx_aux_on(AUX_RACEMODE) && rx_aux_on(AUX_HORIZON))
    return "HORIZON";
  if (rx_aux_on(AUX_RACEMODE) && !rx_aux_on(AUX_HORIZON))
    return "RACEMODE";
  return "LEVEL";
#endif
}

static void failsafe_set_phase(failsafe_phase_t phase, uint32_t now_us) {
  const auto previous_phase = state.failsafe_phase;

  if (previous_phase != phase) {
    state.failsafe_phase = phase;
    failsafe_phase_start_us = now_us;
  }

  if (phase != FAILSAFE_PHASE_STAGE1_GUARD) {
    flags.failsafe_hold = false;
  }

  if (phase == FAILSAFE_PHASE_IDLE) {
    state.failsafe_time_ms = 0;
  } else if (previous_phase == FAILSAFE_PHASE_IDLE) {
    state.failsafe_time_ms = time_millis();
  }
}

static void failsafe_clear_stage1_fallback(void) {
  if (state.failsafe_phase == FAILSAFE_PHASE_STAGE1_GUARD) {
    flags.failsafe_hold = false;
#ifdef VEHICLE_MULTI
    if (state.nav_state >= NAV_STATE_CLIMB) {
      return;
    }
#endif
    flags.controls_override = 0;
  }
}

static bool failsafe_sticks_active(void) {
  return fabsf(state.rx.roll) > FAILSAFE_STICK_THRESHOLD ||
         fabsf(state.rx.pitch) > FAILSAFE_STICK_THRESHOLD ||
         fabsf(state.rx.yaw) > FAILSAFE_STICK_THRESHOLD;
}

// The owner hands the controls back once the link has been stable for the
// recovery time, and on a powered return or mission once the pilot moves a stick.
static bool failsafe_update_recovery(failsafe_recovery_t *recovery, uint32_t now_us, bool require_sticks) {
  if (flags.failsafe_signal_lost) {
    recovery->recovering = false;
    return false;
  }
  if (!recovery->recovering) {
    recovery->recovering = true;
    recovery->recovered_us = now_us;
  }
  return now_us - recovery->recovered_us >= FAILSAFE_RECOVERY_TIME_US && (!require_sticks || failsafe_sticks_active());
}

// A mission flying when the link was lost continues, as ArduPilot does in
// AUTO, and keeps flying at its end. A landing always finishes, whatever
// mission_on_failsafe says. Like failsafe RTH it first rides out the
// hold-last window and keeps the switches locked until the link has been
// stable for the recovery time and the pilot moves a stick; the sticks only
// unlock the switches, they never steer. A mission that can no longer be
// flown hands the loss to the failsafe procedure.
static void failsafe_update_mission(uint32_t now_us) {
  if (!flags.failsafe_signal_lost)
    failsafe_mission.handed_over = false;
  if (state.failsafe_owner != FAILSAFE_OWNER_MISSION) {
#ifdef VEHICLE_MULTI
    const bool continues = profile.navigation.mission_on_failsafe || state.nav_state == NAV_STATE_LAND;
#else
    const bool continues = profile.navigation.mission_on_failsafe;
#endif
    if (continues && flags.mission_engaged && flags.arm_state && flags.rx_ready == 1 &&
        flags.failsafe_signal_lost && !flags.failsafe && now_us - state.rx_frame_time_us >= FAILSAFE_HOLD_TIME_US) {
      state.failsafe_owner = FAILSAFE_OWNER_MISSION;
      failsafe_mission = {};
    }
    return;
  }
  if (!flags.mission_engaged || !flags.arm_state || flags.rx_ready != 1) {
    state.failsafe_owner = FAILSAFE_OWNER_NONE;
#ifdef VEHICLE_MULTI
    // Navigation turned the mission into a return: failsafe RTH owns it, also
    // while a link that is back still waits for the sticks.
    if (state.nav_state >= NAV_STATE_CLIMB && state.nav_target == NAV_TARGET_HOME)
      state.failsafe_owner = FAILSAFE_OWNER_RTH;
#endif
    failsafe_mission = {};
    if (flags.failsafe_signal_lost) {
      failsafe_mission.handed_over = true;
      failsafe_mission.handover_us = now_us;
    }
  } else if (failsafe_update_recovery(&failsafe_mission.recovery, now_us, true)) {
    state.failsafe_owner = FAILSAFE_OWNER_NONE;
  }
}

#ifdef VEHICLE_MULTI
static bool failsafe_airborne(uint32_t now_us) {
  // Guided flight flies the throttle, so a low pilot stick says nothing then.
  return flags.arm_state && flags.in_air &&
         (state.nav_state >= NAV_STATE_CLIMB || failsafe_mission.handed_over ||
          (now_us - failsafe_throttle_up_us) < FAILSAFE_THROTTLE_LOW_TIME_US);
}

static bool failsafe_flying() {
  return state.failsafe_owner != FAILSAFE_OWNER_NONE || flags.failsafe_hold;
}

static void failsafe_update_upright(uint32_t now_us) {
  if (!failsafe_flying() || state.GEstG.yaw / ACC_1G > FAILSAFE_CRASH_MIN_TILT)
    failsafe_upright_us = now_us;
}

static bool failsafe_navigation_crashed(uint32_t now_us) {
  return failsafe_flying() && now_us - failsafe_upright_us >= FAILSAFE_CRASH_TIME_US;
}
#endif

#if defined(VEHICLE_MULTI) || defined(VEHICLE_WING)
// RTH that flew through a link loss keeps control until the link has been
// stable for the recovery time and the pilot moves the sticks. A flapping
// link therefore never restarts or interrupts the return.
static void failsafe_update_rth_ownership(uint32_t now_us) {
  if (state.failsafe_owner == FAILSAFE_OWNER_MISSION) {
    failsafe_rth_recovery = {};
    return;
  }
#ifdef VEHICLE_WING
  const bool active = state.wing_nav_state != WING_NAV_INACTIVE;
  const bool manual_rth = state.wing_nav_state == WING_NAV_RTH_RETURN ||
                          state.wing_nav_state == WING_NAV_RTH_HOME ||
                          state.wing_nav_state == WING_NAV_RTH_HEADING;
  const bool require_sticks = state.wing_nav_state != WING_NAV_DESCEND;
#else
  // Position hold is handled like manual flight: stage 1 engages the failsafe
  // hold, from which RTH starts with a home and the hold keeps altitude without.
  const bool active = state.nav_state >= NAV_STATE_CLIMB && state.nav_state != NAV_STATE_POSHOLD;
  const bool manual_rth = state.nav_target == NAV_TARGET_HOME && state.nav_state != NAV_STATE_POSHOLD;
  const bool require_sticks = true;
#endif
  if (!active || !profile.navigation.rth_on_failsafe || flags.rx_ready != 1 || !flags.arm_state) {
    state.failsafe_owner = FAILSAFE_OWNER_NONE;
  } else if (flags.failsafe_signal_lost &&
             ((manual_rth && !flags.mission_engaged) ||
              now_us - state.rx_frame_time_us >= FAILSAFE_HOLD_TIME_US)) {
    // A mission or ground station target, position hold, and a return the
    // mission switch ends, rides out the hold-last window like manual flight, so a brief
    // dropout neither ends it nor leaves failsafe owning the recovery. After
    // the window failsafe_update_mission has already let a continuing mission
    // claim the loss.
    state.failsafe_owner = FAILSAFE_OWNER_RTH;
  }
  if (state.failsafe_owner != FAILSAFE_OWNER_RTH)
    failsafe_rth_recovery = {};
  else if (failsafe_update_recovery(&failsafe_rth_recovery, now_us, require_sticks))
    state.failsafe_owner = FAILSAFE_OWNER_NONE;
}
#endif

static void failsafe_apply_stage1_fallback(uint32_t now_us) {
  state.rx_override.roll = 0.0f;
  state.rx_override.pitch = 0.0f;
  state.rx_override.yaw = 0.0f;
#ifdef VEHICLE_ROVER
  state.rx_override.throttle = 0.5f;
#elif defined(VEHICLE_MULTI)
  if (flags.failsafe_hold) {
    // Navigation owns throttle while holding.
  } else if (failsafe_airborne(now_us)) {
    // Level and hold altitude from the pilot's last throttle instead of
    // idling; navigation takes over the vertical axis on its next update.
    flags.failsafe_hold = true;
    state.rx_override.throttle = state.throttle;
  } else {
    state.rx_override.throttle = 0.0f;
  }
#else
  state.rx_override.throttle = 0.0f;
#endif
  flags.controls_override = 1;
}

static bool control_throttle_safe_for_arming(void) {
#ifdef VEHICLE_ROVER
  const float neutral = 0.5f;
  const float deadband = constrain(profile.rover.center_deadband, 0.0f, 0.45f);
  if (profile.rover.reversible) {
    return fabsf(state.rx_filtered.throttle - neutral) <= deadband;
  }
  return state.rx_filtered.throttle <= neutral + deadband;
#elif defined(VEHICLE_MULTI) || defined(VEHICLE_WING)
  return state.rx_filtered.throttle <= THROTTLE_SAFETY;
#else
  return true;
#endif
}

static bool control_prearm_requires_cycle(void) {
  return profile.receiver.aux[AUX_PREARM].channel != RX_CHANNEL_ON;
}

static void failsafe_clear(uint32_t now_us) {
  flags.failsafe = 0;
  flags.failsafe_outputs_blocked = 0;
  failsafe_clear_stage1_fallback();
  failsafe_set_phase(FAILSAFE_PHASE_IDLE, now_us);
}

COLD_CODE void control_failsafe_disarm() {
  failsafe_clear_stage1_fallback();
  flags.failsafe = 1;
  flags.failsafe_outputs_blocked = 1;
  failsafe_set_phase(FAILSAFE_PHASE_STAGE2_DROP, time_micros());
  if (flags.arm_state)
    failsafe_rearm_allows_prearm_hold = true;
  flags.arm_state = 0;
}

// Advances failsafe while the link is lost, through hold, stage 1 and stage 2.
COLD_CODE static void failsafe_update_signal_lost(uint32_t now_us) {
  if (state.failsafe_phase == FAILSAFE_PHASE_STAGE2_DROP ||
      state.failsafe_phase == FAILSAFE_PHASE_RECOVERY) {
    control_failsafe_disarm();
    return;
  }

  const uint32_t loss_us = now_us - state.rx_frame_time_us;
  if (loss_us < FAILSAFE_HOLD_TIME_US) {
    flags.failsafe = 0;
    flags.failsafe_outputs_blocked = 0;
    failsafe_set_phase(FAILSAFE_PHASE_HOLD_LAST, now_us);
    return;
  }

  // A mission that ended during the loss starts the procedure there.
  const uint32_t stage1_us = failsafe_mission.handed_over ? now_us - failsafe_mission.handover_us
                                                          : loss_us - FAILSAFE_HOLD_TIME_US;
  uint32_t stage1_time_us = FAILSAFE_STAGE2_TIME_US;
#ifdef VEHICLE_MULTI
  if (flags.failsafe_hold && profile.navigation.rth_on_failsafe && flags.rth_awaits_gps)
    stage1_time_us = FAILSAFE_GPS_WAIT_TIME_US;
#endif
  if (stage1_us < stage1_time_us) {
    flags.failsafe = 1;
    flags.failsafe_outputs_blocked = 0;
    failsafe_set_phase(FAILSAFE_PHASE_STAGE1_GUARD, now_us);
    failsafe_apply_stage1_fallback(now_us);
    return;
  }

  control_failsafe_disarm();
}

#ifdef VEHICLE_MULTI
// Failsafe navigation or hold that stays tilted over has crashed: drop the outputs.
COLD_CODE static void failsafe_navigation_crash_disarm(uint32_t now_us) {
  failsafe_clear_stage1_fallback();
  failsafe_rth_recovery = {};
  failsafe_mission = {};
  state.failsafe_owner = FAILSAFE_OWNER_NONE;
  flags.failsafe = 1;
  flags.failsafe_outputs_blocked = 1;
  failsafe_set_phase(FAILSAFE_PHASE_STAGE2_DROP, now_us);
  failsafe_rearm_allows_prearm_hold = true;
  flags.arm_state = 0;
}
#endif

__attribute__((noinline)) void control_failsafe_update() {
  const uint32_t now_us = time_micros();
  // Receiver loss can change between navigation updates. A continuing
  // mission owns the loss before failsafe RTH can.
  failsafe_update_mission(now_us);
#if defined(VEHICLE_MULTI) || defined(VEHICLE_WING)
  failsafe_update_rth_ownership(now_us);
#endif
#ifdef VEHICLE_MULTI
  failsafe_update_upright(now_us);
  if (!flags.failsafe_signal_lost && state.failsafe_phase == FAILSAFE_PHASE_IDLE &&
      state.rx_filtered.throttle > THROTTLE_SAFETY) {
    failsafe_throttle_up_us = now_us;
  }
#endif

  if (flags.rx_ready != 1) {
    flags.failsafe = 1;
    flags.failsafe_outputs_blocked = 1;
    failsafe_clear_stage1_fallback();
    failsafe_set_phase(FAILSAFE_PHASE_IDLE, now_us);
    return;
  }

#ifdef VEHICLE_MULTI
  if (failsafe_navigation_crashed(now_us)) {
    failsafe_navigation_crash_disarm(now_us);
    return;
  }
#endif
  // Navigation flies through the loss until it gives up or the pilot takes over.
  if (state.failsafe_owner != FAILSAFE_OWNER_NONE) {
    failsafe_clear_stage1_fallback();
    flags.failsafe = 1;
    flags.failsafe_outputs_blocked = 0;
    failsafe_set_phase(FAILSAFE_PHASE_STAGE1_GUARD, now_us);
    return;
  }

  if (flags.failsafe_signal_lost) {
    failsafe_update_signal_lost(now_us);
    return;
  }

  switch (state.failsafe_phase) {
  case FAILSAFE_PHASE_STAGE2_DROP:
    flags.failsafe = 1;
    flags.failsafe_outputs_blocked = 1;
    failsafe_set_phase(FAILSAFE_PHASE_RECOVERY, now_us);
    return;

  case FAILSAFE_PHASE_RECOVERY:
    flags.failsafe = 1;
    flags.failsafe_outputs_blocked = 1;
    if ((now_us - failsafe_phase_start_us) >= FAILSAFE_RECOVERY_TIME_US) {
      failsafe_clear(now_us);
    }
    return;

  case FAILSAFE_PHASE_HOLD_LAST:
  case FAILSAFE_PHASE_STAGE1_GUARD:
  case FAILSAFE_PHASE_IDLE:
  default:
    failsafe_clear(now_us);
    return;
  }
}

void control_request_disarm() {
  disarm_requested = true;
}

__attribute__((noinline)) void control_update_arming() {
  static bool checked_prearm = false;
  static bool rx_ready_seen = false;
  static uint32_t arming_disabled_latch = ARMING_DISABLED_ARM_SWITCH;
  static bool was_failsafe_active = false;

  if (disarm_requested) {
    disarm_requested = false;
    // checked_prearm stays set, so the raised arm switch cannot arm again
    // until it has been lowered.
    flags.arm_state = 0;
  }

  flags.arm_request = rx_aux_on(AUX_ARMING);
  flags.arming_disabled_flags = ARMING_DISABLED_NONE;
  const bool failsafe_active = flags.failsafe != 0 || flags.failsafe_signal_lost != 0;
  const bool failsafe_disables_arming = failsafe_active && (!flags.arm_state || flags.failsafe_outputs_blocked);

  static bool prearm_ready = true;
  const bool prearm_active = rx_aux_on(AUX_PREARM);
  const bool prearm_requires_cycle = control_prearm_requires_cycle();
  if (!prearm_requires_cycle || !prearm_active) {
    prearm_ready = true;
  }
  if (!prearm_active) {
    failsafe_rearm_allows_prearm_hold = false;
  }

  if (was_failsafe_active && !failsafe_active && !flags.arm_request) {
    arming_disabled_latch &= ~ARMING_DISABLED_ARM_SWITCH;
  }
  was_failsafe_active = failsafe_active;

  if (flags.rx_ready != 1) {
    rx_ready_seen = false;
  }

  if (failsafe_disables_arming) {
    flags.arming_disabled_flags |= ARMING_DISABLED_FAILSAFE;
  }

  // A CRSF ground session does not hold off arming: arming ends it, and the
  // ground station keeps the QUIC_RT link. Flight holds profile_mutex
  // through this decision, so no configurator command is half applied.
  const bool configurator_active = flags.usb_active || state.stick_calibration_wizard >= STICK_WIZARD_START;
  if (configurator_active) {
    // USB configurator access and active stick calibration exclude normal
    // arming; motor testing has its own output override and does not bypass
    // this arming gate.
    flags.arming_disabled_flags |= ARMING_DISABLED_CONFIGURATOR;
  }

  if (flags.gyro_uncalibrated) {
    flags.arming_disabled_flags |= ARMING_DISABLED_GYRO;
  }

  // An arm request during configuration or a disarmed failsafe must be
  // lowered before another attempt. Ending the session must not arm the vehicle.
  if (flags.arm_request && ((failsafe_active && !flags.arm_state) || configurator_active)) {
    arming_disabled_latch |= ARMING_DISABLED_ARM_SWITCH;
  }

  if (flags.arm_request && !configurator_active && (flags.arm_state || !failsafe_active)) {
    // A new arm needs cleared latches, valid prearm, safe throttle and no
    // failsafe. An already armed vehicle follows the failsafe output policy.
    bool can_arm = !failsafe_active && !checked_prearm && arming_disabled_latch == ARMING_DISABLED_NONE;
    can_arm = can_arm && !flags.gyro_uncalibrated;

    const bool prearm_allows_arm =
        prearm_active && (!prearm_requires_cycle || prearm_ready || failsafe_rearm_allows_prearm_hold);
    can_arm = can_arm && prearm_allows_arm;
    can_arm = can_arm && control_throttle_safe_for_arming();

    if (can_arm) {
      flags.arm_state = 1;

      if (prearm_requires_cycle) {
        prearm_ready = false;
      }
      failsafe_rearm_allows_prearm_hold = false;

#ifdef VEHICLE_MULTI
      if (!flags.turtle_ready) {
        motor_set_direction(MOTOR_FORWARD);
      }
#endif
    } else if (!flags.arm_state) {
      if (!control_throttle_safe_for_arming()) {
        arming_disabled_latch |= ARMING_DISABLED_THROTTLE;
      } else {
        arming_disabled_latch |= ARMING_DISABLED_ARM_SWITCH;
      }
    }

    checked_prearm = true;
  } else {
    flags.arm_state = 0;
    checked_prearm = false;

    if (flags.rx_ready == 1 && !flags.arm_request) {
      // rx is ready and arm switch has been low for a full control cycle
      if (rx_ready_seen) {
        arming_disabled_latch &= ~ARMING_DISABLED_ARM_SWITCH;
      }
      rx_ready_seen = true;
    }

    arming_disabled_latch &= ~ARMING_DISABLED_THROTTLE;
  }

#ifdef VEHICLE_MULTI
  if (flags.turtle && !flags.turtle_ready) {
    arming_disabled_latch |= ARMING_DISABLED_ARM_SWITCH;
  }
#endif

  flags.arming_disabled_flags |= arming_disabled_latch;

  if (flags.arming_disabled_flags != ARMING_DISABLED_NONE) {
    flags.arm_state = 0;
  }
}
