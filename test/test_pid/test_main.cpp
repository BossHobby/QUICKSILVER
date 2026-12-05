#include "driver/time.h"
#include <unity.h>

// PID tests
#ifdef VEHICLE_WING
extern void test_wing_rate_feedforward_tracks_target_while_disarmed(void);
extern void test_wing_rate_feedforward_profile_switch_and_limits(void);
#endif
#ifdef VEHICLE_MULTI
extern void test_horizon_error_matches_setpoint(void);
extern void test_multi_horizon_and_racemode_yaw_and_angle_reset(void);
extern void test_multi_pilot_throttle_without_idle_up_and_override(void);
extern void test_multi_brushless_mixer_pre_air_negative_and_hex(void);
extern void test_multi_usb_motortest_stays_disarmed_on_ground(void);
extern void test_multi_turtle_mode_arming_failsafe_and_in_air(void);
#endif
extern void test_pid_proportional_control(void);
extern void test_pid_rates_update_preserves_integral(void);
extern void test_pid_filter_update_retains_history_on_period_change(void);
extern void test_pid_integral_accumulation(void);
extern void test_pid_derivative_calculation(void);
extern void test_pid_dterm_ignores_setpoint(void);
#ifdef VEHICLE_MULTI
extern void test_pid_feedforward_follows_setpoint_rate(void);
extern void test_pid_feedforward_ignores_overrides(void);
extern void test_pid_level_tilt_on_ground_does_not_wind_up_iterm(void);
#endif
extern void test_pid_iterm_decay_clamps_large_looptime(void);
extern void test_pid_voltage_compensation(void);
extern void test_pid_complete_loop(void);
extern void test_angle_pid_uses_legacy_dterm_timefactor(void);
extern void test_angle_pid_rth_damps_rotation_without_target_kick(void);
extern void test_angle_pid_failsafe_hold_damps_without_kick(void);

void setUp() { time_test_reset(); }
void tearDown() {}

int main() {
  UNITY_BEGIN();
  // PID tests
#ifdef VEHICLE_WING
  RUN_TEST(test_wing_rate_feedforward_tracks_target_while_disarmed);
  RUN_TEST(test_wing_rate_feedforward_profile_switch_and_limits);
#endif
#ifdef VEHICLE_MULTI
  RUN_TEST(test_horizon_error_matches_setpoint);
  RUN_TEST(test_multi_horizon_and_racemode_yaw_and_angle_reset);
  RUN_TEST(test_multi_pilot_throttle_without_idle_up_and_override);
  RUN_TEST(test_multi_brushless_mixer_pre_air_negative_and_hex);
  RUN_TEST(test_multi_usb_motortest_stays_disarmed_on_ground);
  RUN_TEST(test_multi_turtle_mode_arming_failsafe_and_in_air);
#endif
  RUN_TEST(test_pid_proportional_control);
  RUN_TEST(test_pid_rates_update_preserves_integral);
  RUN_TEST(test_pid_filter_update_retains_history_on_period_change);
  RUN_TEST(test_pid_integral_accumulation);
  RUN_TEST(test_pid_derivative_calculation);
  RUN_TEST(test_pid_dterm_ignores_setpoint);
#ifdef VEHICLE_MULTI
  RUN_TEST(test_pid_feedforward_follows_setpoint_rate);
  RUN_TEST(test_pid_feedforward_ignores_overrides);
  RUN_TEST(test_pid_level_tilt_on_ground_does_not_wind_up_iterm);
#endif
  RUN_TEST(test_pid_iterm_decay_clamps_large_looptime);
  RUN_TEST(test_pid_voltage_compensation);
  RUN_TEST(test_pid_complete_loop);
  RUN_TEST(test_angle_pid_uses_legacy_dterm_timefactor);
  RUN_TEST(test_angle_pid_rth_damps_rotation_without_target_kick);
  RUN_TEST(test_angle_pid_failsafe_hold_damps_without_kick);

  return UNITY_END();
}
