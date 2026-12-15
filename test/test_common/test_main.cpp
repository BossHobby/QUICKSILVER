#include "core/profile.h"
#include "driver/time.h"
#include "mock_helpers.h"
#include <unity.h>

// Test declarations
extern void test_vbat_integrates_current_over_elapsed_time();
extern void test_vbat_runs_on_fixed_period();
extern void test_vbat_current_filter_step_response();
extern void test_vbat_sag_compensation_learns_current_resistance();
extern void test_vbat_sag_compensation_uses_throttle_without_current_sensor();
extern void test_vbat_sag_compensation_ignores_discharge();
extern void test_vbat_sag_compensation_learns_only_in_air();
extern void test_vbat_filtered_warning_has_hysteresis();
extern void test_vbat_detects_cell_count_across_charge();
extern void test_vbat_detects_liion_cell_count_at_lower_charge();
extern void test_vbat_redetects_cells_when_battery_connects();
extern void test_crsf_battery_current_units();
extern void test_crsf_gps_time_frame_follows_clock();
extern void test_crsf_serial_telemetry_rate_limits_gps_time();
extern void test_crsf_gps_home_frame_follows_home();
extern void test_crsf_serial_telemetry_rate_limits_gps_home();
extern void test_datetime_epoch_conversion();
extern void test_gps_time_sets_free_running_clock();
extern void test_rx_serial_protocol_selects_port_configuration();
extern void test_rx_serial_autodetect_selects_protocol_in_profile();
extern void test_rx_serial_autodetect_blocks_power_up_arm_switch();
extern void test_stick_wizard_preserves_idle_throttle_and_defers_save();
extern void test_rx_reset_bind_clears_data_and_requests_dsm_bind();
extern void test_rx_transport_leaves_conditioning_to_flight();
extern void test_rx_mailbox_coalesces_complete_frames();
extern void test_io_worker_publishes_rx_without_configuration_wait();
extern void test_io_worker_services_cadence_without_notification();
extern void test_osd_looptime_warning_is_temporary_until_2khz();
extern void test_osd_mission_status_names_the_waypoint();
extern void test_osd_blackbox_notice_once_per_log();
extern void test_osd_warns_without_home();
extern void test_osd_rx_link_shows_rssi_dbm_and_snr();
extern void test_osd_element_options_and_units();
extern void test_osd_horizon_follows_attitude();
extern void test_osd_symbol_elements();
extern void test_osd_transfer_is_bounded_and_retries();
extern void test_osd_merges_short_gaps_and_retries();
extern void test_osd_render_completes_before_transfer();
extern void test_osd_aux_output_menu_is_reachable();
extern void test_osd_renders_latest_telemetry();
extern void test_osd_worker_serializes_configuration_and_keeps_rendering_armed();
extern void test_osd_msp_keeps_telemetry_but_rejects_airborne_maintenance();
extern void test_msp_maintenance_rechecks_arming_after_configuration_wait();
extern void test_gestures_shortcuts_and_clock_wrap();
extern void test_gestures_menu_taps_and_hold_repeat();
extern void test_gestures_reset_disabled_mode_changes_and_ambiguous_input();
extern void test_gestures_threshold_crossing_and_long_shortcut_press();
extern void test_gestures_slow_stick_travel();
extern void test_flight_native_timer_period_and_coalescing();
extern void test_flight_maintenance_wait_teaches_no_gyro_bias();
extern void test_flight_system_load_tracks_idle_share();
extern void test_flight_timing_separates_runtime_and_period_across_wrap();
extern void test_flight_rate_fallback_cap_and_no_automatic_speedup();
extern void test_flight_rate_fallback_reserves_worker_time_with_background_gyro();
extern void test_flight_maintenance_reset_excludes_delays_and_restarts_average();
extern void test_flight_gyro_pll_tracks_drift_and_mpu6000_phase();
extern void test_flight_gyro_pll_reacquires_and_preserves_fallback();
extern void test_flight_gyro_pll_tolerates_missed_edges();
#ifdef VEHICLE_MULTI
extern void test_flight_navigation_cadence_configuration_and_wrap();
#endif
extern void test_threads_suspend_ground_workers_with_pending_work();
extern void test_imu_without_gps_publishes_tilt_without_heading_estimator();
extern void test_baro_altitude_reference_without_gps();
extern void test_resource_timer_tag_roundtrip();
extern void test_sdcard_csd_capacity();
extern void test_sdcard_target_cbor();
extern void test_target_defaults_cbor_decode();
extern void test_target_defaults_apply();
extern void test_target_defaults_storage_capacity();
extern void test_pinio_polarity_defaults_and_independent_switches();
extern void test_pinio_target_changes_require_reinitialization();
extern void test_pinio_defers_swd_until_switched_on();
extern void test_pinio_target_cbor_roundtrip();
extern void test_aux_output_constants_apply_without_receiver_frames();
extern void test_sdcard_transport_initialization();
extern void test_sdcard_transport_late_insertion();
extern void test_sdcard_transport_reads();
extern void test_sdcard_transport_writes();
extern void test_sdcard_transport_errors();
extern void test_sdcard_transport_busy_and_timer_wrap();
extern void test_sdcard_device_samples_during_write();
extern void test_blackbox_navigation_roundtrip_and_unchanged_home(void);
extern void test_blackbox_state_roundtrip_and_unchanged_state(void);
extern void test_blackbox_gps_velocity_follows_state(void);
extern void test_blackbox_attitude_yaw_crosses_south(void);
extern void test_blackbox_gps_fix_records_navigation_status(void);
extern void test_blackbox_full_frame_fits_device_buffer(void);
extern void test_blackbox_rx_link_records_crsf_statistics(void);
extern void test_blackbox_battery_and_velocity_follow_rx_link(void);
extern void test_flash_streams_without_startup_erase_and_commits_at_stop();
extern void test_flash_flushes_last_page_at_capacity();
extern void test_blackbox_captures_before_delayed_encoding();
extern void test_blackbox_runs_in_own_freertos_task();
extern void test_blackbox_queue_overrun_and_session_drain();
extern void test_blackbox_storage_stall_and_rejected_delta();
extern void test_blackbox_file_records_start_datetime();
extern void test_blackbox_sleeps_until_recording_or_reset();
extern void test_blackbox_wakes_for_samples_and_storage();
extern void test_blackbox_completion_bursts_share_cpu();
extern void test_blackbox_simulator_full_storage_sleeps();
extern void test_blackbox_erase_waits_for_storage();
extern void test_attitude_rth_recovery_strengthens_when_moving_away(void);
extern void test_blackbox_ends_full_log_on_a_whole_frame();
extern void test_attitude_rth_recovery_requires_valid_course_and_phase(void);
extern void test_attitude_normal_heading_pitch_weight_matches_vehicle(void);
extern void test_attitude_imu_pipeline_roll_and_pitch(void);
extern void test_attitude_imu_pipeline_yaw_while_tilted(void);
extern void test_attitude_imu_pipeline_learns_gyro_bias(void);
extern void test_attitude_imu_pipeline_turn_teaches_no_gyro_bias(void);
extern void test_attitude_imu_pipeline_learns_gyro_bias_before_takeoff(void);
extern void test_attitude_imu_pipeline_handling_teaches_no_gyro_bias(void);
extern void test_attitude_imu_pipeline_unobserved_gyro_bias_decays(void);
extern void test_attitude_euler_pitch_saturates_at_vertical(void);
extern void test_attitude_imu_pipeline_drag_deceleration_stays_level(void);
extern void test_gyro_cal_resting_window_averages_offset(void);
extern void test_gyro_cal_changing_rate_restarts_window(void);
extern void test_gyro_cal_steady_roll_never_passes(void);
extern void test_bmp280_raw_reference_sample_returns_pascals(void);
extern void test_bmp280_discards_unused_sample_nibbles(void);
extern void test_bmp388_raw_reference_sample_retains_cubic_correction(void);
extern void test_dshot_gcr_decodes_speeds_and_pin_masks(void);
extern void test_dshot_gcr_tolerates_edge_jitter(void);
extern void test_dshot_gcr_rejects_stopped_bad_crc_and_truncated(void);
extern void test_dshot_gcr_shares_the_idle_search_of_a_port(void);
extern void test_dshot_rpm_holds_through_lost_replies(void);
extern void test_dshot_gcr_buffer_size_matches_rate(void);
extern void test_sdft_batches_match_direct_transform();
extern void test_sdft_tracks_tones_across_sample_rates();
extern void test_sdft_tracks_frequency_sweep();
extern void test_sdft_waits_for_complete_spectrum();
extern void test_sdft_resets_history_on_sample_rate_change();

// Filter tests
extern void test_filter_init(void);
extern void test_filter_coeff_applies_type_change(void);
extern void test_output_masks_hold_only_usable_outputs_and_rules(void);
extern void test_target_decode_keeps_dshot_on_the_first_outputs(void);
extern void test_atan2approx_accuracy(void);
extern void test_filter_reconfigure_type(void);
extern void test_notch_matches_reference_with_changing_frequency(void);
extern void test_filter_lowpass_pt1(void);
extern void test_filter_highfreq_attenuation(void);
extern void test_filter_reset(void);
extern void test_filter_types(void);
extern void test_filter_channels_independent(void);
extern void test_filter_cascade(void);

// IMU tests
extern void test_imu_gravity_vector_init(void);
extern void test_imu_gyro_integration(void);
extern void test_imu_accel_fusion_ground(void);
extern void test_imu_accel_magnitude_rejection(void);
extern void test_imu_zero_gravity_vector_does_not_nan(void);
extern void test_imu_attitude_calculation(void);
extern void test_imu_in_flight_behavior(void);
extern void test_imu_gps_fusion_low_speed(void);
extern void test_imu_gps_fusion_poor_accuracy(void);

// Vector tests
extern void test_vec3_magnitude(void);
extern void test_vec3_rotate(void);
extern void test_vec3_from_array(void);
extern void test_vec3_compress(void);
extern void test_vec4_from_array(void);
extern void test_vec4_compress(void);
extern void test_vector_union_access(void);
extern void test_vec3_rotate_edge_cases(void);

// CRC tests
extern void test_crc8_single_byte(void);
extern void test_crc8_data_array(void);
extern void test_crc8_empty_data(void);
extern void test_crc8_properties(void);
extern void test_crc8_initial_values(void);
extern void test_crc8_sequential_calculation(void);
extern void test_crc8_known_values(void);
extern void test_crc16_ccitt_check_value(void);

// Ring buffer tests
extern void test_ring_buffer_init(void);
extern void test_ring_buffer_single_write_read(void);
extern void test_ring_buffer_multiple_write_read(void);
extern void test_ring_buffer_multi_operations(void);
extern void test_ring_buffer_full(void);
extern void test_ring_buffer_empty_read(void);
extern void test_ring_buffer_wrap_around(void);
extern void test_ring_buffer_clear(void);
extern void test_ring_buffer_partial_multi_write(void);
extern void test_ring_buffer_partial_multi_read(void);

// CBOR tests
extern void test_cbor_profile_servo_rate_roundtrip(void);
extern void test_cbor_profile_metadata_reports_firmware(void);
extern void test_cbor_enum_wire_format(void);
extern void test_cbor_failed_enum_decode_preserves_value(void);
extern void test_cbor_gpio_and_array_bounds(void);

// LZSS tests
extern void test_lzss_roundtrip(void);
extern void test_quic_compresses_reply_only_when_requested(void);

// Mission tests
extern void test_mission_full_route_roundtrip(void);
extern void test_mission_rejects_oversized_and_out_of_range_routes(void);
extern void test_mission_waypoint_types(void);
extern void test_mission_arcs(void);
extern void test_mission_upload_persists_and_rejects_invalid_routes(void);
extern void test_mission_crc_covers_the_sent_route(void);
extern void test_mission_link_replaces_the_route_and_saves_it_on_the_ground(void);

// SPI tests
extern void test_spi_initial_state(void);
extern void test_spi_init(void);
extern void test_spi_txn_queue(void);
extern void test_sdcard_spi_async_busy_deadline(void);
extern void test_sdcard_spi_async_command_and_data(void);
extern void test_spi_txn_full_queue(void);
extern void test_spi_sdcard_block_transfers(void);
extern void test_spi_dma_ready(void);
extern void test_spi_reconfigure(void);

// ADC tests
extern void test_adc_init(void);
extern void test_adc_read_temperature(void);
extern void test_adc_read_vbat(void);
extern void test_adc_read_ibat(void);
extern void test_adc_current_preserves_fractional_millivolts();
extern void test_adc_window_averages_every_scan();
extern void test_adc_incomplete_window_keeps_accumulating();
extern void test_adc_window_skips_absent_external_channels();

// Serial tests
extern void test_serial_init(void);
extern void test_serial_write_bytes(void);
extern void test_serial_write_bytes_null_port(void);
extern void test_serial_write_bytes_null_data(void);
extern void test_serial_write_bytes_zero_count(void);
extern void test_serial_port_defs(void);
extern void test_serial_read_bytes(void);
extern void test_serial_drain(void);

// Blackbox tests
extern void test_blackbox_delta_int16(void);
extern void test_blackbox_compact_vec3_delta(void);
extern void test_blackbox_compact_vec4_delta(void);
extern void test_blackbox_vec3_zero_detection(void);
extern void test_blackbox_vec4_zero_detection(void);
extern void test_blackbox_debug_change_detection(void);
extern void test_blackbox_iframe_encoding(void);
extern void test_blackbox_pframe_encoding(void);
extern void test_blackbox_p_frame_trims_unchanged_tail(void);
extern void test_blackbox_frame_type_bit(void);
extern void test_blackbox_cpu_load_delta(void);
extern void test_blackbox_delta_overflow(void);
extern void test_blackbox_pframe_field_optimization(void);
extern void test_blackbox_cbor_vec3_roundtrip(void);
extern void test_blackbox_cbor_vec4_roundtrip(void);
extern void test_blackbox_iframe_interval(void);

// Failsafe tests
extern void test_failsafe_holds_last_values_before_hold_timeout(void);
extern void test_failsafe_blocks_outputs_while_rx_not_ready(void);
extern void test_failsafe_stage1_applies_neutral_fallback(void);
extern void test_failsafe_stage1_retains_idle_throttle_until_recovery_or_drop(void);
extern void test_failsafe_stage2_drop_blocks_outputs_and_disarms(void);
extern void test_failsafe_rth_keeps_outputs_allowed_past_stage2_time(void);
extern void test_failsafe_mission_rides_out_a_brief_loss(void);
extern void test_failsafe_guided_rides_out_a_brief_loss(void);
extern void test_failsafe_recovery_clears_with_arm_switch_high_but_blocks_rearm(void);
extern void test_failsafe_repeated_loss_keeps_outputs_blocked_after_stage2(void);
extern void test_failsafe_blocks_new_arming_while_outputs_are_allowed(void);
extern void test_failsafe_hold_keeps_existing_arm_until_stage2(void);
extern void test_regular_rearm_requires_prearm_cycle_after_disarm(void);
extern void test_uncalibrated_gyro_blocks_arming_until_calibrated(void);
extern void test_default_prearm_allows_regular_rearm_when_always_on(void);
extern void test_failsafe_rearm_allows_held_prearm_after_drop(void);
extern void test_failsafe_recovery_blocks_automatic_rearm_when_arm_stays_held(void);
extern void test_sbus_failsafe_frame_does_not_refresh_last_frame_time(void);
extern void test_crsf_no_frame_timeout_forces_rssi_to_zero(void);
extern void test_crsf_channel_frame_clears_signal_lost_on_recovery(void);
extern void test_crsf_drains_queued_frames_and_preserves_partial_frame(void);
extern void test_sbus_drain_keeps_last_valid_channels(void);
extern void test_crsf_channel_frame_allows_stage2_failsafe_recovery(void);
extern void test_crsf_v3_subset_channel_frame_clears_signal_lost_on_recovery(void);
extern void test_crsf_v3_subset_channel_frame_handles_offset_10bit_channels(void);
extern void test_crsf_speed_proposal_accepts_baudrate_after_response_flush_and_delay(void);
extern void test_crsf_speed_proposal_rejects_baudrate_above_limit(void);
extern void test_crsf_negotiated_baudrate_falls_back_to_default_on_parse_errors(void);
extern void test_crsf_negotiated_baudrate_falls_back_to_default_on_serial_errors(void);
extern void test_crsf_negotiated_baudrate_does_not_fallback_on_silence(void);
extern void test_crsf_device_ping_queues_device_info_immediately(void);
extern void test_crsf_device_ping_uses_ping_origin_as_device_info_destination(void);
extern void test_crsf_gps_extended_frame_uses_gps_status(void);
extern void test_crsf_gps_frame_units(void);
extern void test_crsf_baro_altitude_frame_packing(void);
extern void test_crsf_flight_mode_frame_reports_mode_text(void);
extern void test_crsf_attitude_frame_units_order_and_crc(void);
extern void test_crsf_serial_telemetry_schedules_attitude(void);
extern void test_crsf_serial_telemetry_schedules_baro_altitude_with_barometer(void);
extern void test_crsf_msp_request_queues_response_immediately(void);
extern void test_crsf_msp_accepts_broadcast_destination(void);
extern void test_crsf_quic_session_serves_configurator_requests(void);
extern void test_crsf_quic_session_paces_standard_telemetry(void);
extern void test_crsf_quic_rt_serves_the_ground_station_while_armed(void);
extern void test_crsf_link_statistics_updates_collected_stats(void);
extern void test_crsf_extended_tx_link_statistics_select_active_antenna(void);
extern void test_crsf_tx_link_statistics_updates_direct_lqi(void);
extern void test_crsf_rx_link_statistics_updates_direct_lqi_and_downlink_stats(void);

// Attitude tests
extern void test_attitude_initial_state(void);
extern void test_attitude_level_flight(void);
extern void test_attitude_accepts_scaled_gravity_vector(void);
extern void test_attitude_ignores_invalid_gravity_vector(void);
extern void test_attitude_converges_faster_when_disarmed(void);
extern void test_attitude_roll_rotation(void);
extern void test_attitude_pitch_rotation(void);
extern void test_attitude_yaw_rotation(void);
extern void test_attitude_accel_correction(void);
extern void test_attitude_gps_heading_fusion(void);
extern void test_attitude_gps_suppression_yaw_stick(void);
extern void test_attitude_gps_suppression_roll(void);
extern void test_attitude_no_gps_when_stationary(void);
extern void test_attitude_gps_heading_requires_fresh_sample(void);
extern void test_attitude_quaternion_normalization(void);
extern void test_attitude_heading_wraparound(void);
extern void test_attitude_acquisition_rejects_bad_course(void);
extern void test_attitude_course_accuracy_tapers_recovery(void);
extern void test_attitude_forward_flight_builds_and_hover_retains_confidence(void);
extern void test_attitude_rth_weak_aligned_course_retains_confidence(void);
extern void test_attitude_nav_course_offset(void);
extern void test_attitude_yaw_between_gps_samples_suppresses_correction(void);
extern void test_gps_configuration_and_fix_validity(void);
extern void test_gps_burst_resumes_partial_packet(void);
extern void test_gps_nav_sat_counts_all_satellites(void);
extern void test_gps_ground_and_airborne_configuration(void);
extern void test_gps_satellite_and_fix_loss_remain_visible_armed(void);
extern void test_gps_stamps_solutions_by_receiver_epoch(void);
extern void test_gps_m10_constellations_select_rate_and_fall_back(void);
extern void test_gps_interference_reports(void);
extern void test_gps_detects_baud_by_listening(void);

// Navigation tests
extern void test_attitude_gps_reacquisition_does_not_snap_yaw(void);
extern void test_attitude_rth_sideways_motion_does_not_correct_heading(void);
extern void test_attitude_rth_large_heading_error_can_recover(void);
extern void test_attitude_heading_correction_is_sample_rate_independent(void);

// Common setUp and tearDown
void setUp(void) {
  // Reset hardware mocks before each test
  mock_hardware_reset_all();
  time_test_reset();
  profile_mutex_init();
}

void tearDown(void) {
  // No specific cleanup needed
}

// Main test runner
int main(int argc, char **argv) {
  if (!test_storage_open()) return 1;
  UNITY_BEGIN();
  RUN_TEST(test_rx_serial_protocol_selects_port_configuration);
  RUN_TEST(test_rx_serial_autodetect_selects_protocol_in_profile);
  RUN_TEST(test_rx_serial_autodetect_blocks_power_up_arm_switch);
  RUN_TEST(test_stick_wizard_preserves_idle_throttle_and_defers_save);
  RUN_TEST(test_rx_reset_bind_clears_data_and_requests_dsm_bind);
  RUN_TEST(test_rx_transport_leaves_conditioning_to_flight);
  RUN_TEST(test_vbat_integrates_current_over_elapsed_time);
  RUN_TEST(test_vbat_runs_on_fixed_period);
  RUN_TEST(test_vbat_current_filter_step_response);
  RUN_TEST(test_vbat_sag_compensation_learns_current_resistance);
  RUN_TEST(test_vbat_sag_compensation_uses_throttle_without_current_sensor);
  RUN_TEST(test_vbat_sag_compensation_ignores_discharge);
  RUN_TEST(test_vbat_sag_compensation_learns_only_in_air);
  RUN_TEST(test_vbat_filtered_warning_has_hysteresis);
  RUN_TEST(test_vbat_detects_cell_count_across_charge);
  RUN_TEST(test_vbat_detects_liion_cell_count_at_lower_charge);
  RUN_TEST(test_vbat_redetects_cells_when_battery_connects);
  RUN_TEST(test_crsf_battery_current_units);
  RUN_TEST(test_rx_mailbox_coalesces_complete_frames);
  RUN_TEST(test_io_worker_publishes_rx_without_configuration_wait);
  RUN_TEST(test_io_worker_services_cadence_without_notification);
  RUN_TEST(test_flight_native_timer_period_and_coalescing);
  RUN_TEST(test_flight_maintenance_wait_teaches_no_gyro_bias);
  RUN_TEST(test_flight_system_load_tracks_idle_share);
  RUN_TEST(test_flight_timing_separates_runtime_and_period_across_wrap);
  RUN_TEST(test_flight_rate_fallback_cap_and_no_automatic_speedup);
  RUN_TEST(test_flight_rate_fallback_reserves_worker_time_with_background_gyro);
  RUN_TEST(test_flight_maintenance_reset_excludes_delays_and_restarts_average);
  RUN_TEST(test_flight_gyro_pll_tracks_drift_and_mpu6000_phase);
  RUN_TEST(test_flight_gyro_pll_reacquires_and_preserves_fallback);
  RUN_TEST(test_flight_gyro_pll_tolerates_missed_edges);
#ifdef VEHICLE_MULTI
  RUN_TEST(test_flight_navigation_cadence_configuration_and_wrap);
#endif
  RUN_TEST(test_threads_suspend_ground_workers_with_pending_work);
  RUN_TEST(test_imu_without_gps_publishes_tilt_without_heading_estimator);
  RUN_TEST(test_osd_looptime_warning_is_temporary_until_2khz);
  RUN_TEST(test_osd_mission_status_names_the_waypoint);
  RUN_TEST(test_osd_warns_without_home);
  RUN_TEST(test_osd_rx_link_shows_rssi_dbm_and_snr);
  RUN_TEST(test_osd_element_options_and_units);
  RUN_TEST(test_osd_horizon_follows_attitude);
  RUN_TEST(test_osd_symbol_elements);
  RUN_TEST(test_osd_transfer_is_bounded_and_retries);
  RUN_TEST(test_osd_blackbox_notice_once_per_log);
  RUN_TEST(test_osd_merges_short_gaps_and_retries);
  RUN_TEST(test_osd_render_completes_before_transfer);
  RUN_TEST(test_osd_aux_output_menu_is_reachable);
  RUN_TEST(test_osd_renders_latest_telemetry);
  RUN_TEST(test_osd_worker_serializes_configuration_and_keeps_rendering_armed);
  RUN_TEST(test_osd_msp_keeps_telemetry_but_rejects_airborne_maintenance);
  RUN_TEST(test_msp_maintenance_rechecks_arming_after_configuration_wait);
  RUN_TEST(test_gestures_shortcuts_and_clock_wrap);
  RUN_TEST(test_gestures_menu_taps_and_hold_repeat);
  RUN_TEST(test_gestures_reset_disabled_mode_changes_and_ambiguous_input);
  RUN_TEST(test_gestures_threshold_crossing_and_long_shortcut_press);
  RUN_TEST(test_gestures_slow_stick_travel);
  RUN_TEST(test_baro_altitude_reference_without_gps);
  RUN_TEST(test_resource_timer_tag_roundtrip);
  RUN_TEST(test_sdcard_csd_capacity);
  RUN_TEST(test_sdcard_target_cbor);
  RUN_TEST(test_target_defaults_cbor_decode);
  RUN_TEST(test_target_defaults_apply);
  RUN_TEST(test_target_defaults_storage_capacity);
  RUN_TEST(test_pinio_polarity_defaults_and_independent_switches);
  RUN_TEST(test_pinio_target_changes_require_reinitialization);
  RUN_TEST(test_pinio_defers_swd_until_switched_on);
  RUN_TEST(test_pinio_target_cbor_roundtrip);
  RUN_TEST(test_aux_output_constants_apply_without_receiver_frames);
  RUN_TEST(test_sdcard_transport_initialization);
  RUN_TEST(test_sdcard_transport_late_insertion);
  RUN_TEST(test_sdcard_transport_reads);
  RUN_TEST(test_sdcard_transport_writes);
  RUN_TEST(test_sdcard_transport_errors);
  RUN_TEST(test_sdcard_transport_busy_and_timer_wrap);
  RUN_TEST(test_sdcard_device_samples_during_write);

  RUN_TEST(test_sdft_batches_match_direct_transform);
  RUN_TEST(test_sdft_tracks_tones_across_sample_rates);
  RUN_TEST(test_sdft_tracks_frequency_sweep);
  RUN_TEST(test_sdft_waits_for_complete_spectrum);
  RUN_TEST(test_sdft_resets_history_on_sample_rate_change);

  // Filter tests
  RUN_TEST(test_filter_init);
  RUN_TEST(test_filter_coeff_applies_type_change);
  RUN_TEST(test_output_masks_hold_only_usable_outputs_and_rules);
  RUN_TEST(test_target_decode_keeps_dshot_on_the_first_outputs);
  RUN_TEST(test_atan2approx_accuracy);
  RUN_TEST(test_filter_reconfigure_type);
  RUN_TEST(test_notch_matches_reference_with_changing_frequency);
  RUN_TEST(test_filter_lowpass_pt1);
  RUN_TEST(test_filter_highfreq_attenuation);
  RUN_TEST(test_filter_reset);
  RUN_TEST(test_filter_types);
  RUN_TEST(test_filter_channels_independent);
  RUN_TEST(test_filter_cascade);

  // IMU tests
  RUN_TEST(test_imu_gravity_vector_init);
  RUN_TEST(test_imu_gyro_integration);
  RUN_TEST(test_imu_accel_fusion_ground);
  RUN_TEST(test_imu_accel_magnitude_rejection);
  RUN_TEST(test_imu_zero_gravity_vector_does_not_nan);
  RUN_TEST(test_imu_attitude_calculation);
  RUN_TEST(test_imu_in_flight_behavior);
  RUN_TEST(test_imu_gps_fusion_low_speed);
  RUN_TEST(test_imu_gps_fusion_poor_accuracy);

  // Vector tests
  RUN_TEST(test_vec3_magnitude);
  RUN_TEST(test_vec3_rotate);
  RUN_TEST(test_vec3_from_array);
  RUN_TEST(test_vec3_compress);
  RUN_TEST(test_vec4_from_array);
  RUN_TEST(test_vec4_compress);
  RUN_TEST(test_vector_union_access);
  RUN_TEST(test_vec3_rotate_edge_cases);

  // CRC tests
  RUN_TEST(test_crc8_single_byte);
  RUN_TEST(test_crc8_data_array);
  RUN_TEST(test_crc8_empty_data);
  RUN_TEST(test_crc8_properties);
  RUN_TEST(test_crc8_initial_values);
  RUN_TEST(test_crc8_sequential_calculation);
  RUN_TEST(test_crc8_known_values);
  RUN_TEST(test_crc16_ccitt_check_value);

  // Ring buffer tests
  RUN_TEST(test_ring_buffer_init);
  RUN_TEST(test_ring_buffer_single_write_read);
  RUN_TEST(test_ring_buffer_multiple_write_read);
  RUN_TEST(test_ring_buffer_multi_operations);
  RUN_TEST(test_ring_buffer_full);
  RUN_TEST(test_ring_buffer_empty_read);
  RUN_TEST(test_ring_buffer_wrap_around);
  RUN_TEST(test_ring_buffer_clear);
  RUN_TEST(test_ring_buffer_partial_multi_write);
  RUN_TEST(test_ring_buffer_partial_multi_read);

  // CBOR tests
  RUN_TEST(test_cbor_profile_servo_rate_roundtrip);
  RUN_TEST(test_cbor_profile_metadata_reports_firmware);
  RUN_TEST(test_cbor_enum_wire_format);
  RUN_TEST(test_cbor_failed_enum_decode_preserves_value);
  RUN_TEST(test_cbor_gpio_and_array_bounds);

  // LZSS tests
  RUN_TEST(test_lzss_roundtrip);
  RUN_TEST(test_quic_compresses_reply_only_when_requested);

  // Mission tests
  RUN_TEST(test_mission_full_route_roundtrip);
  RUN_TEST(test_mission_rejects_oversized_and_out_of_range_routes);
  RUN_TEST(test_mission_waypoint_types);
  RUN_TEST(test_mission_arcs);
  RUN_TEST(test_mission_upload_persists_and_rejects_invalid_routes);
  RUN_TEST(test_mission_crc_covers_the_sent_route);
  RUN_TEST(test_mission_link_replaces_the_route_and_saves_it_on_the_ground);

  // SPI tests
  RUN_TEST(test_spi_initial_state);
  RUN_TEST(test_spi_init);
  RUN_TEST(test_spi_txn_queue);
  RUN_TEST(test_spi_txn_full_queue);
  RUN_TEST(test_spi_sdcard_block_transfers);
  RUN_TEST(test_spi_dma_ready);
  RUN_TEST(test_spi_reconfigure);
  RUN_TEST(test_sdcard_spi_async_busy_deadline);
  RUN_TEST(test_sdcard_spi_async_command_and_data);

  // ADC tests
  RUN_TEST(test_adc_init);
  RUN_TEST(test_adc_read_temperature);
  RUN_TEST(test_adc_read_vbat);
  RUN_TEST(test_adc_read_ibat);
  RUN_TEST(test_adc_current_preserves_fractional_millivolts);
  RUN_TEST(test_adc_window_averages_every_scan);
  RUN_TEST(test_adc_incomplete_window_keeps_accumulating);
  RUN_TEST(test_adc_window_skips_absent_external_channels);

  // Serial tests
  RUN_TEST(test_serial_init);
  RUN_TEST(test_serial_write_bytes);
  RUN_TEST(test_serial_write_bytes_null_port);
  RUN_TEST(test_serial_write_bytes_null_data);
  RUN_TEST(test_serial_write_bytes_zero_count);
  RUN_TEST(test_serial_port_defs);
  RUN_TEST(test_serial_read_bytes);
  RUN_TEST(test_serial_drain);

  // Blackbox tests
  RUN_TEST(test_blackbox_delta_int16);
  RUN_TEST(test_blackbox_compact_vec3_delta);
  RUN_TEST(test_blackbox_compact_vec4_delta);
  RUN_TEST(test_blackbox_vec3_zero_detection);
  RUN_TEST(test_blackbox_vec4_zero_detection);
  RUN_TEST(test_blackbox_debug_change_detection);
  RUN_TEST(test_blackbox_navigation_roundtrip_and_unchanged_home);
  RUN_TEST(test_blackbox_state_roundtrip_and_unchanged_state);
  RUN_TEST(test_blackbox_gps_velocity_follows_state);
  RUN_TEST(test_blackbox_attitude_yaw_crosses_south);
  RUN_TEST(test_blackbox_gps_fix_records_navigation_status);
  RUN_TEST(test_blackbox_full_frame_fits_device_buffer);
  RUN_TEST(test_blackbox_rx_link_records_crsf_statistics);
  RUN_TEST(test_blackbox_battery_and_velocity_follow_rx_link);
  RUN_TEST(test_flash_streams_without_startup_erase_and_commits_at_stop);
  RUN_TEST(test_flash_flushes_last_page_at_capacity);
  RUN_TEST(test_blackbox_captures_before_delayed_encoding);
  RUN_TEST(test_blackbox_runs_in_own_freertos_task);
  RUN_TEST(test_blackbox_queue_overrun_and_session_drain);
  RUN_TEST(test_blackbox_storage_stall_and_rejected_delta);
  RUN_TEST(test_blackbox_file_records_start_datetime);
  RUN_TEST(test_blackbox_sleeps_until_recording_or_reset);
  RUN_TEST(test_blackbox_wakes_for_samples_and_storage);
  RUN_TEST(test_blackbox_completion_bursts_share_cpu);
  RUN_TEST(test_blackbox_simulator_full_storage_sleeps);
  RUN_TEST(test_blackbox_erase_waits_for_storage);
  RUN_TEST(test_blackbox_iframe_encoding);
  RUN_TEST(test_blackbox_pframe_encoding);
  RUN_TEST(test_blackbox_p_frame_trims_unchanged_tail);
  RUN_TEST(test_blackbox_frame_type_bit);
  RUN_TEST(test_blackbox_ends_full_log_on_a_whole_frame);
  RUN_TEST(test_blackbox_cpu_load_delta);
  RUN_TEST(test_blackbox_delta_overflow);
  RUN_TEST(test_blackbox_pframe_field_optimization);
  RUN_TEST(test_blackbox_cbor_vec3_roundtrip);
  RUN_TEST(test_blackbox_cbor_vec4_roundtrip);
  RUN_TEST(test_blackbox_iframe_interval);

  // Failsafe tests
  RUN_TEST(test_failsafe_holds_last_values_before_hold_timeout);
  RUN_TEST(test_failsafe_blocks_outputs_while_rx_not_ready);
  RUN_TEST(test_failsafe_stage1_applies_neutral_fallback);
  RUN_TEST(test_failsafe_stage2_drop_blocks_outputs_and_disarms);
#ifdef VEHICLE_MULTI
  RUN_TEST(test_failsafe_stage1_retains_idle_throttle_until_recovery_or_drop);
  RUN_TEST(test_failsafe_rth_keeps_outputs_allowed_past_stage2_time);
  RUN_TEST(test_failsafe_mission_rides_out_a_brief_loss);
  RUN_TEST(test_failsafe_guided_rides_out_a_brief_loss);
#endif
  RUN_TEST(test_failsafe_recovery_clears_with_arm_switch_high_but_blocks_rearm);
  RUN_TEST(test_failsafe_repeated_loss_keeps_outputs_blocked_after_stage2);
  RUN_TEST(test_failsafe_blocks_new_arming_while_outputs_are_allowed);
  RUN_TEST(test_failsafe_hold_keeps_existing_arm_until_stage2);
  RUN_TEST(test_regular_rearm_requires_prearm_cycle_after_disarm);
  RUN_TEST(test_uncalibrated_gyro_blocks_arming_until_calibrated);
  RUN_TEST(test_default_prearm_allows_regular_rearm_when_always_on);
  RUN_TEST(test_failsafe_rearm_allows_held_prearm_after_drop);
  RUN_TEST(test_failsafe_recovery_blocks_automatic_rearm_when_arm_stays_held);
  RUN_TEST(test_sbus_failsafe_frame_does_not_refresh_last_frame_time);
  RUN_TEST(test_crsf_no_frame_timeout_forces_rssi_to_zero);
  RUN_TEST(test_crsf_channel_frame_clears_signal_lost_on_recovery);
  RUN_TEST(test_crsf_drains_queued_frames_and_preserves_partial_frame);
  RUN_TEST(test_sbus_drain_keeps_last_valid_channels);
  RUN_TEST(test_crsf_channel_frame_allows_stage2_failsafe_recovery);
  RUN_TEST(test_crsf_v3_subset_channel_frame_clears_signal_lost_on_recovery);
  RUN_TEST(test_crsf_v3_subset_channel_frame_handles_offset_10bit_channels);
  RUN_TEST(test_crsf_speed_proposal_accepts_baudrate_after_response_flush_and_delay);
  RUN_TEST(test_crsf_speed_proposal_rejects_baudrate_above_limit);
  RUN_TEST(test_crsf_negotiated_baudrate_falls_back_to_default_on_parse_errors);
  RUN_TEST(test_crsf_negotiated_baudrate_falls_back_to_default_on_serial_errors);
  RUN_TEST(test_crsf_negotiated_baudrate_does_not_fallback_on_silence);
  RUN_TEST(test_crsf_device_ping_queues_device_info_immediately);
  RUN_TEST(test_crsf_device_ping_uses_ping_origin_as_device_info_destination);
  RUN_TEST(test_crsf_gps_extended_frame_uses_gps_status);
  RUN_TEST(test_crsf_gps_frame_units);
  RUN_TEST(test_crsf_baro_altitude_frame_packing);
  RUN_TEST(test_crsf_flight_mode_frame_reports_mode_text);
  RUN_TEST(test_crsf_attitude_frame_units_order_and_crc);
  RUN_TEST(test_crsf_serial_telemetry_schedules_attitude);
  RUN_TEST(test_crsf_gps_time_frame_follows_clock);
  RUN_TEST(test_crsf_serial_telemetry_rate_limits_gps_time);
  RUN_TEST(test_crsf_gps_home_frame_follows_home);
  RUN_TEST(test_crsf_serial_telemetry_rate_limits_gps_home);
  RUN_TEST(test_crsf_serial_telemetry_schedules_baro_altitude_with_barometer);
  RUN_TEST(test_crsf_msp_request_queues_response_immediately);
  RUN_TEST(test_crsf_msp_accepts_broadcast_destination);
  RUN_TEST(test_crsf_quic_session_serves_configurator_requests);
  RUN_TEST(test_crsf_quic_session_paces_standard_telemetry);
  RUN_TEST(test_crsf_quic_rt_serves_the_ground_station_while_armed);
  RUN_TEST(test_crsf_link_statistics_updates_collected_stats);
  RUN_TEST(test_crsf_tx_link_statistics_updates_direct_lqi);
  RUN_TEST(test_crsf_extended_tx_link_statistics_select_active_antenna);
  RUN_TEST(test_crsf_rx_link_statistics_updates_direct_lqi_and_downlink_stats);

  // Attitude tests
  RUN_TEST(test_attitude_initial_state);
  RUN_TEST(test_attitude_level_flight);
  RUN_TEST(test_attitude_accepts_scaled_gravity_vector);
  RUN_TEST(test_attitude_ignores_invalid_gravity_vector);
  RUN_TEST(test_attitude_converges_faster_when_disarmed);
  RUN_TEST(test_attitude_roll_rotation);
  RUN_TEST(test_attitude_pitch_rotation);
  RUN_TEST(test_attitude_yaw_rotation);
  RUN_TEST(test_attitude_accel_correction);
  RUN_TEST(test_attitude_gps_heading_fusion);
  RUN_TEST(test_attitude_gps_suppression_yaw_stick);
  RUN_TEST(test_attitude_gps_suppression_roll);
  RUN_TEST(test_attitude_no_gps_when_stationary);
  RUN_TEST(test_attitude_gps_heading_requires_fresh_sample);
  RUN_TEST(test_attitude_quaternion_normalization);
  RUN_TEST(test_attitude_heading_wraparound);
  RUN_TEST(test_attitude_acquisition_rejects_bad_course);
  RUN_TEST(test_attitude_course_accuracy_tapers_recovery);
  RUN_TEST(test_attitude_forward_flight_builds_and_hover_retains_confidence);
  RUN_TEST(test_attitude_rth_weak_aligned_course_retains_confidence);
  RUN_TEST(test_attitude_nav_course_offset);
  RUN_TEST(test_attitude_yaw_between_gps_samples_suppresses_correction);
  RUN_TEST(test_gps_configuration_and_fix_validity);
  RUN_TEST(test_gps_burst_resumes_partial_packet);
  RUN_TEST(test_gps_nav_sat_counts_all_satellites);
  RUN_TEST(test_gps_ground_and_airborne_configuration);
  RUN_TEST(test_gps_satellite_and_fix_loss_remain_visible_armed);
  RUN_TEST(test_gps_stamps_solutions_by_receiver_epoch);
  RUN_TEST(test_gps_m10_constellations_select_rate_and_fall_back);
  RUN_TEST(test_gps_interference_reports);
  RUN_TEST(test_gps_detects_baud_by_listening);
  RUN_TEST(test_datetime_epoch_conversion);
  RUN_TEST(test_gps_time_sets_free_running_clock);
  RUN_TEST(test_attitude_gps_reacquisition_does_not_snap_yaw);
  RUN_TEST(test_attitude_rth_sideways_motion_does_not_correct_heading);
  RUN_TEST(test_attitude_rth_large_heading_error_can_recover);
  RUN_TEST(test_attitude_heading_correction_is_sample_rate_independent);
  RUN_TEST(test_attitude_rth_recovery_strengthens_when_moving_away);
  RUN_TEST(test_attitude_rth_recovery_requires_valid_course_and_phase);
  RUN_TEST(test_attitude_normal_heading_pitch_weight_matches_vehicle);
  RUN_TEST(test_attitude_imu_pipeline_roll_and_pitch);
  RUN_TEST(test_attitude_imu_pipeline_yaw_while_tilted);
  RUN_TEST(test_attitude_imu_pipeline_learns_gyro_bias);
  RUN_TEST(test_attitude_imu_pipeline_turn_teaches_no_gyro_bias);
  RUN_TEST(test_attitude_imu_pipeline_learns_gyro_bias_before_takeoff);
  RUN_TEST(test_attitude_imu_pipeline_handling_teaches_no_gyro_bias);
  RUN_TEST(test_attitude_imu_pipeline_unobserved_gyro_bias_decays);
  RUN_TEST(test_attitude_euler_pitch_saturates_at_vertical);
#ifndef VEHICLE_WING
  // Wings remove turn acceleration from body rates instead.
  RUN_TEST(test_attitude_imu_pipeline_drag_deceleration_stays_level);
#endif
  RUN_TEST(test_gyro_cal_resting_window_averages_offset);
  RUN_TEST(test_gyro_cal_changing_rate_restarts_window);
  RUN_TEST(test_gyro_cal_steady_roll_never_passes);
  RUN_TEST(test_bmp280_raw_reference_sample_returns_pascals);
  RUN_TEST(test_bmp280_discards_unused_sample_nibbles);
  RUN_TEST(test_bmp388_raw_reference_sample_retains_cubic_correction);
  RUN_TEST(test_dshot_gcr_decodes_speeds_and_pin_masks);
  RUN_TEST(test_dshot_gcr_tolerates_edge_jitter);
  RUN_TEST(test_dshot_gcr_rejects_stopped_bad_crc_and_truncated);
  RUN_TEST(test_dshot_gcr_shares_the_idle_search_of_a_port);
  RUN_TEST(test_dshot_rpm_holds_through_lost_replies);
  RUN_TEST(test_dshot_gcr_buffer_size_matches_rate);
  const int result = UNITY_END();
  test_storage_close();
  return result;
}
