#include <unity.h>

#include <signal.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "control/control.h"
#include "control/output.h"
#include "core/profile.h"
#include "core/target.h"
#include "core/tasks.h"
#include "driver/adc.h"
#include "driver/serial.h"
#include "driver/time.h"
#include "io/vbat.h"
#include "rx/crsf.h"
#include "rx/rx.h"
#include "rx/rx_serial.h"
#include "rx/stick_wizard.h"
#include "util/ring_buffer.h"

extern uint16_t adc_set_raw_value(adc_chan_t chan, uint16_t value);

extern void simulator_rx_test_frame(const uint16_t *channels);

void test_crsf_battery_current_units() {
  const auto saved_state = state;
  uint8_t frame[CRSF_FRAME_SIZE_MAX] = {};
  const struct {
    float current_ma;
    uint16_t encoded_current;
  } cases[] = {{0, 0}, {12500, 125}, {100000, 1000}, {-100, 0}, {7000000, 65535}};
  for (const auto &test : cases) {
    state.ibat_filtered = test.current_ma;
    crsf_tlm_frame_battery_sensor(frame);
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_BATTERY_SENSOR, frame[2]);
    TEST_ASSERT_EQUAL_UINT16(test.encoded_current, (frame[5] << 8) | frame[6]);
  }
  state = saved_state;
}

static void rx_serial_test_port() {
  ring_buffer_clear(serial_rx.rx_buffer);
  ring_buffer_clear(serial_rx.tx_buffer);
  target.serial_ports[SERIAL_PORT1] = (target_serial_port_t){
      .index = 1,
      .rx = PIN_A10,
      .tx = PIN_A9,
      .inverter = PIN_NONE,
  };
  serial_rx.config.port = SERIAL_PORT_INVALID;
  profile.serial.rx = SERIAL_PORT1;
}

static void rx_serial_test_update() {
  if (rx_serial_check()) {
    simulator_rx_test_frame(rx_channels);
  }
  rx_update();
}

void test_rx_serial_protocol_selects_port_configuration() {
  const auto saved_state = state;
  const auto saved_profile = profile;
  const auto saved_target = target;
  rx_serial_test_port();

  profile.receiver.protocol = RX_PROTOCOL_SBUS;
  profile.receiver.invert = 1;
  rx_init();
  TEST_ASSERT_EQUAL(RX_PROTOCOL_SBUS, state.rx_protocol);
  TEST_ASSERT_EQUAL(SERIAL_PORT1, serial_rx.config.port);
  TEST_ASSERT_EQUAL_UINT32(100000, serial_rx.config.baudrate);
  TEST_ASSERT_EQUAL(SERIAL_STOP_BITS_2, serial_rx.config.stop_bits);
  TEST_ASSERT_TRUE(serial_rx.config.invert);

  // Inverted FPort runs full duplex, plain FPort half duplex.
  profile.receiver.protocol = RX_PROTOCOL_FPORT;
  rx_init();
  TEST_ASSERT_EQUAL_UINT32(115200, serial_rx.config.baudrate);
  TEST_ASSERT_TRUE(serial_rx.config.invert);
  TEST_ASSERT_FALSE(serial_rx.config.half_duplex);
  profile.receiver.invert = 0;
  rx_init();
  TEST_ASSERT_FALSE(serial_rx.config.invert);
  TEST_ASSERT_TRUE(serial_rx.config.half_duplex);

  // Protocols the build does not advertise, here an SPI radio without detected
  // hardware, are rejected.
  profile.receiver.protocol = static_cast<rx_protocol_t>(9);
  rx_init();
  TEST_ASSERT_EQUAL(RX_PROTOCOL_INVALID, profile.receiver.protocol);
  TEST_ASSERT_EQUAL(RX_PROTOCOL_INVALID, state.rx_protocol);

  state = saved_state;
  profile = saved_profile;
  target = saved_target;
}

void test_rx_serial_autodetect_selects_protocol_in_profile() {
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_profile = profile;
  const auto saved_target = target;
  rx_serial_test_port();
  flags = {};

  profile.receiver.protocol = RX_PROTOCOL_SERIAL_AUTO;
  profile.receiver.invert = 0;
  rx_init();
  TEST_ASSERT_EQUAL(RX_PROTOCOL_SERIAL_AUTO, state.rx_protocol);

  // Cycle the candidates until plain SBUS is on the port.
  bool sbus_candidate = false;
  for (uint32_t i = 0; i < 20 && !sbus_candidate; i++) {
    time_test_advance_us(1001000);
    rx_serial_check();
    sbus_candidate = serial_rx.config.baudrate == 100000 && !serial_rx.config.invert;
  }
  TEST_ASSERT_TRUE(sbus_candidate);

  uint8_t frame[25] = {};
  frame[0] = 0x0f;
  for (uint32_t i = 0; i < 41; i++) {
    ring_buffer_write_multi(serial_rx.rx_buffer, frame, sizeof(frame));
    rx_serial_test_update();
  }
  TEST_ASSERT_FALSE(flags.rx_ready);
  rx_process();

  TEST_ASSERT_EQUAL(RX_PROTOCOL_SBUS, state.rx_protocol);
  TEST_ASSERT_EQUAL(RX_PROTOCOL_SBUS, profile.receiver.protocol);
  TEST_ASSERT_EQUAL_UINT8(0, profile.receiver.invert);
  TEST_ASSERT_TRUE(flags.rx_ready);

  // Once locked, frames decode as the selected protocol.
  ring_buffer_write_multi(serial_rx.rx_buffer, frame, sizeof(frame));
  TEST_ASSERT_TRUE(rx_serial_check());

  state = saved_state;
  flags = saved_flags;
  profile = saved_profile;
  target = saved_target;
}

static void pack_sbus_ch4_frame(uint8_t frame[25], uint16_t ch2_throttle, uint16_t ch4_arm) {
  memset(frame, 0, 25);
  frame[0] = 0x0f;
  // Default role_map puts throttle on channel 2 (bits 22..32); AUX_ARMING uses channel 4 (bits 44..54).
  const uint64_t bits = (uint64_t)(992 & 0x07FF) |
                        ((uint64_t)(992 & 0x07FF) << 11) |
                        ((uint64_t)(ch2_throttle & 0x07FF) << 22) |
                        ((uint64_t)(992 & 0x07FF) << 33) |
                        ((uint64_t)(ch4_arm & 0x07FF) << 44);
  for (uint32_t i = 0; i < 7; i++) {
    frame[1 + i] = (bits >> (i * 8)) & 0xFF;
  }
}

void test_rx_serial_autodetect_blocks_power_up_arm_switch() {
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_profile = profile;
  const auto saved_target = target;

  state = {};
  flags = {};
  profile_set_defaults(&profile);
  rx_serial_test_port();
  profile.receiver.protocol = RX_PROTOCOL_SERIAL_AUTO;
  profile.receiver.invert = 0;
  profile.receiver.aux[AUX_ARMING] = (aux_function_map_t){RX_CHANNEL_5, AUX_VALUE_MID, AUX_VALUE_MAX};
  profile.receiver.aux[AUX_PREARM] = (aux_function_map_t){RX_CHANNEL_ON, 0, AUX_VALUE_MAX};
  state.looptime_autodetect = 1000.0f;
  rx_init();

  bool sbus_candidate = false;
  for (uint32_t i = 0; i < 20 && !sbus_candidate; i++) {
    time_test_advance_us(1001000);
    rx_serial_test_update();
    rx_process();
    control_update_arming();
    sbus_candidate = serial_rx.config.baudrate == 100000 && !serial_rx.config.invert;
  }
  TEST_ASSERT_TRUE(sbus_candidate);

  // Feed SBUS frames with idle throttle (172 -> 0.0, or 992 -> 0.5 on rover) and AUX_ARMING held high (1811).
#ifdef VEHICLE_ROVER
  const uint16_t safe_throttle = 992;
#else
  const uint16_t safe_throttle = 172;
#endif
  uint8_t armed_frame[25];
  pack_sbus_ch4_frame(armed_frame, safe_throttle, 1811);

  for (uint32_t i = 0; i < 45; i++) {
    ring_buffer_write_multi(serial_rx.rx_buffer, armed_frame, sizeof(armed_frame));
    rx_serial_test_update();
    // Simulate Flight running before and after IO publishes the locked frame.
    control_update_arming();
    TEST_ASSERT_FALSE(flags.arm_state);
    rx_process();
    control_update_arming();
    TEST_ASSERT_FALSE(flags.arm_state);
  }

  TEST_ASSERT_TRUE(flags.rx_ready);
  TEST_ASSERT_TRUE((flags.arming_disabled_flags & ARMING_DISABLED_ARM_SWITCH) != 0);

  // Lowering the arm switch clears the power-up latch, and raising it arms cleanly.
  uint8_t disarmed_frame[25];
  pack_sbus_ch4_frame(disarmed_frame, safe_throttle, 172);
  for (uint32_t i = 0; i < 8; i++) {
    ring_buffer_write_multi(serial_rx.rx_buffer, disarmed_frame, sizeof(disarmed_frame));
    rx_serial_test_update();
    rx_process();
    control_update_arming();
  }
  TEST_ASSERT_EQUAL_UINT32(0, flags.arming_disabled_flags & ARMING_DISABLED_ARM_SWITCH);
  TEST_ASSERT_FALSE(flags.arm_state);

  for (uint32_t i = 0; i < 8; i++) {
    ring_buffer_write_multi(serial_rx.rx_buffer, armed_frame, sizeof(armed_frame));
    rx_serial_test_update();
    rx_process();
    control_update_arming();
  }
  TEST_ASSERT_TRUE(flags.arm_state);

  state.aux_active = 0;
  flags.rx_ready = 0;
  control_update_arming();

  state = saved_state;
  flags = saved_flags;
  profile = saved_profile;
  target = saved_target;
}

void test_stick_wizard_preserves_idle_throttle_and_defers_save() {
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_profile = profile;

  state = {};
  flags = {};
  profile_set_defaults(&profile);
  profile_mutex_init();
  profile.receiver.protocol = RX_PROTOCOL_INVALID;
  state.looptime_autodetect = 1000.0f;
  rx_init();

  uint16_t frame[RX_CHANNEL_MAX] = {};
  frame[0] = 32768; // roll center
  frame[1] = 32768; // pitch center
#ifdef VEHICLE_ROVER
  frame[2] = 32768; // rover throttle trigger is spring-centered at neutral
#else
  frame[2] = 0;     // multi/wing throttle idle (-1.0 raw)
#endif
  frame[3] = 32768; // yaw/steering center

  simulator_rx_test_frame(frame);
  rx_update();
  rx_process();

  stick_wizard_start(true);
  TEST_ASSERT_EQUAL(STICK_WIZARD_START, state.stick_calibration_wizard);

  // Active stick wizard blocks arming.
  control_update_arming();
  TEST_ASSERT_TRUE((flags.arming_disabled_flags & ARMING_DISABLED_CONFIGURATOR) != 0);

  simulator_rx_test_frame(frame);
  rx_update();
  rx_process();
  TEST_ASSERT_EQUAL(STICK_WIZARD_CAPTURE_STICKS, state.stick_calibration_wizard);

  // Sweep sticks to min and max across the USB capture window, returning to idle/neutral throttle.
  frame[0] = 0;
  frame[1] = 0;
  frame[2] = 0;
  frame[3] = 0;
  simulator_rx_test_frame(frame);
  rx_update();
  time_test_advance_us(1000000);
  rx_process();

  frame[0] = 65535;
  frame[1] = 65535;
  frame[2] = 65535;
  frame[3] = 65535;
  simulator_rx_test_frame(frame);
  rx_update();
  time_test_advance_us(1000000);
  rx_process();

  frame[0] = 32768;
  frame[1] = 32768;
#ifdef VEHICLE_ROVER
  frame[2] = 32768;
#else
  frame[2] = 0; // Pilot leaves throttle at idle entering confirmation.
#endif
  frame[3] = 32768;
  simulator_rx_test_frame(frame);
  rx_update();
  time_test_advance_us(18100000);
  rx_process();
  TEST_ASSERT_EQUAL(STICK_WIZARD_WAIT_FOR_CONFIRM, state.stick_calibration_wizard);

  // Confirm calibration by sweeping all roles to min and max again.
  frame[0] = 0;
  frame[1] = 0;
  frame[2] = 0;
  frame[3] = 0;
  simulator_rx_test_frame(frame);
  rx_update();
  time_test_advance_us(100000);
  rx_process();
  TEST_ASSERT_EQUAL(STICK_WIZARD_WAIT_FOR_CONFIRM, state.stick_calibration_wizard);

  frame[0] = 65535;
  frame[1] = 65535;
  frame[2] = 65535;
  frame[3] = 65535;
  simulator_rx_test_frame(frame);
  rx_update();
  time_test_advance_us(100000);
  rx_process();
  // Flight marks CONFIRMED without blocking on flash; USB worker completes the save.
  TEST_ASSERT_EQUAL(STICK_WIZARD_CONFIRMED, state.stick_calibration_wizard);
  stick_wizard_save_update();
  TEST_ASSERT_EQUAL(STICK_WIZARD_SUCCESS, state.stick_calibration_wizard);

  // Idle/minimum throttle must remain finite and map to 0.0 across vehicles.
  frame[0] = 32768;
  frame[1] = 32768;
  frame[2] = 0;
  frame[3] = 32768;
  for (uint32_t i = 0; i < 16; i++) {
    simulator_rx_test_frame(frame);
    rx_update();
    rx_process();
  }
  TEST_ASSERT_TRUE(isfinite(state.rx_filtered.throttle));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, state.rx_filtered.throttle);

  // Full throttle maps to 1.0.
  frame[2] = 65535;
  for (uint32_t i = 0; i < 16; i++) {
    simulator_rx_test_frame(frame);
    rx_update();
    rx_process();
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, state.rx_filtered.throttle);

  state = saved_state;
  flags = saved_flags;
  profile = saved_profile;
}

void test_rx_reset_bind_clears_data_and_requests_dsm_bind() {
  const auto saved_profile = profile;

  profile.receiver.protocol = RX_PROTOCOL_CRSF;
  memset(profile.receiver.bind.raw, 0xAA, BIND_RAW_STORAGE_SIZE);
  rx_reset_bind();
  for (uint32_t i = 0; i < BIND_RAW_STORAGE_SIZE; i++)
    TEST_ASSERT_EQUAL_UINT8(0, profile.receiver.bind.raw[i]);

  profile.receiver.protocol = RX_PROTOCOL_DSM;
  memset(profile.receiver.bind.raw, 0xAA, BIND_RAW_STORAGE_SIZE);
  rx_reset_bind();
  TEST_ASSERT_EQUAL_UINT8(1, profile.receiver.bind.dsm.bind_request);
  for (uint32_t i = sizeof(profile_receiver_bind_dsm_t); i < BIND_RAW_STORAGE_SIZE; i++)
    TEST_ASSERT_EQUAL_UINT8(0, profile.receiver.bind.raw[i]);

  profile = saved_profile;
}

void test_rx_transport_leaves_conditioning_to_flight() {
  const auto saved_state = state;
  const auto saved_protocol = profile.receiver.protocol;
  profile.receiver.protocol = RX_PROTOCOL_INVALID;
  state.rx_filter_hz = 20.0f;
  state.looptime_autodetect = 125.0f;
  rx_init();

  state.rx.roll = 1.0f;
  state.rx_filtered.roll = 0.0f;
  rx_update();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.rx_filtered.roll);

  rx_process();
  const float first = state.rx_filtered.roll;
  TEST_ASSERT_TRUE(first > 0.0f && first < 1.0f);
  // Smoothing must keep advancing even when transport has not run again.
  rx_process();
  TEST_ASSERT_TRUE(state.rx_filtered.roll > first);
  TEST_ASSERT_TRUE(state.rx_filtered.roll < 1.0f);

  state.rx_filter_hz = 0.0f;
  state.rx.roll = 2.0f;
  state.rx.throttle = -1.0f;
  rx_update();
  TEST_ASSERT_EQUAL_FLOAT(2.0f, state.rx.roll);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, state.rx.throttle);
  rx_process();
  TEST_ASSERT_EQUAL_FLOAT(1.0f, state.rx_filtered.roll);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.rx_filtered.throttle);

  state = saved_state;
  profile.receiver.protocol = saved_protocol;
}

void test_rx_mailbox_coalesces_complete_frames() {
  const auto saved_state = state;
  const auto saved_flags = flags;
  const auto saved_profile = profile;
  profile.receiver.protocol = RX_PROTOCOL_INVALID;
  flags = {};
  rx_init();
  uint16_t channels[RX_CHANNEL_MAX];
  for (auto &channel : channels) channel = 1000;
  simulator_rx_test_frame(channels);
  rx_update();
  for (auto &channel : channels) channel = 2000;
  simulator_rx_test_frame(channels);
  rx_update();
  for (auto channel : state.rx_channels) TEST_ASSERT_EQUAL_UINT16(0, channel);

  // A decoder may be building another frame when Flight preempts it.
  rx_channels[0] = 3000;
  rx_process();
  for (auto channel : state.rx_channels) TEST_ASSERT_EQUAL_UINT16(2000, channel);
  rx_process();
  TEST_ASSERT_EQUAL_UINT16(2000, state.rx_channels[0]);

  state = saved_state;
  flags = saved_flags;
  profile = saved_profile;
}

static void io_test_flight(void *) {
  flags = {};
  state = {};
  profile_set_defaults(&profile);
  output_masks_update();
  profile.receiver.protocol = RX_PROTOCOL_INVALID;
  profile.serial.gps = SERIAL_PORT_INVALID;
  profile.voltage.lipo_cell_count = 1;
  state.looptime_autodetect = 1000;
  rx_init();
  adc_init();
  // The tick hook converts; let it complete the first window.
  vTaskDelay(2);
  vbat_init();
  profile_mutex_init();
  if (xSemaphoreTake(profile_mutex, 0) != pdTRUE) _exit(1);
  thread_start(THREAD_IO);

  uint16_t channels[RX_CHANNEL_MAX];
  for (auto &channel : channels) channel = 1000;
  simulator_rx_test_frame(channels);
  // A different source arriving before IO runs must preserve the RX bit.
  xTaskNotify(threads[THREAD_IO].handle, IO_WORK_BARO, eSetBits);
  vTaskDelay(3);
  // Receiving does not wait for configuration ownership; Flight still owns
  // channel publication and conditioning.
  if (state.rx_channels[0] != 0) _exit(2);
  rx_process();
  for (auto channel : state.rx_channels) if (channel != 1000) _exit(4);

  flags.arm_state = 1;
  threads_update();
  for (auto &channel : channels) channel = 2000;
  simulator_rx_test_frame(channels);
  vTaskDelay(3);
  rx_process();
  for (auto channel : state.rx_channels) if (channel != 2000) _exit(5);
  if (eTaskGetState(threads[THREAD_IO].handle) == eSuspended) _exit(6);
  xSemaphoreGive(profile_mutex);
  _exit(0);
}

void test_io_worker_publishes_rx_without_configuration_wait() {
  const pid_t child = fork();
  TEST_ASSERT_TRUE(child >= 0);
  if (child == 0) {
    threads[THREAD_FLIGHT].entry = io_test_flight;
    thread_start(THREAD_FLIGHT);
    vTaskStartScheduler();
    _exit(7);
  }
  int status;
  for (unsigned i = 0; i < 2000; i++) {
    if (waitpid(child, &status, WNOHANG) == child) {
      TEST_ASSERT_TRUE(WIFEXITED(status));
      TEST_ASSERT_EQUAL_INT(0, WEXITSTATUS(status));
      return;
    }
    usleep(1000);
  }
  kill(child, SIGKILL);
  waitpid(child, &status, 0);
  TEST_FAIL_MESSAGE("IO worker stalled");
}

static void io_cadence_test_flight(void *) {
  flags = {};
  state = {};
  profile_set_defaults(&profile);
  output_masks_update();
  profile.receiver.protocol = RX_PROTOCOL_INVALID;
  profile.serial.gps = SERIAL_PORT_INVALID;
  profile.voltage.lipo_cell_count = 1;
  profile.voltage.ibat_scale = 1000;
  target.ibat = PIN_A2;
  state.looptime_autodetect = 1000;
  rx_init();
  adc_init();
  adc_set_raw_value(ADC_CHAN_IBAT, 1000);
  vTaskDelay(2);
  vbat_init();
  profile_mutex_init();
  xSemaphoreTake(profile_mutex, 0);
  thread_start(THREAD_IO);
  vTaskDelay(2);
  xSemaphoreGive(profile_mutex);

  // No notification of any kind: the cadence deadlines alone must wake the
  // worker and run the measurement pass.
  for (unsigned i = 0; i < 50; i++) {
    time_test_advance_us(1000);
    vTaskDelay(1);
  }
  if (!(state.ibat_drawn > 0)) _exit(2);
  const float before = state.ibat_drawn;
  // Repeated RX wakes must not postpone the battery's own deadline.
  for (unsigned i = 0; i < 50; i++) {
    time_test_advance_us(1000);
    xTaskNotify(threads[THREAD_IO].handle, IO_WORK_RX, eSetBits);
    vTaskDelay(1);
  }
  if (!(state.ibat_drawn > before)) _exit(5);
  if (eTaskGetState(threads[THREAD_IO].handle) == eSuspended) _exit(3);
  _exit(0);
}

void test_io_worker_services_cadence_without_notification() {
  const pid_t child = fork();
  TEST_ASSERT_TRUE(child >= 0);
  if (child == 0) {
    threads[THREAD_FLIGHT].entry = io_cadence_test_flight;
    thread_start(THREAD_FLIGHT);
    vTaskStartScheduler();
    _exit(4);
  }
  int status;
  for (unsigned i = 0; i < 2000; i++) {
    if (waitpid(child, &status, WNOHANG) == child) {
      TEST_ASSERT_TRUE(WIFEXITED(status));
      TEST_ASSERT_EQUAL_INT(0, WEXITSTATUS(status));
      return;
    }
    usleep(1000);
  }
  kill(child, SIGKILL);
  waitpid(child, &status, 0);
  TEST_FAIL_MESSAGE("IO worker stalled");
}
