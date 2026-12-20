#include <atomic>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "config/feature.h"

#include "control/control.h"
#include "control/navigation.h"
#ifdef VEHICLE_ROVER
#include "control/rover/control.h"
#else
#include "control/pid.h"
#endif
#include "control/imu.h"
#include "control/sixaxis.h"
#include "core/debug.h"
#include "core/failloop.h"
#include "core/flash.h"
#include "core/profile.h"
#include "core/project.h"
#include "core/tasks.h"
#include "core/target.h"
#include "driver/adc.h"
#include "driver/baro/baro.h"
#include "driver/gpio.h"
#include "driver/gyro/gyro.h"
#include "driver/interrupt.h"
#include "driver/motor.h"
#include "driver/reset.h"
#include "driver/rgb_led.h"
#include "driver/servo.h"
#include "driver/time.h"
#include "driver/timer.h"
#include "driver/usb.h"
#include "io/blackbox.h"
#include "io/buzzer.h"
#include "io/gps.h"
#include "io/led.h"
#include "io/pinio.h"
#include "io/simulator.h"
#include "io/usb_configurator.h"
#include "io/vbat.h"
#include "io/vtx.h"
#include "osd/render.h"
#include "rx/rx.h"
#include "util/filter.h"

static constexpr uint32_t FLIGHT_TIMER_HZ = 2000000;
static constexpr uint32_t FLIGHT_TIMER_CYCLES = SYS_CLOCK_FREQ_HZ / FLIGHT_TIMER_HZ;
static constexpr uint32_t GYRO_PHASE_MARGIN = US_TO_CYCLES(4);

static timer_index_t flight_timer;
static uint32_t last_loop_cycles;
// Loop cycles not yet counted into state.uptime_ms and state.armtime_ms.
static uint32_t uptime_remainder;
static uint32_t armtime_remainder;
static uint32_t runtime_sum;
static uint8_t runtime_samples;
static std::atomic<bool> skip_loop_sample;
static_assert(std::atomic<bool>::is_always_lock_free);

static std::atomic<uint32_t> flight_nominal_period;
static_assert(std::atomic<uint32_t>::is_always_lock_free);
static uint32_t gyro_nominal_period;
// Timer IRQ owns the queued reload and fractional timer-tick remainder.
static uint32_t flight_reload_ticks;
static uint32_t flight_timer_remainder;
// CPU load window.
static bool load_window_started;
static uint32_t load_window_start_cycles;
static uint32_t load_window_start_idle;

extern "C" __attribute__((__used__)) void
memory_section_init() {
#ifdef USE_FAST_CODE
  extern uint8_t _fast_code_start;
  extern uint8_t _fast_code_end;
  extern uint8_t _fast_code_data;
  memcpy(&_fast_code_start, &_fast_code_data, (size_t)(&_fast_code_end - &_fast_code_start));
  // Neither ITCM nor CCM is behind an instruction cache; only the copy must
  // complete before the first fetch from it.
  __DSB();
  __ISB();
#endif
#ifdef USE_FAST_RAM
  extern uint8_t _fast_ram_start;
  extern uint8_t _fast_ram_end;
  extern uint8_t _fast_ram_data;
  memcpy(&_fast_ram_start, &_fast_ram_data, (size_t)(&_fast_ram_end - &_fast_ram_start));
#endif
#ifdef USE_DMA_RAM
  extern uint8_t _dma_ram_start;
  extern uint8_t _dma_ram_end;
  // SystemInit() already mapped DMA_RAM non-cacheable before enabling D-cache.
  memset(&_dma_ram_start, 0, (size_t)(&_dma_ram_end - &_dma_ram_start));
#endif
}

static void flight_timing_init() {
#if defined(USE_GYRO) || defined(USE_SIM)
  float target = gyro_update_period();
#else
  float target = LOOPTIME_MAX;
#endif
  gyro_nominal_period = US_TO_CYCLES(target);
  while (target < LOOPTIME_MAX)
    target *= 2.0f;
  state.looptime = target * 1e-6f;
  state.looptime_us = target;
  state.looptime_autodetect = target;
  state.looptime_warning = 0;
  state.uptime_ms = 0;
  state.armtime_ms = 0;
  uptime_remainder = 0;
  armtime_remainder = 0;
  runtime_sum = 0;
  runtime_samples = 0;
  skip_loop_sample = false;
  last_loop_cycles = time_cycles();
  flight_nominal_period = US_TO_CYCLES(target);
  flight_timer_remainder = 0;
}

void flight_reset_runtime() {
  // Maintenance can delay ground Flight while holding profile_mutex. Flight
  // consumes the reset itself so workers never modify its runtime history.
  skip_loop_sample = true;
}

// Halves the loop rate after sustained overload; runs at most a few times.
COLD_CODE static void flight_reduce_rate() {
  state.looptime_autodetect = MIN(500.0f, state.looptime_autodetect * 2.0f);
  flight_nominal_period = US_TO_CYCLES(state.looptime_autodetect);
  state.looptime_warning++;
  control_filter_update(false);
}

// Every 200 passes: kept out of the loop and its fast RAM.
__attribute__((noinline)) static void flight_check_rate() {
  // Workers run while Flight waits for a synchronous gyro read. Without that
  // wait, keep 10% of the period for them.
  const float limit = gyro_background_read ? state.looptime_autodetect * 0.9f : state.looptime_autodetect + 5.0f;
  const bool overloaded = runtime_sum / 200.0f > limit;
  runtime_sum = 0;
  runtime_samples = 0;
  if (overloaded && state.looptime_autodetect < 500.0f)
    flight_reduce_rate();
}

static void flight_update_rate(uint32_t runtime_us, bool skip_sample) {
  if (skip_sample) {
    runtime_sum = 0;
    runtime_samples = 0;
    return;
  }
  if (state.loop_counter < 200)
    return;
  if (state.looptime_us > 20000)
    failloop(FAILLOOP_LOOPTIME);

  // Measure Flight work, including a synchronous gyro read, but excluding
  // the notification and configuration waits.
  runtime_sum += runtime_us;
  if (++runtime_samples < 200)
    return;
  flight_check_rate();
}

// Publishes system load (0-100 percent) into state.cpu_load from the idle
// task's run-time share over a fixed window. Time spent in ISRs is charged
// to whichever task was interrupted. Runs without a scheduler during unit
// tests, so both entry points are guarded.
// Every 50 ms: kept out of the loop and its fast RAM.
__attribute__((noinline)) static void flight_publish_load(uint32_t clock) {
  if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    return;
  const TaskHandle_t idle_handle = xTaskGetIdleTaskHandle();
  if (idle_handle == nullptr)
    return;

  const uint32_t idle_cycles = ulTaskGetRunTimeCounter(idle_handle);
  if (!load_window_started) {
    load_window_started = true;
    load_window_start_cycles = clock;
    load_window_start_idle = idle_cycles;
    return;
  }
  const uint32_t clock_delta = clock - load_window_start_cycles;
  // The idle counter and this clock are sampled at different instants.
  const uint32_t idle_delta = MIN(idle_cycles - load_window_start_idle, clock_delta);
  load_window_start_cycles = clock;
  load_window_start_idle = idle_cycles;
  state.cpu_load = 100 - (uint32_t)(((uint64_t)idle_delta * 100) / clock_delta);
}

static void flight_update_load() {
  const uint32_t clock = rtos_runtime_clock();
  if (!load_window_started || clock - load_window_start_cycles >= US_TO_CYCLES(50000))
    flight_publish_load(clock);
}

static void flight_time_add(uint32_t *ms, uint32_t *remainder, uint32_t cycles) {
  static constexpr uint32_t CYCLES_PER_MS = SYS_CLOCK_FREQ_HZ / 1000;
  *remainder += cycles;
  *ms += *remainder / CYCLES_PER_MS;
  *remainder %= CYCLES_PER_MS;
}

static void flight_update_loop(uint32_t elapsed_cycles) {
  const uint32_t now = time_cycles();
  const uint32_t loop_cycles = now - last_loop_cycles;
  const bool skip_sample = skip_loop_sample.exchange(false);
  state.looptime_us = CYCLES_TO_US(loop_cycles);
  // After maintenance held Flight, integrate one nominal step: over the whole
  // wait, a single gyro sample would teach the IMU a false gyro bias.
  state.looptime = (skip_sample ? state.looptime_autodetect : state.looptime_us) * 1e-6f;
  state.looptime_inverse = state.looptime > 0.0f ? 1.0f / state.looptime : 0.0f;
  state.loop_counter++;
  last_loop_cycles = now;
  flight_update_load();
  flight_update_rate(CYCLES_TO_US(elapsed_cycles), skip_sample);
  flight_time_add(&state.uptime_ms, &uptime_remainder, loop_cycles);
  if (flags.arm_state)
    flight_time_add(&state.armtime_ms, &armtime_remainder, loop_cycles);
}

#ifdef PIO_UNIT_TESTING
void flight_test_timing_init() { flight_timing_init(); }
void flight_test_update_loop(uint32_t elapsed_cycles) { flight_update_loop(elapsed_cycles); }
#endif

static uint32_t flight_timer_reload(uint32_t event, uint32_t active_ticks) {
  const uint32_t nominal = flight_nominal_period.load();
  uint32_t period = nominal;
  const gyro_clock_t clock = gyro_clock_snapshot();
  const uint32_t sample_period = clock.period;
  const uint32_t divider = MAX(1U, (nominal + gyro_nominal_period / 2) / gyro_nominal_period);
  const int32_t nominal_error = (int32_t)(nominal - divider * gyro_nominal_period);
  // The 500 us fallback cap is not a whole number of periods for every gyro.
  // Preserve that selected rate, running unsynchronized when it cannot lock.
  if (sample_period != 0 && nominal_error >= -(int32_t)FLIGHT_TIMER_CYCLES &&
      nominal_error <= (int32_t)FLIGHT_TIMER_CYCLES &&
      (int32_t)(event - clock.sample) >= -(int32_t)gyro_nominal_period &&
      (int32_t)(event - clock.sample) <= (int32_t)(gyro_nominal_period * 4)) {
    period = divider * sample_period;
    // ARR is buffered: the active interval is already committed. This write
    // controls the following interval, so predict two update events ahead.
    const uint32_t target = event + active_ticks * FLIGHT_TIMER_CYCLES + period;
    int32_t error = (int32_t)(clock.phase + GYRO_PHASE_MARGIN - target) % (int32_t)sample_period;
    if (error > (int32_t)(sample_period / 2))
      error -= sample_period;
    else if (error < -(int32_t)(sample_period / 2))
      error += sample_period;
    // Gentle phase tracking avoids reproducing interrupt jitter in the loop.
    const int32_t correction = constrain(error / 4, -(int32_t)US_TO_CYCLES(1), (int32_t)US_TO_CYCLES(1));
    period += correction;
  }
  const uint32_t cycles = period + flight_timer_remainder;
  flight_timer_remainder = cycles % FLIGHT_TIMER_CYCLES;
  return cycles / FLIGHT_TIMER_CYCLES;
}

#ifdef PIO_UNIT_TESTING
void flight_test_sync_init(uint32_t gyro_period, uint32_t nominal) {
  gyro_nominal_period = gyro_period;
  flight_nominal_period = nominal;
  flight_timer_remainder = 0;
}
uint32_t flight_test_timer_reload(uint32_t event, uint32_t active_ticks) {
  return flight_timer_reload(event, active_ticks);
}
#endif

HOT_DRIVER_CODE bool flight_timer_irq_handler() {
  if (flight_timer == TIMER_INVALID || !timer_up_pending(flight_timer))
    return false;

  uint32_t event;
  // Read the two clocks together; an intervening EXTI/DMA ISR must not look
  // like a phase error. Only the register reads need interrupt exclusion.
  ATOMIC_BLOCK_ALL {
    const uint32_t counter = timer_up_count(flight_timer);
    event = time_cycles() - counter * FLIGHT_TIMER_CYCLES;
  }
  flight_reload_ticks = flight_timer_reload(event, flight_reload_ticks);
  timer_up_set_period(flight_timer, flight_reload_ticks - 1);

  // Flight wakes once the sample arrived, or now when it reads the gyro itself.
  if (gyro_sample_start(threads[THREAD_FLIGHT].handle))
    return false;
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(threads[THREAD_FLIGHT].handle, &wake);
  return wake == pdTRUE;
}

// Startup runs once, before the pacing timer; LTO must not inline it into
// the loop.
COLD_CODE static void flight_init() {
  // Failloops from here on report target_info over USB.
  target_info_init();

  // load settings from flash
  flash_load();

  // wait for flash to stabilze
  time_delay_us(100);

  timer_alloc_init();

  // Turn on LED during boot so that if a delay is used as part of using programming pins for other functions,
  // the FC does not appear inactive while programming times out
  led_init();
  led_on(LEDALL);

  debug_pin_init();
  buzzer_init();
  usb_init();

  // An interrupt-context failloop reset into this boot. Report it before
  // repeating the initialization that may have faulted.
  if (system_reset_failloop != FAILLOOP_NONE)
    failloop((failloop_t)system_reset_failloop);

  target_init();
  pinio_init();

  rgb_led_init();
  motor_init();
  motor_set_all(MOTOR_OFF);
  servo_init();

  // wait for devices to wake up
  time_delay_ms(100);

  baro_init();
  nav_init();
  rx_spektrum_bind();

  profile_mutex_init();
  // DisplayPort-backed VTX service starts with OSD; initialize its state first.
  vtx_init();
  osd_init();
  sixaxis_init();
  // needs to happen after gyro is detected so we know its update period
  flight_timing_init();

  pid_init();
  control_filter_update(false);

  time_delay_ms(50);
  sixaxis_gyro_boot_cal();

  adc_init();
  vbat_init();

  rx_init();
  gps_init();

  blackbox_init();
  imu_init();
  thread_start(THREAD_USB);
  thread_start(THREAD_IO);

  flight_reset_runtime();

  last_loop_cycles = time_cycles();

  flight_timer = TIMER_TAG_TIM(timer_alloc(TIMER_USE_FLIGHT));
  configASSERT(flight_timer != TIMER_INVALID);

  flight_reload_ticks = (flight_nominal_period.load() + FLIGHT_TIMER_CYCLES / 2) / FLIGHT_TIMER_CYCLES;
  timer_up_init(flight_timer, PWM_CLOCK_FREQ_HZ / FLIGHT_TIMER_HZ, flight_reload_ticks - 1);
  interrupt_enable(timer_defs[flight_timer].irq, TIMER_PRIORITY);
  timer_up_start(flight_timer);
}

// Separate from flight_thread(): GCC treats everything behind the COLD_CODE call
// to flight_init() as unlikely and would optimize the whole loop for size.
HOT_CODE __attribute__((hot, noinline)) static void flight_pass() {
  const uint32_t elapsed_cycles = time_cycles() - last_loop_cycles;
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Coalesce overruns; never replay old cycles.

  // Ground workers can finish live edits before the next Flight pass can
  // arm. Armed Flight never locks; OSD then only renders telemetry.
  mutex_guard_t configuration(profile_mutex, !flags.arm_state);

  flight_update_loop(elapsed_cycles);
  simulator_update();
  sixaxis_read();
  imu_calc();
  rx_process();
  control();
  blackbox_capture();
  nav_update();

  // Apply masks after control resolves arming, before releasing configuration
  // ownership: a ground worker must never be suspended holding its mutex.
  threads_update();
}

void flight_thread(void *) {
  flight_init();

  while (1)
    flight_pass();
}

#if !defined(PIO_UNIT_TESTING) && !defined(USE_SIM)
__attribute__((__used__)) int main() {
  gpio_ports_init();
  interrupt_init();
  time_init();
  thread_stack_guard_init();
  thread_start(THREAD_FLIGHT);
  vTaskStartScheduler();
  failloop(FAILLOOP_FAULT);
}
#endif
