#include "driver/gyro/gyro.h"

#include <string.h>

#include <FreeRTOS.h>
#include <task.h>

#include "core/project.h"
#include "driver/exti.h"
#include "driver/interrupt.h"
#include "driver/spi.h"
#include "driver/time.h"

#include "driver/gyro/bmi270.h"
#include "driver/gyro/bmi323.h"
#include "driver/gyro/icm42605.h"
#include "driver/gyro/lsm6dso.h"
#include "driver/gyro/lsm6dsv16x.h"
#include "driver/gyro/mpu6xxx.h"

#ifdef USE_GYRO
gyro_types_t gyro_type = GYRO_TYPE_INVALID;
spi_bus_device_t gyro_bus = {};
#endif
bool gyro_background_read = false;

#define GYRO_CLOCK_MAX_MISSED 3

static constexpr UBaseType_t GYRO_NOTIFY_INDEX = 1;

// EXTI owns this clock except initialization and the masked calibration reset.
static struct {
  gyro_clock_t timing;
  uint32_t nominal_period;
  uint32_t rate_start;
  uint8_t count;
  uint8_t missed;
  bool mpu6000;
  bool phase_valid;
} gyro_clock;

gyro_clock_t gyro_clock_snapshot() {
  gyro_clock_t timing;
  ATOMIC_BLOCK_ALL {
    timing = gyro_clock.timing;
  }
  return timing;
}

#if defined(USE_GYRO) || defined(PIO_UNIT_TESTING)
static void gyro_clock_reset(uint32_t period, bool mpu6000) {
  gyro_clock = {};
  gyro_clock.nominal_period = period;
  gyro_clock.mpu6000 = mpu6000;
}

HOT_DRIVER_CODE static void gyro_clock_update(uint32_t sample) {
  const uint32_t interval = sample - gyro_clock.timing.sample;
  const uint32_t nominal = gyro_clock.nominal_period;
  const bool missed_edge = interval > nominal * 3 / 2 && interval <= nominal * 5 / 2;
  if (gyro_clock.count == 0 || interval < nominal / 2 || interval > nominal * 5 / 2 ||
      (missed_edge && ++gyro_clock.missed > GYRO_CLOCK_MAX_MISSED)) {
    gyro_clock_reset(nominal, gyro_clock.mpu6000);
    gyro_clock.rate_start = sample;
    gyro_clock.count = 1;
    gyro_clock.timing.phase = sample;
  } else if (missed_edge) {
    // A dropped EXTI keeps phase and period. The rate window counts
    // intervals, so it restarts at this edge.
    gyro_clock.rate_start = sample;
    gyro_clock.count = 1;
  } else {
    gyro_clock.missed = 0;
    // MPU6000's delayed eighth edge precedes the short interval. Lock to that
    // late phase, not the alternating intervals, so every read sees new data.
    if (!gyro_clock.mpu6000 || interval < US_TO_CYCLES(85)) {
      gyro_clock.timing.phase = gyro_clock.timing.sample;
      gyro_clock.phase_valid = true;
    }
    if (++gyro_clock.count == 65) {
      if (gyro_clock.phase_valid)
        gyro_clock.timing.period = (sample - gyro_clock.rate_start + 32) / 64;
      gyro_clock.rate_start = sample;
      gyro_clock.count = 1;
    }
  }
  gyro_clock.timing.sample = sample;
}

#ifdef PIO_UNIT_TESTING
void gyro_test_clock_reset(uint32_t period, bool mpu6000) { gyro_clock_reset(period, mpu6000); }
void gyro_test_clock_update(uint32_t sample) { gyro_clock_update(sample); }
#endif
#endif

#ifdef USE_GYRO

// F4 polls instead: SPI1 DMA there must wait for DShot to release DMA2,
// stalling the read behind a frame.
static bool gyro_can_use_dma() {
#ifdef STM32F4
  return false;
#else
  return spi_port_has_dma(gyro_bus.port);
#endif
}

// The sample the pacing timer started. The completion interrupt publishes it,
// Flight consumes it with interrupts masked.
static uint8_t gyro_sample[GYRO_SAMPLE_SIZE];
static volatile bool gyro_sample_busy;
static volatile bool gyro_sample_ready;
static volatile bool gyro_sampling_paused;

// Both run from the SPI completion interrupt after the received bytes are copied.
HOT_DRIVER_CODE static void gyro_sample_done(void *arg) {
  gyro_sample_busy = false;
  gyro_sample_ready = true;
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(arg), &wake);
  portYIELD_FROM_ISR(wake);
}

static void gyro_read_done(void *arg) {
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveIndexedFromISR(static_cast<TaskHandle_t>(arg), GYRO_NOTIFY_INDEX, &wake);
  portYIELD_FROM_ISR(wake);
}

// Out of line: every driver shares it.
HOT_DRIVER_CODE __attribute__((noinline)) void gyro_spi_submit_ex(const gyro_transfer_t &transfer, const spi_txn_segment_t *segs, uint32_t count, bool last) {
  if (!transfer.done_fn) {
    spi_seg_submit_wait_ex(&gyro_bus, segs, count);
    return;
  }
  spi_seg_submit_ex(&gyro_bus, {
                                   .segs = segs,
                                   .seg_count = count,
                                   .done_fn = last ? transfer.done_fn : nullptr,
                                   .done_fn_arg = transfer.done_fn_arg,
                               });
  spi_txn_continue(&gyro_bus);
}

gyro_sampling_pause_t::gyro_sampling_pause_t() {
  gyro_sampling_paused = true;
  while (gyro_sample_busy)
    ;
  gyro_sample_ready = false;
}

gyro_sampling_pause_t::~gyro_sampling_pause_t() {
  gyro_sampling_paused = false;
}

static bool gyro_exti_conflicts(gpio_pins_t pin) {
  return pin != PIN_NONE && gpio_pin_defs[pin].pin_index == gpio_pin_defs[target.gyro.exti].pin_index;
}

static gyro_types_t gyro_spi_detect() {
  gyro_types_t type = GYRO_TYPE_INVALID;

  switch (type) {
  case GYRO_TYPE_INVALID:
    // FALLTHROUGH

  case GYRO_TYPE_MPU6000:
  case GYRO_TYPE_MPU6500:
  case GYRO_TYPE_ICM20601:
  case GYRO_TYPE_ICM20602:
  case GYRO_TYPE_ICM20608:
  case GYRO_TYPE_ICM20689:
    type = mpu6xxx_detect();
    if (type != GYRO_TYPE_INVALID) {
      break;
    }
    // FALLTHROUGH

  case GYRO_TYPE_ICM42605:
  case GYRO_TYPE_ICM42688P:
  case GYRO_TYPE_ICM42622P:
  case GYRO_TYPE_ICM42686P:
    type = icm42605_detect();
    if (type != GYRO_TYPE_INVALID) {
      break;
    }
    // FALLTHROUGH

  case GYRO_TYPE_LSM6DSO:
    type = lsm6dso_detect();
    if (type != GYRO_TYPE_INVALID) {
      break;
    }
    // FALLTHROUGH

  case GYRO_TYPE_LSM6DSV16X:
  case GYRO_TYPE_LSM6DSK320X:
    type = lsm6dsv16x_detect();
    if (type != GYRO_TYPE_INVALID) {
      break;
    }
    // FALLTHROUGH

  case GYRO_TYPE_BMI270:
    type = bmi270_detect();
    if (type != GYRO_TYPE_INVALID) {
      break;
    }
    // FALLTHROUGH
  case GYRO_TYPE_BMI323:
    type = bmi323_detect();
    if (type != GYRO_TYPE_INVALID) {
      break;
    }
    // FALLTHROUGH
  default:
    break;
  }

  return type;
}

gyro_types_t gyro_init() {
  if (!target_gyro_spi_device_valid(&target.gyro)) {
    return GYRO_TYPE_INVALID;
  }

  if (target.gyro.exti != PIN_NONE) {
    gpio_config_t gpio_init;
    gpio_init.mode = GPIO_INPUT;
    gpio_init.output = GPIO_OPENDRAIN;
    gpio_init.pull = GPIO_NO_PULL;
    gpio_init.drive = GPIO_DRIVE_HIGH;
    gpio_pin_init(target.gyro.exti, gpio_init);
  }

  gyro_bus.port = target.gyro.port;
  gyro_bus.nss = target.gyro.nss;
  spi_bus_device_init(&gyro_bus);

  gyro_type = gyro_spi_detect();

  switch (gyro_type) {
  case GYRO_TYPE_MPU6000:
  case GYRO_TYPE_MPU6500:
  case GYRO_TYPE_ICM20601:
  case GYRO_TYPE_ICM20602:
  case GYRO_TYPE_ICM20608:
  case GYRO_TYPE_ICM20689:
    mpu6xxx_configure();
    break;

  case GYRO_TYPE_ICM42605:
  case GYRO_TYPE_ICM42688P:
  case GYRO_TYPE_ICM42622P:
  case GYRO_TYPE_ICM42686P:
    icm42605_configure();
    break;

  case GYRO_TYPE_LSM6DSO:
    lsm6dso_configure();
    break;

  case GYRO_TYPE_LSM6DSV16X:
  case GYRO_TYPE_LSM6DSK320X:
    lsm6dsv16x_configure();
    break;

  case GYRO_TYPE_BMI270:
    bmi270_configure();
    break;
  case GYRO_TYPE_BMI323:
    bmi323_configure();
    break;

  default:
    break;
  }

  gyro_background_read = gyro_type != GYRO_TYPE_INVALID && gyro_can_use_dma();

  gyro_clock_reset(US_TO_CYCLES(gyro_update_period()), gyro_type == GYRO_TYPE_MPU6000);
  if (gyro_type != GYRO_TYPE_INVALID && target.gyro.exti != PIN_NONE &&
      !gyro_exti_conflicts(target.rx_spi.exti) &&
      !(target.rx_spi.busy_exti && gyro_exti_conflicts(target.rx_spi.busy))) {
    exti_enable(target.gyro.exti, EXTI_TRIG_RISING);
  }

  return gyro_type;
}

void gyro_handle_exti() {
  gyro_clock_update(time_cycles());
}

bool gyro_exti_state() {
  if (target.gyro.exti == PIN_NONE) {
    return true;
  }
  return gpio_pin_read(target.gyro.exti);
}

float gyro_update_period() {
  switch (gyro_type) {
  case GYRO_TYPE_MPU6000:
  case GYRO_TYPE_MPU6500:
  case GYRO_TYPE_ICM20601:
  case GYRO_TYPE_ICM20602:
  case GYRO_TYPE_ICM20608:
  case GYRO_TYPE_ICM20689:
    return 125.0f;

  case GYRO_TYPE_ICM42605:
  case GYRO_TYPE_ICM42688P:
  case GYRO_TYPE_ICM42622P:
  case GYRO_TYPE_ICM42686P:
    return 125.0f;

  case GYRO_TYPE_LSM6DSO:
    return 150.06f;

  case GYRO_TYPE_LSM6DSV16X:
  case GYRO_TYPE_LSM6DSK320X:
    return 125.0f;

  case GYRO_TYPE_BMI270:
  case GYRO_TYPE_BMI323:
    return 312.5f;

  default:
    return 250.0f;
  }
}

HOT_DRIVER_CODE static void gyro_transfer_start(const gyro_transfer_t &transfer) {
  switch (gyro_type) {
  case GYRO_TYPE_MPU6000:
  case GYRO_TYPE_MPU6500:
  case GYRO_TYPE_ICM20601:
  case GYRO_TYPE_ICM20602:
  case GYRO_TYPE_ICM20608:
  case GYRO_TYPE_ICM20689:
    mpu6xxx_sample_start(transfer);
    break;

  case GYRO_TYPE_ICM42605:
  case GYRO_TYPE_ICM42688P:
  case GYRO_TYPE_ICM42622P:
  case GYRO_TYPE_ICM42686P:
    icm42605_sample_start(transfer);
    break;

  case GYRO_TYPE_LSM6DSO:
    lsm6dso_sample_start(transfer);
    break;

  case GYRO_TYPE_LSM6DSV16X:
  case GYRO_TYPE_LSM6DSK320X:
    lsm6dsv16x_sample_start(transfer);
    break;

  case GYRO_TYPE_BMI270:
    bmi270_sample_start(transfer);
    break;

  case GYRO_TYPE_BMI323:
    bmi323_sample_start(transfer);
    break;

  default:
    break;
  }
}

HOT_DRIVER_CODE bool gyro_sample_start(TaskHandle_t flight) {
  if (!gyro_background_read || gyro_sampling_paused)
    return false;
  // A transfer still queued behind another device on the bus wakes Flight.
  if (gyro_sample_busy)
    return true;
  gyro_sample_busy = true;
  gyro_transfer_start({gyro_sample, gyro_sample_done, flight});
  return true;
}

// Blocks Flight, or OSD/USB calibration while they own the configuration.
// With DMA the caller sleeps until completion so workers can run meanwhile.
static void gyro_read_blocking(uint8_t *sample) {
  if (!gyro_can_use_dma()) {
    gyro_transfer_start({sample, nullptr, nullptr});
    return;
  }
  gyro_transfer_start({sample, gyro_read_done, xTaskGetCurrentTaskHandle()});
  ulTaskNotifyTakeIndexed(GYRO_NOTIFY_INDEX, pdTRUE, portMAX_DELAY);
}

// Stays in flash: inlining it into HOT_CODE sixaxis_read() would put every
// driver in ITCM.
__attribute__((noinline)) gyro_data_t gyro_read() {
  gyro_data_t data = {};
  if (gyro_type == GYRO_TYPE_INVALID)
    return data;

  uint8_t sample[GYRO_SAMPLE_SIZE];
  bool ready = false;
  ATOMIC_BLOCK_ALL {
    if (gyro_sample_ready) {
      memcpy(sample, gyro_sample, sizeof(sample));
      gyro_sample_ready = false;
      ready = true;
    }
  }
  if (!ready)
    gyro_read_blocking(sample);

  switch (gyro_type) {
  case GYRO_TYPE_MPU6000:
  case GYRO_TYPE_MPU6500:
  case GYRO_TYPE_ICM20601:
  case GYRO_TYPE_ICM20602:
  case GYRO_TYPE_ICM20608:
  case GYRO_TYPE_ICM20689:
    mpu6xxx_sample_parse(sample, &data);
    break;

  case GYRO_TYPE_ICM42605:
  case GYRO_TYPE_ICM42688P:
  case GYRO_TYPE_ICM42622P:
  case GYRO_TYPE_ICM42686P:
    icm42605_sample_parse(sample, &data);
    break;

  case GYRO_TYPE_LSM6DSO:
    lsm6dso_sample_parse(sample, &data);
    break;

  case GYRO_TYPE_LSM6DSV16X:
  case GYRO_TYPE_LSM6DSK320X:
    lsm6dsv16x_sample_parse(sample, &data);
    break;

  case GYRO_TYPE_BMI270:
    bmi270_sample_parse(sample, &data);
    break;

  case GYRO_TYPE_BMI323:
    bmi323_sample_parse(sample, &data);
    break;

  default:
    break;
  }

  return data;
}

void gyro_calibrate() {
  switch (gyro_type) {
  case GYRO_TYPE_BMI270: {
    bmi270_calibrate();
    ATOMIC_BLOCK(EXTI_PRIORITY) {
      gyro_clock_reset(US_TO_CYCLES(gyro_update_period()), false);
    }
    break;
  }

  default:
    break;
  }
}
#elif !defined(USE_SIM)
float gyro_update_period() {
  return 250.0f;
}

bool gyro_sample_start(TaskHandle_t) {
  return false;
}
#endif
