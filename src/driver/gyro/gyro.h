#pragma once

#include <stddef.h>
#include <stdint.h>

#include <FreeRTOS.h>
#include <task.h>

#include "driver/spi.h"
#include "util/vector.h"

typedef enum {
  GYRO_TYPE_INVALID,

  GYRO_TYPE_MPU6000,
  GYRO_TYPE_MPU6500,

  GYRO_TYPE_ICM20601,
  GYRO_TYPE_ICM20602,
  GYRO_TYPE_ICM20608,
  GYRO_TYPE_ICM20689,

  GYRO_TYPE_ICM42605,
  GYRO_TYPE_ICM42688P,

  GYRO_TYPE_BMI270,
  GYRO_TYPE_BMI323,

  GYRO_TYPE_ICM42622P,
  GYRO_TYPE_ICM42686P,

  GYRO_TYPE_LSM6DSO,
  GYRO_TYPE_LSM6DSV16X,
  GYRO_TYPE_LSM6DSK320X,
} gyro_types_t;

typedef struct {
  vec3_t gyro;
  vec3_t accel;
  float temp;
} gyro_data_t;

// CPU cycles; zero period means acquiring or unavailable.
typedef struct {
  uint32_t period;
  uint32_t phase; // Safe DRDY phase, including MPU6000's delayed sample.
  uint32_t sample; // Latest observed edge, for freshness.
} gyro_clock_t;

// One raw sample on its way into data. done_fn runs from the SPI completion
// interrupt; without one the transfer is polled.
typedef struct {
  uint8_t *data;
  spi_txn_done_fn_t done_fn;
  void *done_fn_arg;
} gyro_transfer_t;

static constexpr uint32_t GYRO_SAMPLE_SIZE = 14;

extern gyro_types_t gyro_type;
// The pacing timer interrupt starts the sample reads. Set by gyro_init().
extern bool gyro_background_read;
extern spi_bus_device_t gyro_bus;

// Captures the EXTI-owned clock with interrupts masked.
gyro_clock_t gyro_clock_snapshot();
float gyro_update_period();
bool gyro_exti_state();

gyro_types_t gyro_init();
// Starts the next sample from the pacing timer interrupt and notifies flight
// once it arrived. False when Flight has to read it itself.
bool gyro_sample_start(TaskHandle_t flight);
// The sample started by the interrupt, or a blocking read without one.
gyro_data_t gyro_read();
void gyro_calibrate();
void gyro_spi_submit_ex(const gyro_transfer_t &transfer, const spi_txn_segment_t *segs, uint32_t count, bool last);

// A sample split over several transactions completes with the last one.
template <size_t N>
inline void gyro_spi_submit(const gyro_transfer_t &transfer, const spi_txn_segment_t (&segs)[N], bool last = true) {
  gyro_spi_submit_ex(transfer, segs, N, last);
}

// Keeps the pacing timer off the gyro bus while a calibration owns it.
struct gyro_sampling_pause_t {
  gyro_sampling_pause_t();
  ~gyro_sampling_pause_t();
};
