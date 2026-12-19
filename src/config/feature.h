#pragma once

#define USE_SPI
#define USE_SERIAL
#define USE_RX_SERIAL
#define USE_BLACKBOX
#define USE_ADC
#define USE_GPS
#define USE_SERVO

// The simulated craft and its gyro, which tests replace with their own and
// rovers have no model for.
#if defined(SIMULATOR) && !defined(PIO_UNIT_TESTING) && !defined(VEHICLE_ROVER)
#define USE_SIM
#endif

#ifndef SIMULATOR
#define USE_GYRO
#define USE_BARO
#define USE_SOFT_SERIAL
// STM32 and AT32 bit-bang soft serial from timer interrupts; RP2350 uses PIO.
#ifndef RP2350
#define USE_SOFT_SERIAL_BITBANG
#endif
#define USE_SDCARD
#define USE_DATA_FLASH
#define USE_I2C
#ifdef VEHICLE_WING
#define USE_AIRSPEED
#endif

#define USE_VTX
#define USE_DIGITAL_VTX
#define USE_MAX7456
#ifdef RP2350
#define USE_VIDEO_OSD
#endif
#define USE_RGB_LED

#ifndef VEHICLE_ROVER
#define USE_MOTOR_DSHOT
// STM32 and AT32 bit-bang DShot through GPIO port DMA; RP2350 uses PIO.
#ifndef RP2350
#define USE_DSHOT_BITBANG
#endif
#define USE_MOTOR_PWM
#endif
#define USE_SERIAL_4WAY

// SPI receivers are temporarily disabled pending the SPI interrupt-safety fixes.
#endif
