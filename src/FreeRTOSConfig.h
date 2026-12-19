#pragma once

#include <stdint.h>

#define configUSE_PREEMPTION 1
#define configUSE_TIME_SLICING 0
#define configUSE_TICKLESS_IDLE 0
#define configTICK_RATE_HZ 1000
#define configMAX_PRIORITIES 3
// Bare idle has no local stack or FP context; allow for the saved integer
// context and alignment (128 bytes on Cortex-M). Every other stack has an MPU
// guard, so the kernel does not check for overflows.
// Recheck if idle hooks or task deletion cleanup are enabled.
#define configMINIMAL_STACK_SIZE 32
#define configMAX_TASK_NAME_LEN 12
#define configTICK_TYPE_WIDTH_IN_BITS TICK_TYPE_WIDTH_32_BITS
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0
#define configKERNEL_PROVIDED_STATIC_MEMORY 1
#define configUSE_MUTEXES 1
#define configUSE_TASK_NOTIFICATIONS 1
// Index 0 is each task's own wake signal. Index 1 wakes a task blocked on its
// synchronous gyro SPI DMA read.
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 2
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetIdleTaskHandle 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_eTaskGetState 1
#define configUSE_TIMERS 0
#define configUSE_IDLE_HOOK 0
#ifdef SIMULATOR
#define configUSE_TICK_HOOK 1
#else
#define configUSE_TICK_HOOK 0
#endif
#define configUSE_TRACE_FACILITY 0
#define configUSE_NEWLIB_REENTRANT 0

// Run-time stats clock: DWT cycle counter on MCU, monotonic clock natively.
// Implemented per port in driver/mcu/*/time.cpp and linked into the kernel.
#define configGENERATE_RUN_TIME_STATS 1
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()
#define portGET_RUN_TIME_COUNTER_VALUE() rtos_runtime_clock()
#ifdef __cplusplus
extern "C" {
#endif
uint32_t rtos_runtime_clock(void);
#ifdef __cplusplus
}
#endif

#ifndef SIMULATOR
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configPRIO_BITS 4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 1
#define configKERNEL_INTERRUPT_PRIORITY (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#ifdef RP2350
// Cortex-M33 port, run entirely in the secure state without TrustZone or MPU.
#define configENABLE_FPU 1
#define configENABLE_MPU 0
#define configENABLE_TRUSTZONE 0
#define configRUN_FREERTOS_SECURE_ONLY 1
#endif
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
#ifdef __cplusplus
extern "C" {
#endif
#if defined(RP2350)
// Only the default tick setup reads it, and time.cpp replaces that.
#define configCPU_CLOCK_HZ 150000000
#elif defined(AT32)
extern unsigned int system_core_clock;
#define configCPU_CLOCK_HZ system_core_clock
#else
extern uint32_t SystemCoreClock;
#define configCPU_CLOCK_HZ SystemCoreClock
#endif
#ifdef __cplusplus
}
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif
void thread_assert_failed(void);
#ifdef __cplusplus
}
#endif
#define configASSERT(condition) do { if (!(condition)) thread_assert_failed(); } while (0)
