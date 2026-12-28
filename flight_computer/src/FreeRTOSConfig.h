/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later
///
/// Additional notice:
/// This file was adapted from FreeRTOS (https://github.com/FreeRTOS),
/// released under MIT License.

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/// FreeRTOS V202111.00
/*-----------------------------------------------------------
 * Application specific definitions.
 *
 * These definitions should be adjusted for your particular hardware and
 * application requirements.
 *
 * THESE PARAMETERS ARE DESCRIBED WITHIN THE 'CONFIGURATION' SECTION OF THE
 * FreeRTOS API DOCUMENTATION AVAILABLE ON THE FreeRTOS.org WEB SITE.
 *
 * See http://www.freertos.org/a00110.html
 *----------------------------------------------------------*/

/* Ensure definitions are only used by the compiler, and not by the assembler. */
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
#include <stdint.h>
extern uint32_t SystemCoreClock;
#endif
#define configENABLE_FPU 1
#define configENABLE_MPU 0

#ifdef CATS_TRACE
#include "util/trace_hooks.h"
// FreeRTOS reserves uxTaskNumber for trace clients. Task switches only read it.
#define configUSE_TRACE_FACILITY           1
#define traceTASK_CREATE(t)                ((t)->uxTaskNumber = cats_trace_task_create((t), (t)->pcTaskName, (t)->uxPriority))
#define traceTASK_DELETE(t)                CATS_MARK(CATS_TRACE_TASK_DELETE, (t)->uxTaskNumber, 0)
#define traceTASK_SWITCHED_IN()            CATS_MARK(CATS_TRACE_TASK_SWITCH_IN, pxCurrentTCB->uxTaskNumber, 0)
#define traceTASK_SWITCHED_OUT()           CATS_MARK(CATS_TRACE_TASK_SWITCH_OUT, pxCurrentTCB->uxTaskNumber, 0)
#define traceMOVED_TASK_TO_READY_STATE(t)  CATS_MARK(CATS_TRACE_TASK_READY, (t)->uxTaskNumber, 0)
#define traceTASK_DELAY()                  CATS_MARK(CATS_TRACE_TASK_DELAY, pxCurrentTCB->uxTaskNumber, xTickCount + xTicksToDelay)
#define traceTASK_DELAY_UNTIL(tick)        CATS_MARK(CATS_TRACE_TASK_DELAY, pxCurrentTCB->uxTaskNumber, (tick))
#define traceBLOCKING_ON_QUEUE_SEND(q)     CATS_MARK(CATS_TRACE_QUEUE_BLOCK_SEND, (q)->ucQueueType, (uintptr_t)(q))
#define traceBLOCKING_ON_QUEUE_RECEIVE(q)  CATS_MARK(CATS_TRACE_QUEUE_BLOCK_RECEIVE, (q)->ucQueueType, (uintptr_t)(q))
#define traceQUEUE_SEND_FAILED(q)          CATS_MARK(CATS_TRACE_QUEUE_SEND_FAILED, (q)->ucQueueType, (uintptr_t)(q))
#define traceQUEUE_SEND_FROM_ISR_FAILED(q) traceQUEUE_SEND_FAILED(q)
#else
#define configUSE_TRACE_FACILITY 0
#endif
#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0  // TODO: check if this can be 1
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      (SystemCoreClock)
#define configTICK_RATE_HZ                      ((TickType_t)1000)
#define configMAX_PRIORITIES                    (56)  // TODO: check if this can be reduced
#define configMINIMAL_STACK_SIZE                ((uint16_t)128)
#define configMAX_TASK_NAME_LEN                 (32)
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1  // added
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_QUEUE_SETS                    0  // TODO: see if we can benefit from this
#define configUSE_TIME_SLICING                  1  // added, not changed. TODO: see if we can change this
#define configSTACK_DEPTH_TYPE                  uint16_t
#define configMESSAGE_BUFFER_LENGTH_TYPE        size_t  // TODO: see if this can be reduced to uint8_t
#define configUSE_TASK_NOTIFICATIONS            1       // added, TODO: see if we can benefit from this
// #define configTASK_NOTIFICATION_ARRAY_ENTRIES 1 // dependant on above

/* Memory allocation related definitions. */
#define configSUPPORT_STATIC_ALLOCATION  1
#define configSUPPORT_DYNAMIC_ALLOCATION 1
// #define configAPPLICATION_ALLOCATED_HEAP          1
// #define configSTACK_ALLOCATION_FROM_SEPARATE_HEAP 1
// The extra 20 KiB of heap lets the recorder queue hold 30 KiB of data, up from 10 KiB.
#define configTOTAL_HEAP_SIZE ((size_t)52 * 1024)

/* Hook function related definitions. */
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0

#define configUSE_MALLOC_FAILED_HOOK       0
#define configUSE_DAEMON_TASK_STARTUP_HOOK 0

/* Run time and task stats gathering related definitions. */
#define configGENERATE_RUN_TIME_STATS        0
#define configUSE_STATS_FORMATTING_FUNCTIONS 0

#ifdef CATS_DEV
#define configCHECK_FOR_STACK_OVERFLOW 2
#else
#define configCHECK_FOR_STACK_OVERFLOW 0
#endif

/* Co-routine related definitions. */
#define configUSE_CO_ROUTINES           0
#define configMAX_CO_ROUTINE_PRIORITIES 1

/* Software timer definitions. */
#define configUSE_TIMERS             1
#define configTIMER_TASK_PRIORITY    (2)
#define configTIMER_QUEUE_LENGTH     10
#define configTIMER_TASK_STACK_DEPTH 384

/* Set the following definitions to 1 to include the API function, or zero to exclude the API function. */
#define INCLUDE_vTaskPrioritySet            1
#define INCLUDE_uxTaskPriorityGet           1
#define INCLUDE_vTaskDelete                 1
#define INCLUDE_vTaskSuspend                1
#define INCLUDE_vTaskDelayUntil             1
#define INCLUDE_vTaskDelay                  1
#define INCLUDE_xTaskGetSchedulerState      1
#define INCLUDE_xTaskGetCurrentTaskHandle   1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetIdleTaskHandle      0
#define INCLUDE_eTaskGetState               1
#define INCLUDE_xTimerPendFunctionCall      1
#define INCLUDE_xTaskAbortDelay             0
#define INCLUDE_xTaskGetHandle              0
#define INCLUDE_xTaskResumeFromISR          1
#define INCLUDE_xQueueGetMutexHolder        1

#define configUSE_OS2_THREAD_ENUMERATE 0

/* Cortex-M specific definitions. */
#ifdef __NVIC_PRIO_BITS
/* __BVIC_PRIO_BITS will be specified when CMSIS is being used. */
#define configPRIO_BITS __NVIC_PRIO_BITS
#else
#define configPRIO_BITS 4
#endif

/* The lowest interrupt priority that can be used in a call to a "set priority" function. */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15

/* The highest interrupt priority that can be used by any interrupt service routine that makes calls to interrupt safe
 * FreeRTOS API functions. DO NOT CALL INTERRUPT SAFE FREERTOS API FUNCTIONS FROM ANY INTERRUPT THAT HAS A HIGHER
 * PRIORITY THAN THIS! (higher priorities are lower numeric values) */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* Interrupt priorities used by the kernel port layer itself.  These are generic to all Cortex-M ports, and do not rely
 * on any particular library functions. */
#define configKERNEL_INTERRUPT_PRIORITY (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
/* !!!! configMAX_SYSCALL_INTERRUPT_PRIORITY must not be set to zero !!!!
See http://www.FreeRTOS.org/RTOS-Cortex-M3-M4.html. */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* Normal assert() semantics without relying on the provision of an assert.h header file. */
/* USER CODE BEGIN 1 */
#define configASSERT(x)       \
  if ((x) == 0) {             \
    taskDISABLE_INTERRUPTS(); \
    for (;;)                  \
      ;                       \
  }
/* USER CODE END 1 */

/* Definitions that map the FreeRTOS port interrupt handlers to their CMSIS standard names. */
#define vPortSVCHandler    SVC_Handler
#define xPortPendSVHandler PendSV_Handler

/* IMPORTANT: This define is commented when used with STM32Cube firmware, when the timebase source is SysTick, to
 * prevent overwriting SysTick_Handler defined within STM32Cube HAL */
#define xPortSysTickHandler SysTick_Handler

#ifdef __cplusplus
}
#endif

#endif /* FREERTOS_CONFIG_H */
