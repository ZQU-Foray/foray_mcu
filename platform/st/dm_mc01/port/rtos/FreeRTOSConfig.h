#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* DM-MC01 的 FreeRTOS 配置（手写，生成工程不带 RTOS）。节拍、优先级级数、中断优先级与 DM-MC02 相同。 */

#include <stdint.h>

/* 定义在生成区的 system_stm32c5xx.c */
extern uint32_t SystemCoreClock;

/* ---- Cortex-M33 移植层 ---- */
#define configENABLE_FPU 1
#define configENABLE_MPU 0
#define configENABLE_TRUSTZONE 0
#define configRUN_FREERTOS_SECURE_ONLY 0

/* ---- 调度 ---- */
#define configCPU_CLOCK_HZ (SystemCoreClock)
#define configTICK_RATE_HZ ((TickType_t)1000)
#define configUSE_16_BIT_TICKS 0
#define configUSE_PREEMPTION 1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configMAX_PRIORITIES 56
#define configMINIMAL_STACK_SIZE 128
#define configMAX_TASK_NAME_LEN 16
#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0
#define configUSE_TRACE_FACILITY 1
#define configCHECK_FOR_STACK_OVERFLOW 2

/* ---- 内存：全部静态创建，没有内核堆 ---- */
#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0

/* ---- 内核对象 ---- */
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 2 /* hal::os::Signal 用 1 号槽 */
#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 1
#define configUSE_COUNTING_SEMAPHORES 1
#define configQUEUE_REGISTRY_SIZE 8
#define configUSE_TIMERS 1
#define configTIMER_TASK_PRIORITY 2
#define configTIMER_QUEUE_LENGTH 10
#define configTIMER_TASK_STACK_DEPTH 256

/* ---- 编译进来的 API ---- */
#define INCLUDE_vTaskPrioritySet 1
#define INCLUDE_uxTaskPriorityGet 1
#define INCLUDE_vTaskDelete 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_xTaskDelayUntil 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xQueueGetMutexHolder 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_eTaskGetState 1

/* ---- 中断优先级（4 位）：数值小于 5 的中断不受内核屏蔽，也不能调用内核 ---- */
#define configPRIO_BITS 4
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* 停在原地，由调试器看 */
#define configASSERT(x)                                                                                                \
    if ((x) == 0)                                                                                                      \
    {                                                                                                                  \
        taskDISABLE_INTERRUPTS();                                                                                      \
        for (;;)                                                                                                       \
        {                                                                                                              \
        }                                                                                                              \
    }

#endif /* FREERTOS_CONFIG_H */
