#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "debug.h"

#define configMTIME_BASE_ADDRESS (0)
#define configMTIMECMP_BASE_ADDRESS (0)

#define configUSE_PREEMPTION 1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1 /* Requiere configMAX_PRIORITIES <= 32 */
#define configUSE_TIME_SLICING 1
#define configIDLE_SHOULD_YIELD 1
#define configTICK_RATE_HZ (1000)
#define configCPU_CLOCK_HZ SystemCoreClock

#define configMAX_PRIORITIES (7)
#define configMINIMAL_STACK_SIZE (128)
#define configMAX_TASK_NAME_LEN 16
#define configUSE_16_BIT_TICKS 0
#define configUSE_TRACE_FACILITY 0
#define configUSE_APPLICATION_TASK_TAG 0
#define configUSE_TASK_NOTIFICATIONS 1

#define configSUPPORT_STATIC_ALLOCATION 0
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#define configTOTAL_HEAP_SIZE ((size_t)(12 * 1024))
#define configUSE_MALLOC_FAILED_HOOK 1
#define configCHECK_FOR_STACK_OVERFLOW 2

#define configUSE_IDLE_HOOK 0
#define configUSE_TICK_HOOK 0

#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 0
#define configUSE_COUNTING_SEMAPHORES 0
#define configQUEUE_REGISTRY_SIZE 0
#define configUSE_QUEUE_SETS 0

#define configUSE_TIMERS 1
#define configTIMER_TASK_PRIORITY (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH 10
#define configTIMER_TASK_STACK_DEPTH (256)

#define configUSE_CO_ROUTINES 0

#define configGENERATE_RUN_TIME_STATS 0

#define INCLUDE_vTaskDelete 1
#define INCLUDE_xTaskDelayUntil 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1

#define INCLUDE_vTaskPrioritySet 0
#define INCLUDE_uxTaskPriorityGet 0
#define INCLUDE_vTaskSuspend 0
#define INCLUDE_xTaskGetIdleTaskHandle 0
#define INCLUDE_eTaskGetState 0
#define INCLUDE_xTimerPendFunctionCall 0
#define INCLUDE_xTaskAbortDelay 0
#define INCLUDE_xTaskGetHandle 0
#define INCLUDE_xSemaphoreGetMutexHolder 0
#define INCLUDE_xTaskResumeFromISR 0
#define INCLUDE_vTaskCleanUpResources 0

#define configASSERT(x)                                  \
	if ((x) == 0)                                        \
	{                                                    \
		taskDISABLE_INTERRUPTS();                        \
		printf("ASSERT: %s:%d\r\n", __FILE__, __LINE__); \
		while (1)                                        \
			;                                            \
	}

#endif /* FREERTOS_CONFIG_H */