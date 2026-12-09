#pragma once

#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1

#define configCPU_CLOCK_HZ                      150000000
#define configTICK_RATE_HZ                      1000

#define configMAX_PRIORITIES                    8
#define configMINIMAL_STACK_SIZE                256
#define configTOTAL_HEAP_SIZE                   (80 * 1024)

#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           1

#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_TIMERS                        1

#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configSUPPORT_STATIC_ALLOCATION          0

#define configENABLE_MPU                         0
#define configENABLE_TRUSTZONE                   0
#define configRUN_FREERTOS_SECURE_ONLY           1

#define configENABLE_FPU                         1

#define configMAX_SYSCALL_INTERRUPT_PRIORITY     16

#define configNUMBER_OF_CORES                    2
#define configUSE_CORE_AFFINITY                  1

#define INCLUDE_vTaskDelay                       1
#define INCLUDE_vTaskDelayUntil                  1
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_vTaskDelete                      1

#include "FreeRTOSConfig_extra.h"