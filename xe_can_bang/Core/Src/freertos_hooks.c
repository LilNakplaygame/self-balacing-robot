/**
  ******************************************************************************
  * @file           : freertos_hooks.c
  * @brief          : FreeRTOS application hooks and memory management helpers.
  ******************************************************************************
  */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include <stdio.h>

extern UART_HandleTypeDef huart1;

/**
  * @brief  Stack overflow hook. Called if a task overflows its allocated stack.
  * @param  xTask: Handle of the offending task.
  * @param  pcTaskName: Name of the offending task.
  * @retval None
  */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;

    /* Turn ON LED PC13 to indicate fatal stack overflow */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

    /* Print fatal error banner to UART for immediate debugging */
    char err_msg[64];
    int len = snprintf(err_msg, sizeof(err_msg), "\r\n[FATAL] STACK OVERFLOW in task: %s!\r\n",
                       pcTaskName ? pcTaskName : "UNKNOWN");
    if (len > 0)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)err_msg, (uint16_t)len, 100);
    }

    /* Strobe LED PC13 rapidly for visual identification */
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        for (volatile uint32_t i = 0; i < 100000U; i++)
        {
            __NOP();
        }
    }
}

/**
  * @brief  Malloc failed hook. Called if pvPortMalloc() fails to allocate memory.
  * @retval None
  */
void vApplicationMallocFailedHook(void)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n[FATAL] MALLOC FAILED (Out of FreeRTOS Heap)!\r\n", 48, 100);
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        for (volatile uint32_t i = 0; i < 200000U; i++)
        {
            __NOP();
        }
    }
}

#if (configSUPPORT_STATIC_ALLOCATION == 1)
/**
  * @brief  Static memory buffer providers for Idle Task.
  */
static StaticTask_t xIdleTaskTCB;
static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize)
{
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

#if (configUSE_TIMERS == 1)
/**
  * @brief  Static memory buffer providers for Timer Task.
  */
static StaticTask_t xTimerTaskTCB;
static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
                                    StackType_t **ppxTimerTaskStackBuffer,
                                    uint32_t *pulTimerTaskStackSize)
{
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
#endif /* configUSE_TIMERS */
#endif /* configSUPPORT_STATIC_ALLOCATION */
