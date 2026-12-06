#ifndef TEST_STUB_TASK_H
#define TEST_STUB_TASK_H

#include "FreeRTOS.h"

using TaskHandle_t = void *;

TickType_t xTaskGetTickCount();
BaseType_t xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int32_t,
    TaskHandle_t *, int32_t);
void vTaskDelay(TickType_t);
void vTaskDelete(TaskHandle_t);
void vTaskDelayUntil(TickType_t *, TickType_t);

enum { pdFALSE, pdTRUE, eSetBits };
#define portYIELD_FROM_ISR() ((void)0)
TaskHandle_t xTaskGetCurrentTaskHandle();
void xTaskNotifyFromISR(TaskHandle_t, uint32_t, int, BaseType_t *);
BaseType_t xTaskNotifyWait(uint32_t, uint32_t, uint32_t *, TickType_t);
#endif
