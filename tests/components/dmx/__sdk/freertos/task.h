#pragma once
#include "FreeRTOS.h"

using TaskHandle_t = void *;
inline BaseType_t xTaskCreate(void (*)(void *), const char *, unsigned, void *, unsigned, TaskHandle_t *) { return 1; }
inline void vTaskDelay(TickType_t) {}
