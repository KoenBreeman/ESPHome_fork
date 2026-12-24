#pragma once
#include "FreeRTOS.h"

using SemaphoreHandle_t = bool *;
inline bool test_rdm_mutex = false;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return &test_rdm_mutex; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t) {
  if (*mutex)
    return 0;
  *mutex = true;
  return 1;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex) {
  *mutex = false;
  return 1;
}
inline void vSemaphoreDelete(SemaphoreHandle_t mutex) { *mutex = false; }
