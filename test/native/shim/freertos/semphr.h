#pragma once
#include "freertos/FreeRTOS.h"
struct SemT { int locked = 0; };
typedef SemT* SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new SemT(); }
static inline int xSemaphoreTake(SemaphoreHandle_t s, TickType_t w) {
  if (s->locked && w == 0) return 0;
  s->locked = 1; return pdTRUE;
}
static inline void xSemaphoreGive(SemaphoreHandle_t s) { s->locked = 0; }
static inline void vSemaphoreDelete(SemaphoreHandle_t s) { delete s; }
