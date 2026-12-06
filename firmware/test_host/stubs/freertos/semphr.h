// Single-threaded host tests: mutexes always succeed.
#pragma once
#include "FreeRTOS.h"
typedef struct HostMutex { int locked; } *SemaphoreHandle_t;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { static HostMutex pool[16]; static int n = 0; return &pool[n++ % 16]; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
