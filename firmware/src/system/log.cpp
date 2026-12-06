#include "log.h"
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace {
const int kQueueLen = 32;
LogLine g_queue[kQueueLen];
int g_head = 0, g_count = 0;
uint32_t g_dropped = 0;
SemaphoreHandle_t g_lock = nullptr;
volatile bool g_direct = true;
}

void log_init() {
    if (!g_lock) g_lock = xSemaphoreCreateMutex();
}

void log_set_direct(bool direct) { g_direct = direct; }

void ow_log(LogSeverity sev, const char *fmt, ...) {
    LogLine line;
    line.severity = sev;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line.text, sizeof(line.text), fmt, ap);
    va_end(ap);
    size_t n = strlen(line.text);
    while (n > 0 && (line.text[n - 1] == '\n' || line.text[n - 1] == '\r')) line.text[--n] = '\0';

    if (g_direct || !g_lock) {
        Serial.println(line.text);
        return;
    }
    if (xSemaphoreTake(g_lock, pdMS_TO_TICKS(2)) != pdTRUE) { g_dropped++; return; }
    if (g_count == kQueueLen) {
        g_dropped++;
    } else {
        g_queue[(g_head + g_count) % kQueueLen] = line;
        g_count++;
    }
    xSemaphoreGive(g_lock);
}

bool log_pop(LogLine &out) {
    if (!g_lock || xSemaphoreTake(g_lock, pdMS_TO_TICKS(2)) != pdTRUE) return false;
    bool got = g_count > 0;
    if (got) {
        out = g_queue[g_head];
        g_head = (g_head + 1) % kQueueLen;
        g_count--;
    }
    xSemaphoreGive(g_lock);
    return got;
}

uint32_t log_dropped() { return g_dropped; }
