// Logging. Any task may log; lines are queued and written out by the link task, which owns
// the console/MAVLink port (so log text never splits a MAVLink frame). While a MAVLink peer is
// connected the lines go out as STATUSTEXT, otherwise as plain text.
#pragma once
#include <stdint.h>
#include <stddef.h>

// Same numbering as MAV_SEVERITY.
enum LogSeverity : uint8_t {
    LOG_SEV_EMERGENCY = 0, LOG_SEV_ALERT = 1, LOG_SEV_CRITICAL = 2, LOG_SEV_ERROR = 3,
    LOG_SEV_WARNING = 4, LOG_SEV_NOTICE = 5, LOG_SEV_INFO = 6, LOG_SEV_DEBUG = 7
};

#define LOG_LINE_MAX 128

struct LogLine {
    uint8_t severity;
    char text[LOG_LINE_MAX];
};

void log_init();                       // create the queue lock (call first thing in setup)
void log_set_direct(bool direct);      // true: write straight to Serial (setup, before the link task runs)
void ow_log(LogSeverity sev, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
bool log_pop(LogLine &out);            // link task
uint32_t log_dropped();

#define LOG_CRIT(...)  ow_log(LOG_SEV_CRITICAL, __VA_ARGS__)
#define LOG_ERR(...)   ow_log(LOG_SEV_ERROR, __VA_ARGS__)
#define LOG_WARN(...)  ow_log(LOG_SEV_WARNING, __VA_ARGS__)
#define LOG_NOTICE(...) ow_log(LOG_SEV_NOTICE, __VA_ARGS__)
#define LOG_INFO(...)  ow_log(LOG_SEV_INFO, __VA_ARGS__)
