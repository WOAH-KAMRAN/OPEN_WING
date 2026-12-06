// Minimal Arduino shim for host-side tests of the pure-logic modules.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

extern uint32_t g_sim_time_ms;
inline uint32_t millis() { return g_sim_time_ms; }
inline uint32_t micros() { return g_sim_time_ms * 1000u; }

#include <string>
// Captures what firmware code prints (log module in direct mode).
struct HostSerial {
    std::string out;
    size_t println(const char *s) { out += s; out += "\n"; return strlen(s) + 1; }
    size_t write(const uint8_t *b, size_t n) { out.append((const char *)b, n); return n; }
    int available() { return 0; }
    int read() { return -1; }
};
extern HostSerial Serial;
