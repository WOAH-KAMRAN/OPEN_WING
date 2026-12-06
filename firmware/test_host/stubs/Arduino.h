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
