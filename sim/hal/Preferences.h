// Simulated NVS: in-memory, optionally backed by a file (sim --nvs <file>).
#pragma once
#include <cstddef>
#include <cstdint>
class Preferences {
public:
    bool begin(const char *ns, bool read_only = false);
    void end() {}
    size_t getBytes(const char *key, void *buf, size_t len);
    size_t putBytes(const char *key, const void *buf, size_t len);
    bool clear();
};
