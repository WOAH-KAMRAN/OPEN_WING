// In-memory NVS for host tests.
#pragma once
#include <cstring>
#include <map>
#include <string>
#include <vector>
inline std::map<std::string, std::vector<unsigned char>> &host_nvs() { static std::map<std::string, std::vector<unsigned char>> m; return m; }
class Preferences {
public:
    bool begin(const char *, bool = false) { return true; }
    void end() {}
    size_t getBytes(const char *k, void *buf, size_t len) {
        auto it = host_nvs().find(k);
        if (it == host_nvs().end()) return 0;
        size_t n = it->second.size() < len ? it->second.size() : len;
        memcpy(buf, it->second.data(), n);
        return n;
    }
    size_t putBytes(const char *k, const void *buf, size_t len) {
        host_nvs()[k].assign((const unsigned char *)buf, (const unsigned char *)buf + len);
        return len;
    }
};
