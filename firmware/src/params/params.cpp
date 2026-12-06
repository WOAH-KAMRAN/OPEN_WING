#include "params.h"
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <strings.h>
#include <atomic>

namespace {

struct Def { const char *name; float def, lo, hi; uint8_t flags; };

const Def kDefs[PARAM_COUNT] = {
#define OW_PARAM_DEF(n, d, lo, hi, f) {#n, d, lo, hi, f},
    OW_PARAM_TABLE(OW_PARAM_DEF)
#undef OW_PARAM_DEF
};

float g_values[PARAM_COUNT];
std::atomic<uint32_t> g_version{0};

// NVS blob: header + (name hash, value) pairs, so params can be added or reordered
// without invalidating stored values.
const char *kNamespace = "ow_params";
const char *kKey = "params";
const uint32_t kMagic = 0x4F575031;  // "OWP1"

struct Entry { uint32_t hash; float value; };
struct Blob { uint32_t magic; uint32_t count; Entry e[PARAM_COUNT]; };

uint32_t fnv1a(const char *s) {
    uint32_t h = 2166136261u;
    while (*s) { h ^= (uint8_t)*s++; h *= 16777619u; }
    return h;
}

bool inRange(int i, float v) { return isfinite(v) && v >= kDefs[i].lo && v <= kDefs[i].hi; }

}  // namespace

namespace params {

int begin() {
    for (int i = 0; i < PARAM_COUNT; i++) g_values[i] = kDefs[i].def;
    static Blob blob;
    Preferences prefs;
    int restored = 0;
    if (prefs.begin(kNamespace, true)) {
        size_t n = prefs.getBytes(kKey, &blob, sizeof(blob));
        if (n >= 8 && blob.magic == kMagic) {
            uint32_t cnt = blob.count;
            if (cnt > PARAM_COUNT) cnt = PARAM_COUNT;
            if (n < 8 + cnt * sizeof(Entry)) cnt = (n - 8) / sizeof(Entry);
            for (uint32_t k = 0; k < cnt; k++) {
                for (int i = 0; i < PARAM_COUNT; i++) {
                    if (fnv1a(kDefs[i].name) == blob.e[k].hash) {
                        if (inRange(i, blob.e[k].value)) { g_values[i] = blob.e[k].value; restored++; }
                        break;
                    }
                }
            }
        }
        prefs.end();
    }
    g_version++;
    return restored;
}

float get(ParamId id) { return id < PARAM_COUNT ? g_values[id] : 0.0f; }

ParamSetResult set(ParamId id, float value, bool armed) {
    if (id >= PARAM_COUNT) return ParamSetResult::UNKNOWN;
    if (!isfinite(value)) return ParamSetResult::NOT_FINITE;
    if (!inRange(id, value)) return ParamSetResult::OUT_OF_RANGE;
    if (armed && (kDefs[id].flags & PF_LOCK_ARMED) && value != g_values[id]) return ParamSetResult::LOCKED_ARMED;
    if (g_values[id] != value) {
        g_values[id] = value;
        g_version++;
    }
    return ParamSetResult::OK;
}

ParamSetResult setByName(const char *n, float value, bool armed) {
    int i = find(n);
    if (i < 0) return ParamSetResult::UNKNOWN;
    return set((ParamId)i, value, armed);
}

int count() { return PARAM_COUNT; }

int find(const char *n) {
    if (!n) return -1;
    for (int i = 0; i < PARAM_COUNT; i++) {
        if (strncasecmp(kDefs[i].name, n, 16) == 0) return i;
    }
    return -1;
}

const char *name(ParamId id) { return id < PARAM_COUNT ? kDefs[id].name : ""; }
float defaultValue(ParamId id) { return id < PARAM_COUNT ? kDefs[id].def : 0.0f; }
float minValue(ParamId id) { return id < PARAM_COUNT ? kDefs[id].lo : 0.0f; }
float maxValue(ParamId id) { return id < PARAM_COUNT ? kDefs[id].hi : 0.0f; }
uint8_t flags(ParamId id) { return id < PARAM_COUNT ? kDefs[id].flags : 0; }

bool save() {
    static Blob blob;
    blob.magic = kMagic;
    blob.count = PARAM_COUNT;
    for (int i = 0; i < PARAM_COUNT; i++) blob.e[i] = {fnv1a(kDefs[i].name), g_values[i]};
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    size_t len = 8 + PARAM_COUNT * sizeof(Entry);
    bool ok = prefs.putBytes(kKey, &blob, len) == len;
    prefs.end();
    return ok;
}

void resetToDefaults() {
    for (int i = 0; i < PARAM_COUNT; i++) g_values[i] = kDefs[i].def;
    g_version++;
}

uint32_t version() { return g_version.load(); }

const char *resultText(ParamSetResult r) {
    switch (r) {
        case ParamSetResult::OK: return "ok";
        case ParamSetResult::UNKNOWN: return "unknown parameter";
        case ParamSetResult::OUT_OF_RANGE: return "out of range";
        case ParamSetResult::LOCKED_ARMED: return "locked while armed";
        case ParamSetResult::NOT_FINITE: return "not a number";
    }
    return "?";
}

}  // namespace params
