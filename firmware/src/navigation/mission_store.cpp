#include "mission_store.h"
#include <Preferences.h>
#include <math.h>
#include <string.h>

namespace {
const char *kNamespace = "ow_mission";
const char *kKey = "mission";
const uint32_t kMagic = 0x4F574D31;  // "OWM1"

struct StoredWp { double lat, lon; float alt; };
struct Blob {
    uint32_t magic;
    uint32_t count;
    StoredWp wp[MAX_WAYPOINTS];
    uint32_t crc;  // over magic, count and the used entries
};

uint32_t crc32(const uint8_t *p, size_t n, uint32_t c = 0xFFFFFFFFu) {
    for (size_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return c;
}

uint32_t blobCrc(const Blob &b) {
    uint32_t c = crc32((const uint8_t *)&b.magic, 8);
    return ~crc32((const uint8_t *)b.wp, b.count * sizeof(StoredWp), c);
}

bool valid(const StoredWp &w) {
    return isfinite(w.lat) && isfinite(w.lon) && isfinite(w.alt) && fabs(w.lat) <= 90.0 &&
           fabs(w.lon) <= 180.0 && !(w.lat == 0.0 && w.lon == 0.0);
}
}  // namespace

namespace mission_store {

bool save(const Waypoint *wps, int n) {
    static Blob b;
    if (n < 0 || n > MAX_WAYPOINTS) return false;
    memset(&b, 0, sizeof b);
    b.magic = kMagic;
    b.count = (uint32_t)n;
    for (int i = 0; i < n; i++) b.wp[i] = {wps[i].latitude, wps[i].longitude, wps[i].altitude};
    b.crc = blobCrc(b);
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    bool ok = prefs.putBytes(kKey, &b, sizeof b) == sizeof b;
    prefs.end();
    return ok;
}

int load(Waypoint *wps, int max_n) {
    static Blob b;
    Preferences prefs;
    if (!prefs.begin(kNamespace, true)) return 0;
    size_t got = prefs.getBytes(kKey, &b, sizeof b);
    prefs.end();
    if (got != sizeof b || b.magic != kMagic || b.count > MAX_WAYPOINTS || b.crc != blobCrc(b)) return 0;
    int n = (int)b.count < max_n ? (int)b.count : max_n;
    for (int i = 0; i < n; i++) {
        if (!valid(b.wp[i])) return 0;
        wps[i] = {b.wp[i].lat, b.wp[i].lon, b.wp[i].alt, false};
    }
    return n;
}

}  // namespace mission_store
