// Mission (waypoint list) persistence in NVS. Saved by the medium task only while disarmed
// (no flash writes in flight), loaded at boot. Altitudes stay relative to home, so a stored
// mission flown from another field keeps its heights but not its ground track: check it
// (WP LIST / QGC download) before AUTO.
#pragma once
#include <stdint.h>
#include "navigation.h"

namespace mission_store {
// Returns false on a write error.
bool save(const Waypoint *wps, int n);
// Returns the number of waypoints loaded (0 when nothing valid is stored).
int load(Waypoint *wps, int max_n);
}  // namespace mission_store
