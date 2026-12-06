#include "dead_reckoning.h"
#include <math.h>

DeadReckoning::DeadReckoning()
    : active(false),
      est_lat(0.0f), est_lon(0.0f),
      last_fix_lat(0.0f), last_fix_lon(0.0f),
      last_fix_alt(0.0f),
      last_fix_time(0), activate_time(0) {
}

void DeadReckoning::activate(const GPSData &fix) {
    last_fix_lat = fix.latitude;
    last_fix_lon = fix.longitude;
    last_fix_alt = fix.altitude;
    last_fix_time = fix.timestamp;

    est_lat = last_fix_lat;
    est_lon = last_fix_lon;

    active = true;
    activate_time = millis();
}

void DeadReckoning::update(float heading_rad, float groundspeed_ms, float dt) {
    if (!active) return;

    float dist = groundspeed_ms * dt;
    float dlat = (dist * cosf(heading_rad)) / EARTH_RADIUS_M * (180.0f / M_PI);
    float dlon = (dist * sinf(heading_rad)) / (EARTH_RADIUS_M * cosf(est_lat * M_PI / 180.0f)) * (180.0f / M_PI);

    est_lat += dlat;
    est_lon += dlon;
}

void DeadReckoning::deactivate() {
    active = false;
}

bool DeadReckoning::isExpired(uint32_t timeout_ms) const {
    if (!active) return false;
    return (millis() - activate_time) > timeout_ms;
}
