#ifndef DEAD_RECKONING_H
#define DEAD_RECKONING_H

#include <Arduino.h>
#include "../config/config.h"
#include "../sensors/gps.h"

class DeadReckoning {
private:
    bool active;
    float est_lat, est_lon;
    float last_fix_lat, last_fix_lon;
    float last_fix_alt;
    uint32_t last_fix_time;
    uint32_t activate_time;

    static constexpr float EARTH_RADIUS_M = 6371000.0f;

public:
    DeadReckoning();

    void activate(const GPSData &fix);
    void update(float heading_rad, float groundspeed_ms, float dt);
    void deactivate();

    bool isActive() const { return active; }
    bool isExpired(uint32_t timeout_ms = DEAD_RECKONING_TIMEOUT_MS) const;
    float getEstimatedLat() const { return est_lat; }
    float getEstimatedLon() const { return est_lon; }
    float getLastFixAlt() const { return last_fix_alt; }
};

#endif
