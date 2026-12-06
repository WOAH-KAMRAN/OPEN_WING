#ifndef RTL_H
#define RTL_H

#include <Arduino.h>
#include "../sensors/gps.h"
#include "../config/config.h"
#include "l1_controller.h"
#include "nav_math.h"

// RTL: navigate home at the return altitude (climbing en route), loiter over
// home, then step down to RTL_ALT_MIN_M and keep loitering until the pilot
// takes over. It never descends below RTL_ALT_MIN_M and never cuts throttle.
enum RTLState {
    RTL_NAVIGATE,
    RTL_LOITER,
    RTL_DESCEND   // loitering, target altitude = RTL_ALT_MIN_M
};

class RTLMode {
private:
    RTLState state;
    float return_altitude;
    double home_lat, home_lon;
    uint32_t loiter_start_time;
    L1Controller l1;
    double start_lat, start_lon;   // track origin (RTL entry point)

    float desired_roll;
    float target_alt;

public:
    RTLMode();

    // current_alt and altitudes are metres above home.
    void enter(const GPSData &current, float current_alt,
               double home_lat, double home_lon);
    void update(const GPSData &current, float current_alt,
                float groundspeed, float heading, float dt);

    float getDesiredRoll() const { return desired_roll; }
    float getTargetAltitude() const { return target_alt; }
    RTLState getState() const { return state; }
};

#endif
