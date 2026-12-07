#ifndef RTL_H
#define RTL_H

#include <Arduino.h>
#include "../sensors/gps.h"
#include "../config/config.h"
#include "l1_controller.h"
#include "nav_math.h"

// RTL: navigate home at the return altitude (climbing en route), loiter over home, step down
// to the minimum RTL altitude and keep loitering. It lands only when asked to (critical battery,
// requestLand()) or after `autoland_s` seconds of loitering at home:
//   RTL_LAND  - spiral down over home at `land_sink` m/s
//   RTL_FLARE - below `flare_alt`: motor off, wings level, gentle nose-up glide to touchdown
enum RTLState {
    RTL_NAVIGATE,
    RTL_LOITER,
    RTL_DESCEND,   // loitering, target altitude = alt_min
    RTL_LAND,
    RTL_FLARE
};

struct RtlConfig {
    float return_alt = RTL_ALT_DEFAULT_M;
    float alt_min = RTL_ALT_MIN_M;
    float autoland_s = 600.0f;     // 0 = never land on its own
    float land_sink = 1.5f;        // m/s
    float flare_alt = 4.0f;        // m above home
    float flare_pitch = 0.05f;     // rad
    float loiter_radius = RTL_LOITER_RADIUS_M;  // m
};

class RTLMode {
private:
    RTLState state;
    RtlConfig cfg;
    float return_altitude;
    double home_lat, home_lon;
    uint32_t loiter_start_time;
    L1Controller l1;
    double start_lat, start_lon;   // track origin (RTL entry point)
    bool land_requested;

    float desired_roll;
    float target_alt;

    void startLanding(float current_alt);

public:
    RTLMode();

    void setConfig(const RtlConfig &c) { cfg = c; }
    const RtlConfig &getConfig() const { return cfg; }
    void setL1Tuning(const L1Tuning &t) { l1.setTuning(t); }

    // current_alt and altitudes are metres above home.
    void enter(const GPSData &current, float current_alt,
               double home_lat, double home_lon);
    void update(const GPSData &current, float current_alt,
                float groundspeed, float heading, float dt);

    // Land at home: immediately if already over home, otherwise on arrival.
    void requestLand() { land_requested = true; }
    bool isLandRequested() const { return land_requested; }

    float getDesiredRoll() const { return desired_roll; }
    float getTargetAltitude() const { return target_alt; }
    RTLState getState() const { return state; }
    // In the flare the caller must bypass the altitude controller: throttle 0, pitch below.
    bool isFlaring() const { return state == RTL_FLARE; }
    float getFlarePitch() const { return cfg.flare_pitch; }
};

#endif
