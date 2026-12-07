#ifndef AUTO_MODE_H
#define AUTO_MODE_H

#include <Arduino.h>
#include "../sensors/gps.h"
#include "../config/config.h"
#include "navigation.h"
#include "l1_controller.h"
#include "nav_math.h"

// Sequential waypoint following. Tracks the line from the previous waypoint
// (or the entry point for the first leg) to the current one.
class AutoMode {
private:
    L1Controller l1;
    Navigation *navigation;
    float desired_roll;
    float target_alt;
    double prev_lat, prev_lon;
    bool mission_complete;

public:
    AutoMode();

    void setNavigation(Navigation *nav) { navigation = nav; }
    void enter(const GPSData &current, float current_alt);
    void update(const GPSData &current, float current_alt,
                float groundspeed, float heading, float dt);

    void setL1Tuning(const L1Tuning &t) { l1.setTuning(t); }
    void setWind(bool valid, float wn, float we, float tas) { l1.setWind(valid, wn, we, tas); }
    float getTurnLead() const { return l1.getTurnLead(); }
    float getDesiredRoll() const { return desired_roll; }
    float getTargetAltitude() const { return target_alt; }
    bool isMissionComplete() const { return mission_complete; }
};

#endif
