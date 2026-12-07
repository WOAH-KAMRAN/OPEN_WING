#ifndef LOITER_H
#define LOITER_H

#include <Arduino.h>
#include "../sensors/gps.h"
#include "../config/config.h"
#include "l1_controller.h"
#include "nav_math.h"

// Circle a fixed point at a fixed altitude.
class LoiterMode {
private:
    L1Controller l1;
    double center_lat, center_lon;
    float radius;
    float default_radius;   // WP_LOITER_RAD
    int direction;
    float target_alt;
    float desired_roll;

public:
    LoiterMode();

    void setL1Tuning(const L1Tuning &t) { l1.setTuning(t); }
    void setDefaultRadius(float r) { default_radius = r; }

    // Loiter around the given center (e.g. current position) at the given altitude.
    // radius_m <= 0: the configured default radius.
    void enter(double lat, double lon, float altitude,
               float radius_m = 0.0f, int dir = LOITER_DIRECTION);
    void update(const GPSData &current, float groundspeed, float heading);

    float getDesiredRoll() const { return desired_roll; }
    float getTargetAltitude() const { return target_alt; }
    double getCenterLat() const { return center_lat; }
    double getCenterLon() const { return center_lon; }
    float getRadius() const { return radius; }
};

#endif
