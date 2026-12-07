#include "loiter.h"

LoiterMode::LoiterMode()
    : center_lat(0.0), center_lon(0.0),
      radius(LOITER_RADIUS_M), default_radius(LOITER_RADIUS_M), direction(LOITER_DIRECTION),
      target_alt(0.0f), desired_roll(0.0f) {
}

void LoiterMode::enter(double lat, double lon, float altitude, float radius_m, int dir) {
    center_lat = lat;
    center_lon = lon;
    target_alt = altitude;
    radius = radius_m > 0.0f ? radius_m : default_radius;
    direction = dir;
    desired_roll = 0.0f;
    l1.reset();
}

void LoiterMode::update(const GPSData &current, float groundspeed, float heading) {
    l1.updateLoiter(current, center_lat, center_lon, radius, direction,
                    groundspeed, heading);
    desired_roll = l1.getDesiredRoll();
}
