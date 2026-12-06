#include "rtl.h"

RTLMode::RTLMode()
    : state(RTL_NAVIGATE),
      return_altitude(RTL_ALT_DEFAULT_M),
      home_lat(0.0), home_lon(0.0),
      loiter_start_time(0),
      start_lat(0.0), start_lon(0.0),
      desired_roll(0.0f), target_alt(RTL_ALT_DEFAULT_M) {
}

void RTLMode::enter(const GPSData &current, float current_alt,
                    double h_lat, double h_lon) {
    home_lat = h_lat;
    home_lon = h_lon;

    return_altitude = current_alt > RTL_ALT_DEFAULT_M ? current_alt : RTL_ALT_DEFAULT_M;
    target_alt = return_altitude;

    start_lat = current.latitude;
    start_lon = current.longitude;
    loiter_start_time = 0;
    desired_roll = 0.0f;
    l1.reset();
    l1.setMaxRoll(NAV_MAX_ROLL_RAD);

    float dist_home = nav_math::getDistance2D(current.latitude, current.longitude, home_lat, home_lon);
    if (dist_home < RTL_LOITER_RADIUS_M) {
        state = RTL_LOITER;
        loiter_start_time = millis();
    } else {
        state = RTL_NAVIGATE;
    }
}

void RTLMode::update(const GPSData &current, float current_alt,
                      float groundspeed, float heading, float dt) {
    (void)current_alt;

    switch (state) {
        case RTL_NAVIGATE:
            target_alt = return_altitude;
            l1.update(current, start_lat, start_lon, home_lat, home_lon,
                      groundspeed, heading, dt);
            desired_roll = l1.getDesiredRoll();
            if (l1.isWaypointReached()) {
                state = RTL_LOITER;
                loiter_start_time = millis();
                l1.reset();
            }
            break;

        case RTL_LOITER:
            target_alt = return_altitude;
            l1.updateLoiter(current, home_lat, home_lon, RTL_LOITER_RADIUS_M,
                            LOITER_DIRECTION, groundspeed, heading);
            desired_roll = l1.getDesiredRoll();
            if (millis() - loiter_start_time > RTL_LOITER_TIME_MS) {
                state = RTL_DESCEND;
            }
            break;

        case RTL_DESCEND:
            target_alt = RTL_ALT_MIN_M;
            l1.updateLoiter(current, home_lat, home_lon, RTL_LOITER_RADIUS_M,
                            LOITER_DIRECTION, groundspeed, heading);
            desired_roll = l1.getDesiredRoll();
            break;
    }
}
