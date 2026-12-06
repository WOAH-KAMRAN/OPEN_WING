#include "rtl.h"

RTLMode::RTLMode()
    : state(RTL_NAVIGATE),
      return_altitude(RTL_ALT_DEFAULT_M),
      home_lat(0.0), home_lon(0.0),
      loiter_start_time(0),
      start_lat(0.0), start_lon(0.0),
      land_requested(false),
      desired_roll(0.0f), target_alt(RTL_ALT_DEFAULT_M) {
}

void RTLMode::enter(const GPSData &current, float current_alt,
                    double h_lat, double h_lon) {
    home_lat = h_lat;
    home_lon = h_lon;

    return_altitude = current_alt > cfg.return_alt ? current_alt : cfg.return_alt;
    target_alt = return_altitude;

    start_lat = current.latitude;
    start_lon = current.longitude;
    loiter_start_time = 0;
    desired_roll = 0.0f;
    land_requested = false;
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

void RTLMode::startLanding(float current_alt) {
    state = RTL_LAND;
    // Start the descent from where we are (never step the target up).
    target_alt = current_alt < target_alt ? current_alt : target_alt;
}

void RTLMode::update(const GPSData &current, float current_alt,
                     float groundspeed, float heading, float dt) {
    bool loitering_home = state == RTL_LOITER || state == RTL_DESCEND;
    if (loitering_home) {
        bool timed_out = cfg.autoland_s > 0.0f &&
                         (millis() - loiter_start_time) > (uint32_t)(cfg.autoland_s * 1000.0f);
        if (land_requested || timed_out) startLanding(current_alt);
    }

    switch (state) {
        case RTL_NAVIGATE:
            target_alt = return_altitude;
            l1.update(current, start_lat, start_lon, home_lat, home_lon,
                      groundspeed, heading, dt);
            desired_roll = l1.getDesiredRoll();
            if (l1.isWaypointReached()) {
                l1.reset();
                loiter_start_time = millis();
                if (land_requested) startLanding(current_alt);
                else state = RTL_LOITER;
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
            target_alt = cfg.alt_min;
            l1.updateLoiter(current, home_lat, home_lon, RTL_LOITER_RADIUS_M,
                            LOITER_DIRECTION, groundspeed, heading);
            desired_roll = l1.getDesiredRoll();
            break;

        case RTL_LAND:
            target_alt -= cfg.land_sink * dt;
            if (target_alt < 0.0f) target_alt = 0.0f;
            l1.updateLoiter(current, home_lat, home_lon, RTL_LOITER_RADIUS_M,
                            LOITER_DIRECTION, groundspeed, heading);
            desired_roll = l1.getDesiredRoll();
            if (current_alt < cfg.flare_alt) {
                state = RTL_FLARE;
                desired_roll = 0.0f;
                target_alt = 0.0f;
            }
            break;

        case RTL_FLARE:
            target_alt = 0.0f;
            desired_roll = 0.0f;
            break;
    }
}
