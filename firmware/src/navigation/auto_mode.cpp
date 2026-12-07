#include "auto_mode.h"

AutoMode::AutoMode()
    : navigation(nullptr),
      desired_roll(0.0f), target_alt(0.0f),
      prev_lat(0.0), prev_lon(0.0),
      mission_complete(false) {
}

void AutoMode::enter(const GPSData &current, float current_alt) {
    prev_lat = current.latitude;
    prev_lon = current.longitude;
    target_alt = current_alt;
    mission_complete = false;
    desired_roll = 0.0f;
    l1.reset();
    l1.setMaxRoll(NAV_MAX_ROLL_RAD);
}

void AutoMode::update(const GPSData &current, float current_alt,
                       float groundspeed, float heading, float dt) {
    if (!navigation || !navigation->hasMoreWaypoints()) {
        mission_complete = true;
        desired_roll = 0.0f;
        target_alt = current_alt;
        return;
    }

    Waypoint wp = navigation->getCurrentWaypoint();
    target_alt = wp.altitude;

    // Turn anticipation needs the leg after this one.
    uint8_t next = navigation->getCurrentIndex() + 1;
    if (next < navigation->getNumWaypoints()) {
        Waypoint nw = navigation->getWaypoint(next);
        l1.setNextWaypoint(nw.latitude, nw.longitude);
    } else {
        l1.clearNextWaypoint();
    }

    l1.update(current, prev_lat, prev_lon,
              wp.latitude, wp.longitude,
              groundspeed, heading, dt);
    desired_roll = l1.getDesiredRoll();

    if (l1.isWaypointReached()) {
        // Next leg starts at the waypoint just reached, so the track line is held.
        prev_lat = wp.latitude;
        prev_lon = wp.longitude;
        navigation->setWaypointReached();
        l1.reset();
    }
}
