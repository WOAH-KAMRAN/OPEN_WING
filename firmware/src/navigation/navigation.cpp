#include "navigation.h"

Navigation::Navigation() : current_waypoint_index(0), num_waypoints(0),
                           baro_altitude(0.0f), vertical_speed(0.0f) {
    for (int i = 0; i < MAX_WAYPOINTS; i++) {
        waypoints[i].latitude = 0.0f;
        waypoints[i].longitude = 0.0f;
        waypoints[i].altitude = 0.0f;
        waypoints[i].reached = false;
    }
    home.latitude = 0.0;
    home.longitude = 0.0;
    home.altitude = 0.0f;
    home.set = false;

    current_gps.latitude = 0.0;
    current_gps.longitude = 0.0;
    current_gps.altitude = 0.0f;
    current_gps.ground_speed = 0.0f;
    current_gps.course = 0.0f;
    current_gps.fix_quality = 0;
    current_gps.satellites = 0;
    current_gps.timestamp = 0;
    current_gps.new_data = false;
}

void Navigation::setHome(double lat, double lon, float alt) {
    home.latitude = lat;
    home.longitude = lon;
    home.altitude = alt;
    home.set = true;
}

bool Navigation::addWaypoint(double lat, double lon, float alt) {
    if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;
    if (num_waypoints < MAX_WAYPOINTS) {
        waypoints[num_waypoints].latitude = lat;
        waypoints[num_waypoints].longitude = lon;
        waypoints[num_waypoints].altitude = alt;
        waypoints[num_waypoints].reached = false;
        num_waypoints++;
        return true;
    }
    return false;
}

void Navigation::clearWaypoints() {
    num_waypoints = 0;
    current_waypoint_index = 0;
}

Waypoint Navigation::getCurrentWaypoint() {
    if (current_waypoint_index < num_waypoints) {
        return waypoints[current_waypoint_index];
    }
    return waypoints[0];
}

void Navigation::setWaypointReached() {
    if (current_waypoint_index < num_waypoints) {
        waypoints[current_waypoint_index].reached = true;
        current_waypoint_index++;
    }
}

bool Navigation::hasMoreWaypoints() {
    return current_waypoint_index < num_waypoints;
}
