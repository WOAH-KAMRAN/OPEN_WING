#ifndef NAVIGATION_H
#define NAVIGATION_H

#include <Arduino.h>
#include "../config/config.h"
#include "../sensors/gps.h"

#define MAX_WAYPOINTS 10

struct Waypoint {
    double latitude;
    double longitude;
    float altitude;     // metres above home
    bool reached;
};

struct HomePosition {
    double latitude;
    double longitude;
    float altitude;
    bool set;
};

class Navigation {
private:
    Waypoint waypoints[MAX_WAYPOINTS];
    uint8_t current_waypoint_index;
    uint8_t num_waypoints;
    HomePosition home;

    GPSData current_gps;
    float baro_altitude;    // metres above arming point
    float vertical_speed;
    
public:
    Navigation();

    void setHome(double lat, double lon, float alt);
    HomePosition getHome() { return home; }
    bool hasHome() { return home.set; }

    bool addWaypoint(double lat, double lon, float alt);
    Waypoint getWaypoint(uint8_t i) const { return waypoints[i < MAX_WAYPOINTS ? i : 0]; }
    void restartMission() { current_waypoint_index = 0; }
    bool setCurrentIndex(uint8_t i) { if (i >= num_waypoints) return false; current_waypoint_index = i; return true; }
    void clearWaypoints();
    Waypoint getCurrentWaypoint();
    void setWaypointReached();
    bool hasMoreWaypoints();
    uint8_t getNumWaypoints() const { return num_waypoints; }
    uint8_t getCurrentIndex() const { return current_waypoint_index; }

    void setGPSData(const GPSData &gps) { current_gps = gps; }
    GPSData getGPSData() const { return current_gps; }

    void setBaroAltitude(float alt) { baro_altitude = alt; }
    float getBaroAltitude() const { return baro_altitude; }

    void setVerticalSpeed(float vs) { vertical_speed = vs; }
    float getVerticalSpeed() const { return vertical_speed; }
};

#endif
