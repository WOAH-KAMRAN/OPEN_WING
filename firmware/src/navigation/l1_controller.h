#ifndef L1_CONTROLLER_H
#define L1_CONTROLLER_H

#include <Arduino.h>
#include "../sensors/gps.h"
#include "nav_math.h"

// L1 lateral guidance (Park, Deyst & How, 2004).
// Sign convention: positive desired roll = right bank = clockwise turn,
// matching FBWA (stick right -> positive roll setpoint).
class L1Controller {
private:
    float l1_period;
    float l1_damping;
    float l1_xtrack_i_gain;

    float l1_dist;
    float desired_roll;
    float cross_track_error;
    float xtrack_i;
    bool waypoint_reached;

    float max_roll_angle;

    void setRollFromLatAcc(float lat_acc);

public:
    L1Controller();

    // Track the line prev -> target. heading_deg is GPS course over ground.
    void update(const GPSData &current,
                double prev_lat, double prev_lon,
                double target_lat, double target_lon,
                float groundspeed, float heading_deg, float dt);

    // Circle (center, radius). direction: 1 = clockwise, -1 = counter-clockwise.
    void updateLoiter(const GPSData &current,
                      double center_lat, double center_lon,
                      float radius, int direction,
                      float groundspeed, float heading_deg);

    float getDesiredRoll() const { return desired_roll; }
    float getCrossTrackError() const { return cross_track_error; }
    bool isWaypointReached() const { return waypoint_reached; }

    void setPeriod(float period) { l1_period = period; }
    void setDamping(float damping) { l1_damping = damping; }
    void setMaxRoll(float max_roll) { max_roll_angle = max_roll; }
    void reset();

    float getL1Dist() const { return l1_dist; }
};

#endif
