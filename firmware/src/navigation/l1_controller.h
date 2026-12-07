#ifndef L1_CONTROLLER_H
#define L1_CONTROLLER_H

#include <Arduino.h>
#include "../sensors/gps.h"
#include "nav_math.h"
#include "../config/config.h"

// Tunables (params NAVL1_PERIOD, NAVL1_DAMPING, NAVL1_XTRACK_I, ROLL_LIMIT_DEG, WP_RADIUS).
struct L1Tuning {
    float period = L1_PERIOD_DEFAULT;          // s
    float damping = L1_DAMPING_DEFAULT;
    float xtrack_i = L1_XTRACK_I_DEFAULT;
    float max_roll = NAV_MAX_ROLL_RAD;         // rad
    float reached_radius = NAV_REACHED_RADIUS_M; // m
};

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
    float reached_radius;

    // Turn anticipation: the waypoint after the target, if any (see setNextWaypoint).
    bool has_next;
    double next_lat, next_lon;
    float turn_lead;
    bool wind_valid;
    float wind_n, wind_e, airspeed;

    void setRollFromLatAcc(float lat_acc);
    float turnLead(nav_math::Vec2 u1, nav_math::Vec2 u2, float groundspeed) const;

public:
    L1Controller();

    // Track the line prev -> target. heading_deg is GPS course over ground.
    void update(const GPSData &current,
                double prev_lat, double prev_lon,
                double target_lat, double target_lon,
                float groundspeed, float heading_deg, float dt);

    // Turn anticipation. With the waypoint after the target known, the target counts as
    // reached once the distance left along the track is less than the distance the turn
    // needs, R * tan(turn angle / 2), R = V^2 / (g tan(bank)), capped at the L1 distance.
    // Without it the turn only starts at the acceptance radius and overshoots the next leg.
    // Call before update(); cleared by reset().
    void setNextWaypoint(double lat, double lon) { has_next = true; next_lat = lat; next_lon = lon; }
    void clearNextWaypoint() { has_next = false; }
    // Wind and airspeed (WindEstimator): the turn is sized for the ground speed on the
    // next leg, which differs from the current one in wind. Without it: current ground speed.
    void setWind(bool valid, float wn, float we, float tas) { wind_valid = valid; wind_n = wn; wind_e = we; airspeed = tas; }
    float getTurnLead() const { return turn_lead; }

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
    // Not touched by reset(): survives mode changes.
    void setTuning(const L1Tuning &t) {
        l1_period = t.period; l1_damping = t.damping; l1_xtrack_i_gain = t.xtrack_i;
        max_roll_angle = t.max_roll; reached_radius = t.reached_radius;
    }
    void reset();

    float getL1Dist() const { return l1_dist; }
};

#endif
