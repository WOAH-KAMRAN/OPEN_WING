#include "l1_controller.h"
#include "../config/config.h"
#include <math.h>

using nav_math::Vec2;
using nav_math::cross;
using nav_math::dot;
using nav_math::length;

#define L1_DIST_MIN 5.0f
#define GRAVITY_MSS 9.80665f

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

L1Controller::L1Controller()
    : l1_period(L1_PERIOD_DEFAULT),
      l1_damping(L1_DAMPING_DEFAULT),
      l1_xtrack_i_gain(L1_XTRACK_I_DEFAULT),
      l1_dist(0.0f),
      desired_roll(0.0f),
      cross_track_error(0.0f),
      xtrack_i(0.0f),
      waypoint_reached(false),
      max_roll_angle(NAV_MAX_ROLL_RAD) {
}

void L1Controller::reset() {
    desired_roll = 0.0f;
    cross_track_error = 0.0f;
    xtrack_i = 0.0f;
    waypoint_reached = false;
}

void L1Controller::setRollFromLatAcc(float lat_acc) {
    desired_roll = clampf(atanf(lat_acc / GRAVITY_MSS), -max_roll_angle, max_roll_angle);
}

void L1Controller::update(const GPSData &current,
                           double prev_lat, double prev_lon,
                           double target_lat, double target_lon,
                           float groundspeed, float heading_deg, float dt) {
    waypoint_reached = false;

    // Work in a local frame with the track start A at the origin.
    Vec2 P = nav_math::offsetNE(prev_lat, prev_lon, current.latitude, current.longitude);
    Vec2 B = nav_math::offsetNE(prev_lat, prev_lon, target_lat, target_lon);
    Vec2 PB = {B.n - P.n, B.e - P.e};
    float dist_to_target = length(PB);
    float ab_len = length(B);

    Vec2 ab_unit;
    if (ab_len > 1.0f) {
        ab_unit = {B.n / ab_len, B.e / ab_len};
    } else if (dist_to_target > 0.1f) {
        ab_unit = {PB.n / dist_to_target, PB.e / dist_to_target};  // degenerate track: aim at target
    } else {
        ab_unit = {1.0f, 0.0f};
    }

    // Reached: inside the acceptance radius, or past the "finish line" through B.
    if (dist_to_target < NAV_REACHED_RADIUS_M ||
        (ab_len > 1.0f && dot(P, ab_unit) > ab_len)) {
        waypoint_reached = true;
        desired_roll = 0.0f;
        return;
    }

    if (groundspeed < 1.0f) {
        desired_roll = 0.0f;
        return;
    }

    float V = groundspeed;
    float crs = heading_deg * (float)M_PI / 180.0f;
    Vec2 vel = {V * cosf(crs), V * sinf(crs)};

    l1_dist = (1.0f / (float)M_PI) * l1_damping * l1_period * V;
    if (l1_dist < L1_DIST_MIN) l1_dist = L1_DIST_MIN;

    cross_track_error = cross(ab_unit, P);  // + = right of track
    float dist_from_A = length(P);
    float along = dot(P, ab_unit);

    float nu;
    if (dist_from_A > l1_dist && along / dist_from_A < -0.7071f) {
        // Well behind the start of the track: fly straight at A first.
        Vec2 toA = {-P.n / dist_from_A, -P.e / dist_from_A};
        nu = atan2f(cross(vel, toA), dot(vel, toA));
    } else {
        // nu2: angle from velocity to the track direction (+ = track is to the right).
        float nu2 = atan2f(cross(vel, ab_unit), dot(vel, ab_unit));
        // nu1: intercept angle; right of track -> negative -> turn left.
        float sine_nu1 = clampf(-cross_track_error / l1_dist, -0.7071f, 0.7071f);
        float nu1 = asinf(sine_nu1);

        if (fabsf(nu1) < 5.0f * (float)M_PI / 180.0f) {
            xtrack_i = clampf(xtrack_i + nu1 * l1_xtrack_i_gain * dt, -0.1f, 0.1f);
        }
        nu = nu1 + nu2 + xtrack_i;
    }
    nu = clampf(nu, -(float)M_PI_2, (float)M_PI_2);

    float K_L1 = 4.0f * l1_damping * l1_damping;
    setRollFromLatAcc(K_L1 * V * V / l1_dist * sinf(nu));
}

void L1Controller::updateLoiter(const GPSData &current,
                                 double center_lat, double center_lon,
                                 float radius, int direction,
                                 float groundspeed, float heading_deg) {
    waypoint_reached = false;
    const float dir = (direction >= 0) ? 1.0f : -1.0f;

    float V = groundspeed < 1.0f ? 1.0f : groundspeed;
    float crs = heading_deg * (float)M_PI / 180.0f;
    Vec2 vel = {V * cosf(crs), V * sinf(crs)};

    float omega = 2.0f * (float)M_PI / l1_period;
    float Kx = omega * omega;
    float Kv = 2.0f * l1_damping * omega;
    float K_L1 = 4.0f * l1_damping * l1_damping;

    l1_dist = (1.0f / (float)M_PI) * l1_damping * l1_period * V;
    if (l1_dist < L1_DIST_MIN) l1_dist = L1_DIST_MIN;

    Vec2 P = nav_math::offsetNE(center_lat, center_lon, current.latitude, current.longitude);
    float dist = length(P);
    Vec2 Pu = (dist > 0.1f) ? Vec2{P.n / dist, P.e / dist} : Vec2{vel.n / V, vel.e / V};

    // Capture: steer toward the center using L1 (used while outside the circle).
    float xtrack_vel_cap = cross(Pu, vel);
    float ltrack_vel_cap = -dot(vel, Pu);
    float nu = clampf(atan2f(xtrack_vel_cap, ltrack_vel_cap), -(float)M_PI_2, (float)M_PI_2);
    float lat_acc_cap = K_L1 * V * V / l1_dist * sinf(nu);

    // Circle tracking: PD on radius error + centripetal feed-forward.
    float xtrack_vel_circ = -ltrack_vel_cap;     // outward radial speed
    float xtrack_err_circ = dist - radius;        // + = outside circle
    float lat_acc_pd = xtrack_err_circ * Kx + xtrack_vel_circ * Kv;
    float vel_tangent = xtrack_vel_cap * dir;     // + = moving in the loiter direction
    if (ltrack_vel_cap < 0.0f && vel_tangent < 0.0f) {
        lat_acc_pd = fmaxf(lat_acc_pd, 0.0f);
    }
    float denom = fmaxf(0.5f * radius, radius + xtrack_err_circ);
    float lat_acc_ff = vel_tangent * vel_tangent / denom;
    float lat_acc_circ = dir * (lat_acc_pd + lat_acc_ff);

    cross_track_error = xtrack_err_circ;

    float lat_acc;
    if (xtrack_err_circ > 0.0f && dir * lat_acc_cap < dir * lat_acc_circ) {
        lat_acc = lat_acc_cap;
    } else {
        lat_acc = lat_acc_circ;
    }
    setRollFromLatAcc(lat_acc);
}
