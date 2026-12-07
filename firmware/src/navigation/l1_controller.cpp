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
      max_roll_angle(NAV_MAX_ROLL_RAD),
      reached_radius(NAV_REACHED_RADIUS_M),
      has_next(false), next_lat(0.0), next_lon(0.0), turn_lead(0.0f),
      wind_valid(false), wind_n(0.0f), wind_e(0.0f), airspeed(0.0f) {
}

void L1Controller::reset() {
    desired_roll = 0.0f;
    cross_track_error = 0.0f;
    xtrack_i = 0.0f;
    waypoint_reached = false;
    has_next = false;
    turn_lead = 0.0f;
}

void L1Controller::setRollFromLatAcc(float lat_acc) {
    desired_roll = clampf(atanf(lat_acc / GRAVITY_MSS), -max_roll_angle, max_roll_angle);
}

// Distance before the corner B at which to start turning from track u1 onto track u2.
//
// Model: a coordinated turn is a circle in the AIR, radius R = TAS^2 / (g tan(bank)), from the
// air heading that holds track u1 to the one that holds u2, while the air mass drifts with the
// wind for the turn time T. Ground displacement over the turn: D = arc + W T. Starting at
// S = B - L u1, the turn ends on the new track when cross(u2, D - L u1) = 0, so
// L = cross(u2, D) / cross(u2, u1). Without a wind estimate: W = 0, TAS = ground speed.
float L1Controller::turnLead(Vec2 u1, Vec2 u2, float groundspeed) const {
    const float s12 = cross(u2, u1);
    if (fabsf(s12) < 0.05f) return 0.0f;  // straight on (or a U-turn: handled by the finish line)

    float tas = groundspeed, wn = 0.0f, we = 0.0f;
    if (wind_valid && airspeed > 1.0f) { tas = airspeed; wn = wind_n; we = wind_e; }

    // Air velocity holding a track u: ground speed g along u with |g u - W| = TAS.
    auto airHeading = [&](Vec2 u, float &psi) -> bool {
        float w_along = wn * u.n + we * u.e;
        float w_cross = wn * u.e - we * u.n;
        float a2 = tas * tas - w_cross * w_cross;
        if (a2 <= 0.0f) return false;  // wind stronger than the airspeed across this track
        float g = w_along + sqrtf(a2);
        psi = atan2f(g * u.e - we, g * u.n - wn);
        return true;
    };
    float psi1, psi2;
    if (!airHeading(u1, psi1) || !airHeading(u2, psi2)) return 0.0f;
    float dpsi = psi2 - psi1;
    while (dpsi > (float)M_PI) dpsi -= 2.0f * (float)M_PI;
    while (dpsi < -(float)M_PI) dpsi += 2.0f * (float)M_PI;

    // Plan at 80% of the bank limit: margin for gusts and the time it takes to roll in.
    const float bank = 0.8f * max_roll_angle;
    const float R = tas * tas / (GRAVITY_MSS * tanf(bank));
    const float omega = GRAVITY_MSS * tanf(bank) / tas;
    const float T = fabsf(dpsi) / omega;
    const float sgn = dpsi >= 0.0f ? 1.0f : -1.0f;
    Vec2 D = {sgn * R * (sinf(psi2) - sinf(psi1)) + wn * T,
              sgn * R * (cosf(psi1) - cosf(psi2)) + we * T};
    float L = cross(u2, D) / s12;
    return L > 0.0f ? L : 0.0f;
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

    // Turn anticipation: start the turn onto the next leg early enough not to overshoot it.
    turn_lead = 0.0f;
    if (has_next && ab_len > 1.0f && groundspeed > 1.0f) {
        Vec2 C = nav_math::offsetNE(prev_lat, prev_lon, next_lat, next_lon);
        Vec2 BC = {C.n - B.n, C.e - B.e};
        float bc_len = length(BC);
        if (bc_len > 1.0f) {
            Vec2 u1 = ab_unit, u2 = {BC.n / bc_len, BC.e / bc_len};
            turn_lead = turnLead(u1, u2, groundspeed);
            float turn = fabsf(atan2f(cross(u1, u2), dot(u1, u2)));
            if (turn > 2.0f) {  // sharp turn: keep the switch point within L1 of B (see "behind A")
                float l1_now = fmaxf((1.0f / (float)M_PI) * l1_damping * l1_period * groundspeed, L1_DIST_MIN);
                turn_lead = fminf(turn_lead, l1_now);
            }
            turn_lead = fminf(turn_lead, 0.5f * fminf(ab_len, bc_len));
        }
    }

    // Reached: inside the acceptance radius, within the turn lead of B along the track,
    // or past the "finish line" through B.
    const float along_left = ab_len - dot(P, ab_unit);
    if (dist_to_target < reached_radius ||
        (ab_len > 1.0f && along_left < turn_lead) ||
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
