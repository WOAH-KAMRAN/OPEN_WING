#include "wind_estimator.h"
#include <math.h>
#include "../config/config.h"

namespace {
const double kMinSpeed = 5.0;      // m/s, ignore samples on the ground / at launch
const double kP0Wind = 100.0;      // initial wind variance, (m/s)^2
const double kP0C = 1.0e5;         // initial variance of c
const double kQWind = 0.01;        // wind random walk, (m/s)^2 per s
const double kQC = 400.0;          // c random walk per s (TAS 15 m/s changing ~0.7 m/s per s)
const double kSigmaGs = 0.5;       // m/s, ground-speed noise incl. turbulence
const double kValidVar = 1.0;      // wind variance below which the estimate is trusted (AHRS)
const double kNavVar = 4.0;        // looser, for turn planning
const double kMaxWind = 20.0;      // m/s, sanity limits
const double kMinTas = 5.0, kMaxTas = 40.0;
const float kRateTau = 0.4f;         // s, smoothing of the speed rate
const float kRateMax = 5.0f;         // m/s^2, clamp (a hand launch is a step, not an acceleration)
const float kStraightDegS = 8.0f;    // deg/s course change counted as straight flight
}

WindEstimator::WindEstimator() { reset(); }

void WindEstimator::reset() {
    th_[0] = th_[1] = 0.0;
    th_[2] = (double)NAV_CRUISE_SPEED_MS * NAV_CRUISE_SPEED_MS;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) P_[i][j] = 0.0;
    P_[0][0] = P_[1][1] = kP0Wind;
    P_[2][2] = kP0C;
    tas_ = NAV_CRUISE_SPEED_MS;
    valid_ = false;
    nav_ok_ = false;
    samples_ = 0;
    have_prev_ = false;
    prev_from_tas_ = false;
    prev_speed_ = prev_course_ = dvdt_ = 0.0f;
}

void WindEstimator::updateSpeedRate(float gs, float course_deg, float dt) {
    const bool from_tas = valid_;
    const float speed = from_tas ? tas_ : gs;
    float raw = 0.0f;
    bool use = have_prev_ && prev_from_tas_ == from_tas;  // no jump when the source switches
    if (use && !from_tas) {
        float dc = fmodf(course_deg - prev_course_ + 540.0f, 360.0f) - 180.0f;
        use = fabsf(dc) / dt < kStraightDegS;
    }
    if (use) {
        raw = (speed - prev_speed_) / dt;
        raw = raw > kRateMax ? kRateMax : (raw < -kRateMax ? -kRateMax : raw);
    }
    const float a = dt / kRateTau > 1.0f ? 1.0f : dt / kRateTau;
    dvdt_ += (raw - dvdt_) * a;
    have_prev_ = true;
    prev_from_tas_ = from_tas;
    prev_speed_ = speed;
    prev_course_ = course_deg;
}

void WindEstimator::update(float gs, float course_deg, float dt) {
    if (!(gs >= kMinSpeed) || !(dt > 0.0f) || dt > 5.0f) { clearSpeedRate(); return; }
    updateEstimate(gs, course_deg, dt);
    updateSpeedRate(gs, course_deg, dt);
}

void WindEstimator::updateEstimate(float gs, float course_deg, float dt) {
    const double crs = course_deg * M_PI / 180.0;
    const double vn = gs * cos(crs), ve = gs * sin(crs);

    // Predict: random walk.
    P_[0][0] = fmin(P_[0][0] + kQWind * dt, kP0Wind);
    P_[1][1] = fmin(P_[1][1] + kQWind * dt, kP0Wind);
    P_[2][2] = fmin(P_[2][2] + kQC * dt, kP0C);

    // Update with y = phi' th + noise.
    const double phi[3] = {2.0 * vn, 2.0 * ve, 1.0};
    const double y = (double)gs * gs;
    const double R = 4.0 * y * kSigmaGs * kSigmaGs + 1.0;  // var of gs^2 = (2 gs sigma)^2
    double Pphi[3];
    for (int i = 0; i < 3; i++) Pphi[i] = P_[i][0] * phi[0] + P_[i][1] * phi[1] + P_[i][2] * phi[2];
    const double S = R + phi[0] * Pphi[0] + phi[1] * Pphi[1] + phi[2] * Pphi[2];
    if (!(S > 1e-9)) { reset(); return; }
    double k[3];
    for (int i = 0; i < 3; i++) k[i] = Pphi[i] / S;
    const double innov = y - (phi[0] * th_[0] + phi[1] * th_[1] + phi[2] * th_[2]);
    for (int i = 0; i < 3; i++) th_[i] += k[i] * innov;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) P_[i][j] -= k[i] * Pphi[j];
    for (int i = 0; i < 3; i++)          // keep P symmetric
        for (int j = i + 1; j < 3; j++) P_[i][j] = P_[j][i] = 0.5 * (P_[i][j] + P_[j][i]);

    samples_++;
    const double w2 = th_[0] * th_[0] + th_[1] * th_[1];
    const double an = vn - th_[0], ae = ve - th_[1];
    const double tas = sqrt(an * an + ae * ae);
    const bool sane = w2 < kMaxWind * kMaxWind && tas > kMinTas && tas < kMaxTas;
    const bool settled = samples_ >= 10 && P_[0][0] < kValidVar && P_[1][1] < kValidVar;
    if (!sane && settled) { reset(); return; }  // converged to nonsense: start over
    if (sane) tas_ = (float)tas;
    valid_ = sane && settled && P_[0][0] > 0.0 && P_[1][1] > 0.0;
    nav_ok_ = sane && samples_ >= 10 && P_[0][0] > 0.0 && P_[1][1] > 0.0 &&
              P_[0][0] < kNavVar && P_[1][1] < kNavVar;
}
