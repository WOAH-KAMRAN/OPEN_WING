#ifndef WIND_ESTIMATOR_H
#define WIND_ESTIMATOR_H

// Wind and airspeed from GPS velocity alone (no pitot, no compass).
//
// With constant wind W and constant true airspeed TAS, every GPS ground-velocity sample V
// satisfies |V - W| = TAS, i.e.
//     2 Vn Wn + 2 Ve We + c = Vn^2 + Ve^2,    c = TAS^2 - |W|^2
// which is linear in (Wn, We, c). A 3-state Kalman filter solves it: the wind is a slow
// random walk, c a fast one (airspeed changes with throttle and climbs). The wind only
// becomes observable once the course changes (a turn): in straight flight it holds.
// The airspeed handed out is per sample, |V - W|, so it follows speed changes at once.
//
// Main use: the AHRS centripetal correction needs AIRSPEED. Ground speed is wrong by the
// wind: downwind it over-corrects, upwind it under-corrects, and the attitude estimate
// is off by many degrees in turns.
class WindEstimator {
public:
    WindEstimator();
    void reset();
    // One GPS velocity sample (course over ground, degrees true; ground speed m/s).
    // dt: seconds since the previous sample (for the forgetting factor).
    void update(float ground_speed, float course_deg, float dt);

    bool valid() const { return valid_; }
    // Looser test for navigation (turn planning): a wind error there only changes how early a
    // turn starts. Wind standard deviation below about 2 m/s, sane, after a few samples.
    bool usableForNav() const { return valid_ || (nav_ok_); }
    float windN() const { return (float)th_[0]; }
    float windE() const { return (float)th_[1]; }
    float airspeed() const { return tas_; }   // |V - W| at the last GPS sample
    // Airspeed for the AHRS: the estimate when valid, else the given fallback.
    float airspeedOr(float fallback) const { return valid_ ? tas_ : fallback; }
    // Smoothed rate of change of airspeed, m/s^2 (forward acceleration for the AHRS).
    // From the airspeed estimate when valid; before that from ground speed, and only
    // in straight flight (in a turn ground speed changes with the wind at constant airspeed).
    float speedRate() const { return dvdt_; }
    void clearSpeedRate() { dvdt_ = 0.0f; have_prev_ = false; }

private:
    void updateEstimate(float gs, float course_deg, float dt);
    void updateSpeedRate(float gs, float course_deg, float dt);
    // double: the update loses positive-definiteness of P in single precision (GPS rate only).
    double th_[3];     // Wn, We (m/s), c = TAS^2 - |W|^2
    double P_[3][3];   // covariance
    float tas_;
    bool valid_;
    int samples_;
    bool nav_ok_ = false;
    // speed-rate state
    bool have_prev_;
    bool prev_from_tas_;
    float prev_speed_, prev_course_, dvdt_;
};

#endif
