// Six-position accelerometer calibration (offset and scale per axis).
//
// The user puts the aircraft on each of its six faces in any order (level, inverted, left
// side, right side, nose up, nose down) and holds it still. The calibrator detects which axis
// carries gravity and whether the aircraft is still, averages each face for 2 s, and when all
// six are captured solves offset = (a+ + a-) / 2, scale = 2 / (a+ - a-) for each axis.
// Corrected = (raw - offset) * scale, raw in g in the sensor frame. Pure logic: host tested.
#pragma once
#include <stdint.h>

class AccelCal {
public:
    enum class State : uint8_t { IDLE, RUNNING, DONE, FAILED };
    enum Face : uint8_t { XP, XN, YP, YN, ZP, ZN, FACE_COUNT };   // axis that reads +1 g / -1 g

    // rate_hz: how often add() is called.
    void start(float rate_hz, uint32_t now_ms);
    void cancel() { state_ = State::IDLE; }
    // Feed one raw sample (g, sensor frame). Returns the face captured by this sample, or -1.
    int add(float ax, float ay, float az, uint32_t now_ms);

    State state() const { return state_; }
    bool captured(int face) const { return (done_mask_ >> face) & 1; }
    int capturedCount() const;
    const char *failReason() const { return fail_reason_; }
    static const char *faceName(int face);
    // Valid when state() == DONE.
    float offset(int axis) const { return offset_[axis]; }
    float scale(int axis) const { return scale_[axis]; }

    static const uint32_t kTimeoutMs = 180000;

private:
    State state_ = State::IDLE;
    float rate_hz_ = 50.0f;
    uint32_t start_ms_ = 0;
    uint8_t done_mask_ = 0;
    float face_mean_[FACE_COUNT][3] = {};
    // Current candidate face: still-detection then averaging
    int cand_face_ = -1;
    int cand_n_ = 0;
    double sum_[3] = {}, sum_sq_[3] = {};
    float offset_[3] = {0, 0, 0}, scale_[3] = {1, 1, 1};
    const char *fail_reason_ = "";

    void resetCandidate(int face);
    void solve();
};
