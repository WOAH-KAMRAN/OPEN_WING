#include "accel_cal.h"
#include <math.h>

namespace {
const float kAxisMin = 0.85f;      // g on the gravity axis (|a| ~1 g, tilt < ~30 deg)
const float kOtherMax = 0.35f;     // g on each of the other two
const float kStillStd = 0.02f;     // g, standard deviation while averaging
const float kAverageS = 2.0f;
const float kMaxOffset = 0.35f;    // g
const float kMinScale = 0.8f, kMaxScale = 1.2f;
}  // namespace

const char *AccelCal::faceName(int f) {
    // Sensor axes: which side of the aircraft that is depends on how the board is mounted.
    static const char *n[] = {"X +1g", "X -1g", "Y +1g", "Y -1g", "Z +1g", "Z -1g"};
    return f >= 0 && f < FACE_COUNT ? n[f] : "?";
}

void AccelCal::start(float rate_hz, uint32_t now_ms) {
    state_ = State::RUNNING;
    rate_hz_ = rate_hz > 1.0f ? rate_hz : 1.0f;
    start_ms_ = now_ms;
    done_mask_ = 0;
    fail_reason_ = "";
    resetCandidate(-1);
}

int AccelCal::capturedCount() const {
    int n = 0;
    for (int f = 0; f < FACE_COUNT; f++) n += captured(f);
    return n;
}

void AccelCal::resetCandidate(int face) {
    cand_face_ = face;
    cand_n_ = 0;
    for (int i = 0; i < 3; i++) sum_[i] = sum_sq_[i] = 0.0;
}

int AccelCal::add(float ax, float ay, float az, uint32_t now_ms) {
    if (state_ != State::RUNNING) return -1;
    if (now_ms - start_ms_ > kTimeoutMs) {
        state_ = State::FAILED;
        fail_reason_ = "timed out";
        return -1;
    }
    const float a[3] = {ax, ay, az};

    // Which face is down?
    int face = -1;
    for (int axis = 0; axis < 3; axis++) {
        float o1 = fabsf(a[(axis + 1) % 3]), o2 = fabsf(a[(axis + 2) % 3]);
        if (fabsf(a[axis]) >= kAxisMin && o1 <= kOtherMax && o2 <= kOtherMax) {
            face = axis * 2 + (a[axis] > 0 ? 0 : 1);
        }
    }
    if (face < 0 || captured(face)) { resetCandidate(-1); return -1; }
    if (face != cand_face_) resetCandidate(face);

    for (int i = 0; i < 3; i++) { sum_[i] += a[i]; sum_sq_[i] += (double)a[i] * a[i]; }
    cand_n_++;

    // Movement check on a running basis (from 0.25 s on): start over when it wobbles.
    if (cand_n_ >= (int)(rate_hz_ * 0.25f)) {
        for (int i = 0; i < 3; i++) {
            double m = sum_[i] / cand_n_;
            double sd = sqrt(fmax(0.0, sum_sq_[i] / cand_n_ - m * m));
            if (sd > kStillStd) { resetCandidate(face); return -1; }
        }
    }
    if (cand_n_ < (int)(rate_hz_ * kAverageS)) return -1;

    for (int i = 0; i < 3; i++) face_mean_[face][i] = (float)(sum_[i] / cand_n_);
    done_mask_ |= (uint8_t)(1u << face);
    resetCandidate(-1);
    if (capturedCount() == FACE_COUNT) solve();
    return face;
}

void AccelCal::solve() {
    for (int axis = 0; axis < 3; axis++) {
        float plus = face_mean_[axis * 2][axis], minus = face_mean_[axis * 2 + 1][axis];
        float span = plus - minus;
        if (span < 1.0f) { state_ = State::FAILED; fail_reason_ = "inconsistent faces"; return; }
        float off = 0.5f * (plus + minus), sc = 2.0f / span;
        if (fabsf(off) > kMaxOffset || sc < kMinScale || sc > kMaxScale) {
            state_ = State::FAILED;
            fail_reason_ = "offset or scale out of range (bad sensor or moved)";
            return;
        }
        offset_[axis] = off;
        scale_[axis] = sc;
    }
    state_ = State::DONE;
}
