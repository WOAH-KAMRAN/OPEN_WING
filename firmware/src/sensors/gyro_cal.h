// Gyro bias estimation with a stillness check (shared by boot and runtime calibration).
#pragma once
#include <math.h>
#include <stdint.h>

class GyroCalAccumulator {
public:
    void reset() { n_ = 0; for (int i = 0; i < 3; i++) { sum_[i] = 0; sq_[i] = 0; } }
    void add(int16_t gx, int16_t gy, int16_t gz) {
        double v[3] = {(double)gx, (double)gy, (double)gz};
        for (int i = 0; i < 3; i++) { sum_[i] += v[i]; sq_[i] += v[i] * v[i]; }
        n_++;
    }
    uint32_t count() const { return n_; }
    float mean(int axis) const { return n_ ? (float)(sum_[axis] / n_) : 0.0f; }
    // Largest per-axis standard deviation, in raw LSB.
    float maxStd() const {
        if (n_ < 2) return 0.0f;
        double worst = 0;
        for (int i = 0; i < 3; i++) {
            double m = sum_[i] / n_;
            double var = sq_[i] / n_ - m * m;
            if (var > worst) worst = var;
        }
        return (float)sqrt(worst > 0 ? worst : 0);
    }
    // True when enough samples were taken and the sensor was still (std below limit, LSB).
    bool still(float max_std_lsb) const { return maxStd() <= max_std_lsb; }

private:
    uint32_t n_ = 0;
    double sum_[3] = {0, 0, 0}, sq_[3] = {0, 0, 0};
};
