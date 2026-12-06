#include "battery.h"
#include <math.h>

void BatteryMonitor::configure(const BatteryConfig &c) {
    bool cells_changed = c.cells != cfg_.cells;
    cfg_ = c;
    if (cfg_.cells > 0) cells_ = cfg_.cells;
    else if (cells_changed) cells_ = 0;  // switched back to auto: detect again
}

int BatteryMonitor::detectCells(float pack_v) {
    if (pack_v < kPresentMinV) return 0;
    int n = (int)ceilf(pack_v / 4.35f);
    return n < 1 ? 1 : n;
}

void BatteryMonitor::resetLatches() {
    low_latched_ = crit_latched_ = false;
    low_time_ = crit_time_ = 0;
}

void BatteryMonitor::update(float adc_v, float adc_i_v, float dt, bool armed) {
    if (cfg_.monitor <= 0) {
        state_ = BatteryState::BATT_DISABLED;
        return;
    }
    if (dt <= 0) return;
    float v = adc_v * cfg_.v_mult;
    if (!init_) { v_fast_ = v_filt_ = v; init_ = true; }
    v_fast_ += (v - v_fast_) * (dt / (0.3f + dt));
    v_filt_ += (v - v_filt_) * (dt / (kFilterTau + dt));

    if (cfg_.monitor >= 2) {
        current_a_ = (adc_i_v - cfg_.a_offset_v) * cfg_.a_per_v;
        if (current_a_ < 0) current_a_ = 0;
        used_mah_ += current_a_ * dt / 3.6f;
    } else {
        current_a_ = 0;
    }

    if (v_fast_ < kPresentMinV) {
        present_time_ = 0;
        if (!armed) { state_ = BatteryState::BATT_NOT_PRESENT; if (cfg_.cells <= 0) cells_ = 0; }
        // Armed and reading ~0 V: wiring fault. Keep the last state rather than trigger a failsafe.
        return;
    }
    present_time_ += dt;
    if (cells_ == 0 && !armed && present_time_ > 1.0f) {
        v_filt_ = v_fast_;               // start the slow filter from the settled value
        cells_ = detectCells(v_fast_);
    }
    if (cells_ == 0) { state_ = BatteryState::BATT_NOT_PRESENT; return; }

    float cell = v_filt_ / cells_;
    low_time_ = cell < cfg_.low_cell_v ? low_time_ + dt : 0;
    crit_time_ = cell < cfg_.crit_cell_v ? crit_time_ + dt : 0;
    if (low_time_ >= kLowTimeS) low_latched_ = true;
    if (crit_time_ >= kCritTimeS) crit_latched_ = true;

    // Latched: voltage recovers when the load drops, the pack does not.
    if (crit_latched_) state_ = BatteryState::BATT_CRITICAL;
    else if (low_latched_) state_ = BatteryState::BATT_LOW;
    else state_ = BatteryState::BATT_OK;
}

int BatteryMonitor::remainingPercent() const {
    if (cfg_.monitor >= 2 && cfg_.capacity_mah > 0) {
        float r = 100.0f * (1.0f - used_mah_ / cfg_.capacity_mah);
        return r < 0 ? 0 : (int)r;
    }
    if (cells_ == 0) return -1;
    // Rough resting-voltage curve: 3.3 V = 0 %, 4.2 V = 100 %
    float r = (cellVoltage() - 3.3f) / 0.9f * 100.0f;
    return r < 0 ? 0 : (r > 100 ? 100 : (int)r);
}
