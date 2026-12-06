// Battery monitor: pack voltage (and optionally current) from a divider / power module.
// Pure logic: the caller reads the ADC and passes volts in, so it runs in host tests and the sim.
#pragma once
#include <stdint.h>

enum class BatteryState : uint8_t { BATT_OK, BATT_LOW, BATT_CRITICAL, BATT_NOT_PRESENT, BATT_DISABLED };

struct BatteryConfig {
    int monitor = 1;            // 0 off, 1 voltage, 2 voltage + current
    float v_mult = 11.0f;       // pack volts per ADC volt
    float a_per_v = 36.6f;      // amps per ADC volt
    float a_offset_v = 0.0f;    // ADC volts at 0 A
    int cells = 0;              // 0 = detect from the first stable reading while disarmed
    float capacity_mah = 2200;
    float low_cell_v = 3.5f;
    float crit_cell_v = 3.3f;
};

class BatteryMonitor {
public:
    static constexpr float kFilterTau = 3.0f;     // s, filtered voltage used for decisions
    static constexpr float kLowTimeS = 10.0f;     // below LOW this long (continuously) -> LOW
    static constexpr float kCritTimeS = 5.0f;     // below CRITICAL this long -> CRITICAL
    static constexpr float kPresentMinV = 4.0f;   // below this the pack is treated as not connected

    void configure(const BatteryConfig &c);
    // adc_v: ADC volts on the voltage pin; adc_i_v: ADC volts on the current pin (ignored if monitor < 2)
    void update(float adc_v, float adc_i_v, float dt, bool armed);

    BatteryState state() const { return state_; }
    float voltage() const { return v_fast_; }       // pack volts (lightly filtered, display)
    float voltageFiltered() const { return v_filt_; }
    float current() const { return current_a_; }    // A, 0 if not measured
    bool hasCurrent() const { return cfg_.monitor >= 2; }
    float consumedMah() const { return used_mah_; }
    int cells() const { return cells_; }
    float cellVoltage() const { return cells_ > 0 ? v_filt_ / cells_ : 0.0f; }
    int remainingPercent() const;                    // -1 if unknown
    // Detects cells from a voltage: smallest count with <= 4.35 V per cell.
    static int detectCells(float pack_v);
    // Re-arm the LOW/CRITICAL latches (e.g. after a pack swap, while disarmed).
    void resetLatches();

private:
    BatteryConfig cfg_;
    BatteryState state_ = BatteryState::BATT_NOT_PRESENT;
    float v_fast_ = 0, v_filt_ = 0, current_a_ = 0, used_mah_ = 0;
    int cells_ = 0;
    float present_time_ = 0, low_time_ = 0, crit_time_ = 0;
    bool low_latched_ = false, crit_latched_ = false, init_ = false;
};
