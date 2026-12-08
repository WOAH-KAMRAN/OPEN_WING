// Transmitter switches: flight-mode switch (six PWM bands, like ArduPilot's FLTMODE1-6) and
// an optional dedicated RTL switch. Pure logic, no hardware: host tested.
//
// Parameters: FLTMODE_CH (1-14), FLTMODE1..FLTMODE6 (ArduPlane mode numbers: 0 MANUAL,
// 2 STABILIZE, 5 FBWA, 10 AUTO, 11 RTL, 12 LOITER), RTL_SW_CH (0 = none).
#pragma once
#include <stdint.h>
#include "../config/config.h"

// Band 0..5 of a mode-switch PWM value (ArduPilot limits 1230/1360/1490/1620/1749 us).
int modeSwitchBand(uint16_t us);

struct RcSwitchConfig {
    uint8_t mode_ch = 6;          // 1-based channel
    int8_t band_mode[6] = {0, 5, 5, 2, 2, 5};  // ArduPlane numbers per band
    uint8_t rtl_ch = 0;           // 1-based, 0 = no RTL switch
};

// Edge-triggered: a mode is requested only when the switch position changes (or after
// invalidate()), so modes set by commands or failsafes stay until the pilot moves a switch.
class RcSwitches {
public:
    enum class Event : uint8_t { NONE, MODE, RTL_ON, RTL_OFF };

    void configure(const RcSwitchConfig &c);
    // Re-apply the mode switch position on the next update (RC regained, failsafe cleared,
    // config changed).
    void invalidate() { last_band_ = -1; }
    // channels: 14 IBUS channels (us). Returns the event; *mode is the mode to enter for
    // MODE and RTL_OFF (back to the mode switch position), RTL for RTL_ON.
    Event update(const uint16_t *channels, FlightMode *mode);
    bool rtlSwitchOn() const { return rtl_on_; }
    // Mode for a band; MANUAL when the configured number is not a supported mode.
    FlightMode bandMode(int band) const;
    int lastBand() const { return last_band_; }

private:
    RcSwitchConfig cfg_;
    int last_band_ = -1;
    bool rtl_on_ = false;
    bool rtl_known_ = false;
};
