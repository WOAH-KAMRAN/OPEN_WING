#include "rc_switches.h"
#include "../comms/mavlink_link.h"

int modeSwitchBand(uint16_t us) {
    if (us <= 1230) return 0;
    if (us <= 1360) return 1;
    if (us <= 1490) return 2;
    if (us <= 1620) return 3;
    if (us <= 1749) return 4;
    return 5;
}

void RcSwitches::configure(const RcSwitchConfig &c) {
    bool changed = c.mode_ch != cfg_.mode_ch || c.rtl_ch != cfg_.rtl_ch;
    for (int i = 0; i < 6; i++) changed |= c.band_mode[i] != cfg_.band_mode[i];
    cfg_ = c;
    if (changed) {
        // Re-apply only if the mode in the current band changed, not on every param write.
        last_band_ = -1;
        rtl_known_ = false;
    }
}

FlightMode RcSwitches::bandMode(int band) const {
    if (band < 0 || band > 5) return MANUAL;
    int m = flightModeFromMavMode((uint32_t)cfg_.band_mode[band]);
    return m < 0 ? MANUAL : (FlightMode)m;
}

RcSwitches::Event RcSwitches::update(const uint16_t *ch, FlightMode *mode) {
    // RTL switch first: while it is on, the mode switch is ignored.
    if (cfg_.rtl_ch >= 1 && cfg_.rtl_ch <= 14) {
        uint16_t us = ch[cfg_.rtl_ch - 1];
        bool on = rtl_on_;
        if (us >= 1800) on = true;
        else if (us <= 1200) on = false;    // hysteresis band in between
        if (!rtl_known_) {
            rtl_known_ = true;
            rtl_on_ = on;
            if (on) { *mode = RTL; return Event::RTL_ON; }
        } else if (on != rtl_on_) {
            rtl_on_ = on;
            if (on) { *mode = RTL; return Event::RTL_ON; }
            last_band_ = modeSwitchBand(ch[cfg_.mode_ch - 1]);
            *mode = bandMode(last_band_);
            return Event::RTL_OFF;
        }
        if (rtl_on_) return Event::NONE;
    } else {
        rtl_on_ = false;
    }

    if (cfg_.mode_ch < 1 || cfg_.mode_ch > 14) return Event::NONE;
    int band = modeSwitchBand(ch[cfg_.mode_ch - 1]);
    if (band == last_band_) return Event::NONE;
    // Only a change of the *mode* counts: moving between two bands with the same mode
    // must not override a mode set by a command.
    bool same_mode = last_band_ >= 0 && bandMode(band) == bandMode(last_band_);
    last_band_ = band;
    if (same_mode) return Event::NONE;
    *mode = bandMode(band);
    return Event::MODE;
}
