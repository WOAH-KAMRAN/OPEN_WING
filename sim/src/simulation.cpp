#include "simulation.h"
#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <sstream>
#include "fw_access.h"
#include "ahrs/body_frame.h"
#include "config/config.h"
#include "config/pins.h"
#include "params/params.h"
#include <mavlink/common/mavlink.h>

static const char *kModeNames[] = {"MANUAL", "FBWA", "STABILIZE", "RTL", "AUTO", "LOITER"};
const char *modeName(int m) { return (m >= 0 && m < 6) ? kModeNames[m] : "?"; }
int modeFromName(const std::string &s) {
    std::string u = s;
    for (char &c : u) c = toupper(c);
    for (int i = 0; i < 6; i++) if (u == kModeNames[i]) return i;
    return -1;
}

void Pilot::set(int i, double us, double over_s) {
    if (i < 0 || i >= 14) return;
    ch[i].target = clampd(us, 800, 2200);
    if (over_s <= 0) { ch[i].value = ch[i].target; ch[i].rate = 0; }
    else ch[i].rate = std::fabs(ch[i].target - ch[i].value) / over_s;
}

// --------------------------------------------------------------------------------
bool Simulation::applySetting(const std::string &s, std::string &err) {
    auto w = splitWs(s);
    if (w.empty()) return true;
    const std::string &k = w[0];
    auto num = [&](size_t i, double def = 0) { return i < w.size() ? atof(w[i].c_str()) : def; };
    auto need = [&](size_t n) {
        if (w.size() < n + 1) { err = "set " + k + ": expected " + std::to_string(n) + " value(s)"; return false; }
        return true;
    };
    if (k == "origin") { if (!need(2)) return false; gps.origin.lat = num(1); gps.origin.lon = num(2); }
    else if (k == "field_elevation") { env.field_elevation_m = num(1); gps.field_msl = num(1); }
    else if (k == "heading") launch_heading_deg = num(1);
    else if (k == "wind") { if (!need(2)) return false; env.wind_speed = num(1); env.wind_from_deg = num(2); }
    else if (k == "wind_shear") env.wind_shear = num(1) != 0 || (w.size() > 1 && w[1] == "on");
    else if (k == "turbulence") { if (!need(1)) return false; env.setTurbulence(w[1].c_str()); }
    else if (k == "qnh") env.qnh_pa = num(1) * 100.0;
    else if (k == "pressure_drift") env.pressure_drift_pa_per_min = num(1);   // Pa/min
    else if (k == "temperature_offset") env.temperature_offset_c = num(1);
    else if (k == "mag_declination") env.mag_declination_deg = num(1);
    else if (k == "gps_rate") gps.rate_hz = std::max(0.1, num(1));
    else if (k == "gps_baud") gps.baud = (int)num(1);
    else if (k == "gps_model") {
        if (!need(1)) return false;
        if (w[1] == "m8") gps.model = GPSDevice::UBLOX_M8;
        else if (w[1] == "m10") gps.model = GPSDevice::UBLOX_M10;
        else if (w[1] == "nmea") gps.model = GPSDevice::NMEA_ONLY;
        else { err = "gps_model m8|m10|nmea"; return false; }
    }
    else if (k == "gps_fix_time") gps.fix_time_s = num(1);
    else if (k == "gps_sats") gps.sats = (int)num(1);
    else if (k == "gps_latency") gps.latency_s = num(1);
    else if (k == "gps_noise") { gps.horiz_sigma = num(1); gps.vert_sigma = num(2, gps.vert_sigma); }
    else if (k == "gps_talker") gps.talker = w.size() > 1 ? w[1] : "GN";
    else if (k == "rx_failsafe") {
        if (!need(1)) return false;
        if (w[1] == "silent") rx.failsafe = IBUSReceiver::RXFS_SILENT;
        else if (w[1] == "throttle") rx.failsafe = IBUSReceiver::RXFS_THROTTLE;
        else if (w[1] == "hold") rx.failsafe = IBUSReceiver::RXFS_HOLD;
        else { err = "rx_failsafe silent|throttle|hold"; return false; }
        if (w.size() > 2) rx.fs_throttle = (uint16_t)num(2);
    }
    else if (k == "ibus_errors") rx.byte_error_rate = num(1);
    else if (k == "imu_accel_error") {  // bias x y z (m/s^2) [scale x y z]
        if (!need(3)) return false;
        imu.accel_bias_fixed = Vec3(num(1), num(2), num(3));
        if (w.size() >= 7) imu.accel_scale_fixed = Vec3(num(4), num(5), num(6));
    }
    else if (k == "imu_rotation") { imu.mount = mountMatrix(num(1), num(2), num(3)); }
    else if (k == "mag_rotation") { mag.mount = mountMatrix(num(1), num(2), num(3)); }
    else if (k == "vibration") imu.vibration_g = num(1);
    else if (k == "gyro_bias") imu.gyro_bias_sigma_dps = num(1);
    else if (k == "servo_reverse") {
        if (!need(1)) return false;
        if (w[1] == "ail" || w[1] == "aileron") ac.servo.dir_ail = -ac.servo.dir_ail;
        else if (w[1] == "ele" || w[1] == "elevator") ac.servo.dir_ele = -ac.servo.dir_ele;
        else if (w[1] == "rud" || w[1] == "rudder") ac.servo.dir_rud = -ac.servo.dir_rud;
        else { err = "servo_reverse ail|ele|rud"; return false; }
    }
    else if (k == "servo_trim") {
        if (!need(2)) return false;
        if (w[1][0] == 'a') ac.servo.trim_ail_us = num(2);
        else if (w[1][0] == 'e') ac.servo.trim_ele_us = num(2);
        else ac.servo.trim_rud_us = num(2);
    }
    else if (k == "mass") ac.p.mass = num(1);
    else if (k == "thrust") ac.p.thrust_max = num(1);
    else if (k == "battery") ac.p.bat_capacity_mah = num(1);
    else if (k == "battery_used") ac.bat_used_mah = num(1);
    else if (k == "cg_shift") ac.p.Cm0 += num(1);  // + = tail heavy
    else if (k == "baro_qbar_coef") baro_qbar_coef = num(1);
    else if (k == "stop_on_crash") stop_on_crash = num(1) != 0;
    else if (k == "log_rate") log_rate_hz = std::max(1.0, num(1));
    else if (k == "fdm") {
        if (!need(1)) return false;
        if (w[1] != "inhouse" && w[1] != "jsbsim") { err = "fdm inhouse|jsbsim"; return false; }
        fdm = w[1];
    }
    else if (k == "aircraft") { if (!need(1)) return false; jsbsim_aircraft = w[1]; }
    else { err = "unknown setting '" + k + "'"; return false; }
    return true;
}

bool Simulation::configure(std::string &err) {
    rng.seed(scn.seed);
    for (auto &s : scn.settings) {
        std::string e;
        if (!applySetting(s.first, e)) { err = "line " + std::to_string(s.second) + ": " + e; return false; }
    }
    env.reset(rng);
    imu.reset(rng);
    baro.reset(rng);
    mag.reset(rng);
    gps.reset(rng);
    if (fdm == "jsbsim") {
        const char *root = getenv("OW_JSBSIM_ROOT");
#ifdef OW_JSBSIM_ROOT_DEFAULT
        if (!root) root = OW_JSBSIM_ROOT_DEFAULT;
#endif
        if (!root) { err = "set OW_JSBSIM_ROOT to the JSBSim root directory"; return false; }
        if (!jsb.load(root, jsbsim_aircraft, env.field_elevation_m, err)) return false;
        ac.jsbsim = &jsb;
    }
    ac.placeOnGround(launch_heading_deg);
    std::stable_sort(scn.events.begin(), scn.events.end(), [](const ScenarioEvent &a, const ScenarioEvent &b) { return a.t < b.t; });

    columns = {"t", "north", "east", "alt", "roll", "pitch", "heading", "est_roll", "est_pitch", "est_yaw",
               "est_alt", "airspeed", "groundspeed", "vs", "alpha", "beta", "p", "q", "r",
               "out_ail", "out_ele", "out_thr", "out_rud", "surf_ail", "surf_ele", "surf_rud", "motor",
               "rc1", "rc2", "rc3", "rc4", "rc5", "rc6", "mode", "armed", "flags", "wp", "gps_north", "gps_east",
               "home_north", "home_east", "wind_n", "wind_e", "bat_v", "bat_mah", "load_g", "fs_override",
               "target_alt", "circle_dist", "est_tas", "est_wind_n", "est_wind_e", "est_wind_ok", "ahrs_speed", "ahrs_dvdt"};
    return true;
}

void Simulation::attachHardware() {
    simhal::i2c_attach(0x68, &imu);
    simhal::i2c_attach(BMP280_I2C_ADDR, &baro);
    simhal::i2c_attach(0x0D, &mag);
    gps.pin = PIN_GPS_RX;      // module TX -> FC RX
    simhal::uart_attach_listener(PIN_GPS_TX, &gps);  // FC TX -> module RX (UBX config)
    rx.pin = PIN_IBUS_RX;      // receiver IBUS out -> FC RX
    // Battery sense: 11:1 divider (BATT_V_MULT default) and a 36.6 A/V current sensor.
    simhal::adc_set_source(PIN_BATT_VOLTAGE, [this] { return ac.bat_voltage / 11.0; });
    simhal::adc_set_source(PIN_BATT_CURRENT, [this] { return ac.bat_current / 36.6; });
    ac.servo.pin_ail = SERVO_AILERON_PIN;
    ac.servo.pin_ele = SERVO_ELEVATOR_PIN;
    ac.servo.pin_thr = SERVO_THROTTLE_PIN;
    ac.servo.pin_rud = PIN_SERVO_RUDDER;
}

// --------------------------------------------------------------------------------
void Simulation::addEvent(const std::string &kind, const std::string &text) {
    events.push_back({t, kind, text});
    if (echo_console) printf("[%8.3f] %-7s %s\n", t, kind.c_str(), text.c_str());
}

void Simulation::onConsoleLine(const std::string &line) {
    double now = simhal::now_us() / 1e6;
    console.push_back({now, line});
    if (echo_console) printf("[%8.3f] FC      %s\n", now, line.c_str());
}

void Simulation::runActions(const std::string &actions, const char *source) {
    for (const std::string &a : splitTop(actions, ';')) {
        if (a.empty()) continue;
        std::string err;
        if (!doAction(a, err)) {
            warnings.push_back(std::string(source) + ": '" + a + "': " + err);
            addEvent("error", a + ": " + err);
        }
    }
}

bool Simulation::doAction(const std::string &action, std::string &err) {
    auto w = splitWs(action);
    if (w.empty()) return true;
    const std::string &k = w[0];
    auto num = [&](size_t i, double def = 0) { return i < w.size() ? atof(w[i].c_str()) : def; };
    auto over = [&](size_t i) { return (i + 1 < w.size() && w[i] == "over") ? atof(w[i + 1].c_str()) : 0.0; };
    std::string rest = trim(action.substr(k.size()));

    if (k == "cli") { simhal::serial_input_line(rest); addEvent("cli", rest); }
    else if (k == "wp") {
        if (w.size() < 4) { err = "wp <north_m> <east_m> <alt_m>"; return false; }
        double lat, lon;
        gps.origin.toLatLon(num(1), num(2), lat, lon);
        char b[96];
        snprintf(b, sizeof b, "WP ADD %.7f %.7f %.1f", lat, lon, num(3));
        simhal::serial_input_line(b);
        addEvent("cli", b);
    }
    else if (k == "bench_pose") {  // bench_pose <roll> <pitch>: turn the held aircraft (calibration)
        if (!ac.held) { err = "bench_pose: aircraft is airborne"; return false; }
        double r, p_, y;
        ac.q.toEuler(r, p_, y);
        ac.q = Quat::fromEuler(num(1) * kDeg, num(2) * kDeg, y);
        addEvent("pilot", "aircraft placed at roll " + w[1] + " pitch " + (w.size() > 2 ? w[2] : "0"));
    }
    else if (k == "launch") {
        if (!ac.held) { err = "already airborne"; return false; }
        ac.launch(t, num(1, 11.0), num(2, 8.0), num(3, 1.8));
        addEvent("sim", "hand launch: " + std::to_string((int)num(1, 11.0)) + " m/s");
    }
    else if (k == "sticks") {
        if (w.size() < 5) { err = "sticks <ail> <ele> <thr> <rud>"; return false; }
        for (int i = 0; i < 4; i++) pilot.set(i, num(1 + i), 0);
    }
    else if (k == "roll" || k == "ail") pilot.set(0, num(1), over(2));
    else if (k == "pitch" || k == "ele") pilot.set(1, num(1), over(2));
    else if (k == "throttle" || k == "thr") pilot.set(2, num(1), over(2));
    else if (k == "yaw" || k == "rud") pilot.set(3, num(1), over(2));
    else if (k == "ch") { if (w.size() < 3) { err = "ch <1-14> <us>"; return false; } pilot.set((int)num(1) - 1, num(2), over(3)); }
    else if (k == "center") { pilot.set(0, 1500, 0); pilot.set(1, 1500, 0); pilot.set(3, 1500, 0); }
    else if (k == "switch") {
        if (w.size() < 2) { err = "switch manual|fbwa|stabilize|<us>"; return false; }
        std::string s = w[1];
        double us = s == "manual" ? 1000 : s == "fbwa" ? 1400 : s == "stabilize" ? 1600 : (s == "fbwa_high" || s == "high") ? 1900 : atof(s.c_str());
        if (us < 800) { err = "bad switch position"; return false; }
        pilot.set(5, us, 0);
        addEvent("pilot", "mode switch -> " + s);
    }
    else if (k == "channel") {  // channel <1-14> <us>: any transmitter channel (switches)
        if (w.size() < 3) { err = "channel <1-14> <us>"; return false; }
        int ch = (int)num(1);
        if (ch < 1 || ch > 14) { err = "channel must be 1-14"; return false; }
        pilot.set(ch - 1, num(2), 0);
        addEvent("pilot", "channel " + std::to_string(ch) + " -> " + w[2]);
    }
    else if (k == "joystick") {  // joystick off | joystick <x pitch fwd> <y roll right> <z throttle 0..1000> <r yaw>
        if (w.size() > 1 && w[1] == "off") { joy.on = false; addEvent("gcs", "joystick stopped"); }
        else {
            if (w.size() < 5) { err = "joystick off | joystick <x> <y> <z> <r> (-1000..1000, z 0..1000)"; return false; }
            joy.on = true;
            joy.x = (int)num(1); joy.y = (int)num(2); joy.z = (int)num(3); joy.r = (int)num(4);
            addEvent("gcs", "joystick " + rest);
        }
    }
    else if (k == "pilot") {
        if (w.size() >= 2 && w[1] == "off") { pilot.assist = Pilot::OFF; pilot.set(0, 1500, 0); pilot.set(1, 1500, 0); }
        else if (w.size() >= 3 && w[1] == "heading") {
            pilot.assist = Pilot::HEADING;
            pilot.hdg_target = num(2);
            pilot.alt_target = (w.size() >= 5 && w[3] == "alt") ? num(4) : -1;
            pilot.alt_i = 0;
        } else { err = "pilot off | pilot heading <deg> [alt <m>]"; return false; }
        addEvent("pilot", rest);
    }
    else if (k == "arm_gesture" || k == "disarm_gesture") {
        pilot.set(2, 1000, 0);
        pilot.set(3, k[0] == 'a' ? 2000 : 1000, 0);
        deferred_.push_back({t + 2.6, "yaw 1500"});
        addEvent("pilot", k == "arm_gesture" ? "arming gesture (throttle low, rudder right)" : "disarm gesture");
    }
    else if (k == "rc_link") {
        rx.link_up = !(w.size() > 1 && w[1] == "off");
        addEvent("fault", rx.link_up ? "RC link restored" : "RC link lost");
    }
    else if (k == "gps") {
        std::string m = w.size() > 1 ? w[1] : "on";
        gps.mode = m == "nofix" || m == "off" ? GPSDevice::NO_FIX : m == "silent" ? GPSDevice::SILENT : GPSDevice::NORMAL;
        addEvent("fault", "GPS " + m);
    }
    else if (k == "gps_power_cycle") { gps.powerCycle(); addEvent("fault", "GPS module power cycled (back to 9600 baud, 1 Hz)"); }
    else if (k == "gps_glitch") { gps.glitch(num(1), num(2)); addEvent("fault", "GPS glitch " + rest); }
    else if (k == "imu" || k == "baro" || k == "mag") {
        simhal::I2CDevice *dev = k == "imu" ? (simhal::I2CDevice *)&imu : k == "baro" ? (simhal::I2CDevice *)&baro : (simhal::I2CDevice *)&mag;
        std::string m = w.size() > 1 ? w[1] : "ok";
        dev->nack = m == "fail";
        bool freeze = m == "freeze";
        if (k == "imu") imu.frozen = freeze;
        if (k == "baro") baro.frozen = freeze;
        if (k == "mag") mag.frozen = freeze;
        addEvent("fault", k + " " + m);
    }
    else if (k == "wind") { env.wind_speed = num(1); env.wind_from_deg = num(2); addEvent("env", "wind " + rest); }
    else if (k == "turbulence") { env.setTurbulence(w.size() > 1 ? w[1].c_str() : "none"); addEvent("env", "turbulence " + rest); }
    else if (k == "gust") { env.addGust(t, num(1), num(2), num(3, 2.0), num(4)); addEvent("env", "gust " + rest); }
    else if (k == "thermal") { env.addThermal(num(1), num(2), num(3, 30), num(4, 2)); addEvent("env", "thermal " + rest); }
    else if (k == "set") { if (!applySetting(rest, err)) return false; addEvent("sim", "set " + rest); }
    else if (k == "mark" || k == "note") addEvent("mark", rest);
    else if (k == "end" || k == "stop") { stop_requested = true; addEvent("sim", "end of scenario"); }
    else { err = "unknown action"; return false; }
    return true;
}

// --------------------------------------------------------------------------------
void Simulation::updatePilot(double dt) {
    if (pilot.assist == Pilot::HEADING && !ac.held) {
        double track = std::atan2(ac.vel.y, ac.vel.x) / kDeg;
        double err = wrapPi((pilot.hdg_target - track) * kDeg) / kDeg;
        double roll_cmd = clampd(err * 0.025, -0.8, 0.8);
        pilot.set(0, 1500 + 500 * roll_cmd, 0);
        if (pilot.alt_target >= 0) {
            double e = pilot.alt_target - ac.height();
            pilot.alt_i = clampd(pilot.alt_i + e * dt * 0.01, -0.3, 0.3);
            double pitch_cmd = clampd(e * 0.04 + pilot.alt_i + ac.vel.z * 0.08, -0.6, 0.6);
            pilot.set(1, 1500 + 500 * pitch_cmd, 0);
        }
    }
    for (int i = 0; i < 14; i++) {
        Pilot::Stick &s = pilot.ch[i];
        if (s.rate > 0) {
            double d = s.target - s.value, m = s.rate * dt;
            s.value += d > m ? m : (d < -m ? -m : d);
        } else {
            s.value = s.target;
        }
        rx.channels[i] = (uint16_t)std::lround(s.value);
    }
}

int Simulation::firmwareFlags() {
    int f = 0;
    if (g_mag_healthy) f |= 0x01;
    if (g_home_set) f |= 0x02;
    if (g_gps_valid) f |= 0x04;
    if (g_rc_failsafe) f |= 0x08;
    if (g_gps_failsafe) f |= 0x10;
    if (g_armed) f |= 0x20;
    if (g_imu_healthy) f |= 0x40;
    return f;
}

void Simulation::detectFirmwareChanges() {
    int mode = (int)flight_control.getMode();
    int armed = flight_control.isArmed() ? 1 : 0;
    int flags = firmwareFlags();
    int wp = navigation.getCurrentIndex();
    if (mode != last_mode_) { if (last_mode_ >= 0) addEvent("mode", std::string(modeName(last_mode_)) + " -> " + modeName(mode)); last_mode_ = mode; }
    if (armed != last_armed_) { if (last_armed_ >= 0) addEvent("arm", armed ? "ARMED" : "DISARMED"); last_armed_ = armed; }
    if (flags != last_flags_) {
        static const char *names[] = {"mag", "home", "gps_fix", "rc_failsafe", "gps_failsafe", "armed", "imu"};
        if (last_flags_ >= 0)
            for (int b = 0; b < 7; b++) {
                if (b == 5) continue;
                int was = (last_flags_ >> b) & 1, now = (flags >> b) & 1;
                if (was != now) addEvent("flag", std::string(names[b]) + (now ? " ON" : " OFF"));
            }
        last_flags_ = flags;
    }
    if (wp != last_wp_) { if (last_wp_ >= 0 && navigation.getNumWaypoints() > 0) addEvent("nav", "waypoint index -> " + std::to_string(wp)); last_wp_ = wp; }
}

static double targetAltitude() {
    switch (flight_control.getMode()) {
        case RTL: return rtl_mode.getTargetAltitude();
        case AUTO: return auto_mode.getTargetAltitude();
        case LOITER: return loiter_mode.getTargetAltitude();
        default: return NAN;
    }
}

// Horizontal distance from the aircraft to the centre of the circle the firmware is
// flying (RTL: home, LOITER: loiter centre), NaN otherwise.
double Simulation::circleDistance() {
    double lat, lon;
    FlightMode m = flight_control.getMode();
    if (m == LOITER) { lat = loiter_mode.getCenterLat(); lon = loiter_mode.getCenterLon(); }
    else if (m == RTL) { HomePosition h = navigation.getHome(); lat = h.latitude; lon = h.longitude; }
    else return NAN;
    double n, e;
    gps.origin.toNE(lat, lon, n, e);
    return std::sqrt((ac.pos.x - n) * (ac.pos.x - n) + (ac.pos.y - e) * (ac.pos.y - e));
}

double Simulation::var(const std::string &n, bool &ok) {
    ok = true;
    double r, p, y;
    ac.q.toEuler(r, p, y);
    if (n == "t") return t;
    if (n == "alt" || n == "agl") return ac.height();
    if (n == "airspeed") return ac.airspeed;
    if (n == "groundspeed") return ac.groundspeed();
    if (n == "vs") return -ac.vel.z;
    if (n == "roll") return r / kDeg;
    if (n == "pitch") return p / kDeg;
    if (n == "heading") return std::fmod(y / kDeg + 360, 360);
    if (n == "north") return ac.pos.x;
    if (n == "east") return ac.pos.y;
    if (n == "dist_home") return std::sqrt(ac.pos.x * ac.pos.x + ac.pos.y * ac.pos.y);
    if (n.compare(0, 6, "param_") == 0) {   // any firmware parameter, e.g. param_RTL_ALT
        int i = params::find(n.c_str() + 6);
        return i >= 0 ? params::get((ParamId)i) : NAN;
    }
    if (n == "accel_cal_err") {  // worst error of INS_ACC* against the simulated sensor (g, or scale fraction)
        Vec3 b = imu.accelBias() * (1.0 / 9.80665), sc = imu.accelScale();
        const double ob[3] = {b.x, b.y, b.z}, ss[3] = {sc.x, sc.y, sc.z};
        const ParamId po[3] = {P_INS_ACCOFFS_X, P_INS_ACCOFFS_Y, P_INS_ACCOFFS_Z};
        const ParamId ps[3] = {P_INS_ACCSCAL_X, P_INS_ACCSCAL_Y, P_INS_ACCSCAL_Z};
        double e = 0;
        for (int i = 0; i < 3; i++) {
            e = std::max(e, std::fabs(params::get(po[i]) - ob[i]));
            e = std::max(e, std::fabs(params::get(ps[i]) * ss[i] - 1.0));
        }
        return e;
    }
    if (n == "alpha") return ac.alpha / kDeg;
    if (n == "motor") return ac.motor;
    if (n == "bat_v") return ac.bat_voltage;
    if (n == "bat_mah") return ac.bat_used_mah;
    if (n == "load") return -ac.specific_force.z / kG;
    if (n == "crashed") return ac.crashed;
    if (n == "on_ground") return ac.on_ground;
    if (n == "airborne") return !ac.held && !ac.on_ground;
    AttitudeData a = attitudeToBody(ahrs.getAttitude());
    if (n == "est_roll") return a.roll / kDeg;
    if (n == "est_pitch") return a.pitch / kDeg;
    if (n == "est_yaw") return a.yaw / kDeg;
    if (n == "roll_err") return wrapPi(a.roll - r) / kDeg;
    if (n == "pitch_err") return wrapPi(a.pitch - p) / kDeg;
    if (n == "est_alt") return navigation.getBaroAltitude();
    if (n == "alt_err") return navigation.getBaroAltitude() - ac.height();
    if (n == "mode") return (int)flight_control.getMode();
    if (n == "armed") return flight_control.isArmed();
    if (n == "throttle") return flight_control.getOutput().throttle;
    if (n == "fs_override") return flight_control.getFailsafeOverride();
    if (n == "rc_fs") return g_rc_failsafe.load();
    if (n == "rc_lost") return g_rc_lost.load();
    if (n == "gps_fs") return g_gps_failsafe.load();
    if (n == "gps_valid") return g_gps_valid.load();
    if (n == "home_set") return g_home_set.load();
    if (n == "imu_ok") return g_imu_healthy.load();
    if (n == "baro_ok") return g_baro_healthy.load();
    if (n == "mag_ok") return g_mag_healthy.load();
    if (n == "wp") return navigation.getCurrentIndex();
    if (n == "target_alt") return targetAltitude();
    if (n == "rtl_state") return (int)rtl_mode.getState();
    if (n == "circle_dist") return circleDistance();
    if (n == "est_tas") return wind_est.airspeed();
    if (n == "est_wind_ok") return wind_est.valid();
    if (n == "mission_complete") return auto_mode.isMissionComplete();
    if (n == "telemetry_packets") return (double)radio.packets_ok;
    if (n == "gps_bytes") return (double)gps.bytes_delivered;
    if (n == "gps_module_rate") return gps.rate_hz;
    if (n == "gps_module_baud") return (double)gps.baud;
    if (n == "gps_dyn_model") return (double)gps.dyn_model;
    if (n == "dist_fw_home") {
        HomePosition h = navigation.getHome();
        if (!h.set) return 1e9;
        double hn, he;
        gps.origin.toNE(h.latitude, h.longitude, hn, he);
        return std::sqrt((ac.pos.x - hn) * (ac.pos.x - hn) + (ac.pos.y - he) * (ac.pos.y - he));
    }
    ok = false;
    return 0;
}

// cond := term (and|or term)* ; term := <var> <op> <value>  (left-to-right, no precedence)
bool Simulation::evalCondition(const std::string &cond, bool &ok, std::string *detail) {
    auto w = splitWs(cond);
    ok = true;
    bool result = false;
    std::string join = "first";
    std::string det;
    for (size_t i = 0; i < w.size();) {
        if (i + 2 >= w.size()) { ok = false; return false; }
        bool vok;
        double lhs = var(w[i], vok);
        if (!vok) { ok = false; return false; }
        const std::string &op = w[i + 1];
        double rhs;
        int m = modeFromName(w[i + 2]);
        if (m >= 0) rhs = m;
        else if (w[i + 2] == "true") rhs = 1;
        else if (w[i + 2] == "false") rhs = 0;
        else rhs = atof(w[i + 2].c_str());
        bool v;
        if (op == "<") v = lhs < rhs;
        else if (op == "<=") v = lhs <= rhs;
        else if (op == ">") v = lhs > rhs;
        else if (op == ">=") v = lhs >= rhs;
        else if (op == "==") v = std::fabs(lhs - rhs) < 1e-6;
        else if (op == "!=") v = std::fabs(lhs - rhs) >= 1e-6;
        else { ok = false; return false; }
        char b[96];
        if (w[i] == "mode") snprintf(b, sizeof b, "mode=%s", modeName((int)lhs));
        else snprintf(b, sizeof b, "%s=%.2f", w[i].c_str(), lhs);
        det += (det.empty() ? "" : ", ") + std::string(b);
        if (join == "first") result = v;
        else if (join == "and") result = result && v;
        else result = result || v;
        i += 3;
        if (i < w.size()) { join = w[i]; i++; if (join != "and" && join != "or") { ok = false; return false; } }
    }
    if (detail) *detail = det;
    return result;
}

void Simulation::evalAsserts() {
    for (ScenarioAssert &a : scn.asserts) {
        if (a.decided || a.kind == ScenarioAssert::LOG || a.kind == ScenarioAssert::NOLOG) continue;
        if (a.kind == ScenarioAssert::NO_CRASH) {
            if (ac.crashed) { a.decided = true; a.passed = false; a.detail = "crashed at t=" + std::to_string(ac.crash_time) + ": " + ac.crash_reason; }
            continue;
        }
        if (t < a.t0) continue;
        bool ok;
        std::string det;
        bool v = evalCondition(a.expr, ok, &det);
        if (!ok) { a.decided = true; a.passed = false; a.detail = "cannot evaluate condition"; continue; }
        char b[64];
        snprintf(b, sizeof b, "t=%.2f: ", t);
        switch (a.kind) {
            case ScenarioAssert::ALWAYS:
                if (!v) { a.decided = true; a.passed = false; a.detail = std::string("violated at ") + b + det; }
                else if (t >= a.t1) { a.decided = true; a.passed = true; }
                break;
            case ScenarioAssert::EVENTUALLY:
                if (v) { a.decided = true; a.passed = true; a.detail = std::string("satisfied at ") + b + det; }
                else if (t >= a.t1) { a.decided = true; a.passed = false; a.detail = std::string("never satisfied; at ") + b + det; }
                break;
            case ScenarioAssert::AT:
                a.decided = true; a.passed = v; a.detail = b + det;
                break;
            default: break;
        }
    }
}

void Simulation::record() {
    double r, p, y;
    ac.q.toEuler(r, p, y);
    AttitudeData a = attitudeToBody(ahrs.getAttitude());
    ControlOutput o = flight_control.getOutput();
    GPSData g = navigation.getGPSData();
    HomePosition h = navigation.getHome();
    double gn = 0, ge = 0, hn = 0, he = 0;
    if (g.fix_valid) gps.origin.toNE(g.latitude, g.longitude, gn, ge);
    if (h.set) gps.origin.toNE(h.latitude, h.longitude, hn, he);
    std::vector<double> row = {
        t, ac.pos.x, ac.pos.y, ac.height(), r / kDeg, p / kDeg, std::fmod(y / kDeg + 360, 360),
        a.roll / kDeg, a.pitch / kDeg, a.yaw / kDeg, navigation.getBaroAltitude(),
        ac.airspeed, ac.groundspeed(), -ac.vel.z, ac.alpha / kDeg, ac.beta / kDeg,
        ac.omega.x / kDeg, ac.omega.y / kDeg, ac.omega.z / kDeg,
        o.aileron, o.elevator, o.throttle, o.rudder, ac.d_ail / kDeg, ac.d_ele / kDeg, ac.d_rud / kDeg, ac.motor,
        (double)rx.channels[0], (double)rx.channels[1], (double)rx.channels[2], (double)rx.channels[3],
        (double)rx.channels[4], (double)rx.channels[5],
        (double)flight_control.getMode(), (double)flight_control.isArmed(), (double)firmwareFlags(),
        (double)navigation.getCurrentIndex(), g.fix_valid ? gn : NAN, g.fix_valid ? ge : NAN, h.set ? hn : NAN, h.set ? he : NAN,
        ac.wind.x, ac.wind.y, ac.bat_voltage, ac.bat_used_mah, -ac.specific_force.z / kG,
        (double)flight_control.getFailsafeOverride(), targetAltitude(), circleDistance(),
        (double)wind_est.airspeed(), (double)wind_est.windN(), (double)wind_est.windE(), (double)(wind_est.valid() + wind_est.usableForNav()),
        (double)g_ahrs_speed.load(), (double)g_ahrs_dvdt.load()};
    rows.push_back(std::move(row));
}

void Simulation::tick(uint64_t now_us) {
    const double dt = 0.001;
    t = now_us / 1e6;

    while (next_event_ < scn.events.size() && scn.events[next_event_].t <= t) {
        runActions(scn.events[next_event_].actions, ("line " + std::to_string(scn.events[next_event_].line)).c_str());
        next_event_++;
    }
    for (size_t i = 0; i < deferred_.size();) {
        if (deferred_[i].first <= t) { std::string a = deferred_[i].second; deferred_.erase(deferred_.begin() + i); runActions(a, "macro"); }
        else i++;
    }
    bool slow_tick = (now_us / 1000) % 10 == 0;
    if (slow_tick) {
        for (ScenarioTrigger &tr : scn.triggers) {
            if (tr.fired || t < tr.not_before) continue;
            bool ok;
            if (evalCondition(tr.condition, ok) && ok) {
                tr.fired = true;
                addEvent("trigger", "when " + tr.condition);
                runActions(tr.actions, ("line " + std::to_string(tr.line)).c_str());
            } else if (!ok) {
                tr.fired = true;
                warnings.push_back("line " + std::to_string(tr.line) + ": cannot evaluate '" + tr.condition + "'");
            }
        }
    }

    updatePilot(dt);
    ActuatorPulses u{simhal::pwm_pulse_us(ac.servo.pin_ail), simhal::pwm_pulse_us(ac.servo.pin_ele),
                     simhal::pwm_pulse_us(ac.servo.pin_thr), simhal::pwm_pulse_us(ac.servo.pin_rud)};
    env.step(t, dt, ac.pos, ac.airspeed, rng);
    ac.step(t, dt, u, env);

    double temp = env.temperatureC(ac.height()) + 10.0;  // inside the fuselage
    imu.update(dt, ac.specific_force, ac.omega, ac.motor, temp, rng);
    baro.update(dt, env.pressurePa(t, ac.height()) + baro_qbar_coef * ac.qbar, temp, rng);
    mag.update(dt, ac.q.toMat().transpose() * env.magFieldNED(), ac.bat_current, rng);
    gps.tick(t, dt, ac.pos, ac.vel, rng);
    rx.tick(t, dt, rng);
    if (joy.on && t >= joy.next) {
        joy.next = t + 0.1;
        uint8_t b[MAVLINK_MAX_PACKET_LEN];
        mavlink_message_t m;
        if (t >= joy.next_hb) {
            joy.next_hb = t + 1.0;
            mavlink_msg_heartbeat_pack_chan(254, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_2, &m, MAV_TYPE_GCS,
                                            MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
            simhal::serial_input_bytes(b, mavlink_msg_to_send_buffer(b, &m));
        }
        mavlink_msg_manual_control_pack_chan(254, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_2, &m, 1, joy.x, joy.y,
                                             joy.z, joy.r, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        simhal::serial_input_bytes(b, mavlink_msg_to_send_buffer(b, &m));
    }

    if (slow_tick) {
        detectFirmwareChanges();
        evalAsserts();
    }
    if (t >= next_log_t_) {
        next_log_t_ += 1.0 / log_rate_hz;
        record();
    }
    if (ac.crashed && !crash_logged_) {
        crash_logged_ = true;
        addEvent("crash", ac.crash_reason);
    }
    if (ac.crashed && stop_on_crash && t > ac.crash_time + 3.0) stop_requested = true;
}

// --------------------------------------------------------------------------------
void Simulation::finish() {
    for (ScenarioAssert &a : scn.asserts) {
        if (a.kind == ScenarioAssert::LOG || a.kind == ScenarioAssert::NOLOG) {
            const std::pair<double, std::string> *hit = nullptr;
            for (auto &c : console)
                if (c.first >= a.t0 && c.first <= a.t1 && c.second.find(a.expr) != std::string::npos) { hit = &c; break; }
            a.decided = true;
            a.passed = (a.kind == ScenarioAssert::LOG) == (hit != nullptr);
            if (hit) a.detail = "t=" + std::to_string(hit->first).substr(0, std::to_string(hit->first).find('.') + 3) + ": " + hit->second;
            else a.detail = "no matching console line";
        } else if (a.kind == ScenarioAssert::NO_CRASH && !a.decided) {
            a.decided = true; a.passed = !ac.crashed;
        } else if (!a.decided) {
            a.decided = true;
            if (a.kind == ScenarioAssert::ALWAYS) a.passed = t >= a.t0;
            else a.passed = false;
            if (t < a.t0) a.detail = "run ended before the window started";
            else if (a.kind != ScenarioAssert::ALWAYS) a.detail = "window not reached before end of run";
        }
    }
    // Hardware-level diagnostics a bench test would not easily reveal
    for (int p = 1; p < 3; p++) {
        auto info = simhal::uart_port_info(p);
        if (info.install_errors) warnings.push_back("UART" + std::to_string(p) + ": uart_driver_install called twice (driver already installed) - two peripherals share this port");
    }
    if (gps.bytes_sent > 0 && gps.bytes_delivered == 0)
        warnings.push_back("GPS: " + std::to_string(gps.bytes_sent) + " NMEA bytes sent on pin " + std::to_string(gps.pin) + " but no UART is listening there (check UART/pin assignment)");
    if (gps.bytes_overflow) warnings.push_back("GPS: module TX buffer overflowed (" + std::to_string(gps.bytes_overflow) + " bytes) - baud rate too low for the output rate");
    if (imu.saturations) warnings.push_back("IMU: " + std::to_string(imu.saturations) + " saturated samples (range too small)");
    if (radio.baud_mismatch) warnings.push_back("Telemetry: radio received bytes at the wrong baud rate");
    for (int i = 0; i < simhal::task_count(); i++) {
        auto s = simhal::task_stats(i);
        if (s.overruns) warnings.push_back("task " + s.name + ": " + std::to_string(s.overruns) + " deadline overruns");
    }
}

bool Simulation::passed() const {
    for (const ScenarioAssert &a : scn.asserts) if (!a.passed) return false;
    return true;
}

std::string Simulation::statusLine() {
    char b[256];
    snprintf(b, sizeof b, "t=%6.1fs %-9s %s alt=%5.1fm (est %5.1f) as=%4.1fm/s gs=%4.1f roll=%5.1f pitch=%5.1f home=%5.0fm thr=%.2f%s%s",
             t, modeName((int)flight_control.getMode()), flight_control.isArmed() ? "ARMED" : "disarm",
             ac.height(), navigation.getBaroAltitude(), ac.airspeed, ac.groundspeed(), ac.roll() / kDeg, ac.pitch() / kDeg,
             std::sqrt(ac.pos.x * ac.pos.x + ac.pos.y * ac.pos.y), flight_control.getOutput().throttle,
             g_rc_failsafe ? " RC-FS" : "", ac.crashed ? " CRASHED" : "");
    return b;
}
