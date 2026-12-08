#include "cli.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "command_router.h"
#include "../params/params.h"
#include "../system/vehicle.h"
#include "../sensors/battery.h"

namespace {

struct Out {
    CliOut fn;
    void *ctx;
    void printf(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
        char b[120];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(b, sizeof b, fmt, ap);
        va_end(ap);
        fn(ctx, b);
    }
};

const char *modeName(FlightMode m) {
    switch (m) {
        case MANUAL: return "MANUAL";
        case FBWA: return "FBWA";
        case STABILIZE: return "STABILIZE";
        case RTL: return "RTL";
        case AUTO: return "AUTO";
        case LOITER: return "LOITER";
    }
    return "?";
}

void upper(char *s) { for (; *s; s++) *s = toupper((unsigned char)*s); }

void post(Out &o, CmdType t, int32_t arg = 0, float farg = 0) {
    if (!g_commands.post(t, arg, farg, CmdSource::CLI)) o.printf("Busy: command queue full");
}

// SET <axis> kp ki kd: legacy command kept for existing notes / scripts.
void setAxis(Out &o, const char *axis, float kp, float ki, float kd, bool armed) {
    const char *prefix = nullptr;
    if (!strcmp(axis, "ROLL_RATE")) prefix = "RLL_RATE";
    else if (!strcmp(axis, "PITCH_RATE")) prefix = "PTCH_RATE";
    else if (!strcmp(axis, "ROLL_ANGLE")) prefix = "RLL_ANG";
    else if (!strcmp(axis, "PITCH_ANGLE")) prefix = "PTCH_ANG";
    if (!prefix) { o.printf("Unknown axis: %s", axis); return; }
    const char sfx[3] = {'P', 'I', 'D'};
    float v[3] = {kp, ki, kd};
    for (int i = 0; i < 3; i++) {
        char n[20];
        snprintf(n, sizeof n, "%s_%c", prefix, sfx[i]);
        ParamSetResult r = params::setByName(n, v[i], armed);
        if (r != ParamSetResult::OK) { o.printf("%s: %s", n, params::resultText(r)); return; }
    }
    o.printf("SET %s: %.4f %.4f %.4f", axis, kp, ki, kd);
}

void printGains(Out &o) {
    const char *rows[4][2] = {{"RollRate ", "RLL_RATE"}, {"PitchRate", "PTCH_RATE"},
                              {"RollAngle", "RLL_ANG"}, {"PitchAngle", "PTCH_ANG"}};
    for (auto &r : rows) {
        char n[20];
        float g[3];
        const char sfx[3] = {'P', 'I', 'D'};
        for (int i = 0; i < 3; i++) {
            snprintf(n, sizeof n, "%s_%c", r[1], sfx[i]);
            g[i] = params::get((ParamId)params::find(n));
        }
        o.printf("%s Kp=%.4f Ki=%.4f Kd=%.4f", r[0], g[0], g[1], g[2]);
    }
}

void help(Out &o) {
    o.printf("--- OpenWing CLI ---");
    o.printf("ARM / DISARM [FORCE]        arm (pre-arm checks) / disarm");
    o.printf("MANUAL FBWA STABILIZE RTL AUTO LOITER   mode request");
    o.printf("LAND                        RTL: land at home now");
    o.printf("PARAM LIST | GET <n> | SET <n> <v>   parameters (saved on disarm)");
    o.printf("SAVE / LOAD / RESET         parameters to/from flash, defaults (disarmed)");
    o.printf("SET <AXIS> <KP> <KI> <KD>   PID shortcut (ROLL_RATE..PITCH_ANGLE); GET prints");
    o.printf("CAL GYRO | CAL ACCEL | CAL LEVEL | CAL BATT <volts>   calibration (disarmed)");
    o.printf("WP ADD <lat> <lon> <alt> | WP LIST | WP CLEAR   waypoints (alt above home)");
    o.printf("STATUS / GPS / BARO / BATT  status");
}

}  // namespace

void cli_execute(const char *line_in, CliOut fn, void *ctx) {
    Out o{fn, ctx};
    char line[128];
    strncpy(line, line_in, sizeof line - 1);
    line[sizeof line - 1] = 0;

    char cmd[16] = {0}, arg1[32] = {0}, arg2[32] = {0};
    double d1 = 0, d2 = 0, d3 = 0;
    int parsed = sscanf(line, "%15s %31s %lf %lf %lf", cmd, arg1, &d1, &d2, &d3);
    if (parsed < 1) return;
    upper(cmd);
    upper(arg1);
    VehicleSnapshot v;
    vehicle::snapshot(v);

    if (!strcmp(cmd, "HELP") || !strcmp(cmd, "?")) { help(o); return; }

    // Mode requests
    const struct { const char *n; FlightMode m; } modes[] = {
        {"MANUAL", MANUAL}, {"FBWA", FBWA}, {"STABILIZE", STABILIZE},
        {"RTL", RTL}, {"AUTO", AUTO}, {"LOITER", LOITER}};
    for (auto &m : modes) {
        if (!strcmp(cmd, m.n)) { post(o, CmdType::SET_MODE, m.m); return; }
    }
    if (!strcmp(cmd, "ARM")) { post(o, CmdType::ARM); return; }
    if (!strcmp(cmd, "DISARM")) { post(o, CmdType::DISARM, !strcmp(arg1, "FORCE") ? 1 : 0); return; }
    if (!strcmp(cmd, "LAND")) { post(o, CmdType::RTL_LAND); return; }
    if (!strcmp(cmd, "SAVE")) { post(o, CmdType::PARAMS_SAVE); return; }
    if (!strcmp(cmd, "LOAD")) { post(o, CmdType::PARAMS_LOAD); return; }
    if (!strcmp(cmd, "RESET")) { post(o, CmdType::PARAMS_RESET); return; }

    if (!strcmp(cmd, "SET")) {
        if (parsed != 5) { o.printf("Usage: SET <ROLL_RATE|PITCH_RATE|ROLL_ANGLE|PITCH_ANGLE> <KP> <KI> <KD>"); return; }
        setAxis(o, arg1, (float)d1, (float)d2, (float)d3, v.armed);
        return;
    }
    if (!strcmp(cmd, "GET")) { printGains(o); return; }

    if (!strcmp(cmd, "PARAM")) {
        if (!strcmp(arg1, "LIST")) {
            for (int i = 0; i < params::count(); i++) {
                o.printf("%-16s %g", params::name((ParamId)i), params::get((ParamId)i));
            }
            return;
        }
        // Re-parse: name is the 3rd token, value the 4th
        char name[32] = {0};
        double val = 0;
        int n = sscanf(line, "%*s %*s %31s %lf", name, &val);
        upper(name);
        if (!strcmp(arg1, "GET") && n >= 1) {
            int i = params::find(name);
            if (i < 0) o.printf("Unknown parameter %s", name);
            else o.printf("%s = %g (default %g, range %g..%g)", params::name((ParamId)i), params::get((ParamId)i),
                          params::defaultValue((ParamId)i), params::minValue((ParamId)i), params::maxValue((ParamId)i));
            return;
        }
        if (!strcmp(arg1, "SET") && n == 2) {
            ParamSetResult r = params::setByName(name, (float)val, v.armed);
            if (r == ParamSetResult::OK) o.printf("%s = %g", name, params::get((ParamId)params::find(name)));
            else o.printf("%s: %s", name, params::resultText(r));
            return;
        }
        o.printf("Usage: PARAM LIST | PARAM GET <name> | PARAM SET <name> <value>");
        return;
    }

    if (!strcmp(cmd, "CAL")) {
        if (!strcmp(arg1, "GYRO")) post(o, CmdType::CAL_GYRO);
        else if (!strcmp(arg1, "LEVEL")) post(o, CmdType::CAL_LEVEL);
        else if (!strcmp(arg1, "ACCEL")) post(o, CmdType::CAL_ACCEL);
        else if (!strcmp(arg1, "BATT") && parsed >= 3 && d1 > 0) post(o, CmdType::CAL_BATT, 0, (float)d1);
        else o.printf("Usage: CAL GYRO | CAL ACCEL | CAL LEVEL | CAL BATT <measured pack volts>");
        return;
    }

    if (!strcmp(cmd, "WP")) {
        if (!strcmp(arg1, "ADD") && parsed == 5) {
            int n = vehicle::missionCount();
            Waypoint wps[MAX_WAYPOINTS + 1];
            for (int i = 0; i < n; i++) vehicle::missionGet(i, wps[i]);
            if (n >= MAX_WAYPOINTS || d1 < -90 || d1 > 90 || d2 < -180 || d2 > 180) {
                o.printf("Waypoint rejected (list full or invalid lat/lon)");
                return;
            }
            wps[n] = {d1, d2, (float)d3, false};
            const char *why = "";
            if (vehicle::missionReplace(wps, n + 1, &why)) o.printf("Waypoint added: %.7f %.7f %.1fm (above home)", d1, d2, d3);
            else o.printf("Waypoint rejected: %s", why);
        } else if (!strcmp(arg1, "LIST")) {
            int n = vehicle::missionCount();
            o.printf("Waypoints: %d (current: %d)", n, v.wp_current);
            for (int i = 0; i < n; i++) {
                Waypoint w;
                vehicle::missionGet(i, w);
                o.printf("  %c%d: %.7f %.7f %.1fm", i == v.wp_current ? '>' : ' ', i, w.latitude, w.longitude, w.altitude);
            }
        } else if (!strcmp(arg1, "CLEAR")) {
            const char *why = "";
            if (vehicle::missionReplace(nullptr, 0, &why)) o.printf("Waypoints cleared");
            else o.printf("Refused: %s", why);
        } else {
            o.printf("Usage: WP ADD <lat> <lon> <alt_above_home> | WP LIST | WP CLEAR");
        }
        return;
    }

    if (!strcmp(cmd, "GPS")) {
        o.printf("GPS: valid=%d q=%d sats=%d lat=%.7f lon=%.7f alt=%.1fm spd=%.1fm/s crs=%.1f",
                 v.gps.fix_valid, v.gps.fix_quality, v.gps.satellites, v.gps.latitude, v.gps.longitude,
                 v.gps.altitude, v.gps.ground_speed, v.gps.course);
        static const char *kLink[] = {"detect", "config", "verify", "running"};
        o.printf("GPS link: %s %lu baud, %.1f Hz, u-blox config %s (GPS_TYPE %d, GPS_RATE_HZ %d)",
                 v.gps_link_state < 4 ? kLink[v.gps_link_state] : "?", (unsigned long)v.gps_baud,
                 v.gps_rate_hz, v.gps_cfg_ok ? "acknowledged" : "not acknowledged",
                 params::getInt(P_GPS_TYPE), params::getInt(P_GPS_RATE_HZ));
        o.printf("Home: set=%d %.7f %.7f", v.home.set, v.home.latitude, v.home.longitude);
        return;
    }
    if (!strcmp(cmd, "BARO")) {
        o.printf("Baro: alt=%.2fm (above arming point) vspeed=%.2fm/s healthy=%s", v.alt_rel, v.climb_rate,
                 v.baro_ok ? "yes" : "no");
        return;
    }
    if (!strcmp(cmd, "BATT")) {
        static const char *st[] = {"OK", "LOW", "CRITICAL", "NOT_PRESENT", "DISABLED"};
        o.printf("Battery: %.2f V (%d cells, %.2f V/cell) %.1f A %.0f mAh %d%% state=%s", v.batt_v, v.batt_cells,
                 v.batt_cells ? v.batt_v / v.batt_cells : 0.0f, v.batt_a, v.batt_mah, v.batt_remaining,
                 v.batt_state < 5 ? st[v.batt_state] : "?");
        return;
    }
    if (!strcmp(cmd, "STATUS") || !strcmp(cmd, "FAILSAFE")) {
        o.printf("mode=%s armed=%d rc_lost=%d rc_fs=%d rc_fs_verified=%d gps_valid=%d gps_fs=%d home=%d",
                 modeName(v.mode), v.armed, v.rc_lost, v.rc_failsafe, v.rc_fs_verified, v.gps_valid,
                 v.gps_failsafe, v.home.set);
        o.printf("imu=%d gyro_cal=%d mag=%d baro=%d batt=%.2fV", v.imu_ok, v.gyro_calibrated, v.mag_ok, v.baro_ok,
                 v.batt_v);
        return;
    }
    (void)arg2;
    o.printf("Unknown: %s (type HELP)", cmd);
}
