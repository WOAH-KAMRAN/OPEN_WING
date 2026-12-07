#include "viz_out.h"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "simulation.h"
#include "fw_access.h"
#include "ahrs/body_frame.h"
#include "config/config.h"

VizUdp::~VizUdp() { if (fd_ >= 0) close(fd_); }

bool VizUdp::start(const std::string &spec, std::string &err) {
    std::string host = "127.0.0.1", port = spec;
    size_t c = spec.rfind(':');
    if (c != std::string::npos) { host = spec.substr(0, c); port = spec.substr(c + 1); }
    int p = atoi(port.c_str());
    if (p <= 0 || p > 65535) { err = "bad port in '" + spec + "'"; return false; }
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons((uint16_t)p);
    if (inet_pton(AF_INET, host.c_str(), &dst_.sin_addr) != 1) { err = "bad IPv4 address '" + host + "'"; return false; }
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) { err = "socket() failed"; return false; }
    return true;
}

void VizUdp::send(const std::string &msg) {
    if (fd_ < 0) return;
    // Fire and forget: no listener is fine (ECONNREFUSED is ignored on unconnected UDP).
    sendto(fd_, msg.data(), msg.size(), 0, (const sockaddr *)&dst_, sizeof dst_);
}

namespace {
struct Json {
    std::string s = "{";
    bool first = true;
    void key(const char *k) { s += first ? "\"" : ",\""; s += k; s += "\":"; first = false; }
    void num(const char *k, double v) {
        key(k);
        if (!std::isfinite(v)) { s += "null"; return; }
        char b[32]; snprintf(b, sizeof b, "%.4g", v);
        // %.4g loses metres at km range: use fixed precision for large values.
        if (std::fabs(v) >= 1000) snprintf(b, sizeof b, "%.2f", v);
        s += b;
    }
    void boolean(const char *k, bool v) { key(k); s += v ? "true" : "false"; }
    void str(const char *k, const std::string &v) { key(k); s += "\"" + v + "\""; }
    void raw(const char *k, const std::string &v) { key(k); s += v; }
    std::string done() { return s + "}"; }
};
std::string ne(double n, double e) {
    char b[64]; snprintf(b, sizeof b, "[%.2f,%.2f]", n, e); return b;
}
}  // namespace

std::string vizJson(Simulation &sim) {
    const double kD = 180.0 / M_PI;
    Aircraft &ac = sim.ac;
    double r, p, y;
    ac.q.toEuler(r, p, y);
    AttitudeData a = attitudeToBody(ahrs.getAttitude());
    GPSData g = navigation.getGPSData();
    HomePosition h = navigation.getHome();
    FlightMode m = flight_control.getMode();

    // Run id = wall-clock start of this process (ms): lets a viewer tell runs apart and follow the newest.
    static const long long run_id = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    Json j;
    j.str("type", "state");
    j.key("run"); j.s += std::to_string(run_id);
    j.num("t", sim.t);
    j.str("mode", modeName((int)m));
    j.boolean("armed", flight_control.isArmed());
    j.boolean("crashed", ac.crashed);
    j.str("fdm", sim.fdm == "jsbsim" ? "jsbsim:" + sim.jsbsim_aircraft : "inhouse");
    // Truth
    j.num("n", ac.pos.x); j.num("e", ac.pos.y); j.num("alt", ac.height());
    j.num("roll", r * kD); j.num("pitch", p * kD); j.num("yaw", std::fmod(y * kD + 360, 360));
    // Firmware estimate: attitude from the AHRS, position from GPS + baro.
    j.num("est_roll", a.roll * kD); j.num("est_pitch", a.pitch * kD); j.num("est_yaw", a.yaw * kD);
    j.num("est_alt", navigation.getBaroAltitude());
    j.boolean("gps_fix", g.fix_valid);
    if (g.fix_valid) {
        double gn, ge; sim.gps.origin.toNE(g.latitude, g.longitude, gn, ge);
        j.raw("gps", ne(gn, ge));
    }
    j.num("airspeed", ac.airspeed); j.num("groundspeed", ac.groundspeed()); j.num("vs", -ac.vel.z);
    j.num("throttle", flight_control.getOutput().throttle);
    j.num("wind_n", ac.wind.x); j.num("wind_e", ac.wind.y);
    j.num("bat_v", ac.bat_voltage);
    // Navigation
    double hn = 0, he = 0;
    if (h.set) { sim.gps.origin.toNE(h.latitude, h.longitude, hn, he); j.raw("home", ne(hn, he)); }
    std::string wps = "[";
    for (int i = 0; i < navigation.getNumWaypoints(); i++) {
        Waypoint w = navigation.getWaypoint((uint8_t)i);
        double n, e; sim.gps.origin.toNE(w.latitude, w.longitude, n, e);
        char b[80]; snprintf(b, sizeof b, "%s[%.2f,%.2f,%.1f]", i ? "," : "", n, e, w.altitude);
        wps += b;
    }
    j.raw("waypoints", wps + "]");
    j.num("wp_index", navigation.getCurrentIndex());
    if (m == LOITER || m == RTL) {
        double n = hn, e = he, rad = rtl_mode.getConfig().loiter_radius;
        if (m == LOITER) { sim.gps.origin.toNE(loiter_mode.getCenterLat(), loiter_mode.getCenterLon(), n, e); rad = loiter_mode.getRadius(); }
        char b[96]; snprintf(b, sizeof b, "[%.2f,%.2f,%.1f]", n, e, rad);
        j.raw("circle", b);
    }
    return j.done();
}
