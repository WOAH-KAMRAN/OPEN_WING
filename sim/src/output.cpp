#include "output.h"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <sys/stat.h>
#include "fw_access.h"

std::string jsonEscape(const std::string &s) {
    std::string o;
    for (char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': break;
            case '\t': o += "\\t"; break;
            case '<': o += "\\u003c"; break;  // keeps "</script>" out of the embedded JSON
            default:
                if ((unsigned char)c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
                else o += c;
        }
    }
    return o;
}

static std::string num(double v, int prec = 3) {
    if (std::isnan(v) || std::isinf(v)) return "null";
    char b[32];
    snprintf(b, sizeof b, "%.*f", prec, v);
    // trim trailing zeros
    std::string s = b;
    if (s.find('.') != std::string::npos) {
        while (s.back() == '0') s.pop_back();
        if (s.back() == '.') s.pop_back();
    }
    if (s == "-0") s = "0";
    return s;
}

static void mkdirs(const std::string &dir) {
    std::string cur;
    for (size_t i = 0; i < dir.size(); i++) {
        cur += dir[i];
        if (dir[i] == '/' || i + 1 == dir.size()) mkdir(cur.c_str(), 0755);
    }
}

static std::string buildJson(Simulation &sim) {
    std::ostringstream j;
    j << "{\"scenario\":{\"name\":\"" << jsonEscape(sim.scn.name) << "\",\"description\":\"" << jsonEscape(sim.scn.description)
      << "\",\"known_issue\":\"" << jsonEscape(sim.scn.known_issue) << "\",\"path\":\"" << jsonEscape(sim.scn.path) << "\",\"seed\":" << sim.scn.seed << ",\"duration\":" << num(sim.t, 2) << "},";
    j << "\"passed\":" << (sim.passed() ? "true" : "false") << ",";
    j << "\"crashed\":" << (sim.ac.crashed ? "true" : "false") << ",\"crash_reason\":\"" << jsonEscape(sim.ac.crash_reason) << "\",";
    j << "\"origin\":{\"lat\":" << num(sim.gps.origin.lat, 7) << ",\"lon\":" << num(sim.gps.origin.lon, 7) << "},";
    // waypoints the firmware holds at the end of the run (N/E metres)
    j << "\"waypoints\":[";
    for (int i = 0; i < navigation.getNumWaypoints(); i++) {
        Waypoint w = navigation.getWaypoint(i);
        double n, e;
        sim.gps.origin.toNE(w.latitude, w.longitude, n, e);
        j << (i ? "," : "") << "[" << num(n, 1) << "," << num(e, 1) << "," << num(w.altitude, 1) << "]";
    }
    j << "],\"loiter_radius\":" << num(rtl_mode.getConfig().loiter_radius, 1) << ",\"rtl_alt_min\":" << num(rtl_mode.getConfig().alt_min, 1) << ",";
    j << "\"columns\":[";
    for (size_t i = 0; i < sim.columns.size(); i++) j << (i ? "," : "") << "\"" << sim.columns[i] << "\"";
    j << "],\"data\":[";
    for (size_t c = 0; c < sim.columns.size(); c++) {
        j << (c ? "," : "") << "[";
        for (size_t r = 0; r < sim.rows.size(); r++) j << (r ? "," : "") << num(sim.rows[r][c], c == 0 ? 3 : 3);
        j << "]";
    }
    j << "],\"events\":[";
    for (size_t i = 0; i < sim.events.size(); i++)
        j << (i ? "," : "") << "[" << num(sim.events[i].t, 3) << ",\"" << jsonEscape(sim.events[i].kind) << "\",\"" << jsonEscape(sim.events[i].text) << "\"]";
    j << "],\"console\":[";
    for (size_t i = 0; i < sim.console.size(); i++)
        j << (i ? "," : "") << "[" << num(sim.console[i].first, 3) << ",\"" << jsonEscape(sim.console[i].second) << "\"]";
    j << "],\"asserts\":[";
    for (size_t i = 0; i < sim.scn.asserts.size(); i++) {
        const ScenarioAssert &a = sim.scn.asserts[i];
        j << (i ? "," : "") << "{\"source\":\"" << jsonEscape(a.source) << "\",\"passed\":" << (a.passed ? "true" : "false")
          << ",\"detail\":\"" << jsonEscape(a.detail) << "\",\"line\":" << a.line << "}";
    }
    j << "],\"warnings\":[";
    for (size_t i = 0; i < sim.warnings.size(); i++) j << (i ? "," : "") << "\"" << jsonEscape(sim.warnings[i]) << "\"";
    j << "],\"stats\":{";
    j << "\"telemetry_packets\":" << sim.radio.packets_ok << ",\"telemetry_bad\":" << sim.radio.packets_bad
      << ",\"gps_bytes_sent\":" << sim.gps.bytes_sent << ",\"gps_bytes_delivered\":" << sim.gps.bytes_delivered
      << ",\"ibus_frames\":" << sim.rx.frames_sent << ",\"i2c_transactions\":" << simhal::i2c_transaction_count()
      << ",\"i2c_errors\":" << simhal::i2c_error_count() << ",\"imu_saturations\":" << sim.imu.saturations
      << ",\"battery_mah\":" << num(sim.ac.bat_used_mah, 0) << "}}";
    return j.str();
}

bool writeOutputs(Simulation &sim, const std::string &dir, const std::string &tmpl_path, std::string &err) {
    mkdirs(dir);
    {
        std::ofstream f(dir + "/log.csv");
        if (!f) { err = "cannot write " + dir + "/log.csv"; return false; }
        for (size_t i = 0; i < sim.columns.size(); i++) f << (i ? "," : "") << sim.columns[i];
        f << "\n";
        for (auto &r : sim.rows) {
            for (size_t i = 0; i < r.size(); i++) f << (i ? "," : "") << (std::isnan(r[i]) ? "" : num(r[i], 4));
            f << "\n";
        }
    }
    {
        std::ofstream f(dir + "/console.log");
        for (auto &c : sim.console) { char b[24]; snprintf(b, sizeof b, "[%9.3f] ", c.first); f << b << c.second << "\n"; }
    }
    {
        std::ofstream f(dir + "/events.log");
        for (auto &e : sim.events) { char b[48]; snprintf(b, sizeof b, "[%9.3f] %-8s ", e.t, e.kind.c_str()); f << b << e.text << "\n"; }
    }
    std::string json = buildJson(sim);
    {
        std::ofstream f(dir + "/summary.json");
        // summary without the bulky time series
        std::ostringstream s;
        s << "{\"name\":\"" << jsonEscape(sim.scn.name) << "\",\"known_issue\":\"" << jsonEscape(sim.scn.known_issue) << "\",\"passed\":" << (sim.passed() ? "true" : "false")
          << ",\"crashed\":" << (sim.ac.crashed ? "true" : "false") << ",\"duration\":" << num(sim.t, 2) << ",\"asserts\":[";
        for (size_t i = 0; i < sim.scn.asserts.size(); i++) {
            auto &a = sim.scn.asserts[i];
            s << (i ? "," : "") << "{\"source\":\"" << jsonEscape(a.source) << "\",\"passed\":" << (a.passed ? "true" : "false")
              << ",\"detail\":\"" << jsonEscape(a.detail) << "\"}";
        }
        s << "],\"warnings\":[";
        for (size_t i = 0; i < sim.warnings.size(); i++) s << (i ? "," : "") << "\"" << jsonEscape(sim.warnings[i]) << "\"";
        s << "]}\n";
        f << s.str();
    }
    if (!tmpl_path.empty()) {
        std::ifstream tf(tmpl_path);
        if (!tf) { err = "report template not found: " + tmpl_path; return false; }
        std::stringstream ss;
        ss << tf.rdbuf();
        std::string html = ss.str();
        const std::string marker = "/*__SIM_DATA__*/null";
        size_t pos = html.find(marker);
        if (pos == std::string::npos) { err = "report template has no data marker"; return false; }
        html.replace(pos, marker.size(), json);
        std::ofstream f(dir + "/report.html");
        f << html;
    }
    return true;
}
