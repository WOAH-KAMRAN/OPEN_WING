// Host-side tests. Navigation tests fly a simple kinematic fixed-wing model:
//   roll follows the command with a first-order lag, turn rate = g*tan(roll)/V,
//   optional constant wind. Positive roll = right bank = clockwise turn, which is
//   the same convention FBWA uses (stick right -> positive roll setpoint).
#include <Arduino.h>
#include <vector>

#include "navigation/nav_math.h"
#include "navigation/l1_controller.h"
#include "navigation/rtl.h"
#include "navigation/auto_mode.h"
#include "navigation/loiter.h"
#include "navigation/navigation.h"
#include "sensors/gps.h"
#include "io/ibus.h"
#include "io/rc_switches.h"
#include "navigation/mission_store.h"
#include "sensors/accel_cal.h"
#include <Preferences.h>
#include "control/altitude_controller.h"
#include "navigation/wind_estimator.h"

uint32_t g_sim_time_ms = 0;

int g_failures = 0;
int g_checks = 0;
void run_safety_tests();
#define CHECK(cond, ...)                                              \
    do {                                                              \
        g_checks++;                                                   \
        if (!(cond)) {                                                \
            g_failures++;                                             \
            printf("  FAIL %s:%d: %s | ", __FILE__, __LINE__, #cond); \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
        }                                                             \
    } while (0)

using nav_math::Vec2;

static const double LAT0 = 47.0, LON0 = 8.0;
static const float DT = 0.02f;  // 50 Hz nav loop, as in the firmware

struct Plane {
    float n, e;          // metres from (LAT0, LON0)
    float psi;           // air heading, rad
    float phi = 0.0f;    // roll, rad
    float V = 15.0f;     // airspeed
    float wind_n = 0.0f, wind_e = 0.0f;

    GPSData gps() const {
        GPSData g = {};
        nav_math::applyOffset(LAT0, LON0, Vec2{n, e}, g.latitude, g.longitude);
        float vn = V * cosf(psi) + wind_n, ve = V * sinf(psi) + wind_e;
        g.ground_speed = sqrtf(vn * vn + ve * ve);
        float crs = atan2f(ve, vn) * 180.0f / (float)M_PI;
        g.course = crs < 0 ? crs + 360.0f : crs;
        g.fix_quality = 1;
        g.satellites = 10;
        g.fix_valid = true;
        return g;
    }
    void step(float roll_cmd, float dt) {
        phi += (roll_cmd - phi) * (dt / 0.4f);
        psi += 9.80665f * tanf(phi) / V * dt;
        n += (V * cosf(psi) + wind_n) * dt;
        e += (V * sinf(psi) + wind_e) * dt;
        g_sim_time_ms += (uint32_t)(dt * 1000.0f + 0.5f);
    }
};

static void latlon(float n, float e, double &lat, double &lon) {
    nav_math::applyOffset(LAT0, LON0, Vec2{n, e}, lat, lon);
}

// ---------------------------------------------------------------------------
static void test_l1_signs() {
    printf("L1 sign convention\n");
    L1Controller l1;
    double bl, bo;
    latlon(2000, 0, bl, bo);  // target far north
    Plane p{0, 0, (float)M_PI / 2};  // heading east
    l1.update(p.gps(), LAT0, LON0, bl, bo, 15.0f, 90.0f, DT);
    CHECK(l1.getDesiredRoll() < -0.1f, "heading east, target north: expected left bank, got %.3f", l1.getDesiredRoll());

    Plane q{0, 0, -(float)M_PI / 2};  // heading west
    l1.reset();
    l1.update(q.gps(), LAT0, LON0, bl, bo, 15.0f, 270.0f, DT);
    CHECK(l1.getDesiredRoll() > 0.1f, "heading west, target north: expected right bank, got %.3f", l1.getDesiredRoll());

    // On a north track, 40 m east of it, heading north: must turn left (back to track).
    Plane r{100, 40, 0};
    l1.reset();
    l1.update(r.gps(), LAT0, LON0, bl, bo, 15.0f, 0.0f, DT);
    CHECK(l1.getDesiredRoll() < -0.02f, "right of track: expected left bank, got %.3f", l1.getDesiredRoll());
    CHECK(l1.getCrossTrackError() > 35.0f, "xtrack should be ~+40 (right), got %.1f", l1.getCrossTrackError());
}

static bool fly_to(Plane &p, double a_lat, double a_lon, float bn, float be, float tmax,
                   float *max_xtrack_late = nullptr) {
    L1Controller l1;
    double bl, bo;
    latlon(bn, be, bl, bo);
    float t = 0, worst = 0;
    while (t < tmax) {
        GPSData g = p.gps();
        l1.update(g, a_lat, a_lon, bl, bo, g.ground_speed, g.course, DT);
        if (l1.isWaypointReached()) {
            if (max_xtrack_late) *max_xtrack_late = worst;
            return true;
        }
        if (t > 40.0f) worst = fmaxf(worst, fabsf(l1.getCrossTrackError()));
        p.step(l1.getDesiredRoll(), DT);
        t += DT;
    }
    if (max_xtrack_late) *max_xtrack_late = worst;
    return false;
}

static void test_waypoint_capture() {
    printf("Waypoint capture / track following\n");
    {
        Plane p{0, 100, (float)M_PI / 2};  // 100 m east of track, heading further east
        float xt = 0;
        bool ok = fly_to(p, LAT0, LON0, 1500, 0, 200, &xt);
        CHECK(ok, "did not reach waypoint when starting off-track heading away");
        CHECK(xt < 5.0f, "track not held after capture: max |xtrack| %.1f m", xt);
    }
    {
        Plane p{0, 0, (float)M_PI};  // at A heading south, waypoint north
        bool ok = fly_to(p, LAT0, LON0, 800, 0, 200);
        CHECK(ok, "did not turn around to reach waypoint behind");
    }
    {
        Plane p{0, -50, 0};  // west of track, heading north, 6 m/s crosswind from the west
        p.wind_e = 6.0f;
        float xt = 0;
        bool ok = fly_to(p, LAT0, LON0, 2000, 0, 300, &xt);
        CHECK(ok, "did not reach waypoint in crosswind");
        CHECK(xt < 8.0f, "crosswind track error too large: %.1f m", xt);
    }
    {
        // Miss the acceptance radius: should still sequence via the finish line.
        L1Controller l1;
        double bl, bo;
        latlon(500, 0, bl, bo);
        Plane far{0, 80, 0};
        bool reached = false;
        for (int i = 0; i < 3000 && !reached; i++) {
            GPSData g = far.gps();
            l1.update(g, LAT0, LON0, bl, bo, g.ground_speed, g.course, DT);
            reached = l1.isWaypointReached();
            far.step(0.0f, DT);  // fly straight, ignoring commands, passing 80 m abeam
        }
        CHECK(reached, "waypoint passed abeam was never marked reached");
    }
}

static void loiter_stats(Plane p, int dir, float radius, float tsim, float &mean_err, float &max_err, float &mean_tangent) {
    LoiterMode lm;
    lm.enter(LAT0, LON0, 50.0f, radius, dir);
    float t = 0, sum = 0, sum_tan = 0;
    int n = 0;
    max_err = 0;
    while (t < tsim) {
        GPSData g = p.gps();
        lm.update(g, g.ground_speed, g.course);
        p.step(lm.getDesiredRoll(), DT);
        t += DT;
        if (t > tsim - 90.0f) {
            float r = sqrtf(p.n * p.n + p.e * p.e);
            float err = fabsf(r - radius);
            sum += err;
            max_err = fmaxf(max_err, err);
            Vec2 pu = {p.n / r, p.e / r};
            Vec2 v = {cosf(p.psi), sinf(p.psi)};
            sum_tan += nav_math::cross(pu, v);  // + = clockwise
            n++;
        }
    }
    mean_err = sum / n;
    mean_tangent = sum_tan / n;
}

static void test_loiter() {
    printf("Loiter\n");
    float mean, mx, tan;
    loiter_stats(Plane{0, 400, 0}, 1, 60.0f, 240, mean, mx, tan);
    CHECK(mean < 3.0f, "CW loiter mean radius error %.1f m", mean);
    CHECK(tan > 0.8f, "CW loiter should circle clockwise (tangent %.2f)", tan);

    loiter_stats(Plane{-300, 0, (float)M_PI / 2}, -1, 60.0f, 240, mean, mx, tan);
    CHECK(mean < 3.0f, "CCW loiter mean radius error %.1f m", mean);
    CHECK(tan < -0.8f, "CCW loiter should circle counter-clockwise (tangent %.2f)", tan);

    Plane w{0, 0, 0};  // start at the center
    w.wind_n = 5.0f;
    loiter_stats(w, 1, 80.0f, 300, mean, mx, tan);
    CHECK(mean < 12.0f, "loiter in 5 m/s wind: mean radius error %.1f m", mean);
}

static void test_rtl() {
    printf("RTL\n");
    RTLMode rtl;
    Plane p{900, -700, (float)M_PI / 4};  // NE heading, home is south-east of it
    rtl.enter(p.gps(), 20.0f, LAT0, LON0);
    CHECK(rtl.getTargetAltitude() == RTL_ALT_DEFAULT_M, "return alt should be default when lower, got %.1f", rtl.getTargetAltitude());
    float t = 0;
    while (t < 400) {
        GPSData g = p.gps();
        rtl.update(g, 50.0f, g.ground_speed, g.course, DT);
        p.step(rtl.getDesiredRoll(), DT);
        t += DT;
    }
    float r = sqrtf(p.n * p.n + p.e * p.e);
    CHECK(rtl.getState() == RTL_DESCEND, "RTL should end loitering at the final altitude, state %d", rtl.getState());
    CHECK(fabsf(r - RTL_LOITER_RADIUS_M) < 10.0f, "RTL should circle home at loiter radius, r=%.1f", r);
    CHECK(rtl.getTargetAltitude() >= RTL_ALT_MIN_M, "RTL must never target below RTL_ALT_MIN_M (%.1f)", rtl.getTargetAltitude());

    RTLMode high;
    Plane h{500, 500, 0};
    high.enter(h.gps(), 120.0f, LAT0, LON0);
    CHECK(high.getTargetAltitude() == 120.0f, "RTL from above default should keep current alt, got %.1f", high.getTargetAltitude());
}

static void test_auto_mission() {
    printf("AUTO mission\n");
    Navigation nav;
    float pts[4][2] = {{600, 0}, {600, 600}, {0, 600}, {0, 0}};
    for (auto &pt : pts) {
        double la, lo;
        latlon(pt[0], pt[1], la, lo);
        CHECK(nav.addWaypoint(la, lo, 60.0f), "addWaypoint failed");
    }
    AutoMode am;
    am.setNavigation(&nav);
    Plane p{-100, -50, 0};
    am.enter(p.gps(), 30.0f);
    float t = 0;
    while (t < 600 && !am.isMissionComplete()) {
        GPSData g = p.gps();
        am.update(g, 30.0f, g.ground_speed, g.course, DT);
        p.step(am.getDesiredRoll(), DT);
        t += DT;
    }
    CHECK(am.isMissionComplete(), "square mission not completed (at wp %d)", nav.getCurrentIndex());
    CHECK(am.getTargetAltitude() > 0.0f, "target altitude should follow waypoints");
    CHECK(!nav.addWaypoint(91.0, 0.0, 10.0f), "invalid latitude should be rejected");
}

// ---------------------------------------------------------------------------
static void nmea(char *out, const char *body) {
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
    sprintf(out, "$%s*%02X", body, cs);
}

static void test_gps_parser() {
    printf("NMEA parser\n");
    GPS gps;
    char s[128];

    nmea(s, "GNGGA,123519.00,4807.0381,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,,");
    CHECK(gps.parseSentence(s), "GNGGA (multi-GNSS talker) rejected");
    GPSData d = gps.getData();
    CHECK(d.fix_valid && d.fix_quality == 1 && d.satellites == 8, "GGA fix fields wrong q=%d sats=%d", d.fix_quality, d.satellites);
    CHECK(fabs(d.latitude - 48.1173016) < 1e-6 && fabs(d.longitude - 11.5166667) < 1e-6,
          "GGA position wrong %.7f %.7f", d.latitude, d.longitude);
    CHECK(fabsf(d.altitude - 545.4f) < 0.01f, "GGA altitude wrong %.2f", d.altitude);

    nmea(s, "GNRMC,123520.00,A,4807.0400,N,01131.0100,E,10.0,084.4,230394,,,A");
    CHECK(gps.parseSentence(s), "GNRMC rejected");
    d = gps.getData();
    CHECK(fabsf(d.ground_speed - 5.14444f) < 0.01f && fabsf(d.course - 84.4f) < 0.01f,
          "RMC speed/course wrong %.3f %.1f", d.ground_speed, d.course);

    // Stationary: empty course field must not shift the date into the course.
    nmea(s, "GNRMC,123521.00,A,4807.0400,N,01131.0100,E,0.02,,230394,,,A");
    CHECK(gps.parseSentence(s), "RMC with empty course rejected");
    CHECK(fabsf(gps.getData().course - 84.4f) < 0.01f, "empty course should keep last value, got %.1f", gps.getData().course);

    // No fix: all empty fields. Must not produce a fix or garbage position.
    nmea(s, "GPGGA,123522.00,,,,,0,00,99.99,,,,,,");
    CHECK(gps.parseSentence(s), "no-fix GGA should still parse");
    d = gps.getData();
    CHECK(!d.fix_valid && d.fix_quality == 0, "no-fix GGA reported a fix");
    CHECK(fabs(d.latitude - 48.1173333) < 1e-5, "no-fix GGA changed the position to %.7f", d.latitude);

    nmea(s, "GPRMC,123523.00,V,,,,,,,230394,,,N");
    CHECK(gps.parseSentence(s), "void RMC should parse");
    CHECK(!gps.getData().fix_valid, "void RMC must clear fix_valid");

    nmea(s, "GNGGA,123519.00,4807.0381,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,,");
    s[strlen(s) - 1] = (s[strlen(s) - 1] == '0') ? '1' : '0';
    CHECK(!gps.parseSentence(s), "bad checksum accepted");

    nmea(s, "GNGGA,123519.00,3352.0000,S,15112.0000,W,6,08,0.9,10.0,M,0,M,,");
    gps.parseSentence(s);
    CHECK(!gps.getData().fix_valid, "quality 6 (dead-reckoning estimate) must not count as a fix");
}

// Fake GPS module on the other end of the UART: talks NMEA at its own baud and rate,
// optionally understands UBX (CFG-PRT / CFG-VALSET baud, CFG-RATE) and ACKs.
struct FakeGpsModule {
    uint32_t baud = 9600;
    int rate_hz = 1;
    bool ublox = true;
    bool m10 = false;          // only VALSET (NAKs legacy CFG)
    uint32_t next_ms = 0;
    std::vector<uint8_t> out;  // bytes to the FC
    size_t parsed = 0;
    int ubx_frames = 0;

    void sendAck(bool ack, uint8_t cls, uint8_t id) {
        uint8_t p[2] = {cls, id}, f[16];
        size_t n = GPS::buildUbx(0x05, ack ? 0x01 : 0x00, p, 2, f, sizeof f);
        out.insert(out.end(), f, f + n);
    }
    void handleFrame(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len) {
        ubx_frames++;
        if (!ublox || cls != 0x06) return;
        auto u32 = [](const uint8_t *q) { return (uint32_t)q[0] | q[1] << 8 | q[2] << 16 | (uint32_t)q[3] << 24; };
        if (id == 0x8A) {  // VALSET
            for (uint16_t i = 4; i + 4 < len;) {
                uint32_t key = u32(pl + i);
                int size = (key >> 28) & 7;  // 1: bit, 2: 1 byte, 3: 2 bytes, 4: 4 bytes
                int nb = size == 4 ? 4 : size == 3 ? 2 : 1;
                uint32_t v = nb == 4 ? u32(pl + i + 4) : nb == 2 ? (pl[i + 4] | pl[i + 5] << 8) : pl[i + 4];
                if (m10 && key == 0x40520001) baud = v;
                if (m10 && key == 0x30210001) rate_hz = 1000 / v;
                i += 4 + nb;
            }
            sendAck(m10, cls, id);
            return;
        }
        if (m10) { sendAck(false, cls, id); return; }
        if (id == 0x00 && len == 20) { sendAck(true, cls, id); baud = u32(pl + 8); }
        else if (id == 0x08 && len == 6) { rate_hz = 1000 / (pl[0] | pl[1] << 8); sendAck(true, cls, id); }
        else sendAck(true, cls, id);
    }
    // Consume what the FC wrote (only if the FC's baud matches ours).
    void rx(uint32_t fc_baud) {
        std::vector<uint8_t> &tx = uart_stub_tx();
        if (fc_baud != baud) { tx.clear(); return; }
        size_t i = 0;
        while (i + 8 <= tx.size()) {
            if (tx[i] != 0xB5 || tx[i + 1] != 0x62) { i++; continue; }
            uint16_t len = tx[i + 4] | tx[i + 5] << 8;
            if (i + 8 + len > tx.size()) break;
            handleFrame(tx[i + 2], tx[i + 3], &tx[i + 6], len);
            i += 8 + len;
        }
        tx.clear();
    }
    void tick(uint32_t now) {
        if (now < next_ms) return;
        next_ms = now + 1000 / rate_hz;
        char s[128];
        nmea(s, "GNRMC,123520.00,A,4807.0400,N,01131.0100,E,10.0,084.4,230394,,,A");
        out.insert(out.end(), s, s + strlen(s)); out.push_back('\r'); out.push_back('\n');
        nmea(s, "GNGGA,123519.00,4807.0381,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,,");
        out.insert(out.end(), s, s + strlen(s)); out.push_back('\r'); out.push_back('\n');
    }
};

// Runs FC driver + module for `ms` in 10 ms steps.
static void run_gps(GPS &gps, FakeGpsModule &m, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10) {
        g_sim_time_ms += 10;
        m.rx(gps.baud());
        m.tick(g_sim_time_ms);
        if (!m.out.empty()) {
            if (gps.baud() == m.baud) gps.processBytes(m.out.data(), m.out.size(), g_sim_time_ms);
            m.out.clear();
        }
        gps.update();
    }
}

static void test_gps_link() {
    printf("GPS baud detection and u-blox config\n");
    {   // u-blox M8 at its 9600 / 1 Hz default -> 115200, 5 Hz
        uart_stub_tx().clear();
        GPS gps;
        gps.begin(GPS_TYPE_UBLOX, 5);
        FakeGpsModule m;
        run_gps(gps, m, 8000);
        CHECK(gps.linkState() == GpsLinkState::RUNNING, "M8: state %s", gps.linkStateName());
        CHECK(gps.baud() == 115200 && m.baud == 115200, "M8: baud fc %u module %u", (unsigned)gps.baud(), (unsigned)m.baud);
        CHECK(m.rate_hz == 5 && gps.configAcked(), "M8: module rate %d acked %d", m.rate_hz, gps.configAcked());
        CHECK(fabsf(gps.measuredRateHz() - 5.0f) < 0.6f, "M8: measured %.2f Hz", gps.measuredRateHz());
        CHECK(gps.hasFix(), "M8: no fix after config");

        // Module loses power and comes back at its defaults: FC must find it and configure again.
        m.baud = 9600; m.rate_hz = 1;
        run_gps(gps, m, 15000);
        CHECK(gps.linkState() == GpsLinkState::RUNNING && gps.baud() == 115200 && m.rate_hz == 5,
              "M8 after reset: state %s baud %u rate %d", gps.linkStateName(), (unsigned)gps.baud(), m.rate_hz);
    }
    {   // M10: only VALSET
        uart_stub_tx().clear();
        GPS gps;
        gps.begin(GPS_TYPE_UBLOX, 10);
        FakeGpsModule m;
        m.m10 = true;
        run_gps(gps, m, 8000);
        CHECK(gps.linkState() == GpsLinkState::RUNNING && gps.baud() == 115200 && m.rate_hz == 10 && gps.configAcked(),
              "M10: state %s baud %u rate %d", gps.linkStateName(), (unsigned)gps.baud(), m.rate_hz);
    }
    {   // NMEA-only module at 38400: found, config attempts give up, runs at 38400.
        uart_stub_tx().clear();
        GPS gps;
        gps.begin(GPS_TYPE_UBLOX, 5);
        FakeGpsModule m;
        m.ublox = false;
        m.baud = 38400;
        run_gps(gps, m, 40000);
        CHECK(gps.linkState() == GpsLinkState::RUNNING && gps.baud() == 38400 && !gps.configAcked(),
              "NMEA@38400: state %s baud %u", gps.linkStateName(), (unsigned)gps.baud());
        CHECK(gps.hasFix(), "NMEA@38400: no fix");
    }
    {   // GPS_TYPE 0: detect only, never write to the module.
        uart_stub_tx().clear();
        GPS gps;
        gps.begin(GPS_TYPE_NMEA, 5);
        FakeGpsModule m;
        m.baud = 57600;
        run_gps(gps, m, 10000);
        CHECK(gps.linkState() == GpsLinkState::RUNNING && gps.baud() == 57600 && m.ubx_frames == 0,
              "type 0: state %s baud %u frames %d", gps.linkStateName(), (unsigned)gps.baud(), m.ubx_frames);
    }
}

static void test_rc_switches() {
    printf("RC mode / RTL switches\n");
    CHECK(modeSwitchBand(1000) == 0 && modeSwitchBand(1230) == 0 && modeSwitchBand(1231) == 1 &&
          modeSwitchBand(1500) == 3 && modeSwitchBand(1749) == 4 && modeSwitchBand(1750) == 5 &&
          modeSwitchBand(2000) == 5, "band limits");

    uint16_t ch[14];
    for (auto &c : ch) c = 1500;
    RcSwitches sw;
    RcSwitchConfig cfg;   // defaults: MANUAL FBWA FBWA STABILIZE STABILIZE FBWA
    sw.configure(cfg);
    FlightMode m = MANUAL;

    // Defaults keep the old mapping of a 3-position switch.
    ch[5] = 1000; CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == MANUAL, "1000 -> MANUAL (%d)", m);
    ch[5] = 1500; CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == STABILIZE, "1500 -> STABILIZE (%d)", m);
    ch[5] = 2000; CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == FBWA, "2000 -> FBWA (%d)", m);
    CHECK(sw.update(ch, &m) == RcSwitches::Event::NONE, "no change -> no event (edge triggered)");
    ch[5] = 1300; CHECK(sw.update(ch, &m) == RcSwitches::Event::NONE, "band change with the same mode -> no event");
    sw.invalidate(); CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == FBWA, "invalidate re-applies");

    // RTL / LOITER / AUTO on the switch.
    cfg.band_mode[0] = 11; cfg.band_mode[3] = 12; cfg.band_mode[5] = 10;
    sw.configure(cfg);
    ch[5] = 1000; CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == RTL, "FLTMODE1=11 -> RTL (%d)", m);
    ch[5] = 1500; CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == LOITER, "FLTMODE4=12 -> LOITER (%d)", m);
    ch[5] = 2000; CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == AUTO, "FLTMODE6=10 -> AUTO (%d)", m);
    cfg.band_mode[5] = 7;  // not a supported ArduPlane mode -> MANUAL
    sw.configure(cfg);
    CHECK(sw.update(ch, &m) == RcSwitches::Event::MODE && m == MANUAL, "unsupported mode number -> MANUAL (%d)", m);

    // Dedicated RTL switch on channel 7 with hysteresis.
    RcSwitches r;
    RcSwitchConfig rc;
    rc.rtl_ch = 7;
    r.configure(rc);
    ch[5] = 1400; ch[6] = 1000;
    CHECK(r.update(ch, &m) == RcSwitches::Event::MODE && m == FBWA, "mode switch works with RTL switch off");
    ch[6] = 1900; CHECK(r.update(ch, &m) == RcSwitches::Event::RTL_ON && m == RTL, "RTL switch on");
    ch[5] = 1000; CHECK(r.update(ch, &m) == RcSwitches::Event::NONE, "mode switch ignored while RTL switch on");
    ch[6] = 1500; CHECK(r.update(ch, &m) == RcSwitches::Event::NONE && r.rtlSwitchOn(), "hysteresis: 1500 keeps RTL");
    ch[6] = 1100; CHECK(r.update(ch, &m) == RcSwitches::Event::RTL_OFF && m == MANUAL, "RTL off -> mode switch position (%d)", m);
    CHECK(r.update(ch, &m) == RcSwitches::Event::NONE, "no repeat after RTL off");
    // Switch already on at power-up / after a config change: RTL requested once.
    RcSwitches r2; r2.configure(rc); ch[6] = 2000;
    CHECK(r2.update(ch, &m) == RcSwitches::Event::RTL_ON, "RTL switch on at start");
}

static void test_mission_store() {
    printf("Mission store (NVS)\n");
    Waypoint w[MAX_WAYPOINTS], r[MAX_WAYPOINTS];
    for (int i = 0; i < 4; i++) w[i] = {47.39 + i * 0.001, 8.54 - i * 0.002, 50.0f + i, false};
    CHECK(mission_store::save(w, 4), "save failed");
    int n = mission_store::load(r, MAX_WAYPOINTS);
    CHECK(n == 4, "loaded %d", n);
    bool same = true;
    for (int i = 0; i < 4; i++) same &= r[i].latitude == w[i].latitude && r[i].longitude == w[i].longitude && r[i].altitude == w[i].altitude;
    CHECK(same, "round trip changed a waypoint");
    CHECK(mission_store::load(r, 2) == 2, "max_n not honoured");

    // Corrupt one byte: nothing must be loaded.
    host_nvs()["mission"][20] ^= 0x40;
    CHECK(mission_store::load(r, MAX_WAYPOINTS) == 0, "corrupted mission accepted");

    CHECK(mission_store::save(w, 0), "save empty failed");
    CHECK(mission_store::load(r, MAX_WAYPOINTS) == 0, "cleared mission loaded waypoints");
    CHECK(!mission_store::save(w, MAX_WAYPOINTS + 1), "oversized mission saved");
}

static void test_accel_cal() {
    printf("Accelerometer six-position calibration\n");
    // Sensor with offset (0.05, -0.08, 0.12) g and scale error (+3 %, -2 %, +4 %).
    const float off[3] = {0.05f, -0.08f, 0.12f}, gain[3] = {1.03f, 0.98f, 1.04f};
    auto raw = [&](float gx, float gy, float gz, float out[3]) {
        const float g[3] = {gx, gy, gz};
        for (int i = 0; i < 3; i++) out[i] = g[i] * gain[i] + off[i];
    };
    const float faces[6][3] = {{0, 0, -1}, {0, 0, 1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}};
    AccelCal cal;
    uint32_t t = 0;
    cal.start(50.0f, t);
    unsigned seed = 1;
    auto noise = [&]() { seed = seed * 1103515245u + 12345u; return ((seed >> 16) % 1000 / 1000.0f - 0.5f) * 0.004f; };
    for (int f = 0; f < 6; f++) {
        // Carried to the face: moving samples first (must not be captured), then 3 s still,
        // slightly tilted (5 deg) as on a real bench.
        float a[3];
        for (int k = 0; k < 40; k++, t += 20) {
            raw(faces[f][0] + 0.3f * sinf(k * 0.7f), faces[f][1] + 0.2f, faces[f][2] * 0.9f, a);
            cal.add(a[0], a[1], a[2], t);
        }
        float tilt = 0.087f;
        for (int k = 0; k < 150; k++, t += 20) {
            float gx = faces[f][0] * cosf(tilt) + (faces[f][0] == 0 ? sinf(tilt) * 0.5f : 0);
            float gy = faces[f][1] * cosf(tilt);
            float gz = faces[f][2] * cosf(tilt) + (faces[f][2] == 0 ? sinf(tilt) * 0.5f : 0);
            raw(gx + noise(), gy + noise(), gz + noise(), a);
            cal.add(a[0], a[1], a[2], t);
        }
        CHECK(cal.capturedCount() == f + 1 || cal.state() == AccelCal::State::DONE,
              "face %d not captured (count %d)", f, cal.capturedCount());
    }
    CHECK(cal.state() == AccelCal::State::DONE, "state %d (%s)", (int)cal.state(), cal.failReason());
    for (int i = 0; i < 3; i++) {
        // A tilted face shrinks the gravity component a little (cos 5 deg): scale error < 0.5 %.
        CHECK(fabsf(cal.offset(i) - off[i]) < 0.01f, "axis %d offset %.4f want %.4f", i, cal.offset(i), off[i]);
        CHECK(fabsf(cal.scale(i) - 1.0f / gain[i]) < 0.006f, "axis %d scale %.4f want %.4f", i, cal.scale(i), 1.0f / gain[i]);
    }

    // Moving all the time: nothing captured, times out.
    AccelCal c2;
    c2.start(50.0f, 0);
    float a[3];
    for (uint32_t k = 0; k < 10000; k++) {
        raw(0.05f * sinf(k * 0.9f), 0.04f * cosf(k * 1.3f), -1.0f + 0.06f * sinf(k * 0.37f), a);
        c2.add(a[0], a[1], a[2], k * 20);
    }
    CHECK(c2.capturedCount() == 0 && c2.state() == AccelCal::State::FAILED, "moving: captured %d state %d",
          c2.capturedCount(), (int)c2.state());
}

static void make_ibus(uint8_t *f, const uint16_t ch[14]) {
    f[0] = 0x20;
    f[1] = 0x40;
    for (int i = 0; i < 14; i++) {
        f[2 + 2 * i] = ch[i] & 0xFF;
        f[3 + 2 * i] = ch[i] >> 8;
    }
    uint16_t sum = 0;
    for (int i = 0; i < 30; i++) sum += f[i];
    uint16_t cs = 0xFFFF - sum;
    f[30] = cs & 0xFF;
    f[31] = cs >> 8;
}

static void test_ibus() {
    printf("IBUS\n");
    uint16_t ch[14];
    for (int i = 0; i < 14; i++) ch[i] = 1500;
    ch[2] = 1000;
    ch[0] = 1734;
    uint8_t f[32];
    make_ibus(f, ch);
    CHECK(IBUS::frameValid(f), "valid IBUS frame rejected");
    IBUSData d = {};
    IBUS::decodeFrame(f, d);
    CHECK(d.channels[0] == 1734 && d.channels[2] == 1000, "IBUS decode wrong %d %d", d.channels[0], d.channels[2]);
    CHECK(!d.failsafe, "normal frame flagged failsafe");

    f[5] ^= 0x01;
    CHECK(!IBUS::frameValid(f), "corrupted IBUS frame accepted");

    ch[2] = 900;  // receiver failsafe throttle
    make_ibus(f, ch);
    IBUS::decodeFrame(f, d);
    CHECK(d.failsafe, "throttle below RC_FS_THROTTLE_US should flag failsafe");

    IBUS rx;
    CHECK(rx.isFailsafe(), "IBUS with no frames ever received must report failsafe");
}

static void test_altitude_controller() {
    printf("Altitude controller\n");
    AltitudeController ac;
    ac.update(100.0f, 50.0f, 0.0f, DT);
    CHECK(ac.getDesiredPitch() > 0.05f && ac.getDesiredThrottle() > NAV_CRUISE_THROTTLE,
          "below target: pitch %.3f thr %.2f", ac.getDesiredPitch(), ac.getDesiredThrottle());
    CHECK(ac.getDesiredPitch() <= NAV_PITCH_MAX_RAD, "pitch above limit");
    ac.reset();
    ac.update(30.0f, 80.0f, 0.0f, DT);
    CHECK(ac.getDesiredPitch() < -0.05f && ac.getDesiredThrottle() < NAV_CRUISE_THROTTLE,
          "above target: pitch %.3f thr %.2f", ac.getDesiredPitch(), ac.getDesiredThrottle());
    CHECK(ac.getDesiredPitch() >= NAV_PITCH_MIN_RAD && ac.getDesiredThrottle() >= NAV_THR_MIN, "limits violated");

    // Closed loop on a point-mass: vs = V*sin(pitch) (lagged)
    ac.reset();
    float alt = 20.0f, vs = 0.0f;
    for (int i = 0; i < 50 * 60; i++) {
        ac.update(50.0f, alt, vs, DT);
        float vs_cmd = NAV_CRUISE_SPEED_MS * sinf(ac.getDesiredPitch());
        vs += (vs_cmd - vs) * (DT / 1.0f);
        alt += vs * DT;
    }
    CHECK(fabsf(alt - 50.0f) < 1.5f, "altitude hold did not converge: %.2f m", alt);
}

static void test_pwm_math() {
    printf("PWM duty math\n");
    // Same expression as PWMOutput::writeMicroseconds.
    const uint32_t max_duty = (1UL << 16) - 1, freq = 50;
    for (uint32_t us : {1000u, 1500u, 2000u}) {
        uint64_t duty = ((uint64_t)us * freq * max_duty) / 1000000ULL;
        double expected = us / 20000.0 * max_duty;
        CHECK(fabs((double)duty - expected) < 1.0, "%u us -> duty %llu, expected %.0f", us,
              (unsigned long long)duty, expected);
    }
}


// Wind / airspeed from GPS velocity only: circle in wind, airspeed varying, GPS noise.
static void test_wind_estimator() {
    printf("wind estimator\n");
    unsigned seed = 1;
    auto noise = [&]() {  // ~N(0, 0.3) from a sum of uniforms
        float s = 0;
        for (int i = 0; i < 6; i++) { seed = seed * 1103515245u + 12345u; s += (float)((seed >> 8) & 0xFFFF) / 65536.0f - 0.5f; }
        return s * 0.42f;
    };
    struct Case { float wn, we, tas; };
    const Case cases[] = {{0, 5, 14}, {-6, -3, 16}, {0, 0, 13}};
    for (const Case &c : cases) {
        WindEstimator w;
        float psi = 0.3f, t = 0;
        // 20 s straight: course never changes, so the wind is not observable yet
        for (int i = 0; i < 100; i++, t += 0.2f) {
            float V = c.tas + 0.8f * sinf(t * 0.3f);
            float vn = V * cosf(psi) + c.wn, ve = V * sinf(psi) + c.we;
            w.update(sqrtf(vn * vn + ve * ve) + noise(), atan2f(ve, vn) * 57.29578f, 0.2f);
        }
        CHECK(!w.valid(), "straight flight must not validate (wind %.1f %.1f)", w.windN(), w.windE());
        CHECK(w.airspeedOr(-1.0f) == -1.0f, "fallback used while not valid");
        // two full circles at 0.3 rad/s
        for (int i = 0; i < 210; i++, t += 0.2f) {
            psi += 0.3f * 0.2f;
            float V = c.tas + 0.8f * sinf(t * 0.3f);
            float vn = V * cosf(psi) + c.wn, ve = V * sinf(psi) + c.we;
            w.update(sqrtf(vn * vn + ve * ve) + noise(), atan2f(ve, vn) * 57.29578f, 0.2f);
        }
        float V = c.tas + 0.8f * sinf((t - 0.2f) * 0.3f);
        CHECK(w.valid(), "valid after circling (wind %.1f %.1f)", w.windN(), w.windE());
        CHECK(fabsf(w.windN() - c.wn) < 1.0f && fabsf(w.windE() - c.we) < 1.0f,
              "wind %.2f %.2f, true %.1f %.1f", w.windN(), w.windE(), c.wn, c.we);
        CHECK(fabsf(w.airspeed() - V) < 1.0f, "airspeed %.2f, true %.2f", w.airspeed(), V);
    }
    // the ground and the launch run are ignored
    WindEstimator w;
    for (int i = 0; i < 50; i++) w.update(2.0f, (float)(i * 7), 0.2f);
    CHECK(!w.valid() && w.windN() == 0.0f && w.windE() == 0.0f, "slow samples ignored");
}

// Turn anticipation: the lead distance matches the geometry, and a square mission in wind
// overshoots the next leg far less than switching at the acceptance radius.
static void test_turn_anticipation() {
    printf("turn anticipation\n");
    // Calm, 90 deg right turn at 15 m/s: lead = turn radius at 80% of the bank limit.
    {
        L1Controller l1;
        double alat, alon, blat, blon, clat, clon;
        latlon(0, 0, alat, alon); latlon(400, 0, blat, blon); latlon(400, 400, clat, clon);
        Plane p{100, 0, 0.0f};
        l1.setNextWaypoint(clat, clon);
        l1.update(p.gps(), alat, alon, blat, blon, 15.0f, 0.0f, DT);
        float R = 15.0f * 15.0f / (9.80665f * tanf(0.8f * NAV_MAX_ROLL_RAD));
        CHECK(fabsf(l1.getTurnLead() - R) < 0.5f, "lead %.1f, expected R %.1f", l1.getTurnLead(), R);
        // 45 deg turn: R tan(22.5 deg)
        latlon(800, 400, clat, clon);
        l1.setNextWaypoint(clat, clon);
        l1.update(p.gps(), alat, alon, blat, blon, 15.0f, 0.0f, DT);
        CHECK(fabsf(l1.getTurnLead() - R * tanf(0.3927f)) < 0.5f, "45 deg lead %.1f", l1.getTurnLead());
        // Turning off a downwind leg needs more room than in calm air (the air drifts on).
        latlon(400, 400, clat, clon);
        l1.setNextWaypoint(clat, clon);
        l1.setWind(true, 6.0f, 0.0f, 15.0f);  // wind blowing north, along the first leg
        l1.update(p.gps(), alat, alon, blat, blon, 21.0f, 0.0f, DT);
        CHECK(l1.getTurnLead() > R + 15.0f, "downwind lead %.1f vs calm %.1f", l1.getTurnLead(), R);
    }
    // Square mission in wind with the kinematic plane: worst overshoot past each new leg.
    auto fly = [](bool anticipate) {
        Navigation nav;
        double lat, lon;
        const float pts[4][2] = {{300, 0}, {300, 300}, {0, 300}, {0, 0}};
        for (auto &q : pts) { latlon(q[0], q[1], lat, lon); nav.addWaypoint(lat, lon, 60); }
        L1Controller l1;
        Plane p{-100, 0, 0.0f};
        p.wind_e = 5.0f;
        double plat, plon;
        latlon(p.n, p.e, plat, plon);
        float worst = 0;
        int legs = 0;
        for (int i = 0; i < 20000 && nav.hasMoreWaypoints(); i++) {
            GPSData g = p.gps();
            uint8_t idx = nav.getCurrentIndex();
            Waypoint wp = nav.getCurrentWaypoint();
            if (anticipate && idx + 1 < nav.getNumWaypoints()) {
                Waypoint nw = nav.getWaypoint(idx + 1);
                l1.setNextWaypoint(nw.latitude, nw.longitude);
                l1.setWind(true, p.wind_n, p.wind_e, p.V);
            }
            l1.update(g, plat, plon, wp.latitude, wp.longitude, g.ground_speed, g.course, DT);
            if (l1.isWaypointReached()) { plat = wp.latitude; plon = wp.longitude; nav.setWaypointReached(); l1.reset(); legs++; continue; }
            // overshoot = distance beyond the leg line on the outside (left of track, all turns are right)
            if (idx >= 1) worst = fmaxf(worst, -l1.getCrossTrackError());
            p.step(l1.getDesiredRoll(), DT);
        }
        return worst;
    };
    float late = fly(false), early = fly(true);
    CHECK(early < 0.5f * late, "overshoot with anticipation %.1f m, without %.1f m", early, late);
    printf("  square in 5 m/s wind: overshoot %.1f m -> %.1f m\n", late, early);
}

static void test_l1_tuning() {
    printf("L1 tuning (params)\n");
    double bl, bo;
    latlon(500, 0, bl, bo);
    // WP_RADIUS: 70 m short of the waypoint, on track.
    {
        Plane p{430, 0, 0};
        GPSData g = p.gps();
        L1Controller a, b;
        L1Tuning t;
        t.reached_radius = 80.0f;
        b.setTuning(t);
        a.update(g, LAT0, LON0, bl, bo, 15.0f, 0.0f, DT);
        b.update(g, LAT0, LON0, bl, bo, 15.0f, 0.0f, DT);
        CHECK(!a.isWaypointReached(), "default 30 m radius should not capture at 70 m");
        CHECK(b.isWaypointReached(), "80 m radius should capture at 70 m");
    }
    // ROLL_LIMIT_DEG: far off track heading away, the command saturates at the limit.
    {
        Plane p{0, 200, (float)M_PI / 2};
        GPSData g = p.gps();
        L1Controller l1;
        L1Tuning t;
        t.max_roll = 20.0f * (float)M_PI / 180.0f;
        l1.setTuning(t);
        l1.reset();  // tuning must survive reset (mode entry)
        l1.update(g, LAT0, LON0, bl, bo, g.ground_speed, g.course, DT);
        CHECK(fabsf(fabsf(l1.getDesiredRoll()) - t.max_roll) < 1e-4f, "roll %.3f, limit %.3f", l1.getDesiredRoll(), t.max_roll);
    }
    // NAVL1_PERIOD: a shorter period corrects the same small offset harder.
    {
        Plane p{100, 20, 0};
        GPSData g = p.gps();
        L1Controller slow, fast;
        L1Tuning t;
        t.period = 12.0f;
        fast.setTuning(t);
        slow.update(g, LAT0, LON0, bl, bo, g.ground_speed, g.course, DT);
        fast.update(g, LAT0, LON0, bl, bo, g.ground_speed, g.course, DT);
        CHECK(fabsf(fast.getDesiredRoll()) > 1.3f * fabsf(slow.getDesiredRoll()),
              "period 12 roll %.3f vs 17 roll %.3f", fast.getDesiredRoll(), slow.getDesiredRoll());
    }
    // WP_LOITER_RAD: LoiterMode uses the configured radius unless given one.
    {
        LoiterMode lm;
        lm.setDefaultRadius(100.0f);
        lm.enter(LAT0, LON0, 50.0f);
        CHECK(fabsf(lm.getRadius() - 100.0f) < 1e-3f, "loiter radius %.1f", lm.getRadius());
        lm.enter(LAT0, LON0, 50.0f, 70.0f);
        CHECK(fabsf(lm.getRadius() - 70.0f) < 1e-3f, "explicit loiter radius %.1f", lm.getRadius());
    }
}

int main() {
    test_l1_signs();
    test_waypoint_capture();
    test_loiter();
    test_rtl();
    test_auto_mission();
    test_gps_parser();
    test_gps_link();
    test_rc_switches();
    test_mission_store();
    test_accel_cal();
    test_ibus();
    test_altitude_controller();
    test_pwm_math();
    test_wind_estimator();
    test_turn_anticipation();
    test_l1_tuning();
    run_safety_tests();
    printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
