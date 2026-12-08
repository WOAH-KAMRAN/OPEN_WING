// Host tests for the Phase 0 safety work: battery monitor, gyro calibration stillness check,
// parameters, command router, RTL landing, and the MAVLink link (fake port + fake vehicle).
#include <Arduino.h>
#include <string>
#include <vector>
#include <mavlink/common/mavlink.h>
#include <Preferences.h>

#include "sensors/battery.h"
#include "sensors/gyro_cal.h"
#include "params/params.h"
#include "comms/command_router.h"
#include "comms/mavlink_link.h"
#include "navigation/rtl.h"
#include "system/log.h"
#include "system/vehicle.h"

extern int g_failures, g_checks;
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

HostSerial Serial;

// ---- Fake vehicle --------------------------------------------------------------------------
static VehicleSnapshot g_veh;
static std::vector<Waypoint> g_mission;
static bool g_refuse_mission = false;
static int g_reboots = 0;

namespace vehicle {
void snapshot(VehicleSnapshot &out) { out = g_veh; }
int missionCount() { return (int)g_mission.size(); }
bool missionGet(int i, Waypoint &out) {
    if (i < 0 || i >= (int)g_mission.size()) return false;
    out = g_mission[i];
    return true;
}
bool missionReplace(const Waypoint *wps, int n, const char **why) {
    if (g_refuse_mission) { *why = "switch out of AUTO first"; return false; }
    g_mission.assign(wps, wps + n);
    return true;
}
bool missionSetCurrent(int i) { if (i < 0 || i >= (int)g_mission.size()) return false; g_veh.wp_current = i; return true; }
void reboot() { g_reboots++; }
static int16_t g_mc[4] = {0, 0, 0, 0};
static int g_mc_count = 0;
void manualControl(int16_t x, int16_t y, int16_t z, int16_t r, uint16_t) {
    g_mc[0] = x; g_mc[1] = y; g_mc[2] = z; g_mc[3] = r;
    g_mc_count++;
}
}  // namespace vehicle

// ---- Battery -------------------------------------------------------------------------------
static void test_battery() {
    printf("Battery monitor\n");
    CHECK(BatteryMonitor::detectCells(12.6f) == 3, "3S full -> %d", BatteryMonitor::detectCells(12.6f));
    CHECK(BatteryMonitor::detectCells(11.1f) == 3, "3S nominal -> %d", BatteryMonitor::detectCells(11.1f));
    CHECK(BatteryMonitor::detectCells(16.8f) == 4, "4S full -> %d", BatteryMonitor::detectCells(16.8f));
    CHECK(BatteryMonitor::detectCells(13.6f) == 4, "4S low -> %d", BatteryMonitor::detectCells(13.6f));
    CHECK(BatteryMonitor::detectCells(8.4f) == 2, "2S full -> %d", BatteryMonitor::detectCells(8.4f));
    CHECK(BatteryMonitor::detectCells(0.3f) == 0, "nothing connected -> %d", BatteryMonitor::detectCells(0.3f));

    BatteryMonitor b;
    BatteryConfig c;  // 11:1 divider, voltage only, auto cells, 3.5 / 3.3 V
    b.configure(c);
    const float dt = 0.02f;
    for (int i = 0; i < 100; i++) b.update(12.4f / 11.0f, 0, dt, false);  // 2 s
    CHECK(b.cells() == 3, "cells detected %d", b.cells());
    CHECK(b.state() == BatteryState::BATT_OK, "state %d", (int)b.state());
    CHECK(fabsf(b.voltage() - 12.4f) < 0.05f, "voltage %.2f", b.voltage());

    // Short sag below LOW (motor burst) must not trigger
    for (int i = 0; i < 250; i++) b.update(10.2f / 11.0f, 0, dt, true);  // 5 s at 3.4 V/cell
    for (int i = 0; i < 250; i++) b.update(11.4f / 11.0f, 0, dt, true);
    CHECK(b.state() == BatteryState::BATT_OK, "5 s sag must not latch LOW, state %d", (int)b.state());

    // Sustained low: LOW within ~10 s plus filter lag, then latched even if voltage recovers
    int t_low = -1;
    for (int i = 0; i < 1500 && t_low < 0; i++) {
        b.update(10.3f / 11.0f, 0, dt, true);  // 3.43 V/cell
        if (b.state() == BatteryState::BATT_LOW) t_low = i;
    }
    CHECK(t_low > 0 && t_low * dt >= 10.0f && t_low * dt < 20.0f, "LOW after %.1f s", t_low * dt);
    for (int i = 0; i < 500; i++) b.update(11.4f / 11.0f, 0, dt, true);
    CHECK(b.state() == BatteryState::BATT_LOW, "LOW must stay latched while armed, state %d", (int)b.state());

    int t_crit = -1;
    for (int i = 0; i < 1500 && t_crit < 0; i++) {
        b.update(9.6f / 11.0f, 0, dt, true);  // 3.2 V/cell
        if (b.state() == BatteryState::BATT_CRITICAL) t_crit = i;
    }
    CHECK(t_crit > 0 && t_crit * dt >= 5.0f, "CRITICAL after %.1f s", t_crit * dt);

    // Wire falls off in flight: keep the last state, no new failsafe
    for (int i = 0; i < 200; i++) b.update(0.0f, 0, dt, true);
    CHECK(b.state() == BatteryState::BATT_CRITICAL, "0 V while armed keeps state, got %d", (int)b.state());

    BatteryMonitor none;
    none.configure(c);
    for (int i = 0; i < 200; i++) none.update(0.0f, 0, dt, false);
    CHECK(none.state() == BatteryState::BATT_NOT_PRESENT, "no pack -> NOT_PRESENT, got %d", (int)none.state());

    BatteryConfig off = c;
    off.monitor = 0;
    BatteryMonitor d;
    d.configure(off);
    d.update(1.0f, 0, dt, false);
    CHECK(d.state() == BatteryState::BATT_DISABLED, "monitor 0 -> DISABLED, got %d", (int)d.state());

    BatteryConfig vi = c;
    vi.monitor = 2;
    vi.a_per_v = 20.0f;
    vi.a_offset_v = 0.1f;
    BatteryMonitor m;
    m.configure(vi);
    for (int i = 0; i < 3600 * 50 / 60; i++) m.update(12.0f / 11.0f, 0.6f, dt, true);  // 10 A for 60 s
    CHECK(fabsf(m.current() - 10.0f) < 0.01f, "current %.2f A", m.current());
    CHECK(fabsf(m.consumedMah() - 166.7f) < 2.0f, "consumed %.1f mAh", m.consumedMah());
}

// ---- Gyro calibration ------------------------------------------------------------------------
static void test_gyro_cal() {
    printf("Gyro calibration stillness check\n");
    GyroCalAccumulator still, moving;
    uint32_t seed = 1;
    auto noise = [&]() { seed = seed * 1103515245u + 12345u; return (int)((seed >> 16) % 7) - 3; };
    for (int i = 0; i < 1000; i++) still.add(40 + noise(), -12 + noise(), 3 + noise());
    // 1000 deg/s range: 32.8 LSB/(deg/s). Limit 0.6 deg/s rms.
    float lim = 0.6f * 32.8f;
    CHECK(still.still(lim), "still sensor rejected, std %.1f LSB", still.maxStd());
    CHECK(fabsf(still.mean(0) - 40) < 0.5f && fabsf(still.mean(1) + 12) < 0.5f, "bias %.1f %.1f", still.mean(0), still.mean(1));
    for (int i = 0; i < 1000; i++) moving.add(40 + (int)(300 * sinf(i * 0.05f)), -12, 3);  // ~6 deg/s rms
    CHECK(!moving.still(lim), "moving sensor accepted, std %.1f LSB", moving.maxStd());
}

// ---- Params ------------------------------------------------------------------------------------
static void test_params() {
    printf("Parameters\n");
    host_nvs().clear();
    CHECK(params::begin() == 0, "fresh NVS restores nothing");
    CHECK(params::get(P_RTL_ALT) == 50.0f, "RTL_ALT default %.1f", params::get(P_RTL_ALT));
    CHECK(params::find("rtl_alt") == P_RTL_ALT, "case-insensitive find");
    CHECK(params::find("NOPE") == -1, "unknown -> -1");
    for (int i = 0; i < params::count(); i++) {
        CHECK(strlen(params::name((ParamId)i)) <= 16, "%s longer than a MAVLink param id", params::name((ParamId)i));
        float d = params::defaultValue((ParamId)i);
        CHECK(d >= params::minValue((ParamId)i) && d <= params::maxValue((ParamId)i), "%s default out of range",
              params::name((ParamId)i));
    }
    uint32_t v0 = params::version();
    CHECK(params::set(P_RTL_ALT, 80.0f, false) == ParamSetResult::OK, "set ok");
    CHECK(params::version() != v0, "version bumps on change");
    CHECK(params::set(P_RTL_ALT, 1000.0f, false) == ParamSetResult::OUT_OF_RANGE, "range enforced");
    CHECK(params::set(P_RTL_ALT, NAN, false) == ParamSetResult::NOT_FINITE, "NaN rejected");
    CHECK(params::set(P_BATT_MONITOR, 0.0f, true) == ParamSetResult::LOCKED_ARMED, "BATT_MONITOR locked while armed");
    CHECK(params::set(P_RLL_RATE_P, 0.2f, true) == ParamSetResult::OK, "gains tunable while armed");
    CHECK(params::save(), "save");
    params::resetToDefaults();
    CHECK(params::get(P_RTL_ALT) == 50.0f, "reset to default");
    CHECK(params::begin() >= 2, "values restored from NVS");
    CHECK(params::get(P_RTL_ALT) == 80.0f && fabsf(params::get(P_RLL_RATE_P) - 0.2f) < 1e-6f, "restored values");
    params::resetToDefaults();
    params::save();
}

// ---- Command router ----------------------------------------------------------------------------
static void test_router() {
    printf("Command router\n");
    CommandRouter r;
    r.begin();
    uint32_t t1 = r.post(CmdType::ARM, 0, 0, CmdSource::MAVLINK);
    uint32_t t2 = r.post(CmdType::SET_MODE, RTL);
    CHECK(t1 && t2 && t1 != t2, "tickets %u %u", t1, t2);
    CHECK(r.result(t1) == CmdResult::PENDING, "pending until completed");
    Command c;
    CHECK(r.take(c) && c.ticket == t1 && c.type == CmdType::ARM && c.source == CmdSource::MAVLINK, "FIFO order");
    r.complete(c.ticket, CmdResult::DENIED);
    CHECK(r.result(t1) == CmdResult::DENIED, "result stored");
    CHECK(r.take(c) && c.type == CmdType::SET_MODE && c.arg == RTL, "second command");
    CHECK(!r.take(c), "queue empty");
    for (int i = 0; i < CommandRouter::kQueueLen; i++) r.post(CmdType::ARM);
    CHECK(r.post(CmdType::ARM) == 0, "full queue refuses");
}

// ---- RTL landing -------------------------------------------------------------------------------
static GPSData gpsAt(double lat, double lon, float spd = 15.0f) {
    GPSData g = {};
    g.latitude = lat; g.longitude = lon; g.ground_speed = spd; g.course = 0;
    g.fix_valid = true; g.fix_quality = 1; g.satellites = 10;
    return g;
}

static void test_rtl_land() {
    printf("RTL landing\n");
    const double H_LAT = 47.0, H_LON = 8.0;
    RTLMode rtl;
    RtlConfig c;
    c.autoland_s = 0;  // never on its own
    rtl.setConfig(c);
    GPSData home = gpsAt(H_LAT, H_LON);
    rtl.enter(home, 40.0f, H_LAT, H_LON);
    CHECK(rtl.getState() == RTL_LOITER, "over home -> loiter, state %d", rtl.getState());
    for (int i = 0; i < 50 * 60; i++) { g_sim_time_ms += 20; rtl.update(home, 40.0f, 15, 0, 0.02f); }
    CHECK(rtl.getState() == RTL_DESCEND, "autoland 0: keeps loitering, state %d", rtl.getState());

    rtl.requestLand();
    float alt = 30.0f;
    rtl.update(home, alt, 15, 0, 0.02f);
    CHECK(rtl.getState() == RTL_LAND, "land requested -> LAND, state %d", rtl.getState());
    for (int i = 0; i < 50; i++) { g_sim_time_ms += 20; rtl.update(home, alt, 15, 0, 0.02f); }
    CHECK(rtl.getTargetAltitude() < 30.0f && rtl.getTargetAltitude() > 27.0f, "descends at LAND_SINK: target %.2f", rtl.getTargetAltitude());
    rtl.update(home, 3.0f, 15, 0, 0.02f);
    CHECK(rtl.isFlaring() && rtl.getDesiredRoll() == 0.0f, "below flare alt -> FLARE, wings level");

    RTLMode timed;
    RtlConfig tc;
    tc.autoland_s = 120;
    timed.setConfig(tc);
    timed.enter(home, 40.0f, H_LAT, H_LON);
    for (int i = 0; i < 50 * 119; i++) { g_sim_time_ms += 20; timed.update(home, 40.0f, 15, 0, 0.02f); }
    CHECK(timed.getState() != RTL_LAND, "no landing before RTL_AUTOLAND");
    for (int i = 0; i < 50 * 2; i++) { g_sim_time_ms += 20; timed.update(home, 40.0f, 15, 0, 0.02f); }
    CHECK(timed.getState() == RTL_LAND, "lands after RTL_AUTOLAND, state %d", timed.getState());

    RTLMode far;
    far.setConfig(c);
    far.enter(gpsAt(H_LAT + 0.005, H_LON), 50.0f, H_LAT, H_LON);  // ~550 m north
    far.requestLand();
    far.update(gpsAt(H_LAT + 0.005, H_LON), 50.0f, 15, 180, 0.02f);
    CHECK(far.getState() == RTL_NAVIGATE, "land request away from home: return first, state %d", far.getState());
}

// ---- MAVLink link ------------------------------------------------------------------------------
class FakePort : public LinkPort {
public:
    std::vector<uint8_t> rx, tx;
    size_t pos = 0;
    int available() override { return (int)(rx.size() - pos); }
    int read() override { return pos < rx.size() ? rx[pos++] : -1; }
    size_t write(const uint8_t *d, size_t n) override { tx.insert(tx.end(), d, d + n); return n; }
    void inject(const mavlink_message_t &m) {
        uint8_t buf[MAVLINK_MAX_PACKET_LEN];
        uint16_t n = mavlink_msg_to_send_buffer(buf, &m);
        rx.insert(rx.end(), buf, buf + n);
    }
    void injectText(const char *s) { rx.insert(rx.end(), s, s + strlen(s)); }
    // Parse everything sent so far; returns messages, collects non-MAVLink text.
    std::vector<mavlink_message_t> drain(std::string *text = nullptr) {
        std::vector<mavlink_message_t> out;
        mavlink_message_t m;
        mavlink_status_t st;
        for (uint8_t c : tx) {
            mavlink_status_t *cs = mavlink_get_channel_status(MAVLINK_COMM_1);
            if (cs->parse_state <= MAVLINK_PARSE_STATE_IDLE && c != MAVLINK_STX) {
                if (text) text->push_back((char)c);
                continue;
            }
            if (mavlink_parse_char(MAVLINK_COMM_1, c, &m, &st)) out.push_back(m);
        }
        tx.clear();
        return out;
    }
};

static void pid16(char out[16], const char *n) { memset(out, 0, 16); strncpy(out, n, 16); }

static int countId(const std::vector<mavlink_message_t> &v, uint32_t id) {
    int n = 0;
    for (auto &m : v) n += m.msgid == id;
    return n;
}

static const mavlink_message_t *findId(const std::vector<mavlink_message_t> &v, uint32_t id) {
    for (auto &m : v) if (m.msgid == id) return &m;
    return nullptr;
}

static void runLink(MavlinkLink &l, uint32_t &t, int ms) {
    for (int i = 0; i < ms / 10; i++) { t += 10; l.update(t); }
}

static void test_mavlink() {
    printf("MAVLink link\n");
    params::resetToDefaults();
    memset(&g_veh, 0, sizeof g_veh);
    g_veh.mode = FBWA;
    g_veh.imu_ok = g_veh.baro_ok = true;
    g_veh.batt_v = 12.3f;
    g_veh.batt_state = (uint8_t)BatteryState::BATT_OK;
    g_veh.batt_remaining = 80;
    g_commands = CommandRouter();
    g_commands.begin();
    log_init();
    log_set_direct(false);

    FakePort port;
    MavlinkLink link;
    link.begin(&port, 1, false);
    uint32_t t = 1000;

    // Text mode until a peer heartbeat: CLI works, no binary output.
    port.injectText("PARAM GET RTL_ALT\n");
    runLink(link, t, 1100);
    std::string text;
    auto msgs = port.drain(&text);
    CHECK(msgs.empty(), "no MAVLink before a peer is seen (%d msgs)", (int)msgs.size());
    CHECK(text.find("RTL_ALT = 50") != std::string::npos, "CLI answers in text mode: '%s'", text.c_str());

    // GCS heartbeat -> streams start
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack_chan(255, 190, MAVLINK_COMM_2, &m, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 1100);
    msgs = port.drain();
    const mavlink_message_t *hb = findId(msgs, MAVLINK_MSG_ID_HEARTBEAT);
    CHECK(hb != nullptr, "heartbeat sent");
    if (hb) {
        mavlink_heartbeat_t h;
        mavlink_msg_heartbeat_decode(hb, &h);
        CHECK(h.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA && h.type == MAV_TYPE_FIXED_WING, "identity %d %d", h.autopilot, h.type);
        CHECK(h.custom_mode == 5, "FBWA -> ArduPlane mode 5, got %u", h.custom_mode);
        CHECK(h.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, "custom mode flag");
    }
    CHECK(countId(msgs, MAVLINK_MSG_ID_ATTITUDE) >= 15, "attitude ~20 Hz: %d in 1.1 s", countId(msgs, MAVLINK_MSG_ID_ATTITUDE));
    const mavlink_message_t *ss = findId(msgs, MAVLINK_MSG_ID_SYS_STATUS);
    CHECK(ss && mavlink_msg_sys_status_get_voltage_battery(ss) == 12300, "battery voltage in SYS_STATUS");
    CHECK(findId(msgs, MAVLINK_MSG_ID_STATUSTEXT) != nullptr, "log goes out as STATUSTEXT once connected");

    // Parameter list
    mavlink_msg_param_request_list_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1);
    port.inject(m);
    runLink(link, t, 1000);
    msgs = port.drain();
    CHECK(countId(msgs, MAVLINK_MSG_ID_PARAM_VALUE) == params::count(), "all params sent: %d of %d",
          countId(msgs, MAVLINK_MSG_ID_PARAM_VALUE), params::count());

    // Param set (valid, then out of range)
    char rtl_alt_id[16];
    pid16(rtl_alt_id, "RTL_ALT");
    mavlink_msg_param_set_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, rtl_alt_id, 70.0f, MAV_PARAM_TYPE_REAL32);
    port.inject(m);
    runLink(link, t, 20);
    CHECK(params::get(P_RTL_ALT) == 70.0f, "PARAM_SET applied: %.1f", params::get(P_RTL_ALT));
    mavlink_msg_param_set_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, rtl_alt_id, 9999.0f, MAV_PARAM_TYPE_REAL32);
    port.inject(m);
    runLink(link, t, 20);
    msgs = port.drain();
    const mavlink_message_t *pv = nullptr;
    for (auto &x : msgs) if (x.msgid == MAVLINK_MSG_ID_PARAM_VALUE) pv = &x;
    CHECK(pv && mavlink_msg_param_value_get_param_value(pv) == 70.0f, "rejected set echoes the current value");

    // Arm command -> router -> ack with the router's result
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    Command c;
    CHECK(g_commands.take(c) && c.type == CmdType::ARM && c.source == CmdSource::MAVLINK, "ARM posted to router");
    msgs = port.drain();
    CHECK(countId(msgs, MAVLINK_MSG_ID_COMMAND_ACK) == 0, "no ack before the medium task decides");
    g_commands.complete(c.ticket, CmdResult::DENIED);
    runLink(link, t, 20);
    msgs = port.drain();
    const mavlink_message_t *ack = findId(msgs, MAVLINK_MSG_ID_COMMAND_ACK);
    CHECK(ack && mavlink_msg_command_ack_get_result(ack) == MAV_RESULT_TEMPORARILY_REJECTED, "denied arm -> TEMPORARILY_REJECTED");

    // Mode change via DO_SET_MODE (ArduPlane RTL = 11)
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_CMD_DO_SET_MODE, 0,
                                       MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 11, 0, 0, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    CHECK(g_commands.take(c) && c.type == CmdType::SET_MODE && c.arg == RTL, "DO_SET_MODE 11 -> RTL");
    g_commands.complete(c.ticket, CmdResult::ACCEPTED);
    runLink(link, t, 20);
    msgs = port.drain();
    ack = findId(msgs, MAVLINK_MSG_ID_COMMAND_ACK);
    CHECK(ack && mavlink_msg_command_ack_get_result(ack) == MAV_RESULT_ACCEPTED, "accepted mode -> ACCEPTED");

    // Calibration command
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 0, 0, 2, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    CHECK(g_commands.take(c) && c.type == CmdType::CAL_LEVEL, "PREFLIGHT_CALIBRATION accel=2 -> level");
    g_commands.complete(c.ticket, CmdResult::ACCEPTED);
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_CMD_DO_REPOSITION, 0, 0, 0, 0, 0, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    msgs = port.drain();
    bool unsupported = false;
    for (auto &x : msgs)
        if (x.msgid == MAVLINK_MSG_ID_COMMAND_ACK && mavlink_msg_command_ack_get_command(&x) == MAV_CMD_DO_REPOSITION)
            unsupported = mavlink_msg_command_ack_get_result(&x) == MAV_RESULT_UNSUPPORTED;
    CHECK(unsupported, "unknown command -> UNSUPPORTED");

    // Accel six-position calibration
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 0, 0, 1, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    CHECK(g_commands.take(c) && c.type == CmdType::CAL_ACCEL, "PREFLIGHT_CALIBRATION accel=1 -> six-position");
    for (int i = 0; i < 5; i++) {  // the GCS keeps sending heartbeats while the user turns the aircraft
        mavlink_msg_heartbeat_pack_chan(255, 190, MAVLINK_COMM_2, &m, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0);
        port.inject(m);
        runLink(link, t, 1000);
    }
    msgs = port.drain();
    CHECK(countId(msgs, MAVLINK_MSG_ID_COMMAND_ACK) == 0, "accel cal: no timeout ack while the user turns the aircraft");
    g_commands.complete(c.ticket, CmdResult::ACCEPTED);
    runLink(link, t, 20);
    msgs = port.drain();
    ack = findId(msgs, MAVLINK_MSG_ID_COMMAND_ACK);
    CHECK(ack && mavlink_msg_command_ack_get_result(ack) == MAV_RESULT_ACCEPTED, "accel cal ACCEPTED when done");

    // Mode names: AVAILABLE_MODES on request, CURRENT_MODE streamed
    mavlink_msg_command_long_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_CMD_REQUEST_MESSAGE, 0,
                                       MAVLINK_MSG_ID_AVAILABLE_MODES, 0, 0, 0, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 1100);
    msgs = port.drain();
    CHECK(countId(msgs, MAVLINK_MSG_ID_AVAILABLE_MODES) == 6, "AVAILABLE_MODES: %d", countId(msgs, MAVLINK_MSG_ID_AVAILABLE_MODES));
    bool rtl_named = false;
    for (auto &x : msgs) {
        if (x.msgid != MAVLINK_MSG_ID_AVAILABLE_MODES) continue;
        mavlink_available_modes_t am;
        mavlink_msg_available_modes_decode(&x, &am);
        if (am.custom_mode == 11) rtl_named = !strncmp(am.mode_name, "RTL", 3) && am.standard_mode == MAV_STANDARD_MODE_SAFE_RECOVERY;
    }
    CHECK(rtl_named, "RTL listed as custom mode 11, SAFE_RECOVERY");
    const mavlink_message_t *cm = findId(msgs, MAVLINK_MSG_ID_CURRENT_MODE);
    CHECK(cm && mavlink_msg_current_mode_get_custom_mode(cm) == 5, "CURRENT_MODE streamed (FBWA = 5)");

    // GCS joystick reaches the vehicle (the medium task decides whether to use it)
    mavlink_msg_manual_control_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 200, -300, 600, 100, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    CHECK(vehicle::g_mc_count == 1 && vehicle::g_mc[0] == 200 && vehicle::g_mc[1] == -300 && vehicle::g_mc[2] == 600,
          "MANUAL_CONTROL forwarded (%d: %d %d %d)", vehicle::g_mc_count, vehicle::g_mc[0], vehicle::g_mc[1], vehicle::g_mc[2]);
    mavlink_msg_manual_control_pack_chan(255, 190, MAVLINK_COMM_2, &m, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    port.inject(m);
    runLink(link, t, 20);
    CHECK(vehicle::g_mc_count == 1, "MANUAL_CONTROL for another system ignored");

    // Mission upload: takeoff (ignored) + 3 waypoints
    g_mission.clear();
    mavlink_msg_mission_count_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, 4, MAV_MISSION_TYPE_MISSION, 0);
    port.inject(m);
    for (int seq = 0; seq < 4; seq++) {
        runLink(link, t, 20);
        msgs = port.drain();
        const mavlink_message_t *req = findId(msgs, MAVLINK_MSG_ID_MISSION_REQUEST_INT);
        CHECK(req && mavlink_msg_mission_request_int_get_seq(req) == seq, "request for item %d", seq);
        uint16_t cmd = seq == 0 ? MAV_CMD_NAV_TAKEOFF : MAV_CMD_NAV_WAYPOINT;
        mavlink_msg_mission_item_int_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, seq, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                               cmd, 0, 1, 0, 0, 0, 0, 470000000 + seq * 1000, 80000000, 60.0f + seq,
                                               MAV_MISSION_TYPE_MISSION);
        port.inject(m);
    }
    runLink(link, t, 20);
    msgs = port.drain();
    const mavlink_message_t *mack = findId(msgs, MAVLINK_MSG_ID_MISSION_ACK);
    CHECK(mack && mavlink_msg_mission_ack_get_type(mack) == MAV_MISSION_ACCEPTED, "mission accepted");
    CHECK(g_mission.size() == 3 && fabs(g_mission[0].latitude - 47.0001) < 1e-7 && g_mission[2].altitude == 63.0f,
          "3 waypoints stored (takeoff skipped): %d", (int)g_mission.size());

    // Download it back
    mavlink_msg_mission_request_list_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_MISSION_TYPE_MISSION);
    port.inject(m);
    mavlink_msg_mission_request_int_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, 1, MAV_MISSION_TYPE_MISSION);
    port.inject(m);
    runLink(link, t, 20);
    msgs = port.drain();
    const mavlink_message_t *cnt = findId(msgs, MAVLINK_MSG_ID_MISSION_COUNT);
    const mavlink_message_t *item = findId(msgs, MAVLINK_MSG_ID_MISSION_ITEM_INT);
    CHECK(cnt && mavlink_msg_mission_count_get_count(cnt) == 3, "download count");
    CHECK(item && mavlink_msg_mission_item_int_get_seq(item) == 1 && mavlink_msg_mission_item_int_get_z(item) == 62.0f,
          "download item 1");

    // Mission refused in AUTO
    g_refuse_mission = true;
    mavlink_msg_mission_clear_all_pack_chan(255, 190, MAVLINK_COMM_2, &m, 1, 1, MAV_MISSION_TYPE_MISSION);
    port.inject(m);
    runLink(link, t, 20);
    msgs = port.drain();
    mack = findId(msgs, MAVLINK_MSG_ID_MISSION_ACK);
    CHECK(mack && mavlink_msg_mission_ack_get_type(mack) == MAV_MISSION_DENIED, "clear refused in AUTO");
    g_refuse_mission = false;

    // Shell over SERIAL_CONTROL (QGroundControl MAVLink Console)
    const char *line = "PARAM GET RTL_ALT\n";
    uint8_t data[70] = {0};
    memcpy(data, line, strlen(line));
    mavlink_msg_serial_control_pack_chan(255, 190, MAVLINK_COMM_2, &m, SERIAL_CONTROL_DEV_SHELL,
                                         SERIAL_CONTROL_FLAG_RESPOND | SERIAL_CONTROL_FLAG_EXCLUSIVE, 0, 0,
                                         (uint8_t)strlen(line), data, 1, 1);
    port.inject(m);
    runLink(link, t, 20);
    msgs = port.drain();
    std::string shell;
    for (auto &x : msgs) {
        if (x.msgid != MAVLINK_MSG_ID_SERIAL_CONTROL) continue;
        mavlink_serial_control_t s;
        mavlink_msg_serial_control_decode(&x, &s);
        shell.append((const char *)s.data, s.count);
    }
    CHECK(shell.find("RTL_ALT = 70") != std::string::npos, "shell reply: '%s'", shell.c_str());

    // Peer gone -> back to text
    runLink(link, t, 6000);
    port.drain();
    port.injectText("BATT\n");
    runLink(link, t, 20);
    text.clear();
    msgs = port.drain(&text);
    CHECK(text.find("Battery: 12.30 V") != std::string::npos, "text console after the peer left: '%s'", text.c_str());
    params::resetToDefaults();
}

void run_safety_tests() {
    test_battery();
    test_gyro_cal();
    test_params();
    test_router();
    test_rtl_land();
    test_mavlink();
}
