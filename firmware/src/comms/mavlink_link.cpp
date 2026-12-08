#include "mavlink_link.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <mavlink/common/mavlink.h>
#include "cli.h"
#include "../params/params.h"
#include "../sensors/battery.h"
#include "../system/log.h"
#include "../system/vehicle.h"

static_assert(sizeof(mavlink_message_t) <= 300, "rx_msg_ buffer too small for mavlink_message_t");

#define OW_FW_VERSION_MAJOR 0
#define OW_FW_VERSION_MINOR 2
#define OW_FW_VERSION_PATCH 0

namespace {

const uint8_t kChan = MAVLINK_COMM_0;
const uint32_t kPeerTimeoutMs = 5000;
const uint32_t kAckTimeoutMs = 1500;
const uint32_t kCalAckTimeoutMs = 30000;
const uint32_t kAccelCalAckTimeoutMs = 190000;  // six faces, placed by hand
const uint32_t kMissionTimeoutMs = 1500;

struct StreamDef { uint32_t msg_id; uint16_t default_ms; };
const StreamDef kStreams[MavlinkLink::S_COUNT] = {
    {MAVLINK_MSG_ID_HEARTBEAT, 1000},
    {MAVLINK_MSG_ID_SYS_STATUS, 500},
    {MAVLINK_MSG_ID_ATTITUDE, 50},
    {MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200},
    {MAVLINK_MSG_ID_GPS_RAW_INT, 500},
    {MAVLINK_MSG_ID_VFR_HUD, 250},
    {MAVLINK_MSG_ID_HOME_POSITION, 2000},
    {MAVLINK_MSG_ID_BATTERY_STATUS, 1000},
    {MAVLINK_MSG_ID_RC_CHANNELS, 500},
    {MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 500},
    {MAVLINK_MSG_ID_MISSION_CURRENT, 1000},
    {MAVLINK_MSG_ID_CURRENT_MODE, 1000},
};

// Modes this firmware flies, for AVAILABLE_MODES (names the GCS shows, whatever the autopilot id)
struct ModeInfo { FlightMode mode; uint8_t standard; uint32_t properties; const char *name; };
const ModeInfo kModes[] = {
    {MANUAL, MAV_STANDARD_MODE_NON_STANDARD, 0, "MANUAL"},
    {STABILIZE, MAV_STANDARD_MODE_NON_STANDARD, 0, "STABILIZE"},
    {FBWA, MAV_STANDARD_MODE_NON_STANDARD, 0, "FBWA"},
    {AUTO, MAV_STANDARD_MODE_MISSION, MAV_MODE_PROPERTY_AUTO_MODE, "AUTO"},
    {RTL, MAV_STANDARD_MODE_SAFE_RECOVERY, MAV_MODE_PROPERTY_AUTO_MODE, "RTL"},
    {LOITER, MAV_STANDARD_MODE_NON_STANDARD, MAV_MODE_PROPERTY_AUTO_MODE, "LOITER"},
};
const int kModeCount = sizeof(kModes) / sizeof(kModes[0]);
uint8_t standardMode(FlightMode m) {
    for (const auto &i : kModes) if (i.mode == m) return i.standard;
    return MAV_STANDARD_MODE_NON_STANDARD;
}

uint16_t surfaceUs(float v) { return (uint16_t)(1500.0f + 500.0f * (v < -1 ? -1 : (v > 1 ? 1 : v))); }
uint16_t throttleUs(float v) { return (uint16_t)(1000.0f + 1000.0f * (v < 0 ? 0 : (v > 1 ? 1 : v))); }
float wrap360(float deg) { deg = fmodf(deg, 360.0f); return deg < 0 ? deg + 360.0f : deg; }

}  // namespace

int mavModeFromFlightMode(FlightMode m) {
    switch (m) {
        case MANUAL: return 0;
        case STABILIZE: return 2;
        case FBWA: return 5;
        case AUTO: return 10;
        case RTL: return 11;
        case LOITER: return 12;
    }
    return 0;
}

int flightModeFromMavMode(uint32_t custom_mode) {
    switch (custom_mode) {
        case 0: return MANUAL;
        case 2: return STABILIZE;
        case 5: return FBWA;
        case 10: return AUTO;
        case 11: return RTL;
        case 12: return LOITER;
    }
    return -1;
}

// ---------------------------------------------------------------------------------------------
void MavlinkLink::begin(LinkPort *port, uint8_t sysid, bool mavlink_only) {
    port_ = port;
    sysid_ = sysid;
    mavlink_only_ = mavlink_only;
    for (int i = 0; i < S_COUNT; i++) {
        interval_ms_[i] = kStreams[i].default_ms;
        next_send_[i] = 0;
    }
    mavlink_reset_channel_status(kChan);
}

bool MavlinkLink::peerConnected(uint32_t now_ms) const {
    return peer_seen_ && (now_ms - last_peer_hb_) < kPeerTimeoutMs;
}

void MavlinkLink::update(uint32_t now_ms) {
    now_ = now_ms;
    if (!port_) return;

    int budget = 512;  // bytes per call: keeps one call short even when flooded
    while (budget-- > 0 && port_->available() > 0) {
        int c = port_->read();
        if (c < 0) break;
        handleByte((uint8_t)c);
    }

    pollAcks();
    drainLog();

    if (mavlinkActive(now_)) {
        sendStreams();
        // Parameter list: a few per call so the link and the log keep flowing.
        for (int i = 0; i < 2 && param_send_index_ >= 0; i++) {
            sendParam(param_send_index_);
            if (++param_send_index_ >= params::count()) param_send_index_ = -1;
        }
        // Mission upload: re-request a missing item, give up after 5 tries.
        if (mis_rx_active_ && (int32_t)(now_ - mis_rx_deadline_) > 0) {
            if (++mis_rx_retries_ > 5) {
                mis_rx_active_ = false;
                sendMissionAck(mis_rx_sys_, mis_rx_comp_, MAV_MISSION_OPERATION_CANCELLED);
                LOG_WARN("Mission upload timed out");
            } else {
                sendMissionRequest(mis_rx_next_);
            }
        }
        flushShell();
    } else if (now_ - last_text_status_ >= 1000) {
        last_text_status_ = now_;
        VehicleSnapshot v;
        vehicle::snapshot(v);
        static const char *names[] = {"MANUAL", "FBWA", "STABILIZE", "RTL", "AUTO", "LOITER"};
        char b[160];
        snprintf(b, sizeof b, "Roll: %.1f, Pitch: %.1f, Yaw: %.1f, Mode: %s, %s, GPS: %s, Alt: %.1fm, Batt: %.2fV",
                 v.roll * 57.2958f, v.pitch * 57.2958f, v.yaw * 57.2958f,
                 (unsigned)v.mode < 6 ? names[v.mode] : "?", v.armed ? "ARMED" : "disarmed",
                 v.gps_valid ? "OK" : "NO_FIX", v.alt_rel, v.batt_v);
        textPrint(b);
    }

    if (reboot_at_ && (int32_t)(now_ - reboot_at_) > 0) {
        reboot_at_ = 0;
        vehicle::reboot();
    }
}

// ---------------------------------------------------------------------------------------------
// Receive
void MavlinkLink::handleByte(uint8_t c) {
    mavlink_status_t *st = mavlink_get_channel_status(kChan);
    bool idle = st->parse_state <= MAVLINK_PARSE_STATE_IDLE;
    if (idle && c != MAVLINK_STX && c != MAVLINK_STX_MAVLINK1) {
        handleText((char)c);
        return;
    }
    mavlink_message_t *msg = reinterpret_cast<mavlink_message_t *>(rx_msg_);
    mavlink_status_t status;
    if (mavlink_parse_char(kChan, c, msg, &status)) handleMessage(msg);
}

void MavlinkLink::handleText(char c) {
    if (c == '\r' || c == '\n') {
        if (text_len_ == 0) return;
        text_line_[text_len_] = 0;
        text_len_ = 0;
        cli_execute(text_line_, &MavlinkLink::textOut, this);
        return;
    }
    if (c < 0x20 || c > 0x7E) return;  // binary noise (boot ROM output, line glitches)
    if (text_len_ < sizeof(text_line_) - 1) text_line_[text_len_++] = c;
}

void MavlinkLink::handleMessage(const void *m) {
    const mavlink_message_t *msg = static_cast<const mavlink_message_t *>(m);
    if (msg->sysid == sysid_) return;  // our own echo / another vehicle with the same id

    switch (msg->msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
            if (!peer_seen_ || !peerConnected(now_)) {
                peer_seen_ = true;
                last_peer_hb_ = now_;
                for (int i = 0; i < S_COUNT; i++) next_send_[i] = now_;
                LOG_INFO("MAVLink peer connected (sys %d comp %d)", msg->sysid, msg->compid);
            }
            last_peer_hb_ = now_;
            gcs_sysid_ = msg->sysid;
            gcs_compid_ = msg->compid;
            break;

        case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
            mavlink_param_request_list_t r;
            mavlink_msg_param_request_list_decode(msg, &r);
            if (r.target_system == sysid_) param_send_index_ = 0;
            break;
        }
        case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
            mavlink_param_request_read_t r;
            mavlink_msg_param_request_read_decode(msg, &r);
            if (r.target_system != sysid_) break;
            int idx = r.param_index;
            if (idx < 0) {
                char id[17] = {0};
                memcpy(id, r.param_id, 16);
                idx = params::find(id);
            }
            if (idx >= 0 && idx < params::count()) sendParam(idx);
            break;
        }
        case MAVLINK_MSG_ID_PARAM_SET:
            handleParamSet(msg);
            break;

        case MAVLINK_MSG_ID_COMMAND_LONG: {
            mavlink_command_long_t c;
            mavlink_msg_command_long_decode(msg, &c);
            if (c.target_system != sysid_ && c.target_system != 0) break;
            float p[7] = {c.param1, c.param2, c.param3, c.param4, c.param5, c.param6, c.param7};
            handleCommand(c.command, p, msg->sysid, msg->compid, false, 0, 0);
            break;
        }
        case MAVLINK_MSG_ID_COMMAND_INT: {
            mavlink_command_int_t c;
            mavlink_msg_command_int_decode(msg, &c);
            if (c.target_system != sysid_ && c.target_system != 0) break;
            float p[7] = {c.param1, c.param2, c.param3, c.param4, 0, 0, c.z};
            handleCommand(c.command, p, msg->sysid, msg->compid, true, c.x, c.y);
            break;
        }
        case MAVLINK_MSG_ID_SET_MODE: {
            mavlink_set_mode_t s;
            mavlink_msg_set_mode_decode(msg, &s);
            if (s.target_system != sysid_) break;
            int m = flightModeFromMavMode(s.custom_mode);
            if (m < 0) LOG_WARN("Mode %u not supported", (unsigned)s.custom_mode);
            else g_commands.post(CmdType::SET_MODE, m, 0, CmdSource::MAVLINK);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_LIST:
        case MAVLINK_MSG_ID_MISSION_COUNT:
        case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        case MAVLINK_MSG_ID_MISSION_REQUEST:
        case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
        case MAVLINK_MSG_ID_MISSION_SET_CURRENT:
            handleMission(msg);
            break;

        case MAVLINK_MSG_ID_SERIAL_CONTROL:
            handleSerialControl(msg);
            break;

        case MAVLINK_MSG_ID_MANUAL_CONTROL: {
            mavlink_manual_control_t mc;
            mavlink_msg_manual_control_decode(msg, &mc);
            if (mc.target != sysid_) break;
            vehicle::manualControl(mc.x, mc.y, mc.z, mc.r, mc.buttons);
            break;
        }

        default:
            break;
    }
}

void MavlinkLink::handleParamSet(const void *m) {
    const mavlink_message_t *msg = static_cast<const mavlink_message_t *>(m);
    mavlink_param_set_t s;
    mavlink_msg_param_set_decode(msg, &s);
    if (s.target_system != sysid_) return;
    char id[17] = {0};
    memcpy(id, s.param_id, 16);
    int idx = params::find(id);
    if (idx < 0) {
        LOG_WARN("PARAM_SET: unknown %s", id);
        return;
    }
    VehicleSnapshot v;
    vehicle::snapshot(v);
    ParamSetResult r = params::set((ParamId)idx, s.param_value, v.armed);
    if (r != ParamSetResult::OK) LOG_WARN("%s: %s", params::name((ParamId)idx), params::resultText(r));
    sendParam(idx);  // the current value, whether or not it changed (protocol requirement)
}

void MavlinkLink::handleCommand(uint16_t command, const float p[7], uint8_t sys, uint8_t comp, bool is_int,
                                int32_t x, int32_t y) {
    (void)is_int; (void)x; (void)y;
    CmdType type = CmdType::NONE;
    int32_t arg = 0;
    float farg = 0;
    uint32_t timeout = kAckTimeoutMs;

    switch (command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            if (p[0] > 0.5f) type = CmdType::ARM;
            else { type = CmdType::DISARM; arg = (p[1] > 21195.0f && p[1] < 21197.0f) ? 1 : 0; }
            break;
        case MAV_CMD_DO_SET_MODE: {
            if (!((int)p[0] & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED)) {
                sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp);
                return;
            }
            int m = flightModeFromMavMode((uint32_t)p[1]);
            if (m < 0) { sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp); return; }
            type = CmdType::SET_MODE;
            arg = m;
            break;
        }
        case MAV_CMD_NAV_RETURN_TO_LAUNCH:
            type = CmdType::SET_MODE;
            arg = RTL;
            break;
        case MAV_CMD_NAV_LAND:
            type = CmdType::RTL_LAND;
            break;
        case MAV_CMD_PREFLIGHT_CALIBRATION: {
            int gyro = (int)p[0], mag = (int)p[1], baro = (int)p[2], radio = (int)p[3], accel = (int)p[4];
            if (gyro == 1) { type = CmdType::CAL_GYRO; timeout = kCalAckTimeoutMs; }
            else if (accel == 2) { type = CmdType::CAL_LEVEL; timeout = kCalAckTimeoutMs; }
            else if (accel == 1) { type = CmdType::CAL_ACCEL; timeout = kAccelCalAckTimeoutMs; }
            else if (baro == 1) { sendAck(command, MAV_RESULT_ACCEPTED, sys, comp); return; }  // zeroed at arming
            else if (mag || radio || accel) { sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp); return; }
            else { sendAck(command, MAV_RESULT_ACCEPTED, sys, comp); return; }
            break;
        }
        case MAV_CMD_PREFLIGHT_STORAGE: {
            int a = (int)p[0];
            if (a == 0) type = CmdType::PARAMS_LOAD;
            else if (a == 1) type = CmdType::PARAMS_SAVE;
            else if (a == 2) type = CmdType::PARAMS_RESET;
            else { sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp); return; }
            break;
        }
        case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: {
            VehicleSnapshot v;
            vehicle::snapshot(v);
            if ((int)p[0] != 1) { sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp); return; }
            if (v.armed) { sendAck(command, MAV_RESULT_TEMPORARILY_REJECTED, sys, comp); return; }
            sendAck(command, MAV_RESULT_ACCEPTED, sys, comp);
            LOG_WARN("Rebooting");
            reboot_at_ = now_ + 300;
            return;
        }
        case MAV_CMD_REQUEST_MESSAGE: {
            uint32_t id = (uint32_t)p[0];
            if (id == MAVLINK_MSG_ID_AUTOPILOT_VERSION) sendAutopilotVersion();
            else if (id == MAVLINK_MSG_ID_AVAILABLE_MODES) {
                int idx = (int)p[1];
                if (idx < 0 || idx > kModeCount) { sendAck(command, MAV_RESULT_DENIED, sys, comp); return; }
                sendAck(command, MAV_RESULT_ACCEPTED, sys, comp);
                sendAvailableModes(idx);
                return;
            }
            else if (id == MAVLINK_MSG_ID_HOME_POSITION) sendHome();
            else if (id == MAVLINK_MSG_ID_PROTOCOL_VERSION) { sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp); return; }
            else {
                bool known = false;
                for (int i = 0; i < S_COUNT; i++) {
                    if (kStreams[i].msg_id == id) { next_send_[i] = now_; known = true; }
                }
                if (!known) { sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp); return; }
            }
            sendAck(command, MAV_RESULT_ACCEPTED, sys, comp);
            return;
        }
        case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
            sendAck(command, MAV_RESULT_ACCEPTED, sys, comp);
            sendAutopilotVersion();
            return;
        case MAV_CMD_SET_MESSAGE_INTERVAL:
            sendAck(command, setInterval((uint32_t)p[0], (int32_t)p[1]) ? MAV_RESULT_ACCEPTED : MAV_RESULT_UNSUPPORTED,
                    sys, comp);
            return;
        default:
            sendAck(command, MAV_RESULT_UNSUPPORTED, sys, comp);
            return;
    }

    uint32_t ticket = g_commands.post(type, arg, farg, CmdSource::MAVLINK);
    if (!ticket) {
        sendAck(command, MAV_RESULT_TEMPORARILY_REJECTED, sys, comp);
        return;
    }
    for (auto &a : acks_) {
        if (!a.ticket) {
            a = {ticket, command, sys, comp, now_ + timeout};
            return;
        }
    }
    // No slot to track the result: the command is still executed.
    sendAck(command, MAV_RESULT_ACCEPTED, sys, comp);
}

bool MavlinkLink::setInterval(uint32_t msg_id, int32_t interval_us) {
    for (int i = 0; i < S_COUNT; i++) {
        if (kStreams[i].msg_id != msg_id) continue;
        if (interval_us == 0) interval_ms_[i] = kStreams[i].default_ms;
        else if (interval_us < 0) interval_ms_[i] = 0;  // disabled
        else {
            uint32_t ms = (uint32_t)interval_us / 1000;
            interval_ms_[i] = ms < 10 ? 10 : (ms > 60000 ? 60000 : ms);
        }
        next_send_[i] = now_;
        return true;
    }
    return false;
}

void MavlinkLink::pollAcks() {
    for (auto &a : acks_) {
        if (!a.ticket) continue;
        CmdResult r = g_commands.result(a.ticket);
        uint8_t res;
        if (r == CmdResult::PENDING) {
            if ((int32_t)(now_ - a.deadline) < 0) continue;
            res = MAV_RESULT_FAILED;
        } else if (r == CmdResult::ACCEPTED) res = MAV_RESULT_ACCEPTED;
        else if (r == CmdResult::DENIED) res = MAV_RESULT_TEMPORARILY_REJECTED;
        else res = MAV_RESULT_FAILED;
        sendAck(a.command, res, a.sysid, a.compid);
        a.ticket = 0;
    }
}

// ---------------------------------------------------------------------------------------------
// Mission protocol (mission_type MISSION only; fence/rally report empty lists)
void MavlinkLink::handleMission(const void *m) {
    const mavlink_message_t *msg = static_cast<const mavlink_message_t *>(m);
    uint8_t sys = msg->sysid, comp = msg->compid;
    mavlink_message_t out;

    switch (msg->msgid) {
        case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
            mavlink_mission_request_list_t r;
            mavlink_msg_mission_request_list_decode(msg, &r);
            if (r.target_system != sysid_) return;
            uint16_t n = r.mission_type == MAV_MISSION_TYPE_MISSION ? (uint16_t)vehicle::missionCount() : 0;
            mavlink_msg_mission_count_pack_chan(sysid_, compid_, kChan, &out, sys, comp, n, r.mission_type, 0);
            sendFinal(&out);
            return;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        case MAVLINK_MSG_ID_MISSION_REQUEST: {
            uint16_t seq;
            uint8_t type, target;
            if (msg->msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) {
                mavlink_mission_request_int_t r;
                mavlink_msg_mission_request_int_decode(msg, &r);
                seq = r.seq; type = r.mission_type; target = r.target_system;
            } else {
                mavlink_mission_request_t r;
                mavlink_msg_mission_request_decode(msg, &r);
                seq = r.seq; type = r.mission_type; target = r.target_system;
            }
            if (target != sysid_) return;
            if (type != MAV_MISSION_TYPE_MISSION || seq >= vehicle::missionCount()) {
                mavlink_msg_mission_ack_pack_chan(sysid_, compid_, kChan, &out, sys, comp, MAV_MISSION_INVALID_SEQUENCE, type, 0);
                sendFinal(&out);
                return;
            }
            sendMissionItem(seq, sys, comp);
            return;
        }
        case MAVLINK_MSG_ID_MISSION_COUNT: {
            mavlink_mission_count_t c;
            mavlink_msg_mission_count_decode(msg, &c);
            if (c.target_system != sysid_) return;
            if (c.mission_type != MAV_MISSION_TYPE_MISSION) {
                uint8_t res = c.count == 0 ? MAV_MISSION_ACCEPTED : MAV_MISSION_UNSUPPORTED;
                mavlink_msg_mission_ack_pack_chan(sysid_, compid_, kChan, &out, sys, comp, res, c.mission_type, 0);
                sendFinal(&out);
                return;
            }
            if (c.count > MAX_WAYPOINTS * 2) {  // room for skipped TAKEOFF / speed items
                sendMissionAck(sys, comp, MAV_MISSION_NO_SPACE);
                return;
            }
            if (c.count == 0) {
                const char *why = "";
                bool ok = vehicle::missionReplace(nullptr, 0, &why);
                if (!ok) LOG_WARN("Mission clear refused: %s", why);
                sendMissionAck(sys, comp, ok ? MAV_MISSION_ACCEPTED : MAV_MISSION_DENIED);
                return;
            }
            mis_rx_active_ = true;
            mis_rx_count_ = c.count;
            mis_rx_next_ = 0;
            mis_rx_stored_ = 0;
            mis_rx_sys_ = sys;
            mis_rx_comp_ = comp;
            mis_rx_retries_ = 0;
            sendMissionRequest(0);
            return;
        }
        case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
            mavlink_mission_item_int_t it;
            mavlink_msg_mission_item_int_decode(msg, &it);
            if (it.target_system != sysid_ || !mis_rx_active_ || it.mission_type != MAV_MISSION_TYPE_MISSION) return;
            if (it.seq != mis_rx_next_) {
                sendMissionRequest(mis_rx_next_);
                return;
            }
            bool relative = it.frame == MAV_FRAME_GLOBAL_RELATIVE_ALT || it.frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
            switch (it.command) {
                case MAV_CMD_NAV_WAYPOINT:
                    if (!relative) {
                        mis_rx_active_ = false;
                        LOG_WARN("Mission: use relative altitude frame");
                        sendMissionAck(sys, comp, MAV_MISSION_UNSUPPORTED_FRAME);
                        return;
                    }
                    if (mis_rx_stored_ >= MAX_WAYPOINTS) {
                        mis_rx_active_ = false;
                        sendMissionAck(sys, comp, MAV_MISSION_NO_SPACE);
                        return;
                    }
                    mis_rx_buf_[mis_rx_stored_++] = {it.x * 1e-7, it.y * 1e-7, it.z, false};
                    break;
                case MAV_CMD_NAV_TAKEOFF:
                case MAV_CMD_DO_CHANGE_SPEED:
                case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                    break;  // ignored: hand launch, fixed cruise speed, RTL is automatic after the last waypoint
                default:
                    mis_rx_active_ = false;
                    LOG_WARN("Mission: command %u not supported (waypoints only)", it.command);
                    sendMissionAck(sys, comp, MAV_MISSION_UNSUPPORTED);
                    return;
            }
            mis_rx_next_++;
            mis_rx_retries_ = 0;
            if (mis_rx_next_ < mis_rx_count_) {
                sendMissionRequest(mis_rx_next_);
                return;
            }
            mis_rx_active_ = false;
            const char *why = "";
            if (vehicle::missionReplace(mis_rx_buf_, mis_rx_stored_, &why)) {
                LOG_INFO("Mission received: %u waypoints", mis_rx_stored_);
                sendMissionAck(sys, comp, MAV_MISSION_ACCEPTED);
            } else {
                LOG_WARN("Mission refused: %s", why);
                sendMissionAck(sys, comp, MAV_MISSION_DENIED);
            }
            return;
        }
        case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
            mavlink_mission_clear_all_t c;
            mavlink_msg_mission_clear_all_decode(msg, &c);
            if (c.target_system != sysid_) return;
            if (c.mission_type != MAV_MISSION_TYPE_MISSION && c.mission_type != MAV_MISSION_TYPE_ALL) {
                mavlink_msg_mission_ack_pack_chan(sysid_, compid_, kChan, &out, sys, comp, MAV_MISSION_ACCEPTED, c.mission_type, 0);
                sendFinal(&out);
                return;
            }
            const char *why = "";
            bool ok = vehicle::missionReplace(nullptr, 0, &why);
            if (!ok) LOG_WARN("Mission clear refused: %s", why);
            sendMissionAck(sys, comp, ok ? MAV_MISSION_ACCEPTED : MAV_MISSION_DENIED);
            return;
        }
        case MAVLINK_MSG_ID_MISSION_SET_CURRENT: {
            mavlink_mission_set_current_t s;
            mavlink_msg_mission_set_current_decode(msg, &s);
            if (s.target_system != sysid_) return;
            if (vehicle::missionSetCurrent(s.seq)) next_send_[S_MISSION_CURRENT] = now_;
            else LOG_WARN("Mission: no item %u", s.seq);
            return;
        }
    }
}

void MavlinkLink::sendMissionAck(uint8_t sys, uint8_t comp, uint8_t type) {
    mavlink_message_t out;
    mavlink_msg_mission_ack_pack_chan(sysid_, compid_, kChan, &out, sys, comp, type, MAV_MISSION_TYPE_MISSION, 0);
    sendFinal(&out);
}

void MavlinkLink::sendMissionRequest(uint16_t seq) {
    mavlink_message_t out;
    mavlink_msg_mission_request_int_pack_chan(sysid_, compid_, kChan, &out, mis_rx_sys_, mis_rx_comp_, seq,
                                              MAV_MISSION_TYPE_MISSION);
    sendFinal(&out);
    mis_rx_deadline_ = now_ + kMissionTimeoutMs;
}

void MavlinkLink::sendMissionItem(uint16_t seq, uint8_t sys, uint8_t comp) {
    Waypoint w;
    if (!vehicle::missionGet(seq, w)) return;
    VehicleSnapshot v;
    vehicle::snapshot(v);
    mavlink_message_t out;
    mavlink_msg_mission_item_int_pack_chan(sysid_, compid_, kChan, &out, sys, comp, seq,
                                           MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, MAV_CMD_NAV_WAYPOINT,
                                           seq == v.wp_current, 1, 0, 0, 0, NAN,
                                           (int32_t)lround(w.latitude * 1e7), (int32_t)lround(w.longitude * 1e7),
                                           w.altitude, MAV_MISSION_TYPE_MISSION);
    sendFinal(&out);
}

// ---------------------------------------------------------------------------------------------
// Shell over SERIAL_CONTROL (QGroundControl "MAVLink Console")
void MavlinkLink::handleSerialControl(const void *m) {
    const mavlink_message_t *msg = static_cast<const mavlink_message_t *>(m);
    mavlink_serial_control_t s;
    mavlink_msg_serial_control_decode(msg, &s);
    if (s.device != SERIAL_CONTROL_DEV_SHELL) return;
    gcs_sysid_ = msg->sysid;
    gcs_compid_ = msg->compid;
    uint8_t n = s.count > sizeof(s.data) ? sizeof(s.data) : s.count;
    for (uint8_t i = 0; i < n; i++) {
        char c = (char)s.data[i];
        if (c == '\r' || c == '\n') {
            shell_line_[shell_len_] = 0;
            shellOut(this, "");  // newline after the echoed input
            if (shell_len_ > 0) cli_execute(shell_line_, &MavlinkLink::shellOut, this);
            shell_len_ = 0;
            const char *prompt = "ow> ";
            size_t pl = strlen(prompt);
            if (shell_out_len_ + pl < sizeof(shell_out_)) {
                memcpy(shell_out_ + shell_out_len_, prompt, pl);
                shell_out_len_ += pl;
            }
        } else if (c >= 0x20 && c <= 0x7E && shell_len_ < sizeof(shell_line_) - 1) {
            shell_line_[shell_len_++] = c;
            if (shell_out_len_ < sizeof(shell_out_)) shell_out_[shell_out_len_++] = c;  // echo
        }
    }
}

void MavlinkLink::shellOut(void *ctx, const char *line) {
    MavlinkLink *self = static_cast<MavlinkLink *>(ctx);
    size_t n = strlen(line);
    if (self->shell_out_len_ + n + 2 > sizeof(self->shell_out_)) return;  // drop on overflow
    memcpy(self->shell_out_ + self->shell_out_len_, line, n);
    self->shell_out_len_ += n;
    self->shell_out_[self->shell_out_len_++] = '\r';
    self->shell_out_[self->shell_out_len_++] = '\n';
}

void MavlinkLink::flushShell() {
    uint16_t off = 0;
    while (off < shell_out_len_) {
        uint8_t chunk[70] = {0};
        uint8_t n = (shell_out_len_ - off) > 70 ? 70 : (uint8_t)(shell_out_len_ - off);
        memcpy(chunk, shell_out_ + off, n);
        mavlink_message_t out;
        mavlink_msg_serial_control_pack_chan(sysid_, compid_, kChan, &out, SERIAL_CONTROL_DEV_SHELL,
                                             SERIAL_CONTROL_FLAG_REPLY, 0, 0, n, chunk, gcs_sysid_, gcs_compid_);
        sendFinal(&out);
        off += n;
    }
    shell_out_len_ = 0;
}

// ---------------------------------------------------------------------------------------------
// Text console
void MavlinkLink::textOut(void *ctx, const char *line) {
    MavlinkLink *self = static_cast<MavlinkLink *>(ctx);
    if (self->mavlinkActive(self->now_)) self->sendStatusText(MAV_SEVERITY_INFO, line);
    else self->textPrint(line);
}

void MavlinkLink::textPrint(const char *s) {
    port_->write((const uint8_t *)s, strlen(s));
    port_->write((const uint8_t *)"\r\n", 2);
}

void MavlinkLink::drainLog() {
    LogLine l;
    for (int i = 0; i < 8 && log_pop(l); i++) {
        if (mavlinkActive(now_)) sendStatusText(l.severity, l.text);
        else textPrint(l.text);
    }
}

// ---------------------------------------------------------------------------------------------
// Send
void MavlinkLink::sendFinal(const void *m) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, static_cast<const mavlink_message_t *>(m));
    port_->write(buf, len);
}

void MavlinkLink::sendAck(uint16_t command, uint8_t result, uint8_t sys, uint8_t comp) {
    mavlink_message_t out;
    mavlink_msg_command_ack_pack_chan(sysid_, compid_, kChan, &out, command, result, 0, 0, sys, comp);
    sendFinal(&out);
}

void MavlinkLink::sendStatusText(uint8_t severity, const char *text) {
    // STATUSTEXT carries 50 characters; longer lines go out in chunks sharing one id.
    static uint16_t next_id = 1;
    size_t len = strlen(text);
    uint16_t id = len > 50 ? next_id++ : 0;
    if (next_id == 0) next_id = 1;
    uint8_t seq = 0;
    size_t off = 0;
    do {
        char chunk[51] = {0};
        size_t n = len - off > 50 ? 50 : len - off;
        memcpy(chunk, text + off, n);
        mavlink_message_t out;
        mavlink_msg_statustext_pack_chan(sysid_, compid_, kChan, &out, severity, chunk, id, seq++);
        sendFinal(&out);
        off += n;
    } while (off < len);
}

void MavlinkLink::sendParam(int index) {
    char id[16];
    const char *n = params::name((ParamId)index);
    memset(id, 0, sizeof id);
    strncpy(id, n, sizeof id);
    mavlink_message_t out;
    mavlink_msg_param_value_pack_chan(sysid_, compid_, kChan, &out, id, params::get((ParamId)index),
                                      MAV_PARAM_TYPE_REAL32, params::count(), index);
    sendFinal(&out);
}

void MavlinkLink::sendStreams() {
    for (int i = 0; i < S_COUNT; i++) {
        if (!interval_ms_[i] || (int32_t)(now_ - next_send_[i]) < 0) continue;
        next_send_[i] = now_ + interval_ms_[i];
        switch ((Stream)i) {
            case S_HEARTBEAT: sendHeartbeat(); break;
            case S_SYS_STATUS: sendSysStatus(); break;
            case S_ATTITUDE: sendAttitude(); break;
            case S_GLOBAL_POS: sendGlobalPosition(); break;
            case S_GPS_RAW: sendGpsRaw(); break;
            case S_VFR_HUD: sendVfrHud(); break;
            case S_HOME: sendHome(); break;
            case S_BATTERY: sendBattery(); break;
            case S_RC: sendRc(); break;
            case S_SERVO: sendServo(); break;
            case S_MISSION_CURRENT: sendMissionCurrent(); break;
            case S_CURRENT_MODE: sendCurrentMode(); break;
            default: break;
        }
    }
}

void MavlinkLink::sendHeartbeat() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    uint8_t base = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
    if (v.armed) base |= MAV_MODE_FLAG_SAFETY_ARMED;
    if (v.mode != MANUAL) base |= MAV_MODE_FLAG_STABILIZE_ENABLED;
    if (v.mode == AUTO || v.mode == RTL || v.mode == LOITER) base |= MAV_MODE_FLAG_GUIDED_ENABLED | MAV_MODE_FLAG_AUTO_ENABLED;
    uint8_t state = v.armed ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY;
    if (v.armed && (v.rc_failsafe || v.batt_state == (uint8_t)BatteryState::BATT_CRITICAL || !v.imu_ok)) state = MAV_STATE_CRITICAL;
    mavlink_message_t out;
    // QGroundControl / Mission Planner only name the modes of autopilots they know. custom_mode
    // already uses ArduPlane numbers, so MAV_GCS_COMPAT = 1 reports ArduPilot and the GCS shows
    // and sets MANUAL/STABILIZE/FBWA/AUTO/RTL/LOITER (other ArduPlane modes are refused).
    const uint8_t autopilot = params::getInt(P_MAV_GCS_COMPAT) ? MAV_AUTOPILOT_ARDUPILOTMEGA : MAV_AUTOPILOT_GENERIC;
    mavlink_msg_heartbeat_pack_chan(sysid_, compid_, kChan, &out, MAV_TYPE_FIXED_WING, autopilot, base,
                                    mavModeFromFlightMode(v.mode), state);
    sendFinal(&out);
}

void MavlinkLink::sendSysStatus() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    uint32_t present = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                       MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE | MAV_SYS_STATUS_SENSOR_GPS |
                       MAV_SYS_STATUS_SENSOR_RC_RECEIVER | MAV_SYS_STATUS_AHRS |
                       MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |
                       MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS | MAV_SYS_STATUS_SENSOR_BATTERY;
    uint32_t enabled = present;
    uint32_t health = 0;
    if (v.imu_ok) health |= MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL | MAV_SYS_STATUS_AHRS |
                            MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL | MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION;
    if (v.baro_ok) health |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
    if (v.gps_valid) health |= MAV_SYS_STATUS_SENSOR_GPS;
    if (!v.rc_lost) health |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
    health |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    if (v.batt_state == (uint8_t)BatteryState::BATT_OK) health |= MAV_SYS_STATUS_SENSOR_BATTERY;
    if (v.mag_ok) {
        present |= MAV_SYS_STATUS_SENSOR_3D_MAG;
        health |= MAV_SYS_STATUS_SENSOR_3D_MAG;
    }
    uint16_t mv = v.batt_v > 0 ? (uint16_t)(v.batt_v * 1000.0f) : UINT16_MAX;
    int16_t ca = v.batt_has_current ? (int16_t)(v.batt_a * 100.0f) : -1;
    mavlink_message_t out;
    mavlink_msg_sys_status_pack_chan(sysid_, compid_, kChan, &out, present, enabled, health, 0, mv, ca,
                                     v.batt_remaining, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    sendFinal(&out);
}

void MavlinkLink::sendAttitude() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    mavlink_message_t out;
    mavlink_msg_attitude_pack_chan(sysid_, compid_, kChan, &out, v.time_ms, v.roll, v.pitch, v.yaw, v.roll_rate,
                                   v.pitch_rate, v.yaw_rate);
    sendFinal(&out);
}

void MavlinkLink::sendGlobalPosition() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    if (!v.gps.fix_valid && !v.home.set) return;
    float crs = v.gps.course * (float)M_PI / 180.0f;
    int16_t vx = (int16_t)(v.gps.ground_speed * cosf(crs) * 100.0f);
    int16_t vy = (int16_t)(v.gps.ground_speed * sinf(crs) * 100.0f);
    int16_t vz = (int16_t)(-v.climb_rate * 100.0f);
    float alt_msl = v.home.set ? v.home_alt_msl + v.alt_rel : v.gps.altitude;
    uint16_t hdg = (uint16_t)(wrap360(v.yaw * 57.2958f) * 100.0f) % 36000;
    mavlink_message_t out;
    mavlink_msg_global_position_int_pack_chan(sysid_, compid_, kChan, &out, v.time_ms,
                                              (int32_t)lround(v.gps.latitude * 1e7), (int32_t)lround(v.gps.longitude * 1e7),
                                              (int32_t)(alt_msl * 1000.0f), (int32_t)(v.alt_rel * 1000.0f), vx, vy, vz, hdg);
    sendFinal(&out);
}

void MavlinkLink::sendGpsRaw() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    uint8_t fix = v.gps.fix_valid ? (v.gps.fix_quality == 2 ? GPS_FIX_TYPE_DGPS : GPS_FIX_TYPE_3D_FIX)
                                  : (v.gps.timestamp ? GPS_FIX_TYPE_NO_FIX : GPS_FIX_TYPE_NO_GPS);
    uint16_t cog = (uint16_t)(wrap360(v.gps.course) * 100.0f) % 36000;
    mavlink_message_t out;
    mavlink_msg_gps_raw_int_pack_chan(sysid_, compid_, kChan, &out, (uint64_t)v.time_ms * 1000ULL, fix,
                                      (int32_t)lround(v.gps.latitude * 1e7), (int32_t)lround(v.gps.longitude * 1e7),
                                      (int32_t)(v.gps.altitude * 1000.0f), UINT16_MAX, UINT16_MAX,
                                      (uint16_t)(v.gps.ground_speed * 100.0f), cog, v.gps.satellites, 0, 0, 0, 0, 0, 0);
    sendFinal(&out);
}

void MavlinkLink::sendVfrHud() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    float alt_msl = v.home.set ? v.home_alt_msl + v.alt_rel : v.gps.altitude;
    mavlink_message_t out;
    // No airspeed sensor: airspeed reports ground speed.
    mavlink_msg_vfr_hud_pack_chan(sysid_, compid_, kChan, &out, v.gps.ground_speed, v.gps.ground_speed,
                                  (int16_t)wrap360(v.yaw * 57.2958f), (uint16_t)(v.out_throttle * 100.0f), alt_msl,
                                  v.climb_rate);
    sendFinal(&out);
}

void MavlinkLink::sendHome() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    if (!v.home.set) return;
    const float q[4] = {1, 0, 0, 0};
    mavlink_message_t out;
    mavlink_msg_home_position_pack_chan(sysid_, compid_, kChan, &out, (int32_t)lround(v.home.latitude * 1e7),
                                        (int32_t)lround(v.home.longitude * 1e7), (int32_t)(v.home_alt_msl * 1000.0f),
                                        0, 0, 0, q, 0, 0, 0, (uint64_t)v.time_ms * 1000ULL);
    sendFinal(&out);
}

void MavlinkLink::sendBattery() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    if (v.batt_state == (uint8_t)BatteryState::BATT_DISABLED) return;
    uint16_t cells[10];
    uint16_t ext[4] = {0, 0, 0, 0};
    for (auto &c : cells) c = UINT16_MAX;
    cells[0] = v.batt_v > 0 ? (uint16_t)(v.batt_v * 1000.0f) : UINT16_MAX;
    uint8_t charge = MAV_BATTERY_CHARGE_STATE_OK;
    if (v.batt_state == (uint8_t)BatteryState::BATT_LOW) charge = MAV_BATTERY_CHARGE_STATE_LOW;
    else if (v.batt_state == (uint8_t)BatteryState::BATT_CRITICAL) charge = MAV_BATTERY_CHARGE_STATE_CRITICAL;
    mavlink_message_t out;
    mavlink_msg_battery_status_pack_chan(sysid_, compid_, kChan, &out, 0, MAV_BATTERY_FUNCTION_ALL,
                                         MAV_BATTERY_TYPE_LIPO, INT16_MAX, cells,
                                         v.batt_has_current ? (int16_t)(v.batt_a * 100.0f) : -1,
                                         v.batt_has_current ? (int32_t)v.batt_mah : -1, -1, v.batt_remaining, 0,
                                         charge, ext, 0, 0);
    sendFinal(&out);
}

void MavlinkLink::sendRc() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    const uint16_t U = UINT16_MAX;
    mavlink_message_t out;
    mavlink_msg_rc_channels_pack_chan(sysid_, compid_, kChan, &out, v.time_ms, v.rc_lost ? 0 : 8,
                                      v.rc[0], v.rc[1], v.rc[2], v.rc[3], v.rc[4], v.rc[5], v.rc[6], v.rc[7],
                                      U, U, U, U, U, U, U, U, U, U, v.rc_lost ? 0 : 255);
    sendFinal(&out);
}

void MavlinkLink::sendServo() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    mavlink_message_t out;
    mavlink_msg_servo_output_raw_pack_chan(sysid_, compid_, kChan, &out, (uint64_t)v.time_ms * 1000ULL, 0,
                                           surfaceUs(v.out_aileron), surfaceUs(v.out_elevator),
                                           throttleUs(v.out_throttle), surfaceUs(v.out_rudder), 0, 0, 0, 0,
                                           0, 0, 0, 0, 0, 0, 0, 0);
    sendFinal(&out);
}

void MavlinkLink::sendMissionCurrent() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    if (!v.wp_count) return;
    uint8_t state = v.mode == AUTO ? MISSION_STATE_ACTIVE : MISSION_STATE_NOT_STARTED;
    mavlink_message_t out;
    mavlink_msg_mission_current_pack_chan(sysid_, compid_, kChan, &out, v.wp_current, v.wp_count, state, 0, 0, 0, 0);
    sendFinal(&out);
}

void MavlinkLink::sendCurrentMode() {
    VehicleSnapshot v;
    vehicle::snapshot(v);
    mavlink_message_t out;
    uint32_t cm = (uint32_t)mavModeFromFlightMode(v.mode);
    mavlink_msg_current_mode_pack_chan(sysid_, compid_, kChan, &out, standardMode(v.mode), cm, cm);
    sendFinal(&out);
    mavlink_msg_available_modes_monitor_pack_chan(sysid_, compid_, kChan, &out, 0);  // mode list never changes
    sendFinal(&out);
}

void MavlinkLink::sendAvailableModes(int index) {
    for (int i = 0; i < kModeCount; i++) {
        if (index != 0 && index != i + 1) continue;
        mavlink_message_t out;
        mavlink_msg_available_modes_pack_chan(sysid_, compid_, kChan, &out, kModeCount, i + 1, kModes[i].standard,
                                              (uint32_t)mavModeFromFlightMode(kModes[i].mode), kModes[i].properties,
                                              kModes[i].name, 0);
        sendFinal(&out);
    }
}

void MavlinkLink::sendAutopilotVersion() {
    uint8_t zeros[18] = {0};
    uint64_t caps = MAV_PROTOCOL_CAPABILITY_MAVLINK2 | MAV_PROTOCOL_CAPABILITY_MISSION_INT |
                    MAV_PROTOCOL_CAPABILITY_COMMAND_INT | MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST;
    uint32_t ver = (OW_FW_VERSION_MAJOR << 24) | (OW_FW_VERSION_MINOR << 16) | (OW_FW_VERSION_PATCH << 8) |
                   FIRMWARE_VERSION_TYPE_DEV;
    mavlink_message_t out;
    mavlink_msg_autopilot_version_pack_chan(sysid_, compid_, kChan, &out, caps, ver, 0, 0, 0, zeros, zeros, zeros,
                                            0, 0, 0, zeros);
    sendFinal(&out);
}
