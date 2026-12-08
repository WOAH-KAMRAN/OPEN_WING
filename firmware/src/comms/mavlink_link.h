// MAVLink v2 link (common dialect), sharing one serial port with the text console.
//
// Identity: HEARTBEAT autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA (param MAV_GCS_COMPAT = 1, so ground
// stations name the modes; 0 = MAV_AUTOPILOT_GENERIC), type = MAV_TYPE_FIXED_WING,
// custom_mode = ArduPlane mode numbers (MANUAL 0, STABILIZE 2, FBWA 5, AUTO 10, RTL 11,
// LOITER 12) so QGroundControl, MAVROS and pymavlink show familiar mode numbers.
//
// Port sharing: bytes that are not part of a MAVLink frame are collected as text lines for the
// CLI. Until a MAVLink peer (GCS, MAVROS) has sent a HEARTBEAT the port speaks plain text, so a
// serial monitor works on the bench; once a peer is seen, log lines go out as STATUSTEXT and the
// telemetry streams start. Builds with OW_LINK_MAVLINK_ONLY (the flight build, port wired to the
// companion computer) send MAVLink from boot.
//
// Supported: HEARTBEAT, SYS_STATUS, ATTITUDE, GLOBAL_POSITION_INT, GPS_RAW_INT, VFR_HUD,
// HOME_POSITION, BATTERY_STATUS, RC_CHANNELS, SERVO_OUTPUT_RAW, MISSION_CURRENT, STATUSTEXT,
// AUTOPILOT_VERSION; PARAM_* (all parameters); MISSION_* upload/download/clear/set-current;
// CURRENT_MODE, AVAILABLE_MODES(_MONITOR) (mode names for any GCS); MANUAL_CONTROL (GCS
// joystick, used only with RC_GCS_JOY = 1 and no receiver link); SET_MODE; COMMAND_LONG/COMMAND_INT: ARM_DISARM, DO_SET_MODE, NAV_RETURN_TO_LAUNCH, NAV_LAND,
// PREFLIGHT_CALIBRATION (gyro, accel six-position, level), PREFLIGHT_STORAGE, PREFLIGHT_REBOOT_SHUTDOWN,
// REQUEST_MESSAGE, REQUEST_AUTOPILOT_CAPABILITIES, SET_MESSAGE_INTERVAL; SERIAL_CONTROL (shell).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "../config/config.h"
#include "../navigation/navigation.h"
#include "command_router.h"

// Byte-stream port (HAL seam): Arduino Serial on the target, a fake in host tests, a socket
// or the HIL bridge later.
class LinkPort {
public:
    virtual ~LinkPort() = default;
    virtual int available() = 0;
    virtual int read() = 0;
    virtual size_t write(const uint8_t *data, size_t n) = 0;
};

// ArduPlane custom_mode numbers
int mavModeFromFlightMode(FlightMode m);
int flightModeFromMavMode(uint32_t custom_mode);  // -1 if unsupported

class MavlinkLink {
public:
    void begin(LinkPort *port, uint8_t sysid, bool mavlink_only);
    // Call every 10 ms from the link task.
    void update(uint32_t now_ms);
    bool peerConnected(uint32_t now_ms) const;
    bool mavlinkActive(uint32_t now_ms) const { return mavlink_only_ || peerConnected(now_ms); }

    // Stream ids for SET_MESSAGE_INTERVAL / defaults
    enum Stream : uint8_t {
        S_HEARTBEAT, S_SYS_STATUS, S_ATTITUDE, S_GLOBAL_POS, S_GPS_RAW, S_VFR_HUD, S_HOME,
        S_BATTERY, S_RC, S_SERVO, S_MISSION_CURRENT, S_CURRENT_MODE, S_COUNT
    };

private:
    LinkPort *port_ = nullptr;
    uint8_t sysid_ = 1, compid_ = 1;
    bool mavlink_only_ = false;
    uint32_t now_ = 0;
    uint32_t last_peer_hb_ = 0;
    bool peer_seen_ = false;
    uint8_t gcs_sysid_ = 255, gcs_compid_ = 190;

    // Parsed message (mavlink_message_t; the MAVLink headers are kept out of this header)
    alignas(8) uint8_t rx_msg_[300];
    char text_line_[128];
    uint8_t text_len_ = 0;

    // Streams
    uint16_t interval_ms_[S_COUNT];
    uint32_t next_send_[S_COUNT];

    // Parameter list transfer
    int param_send_index_ = -1;

    // Pending command acks (results come from the CommandRouter)
    struct PendingAck { uint32_t ticket; uint16_t command; uint8_t sysid, compid; uint32_t deadline; };
    PendingAck acks_[4] = {};

    // Mission upload
    bool mis_rx_active_ = false;
    uint16_t mis_rx_count_ = 0, mis_rx_next_ = 0;
    uint8_t mis_rx_sys_ = 0, mis_rx_comp_ = 0;
    uint32_t mis_rx_deadline_ = 0;
    uint8_t mis_rx_retries_ = 0;
    Waypoint mis_rx_buf_[MAX_WAYPOINTS];
    uint16_t mis_rx_stored_ = 0;

    // Shell (SERIAL_CONTROL)
    char shell_line_[128];
    uint8_t shell_len_ = 0;
    char shell_out_[512];
    uint16_t shell_out_len_ = 0;

    uint32_t reboot_at_ = 0;
    uint32_t last_text_status_ = 0;

    void handleByte(uint8_t c);
    void handleText(char c);
    void handleMessage(const void *msg);
    void handleCommand(uint16_t command, const float p[7], uint8_t sys, uint8_t comp, bool is_int,
                       int32_t x, int32_t y);
    void handleParamSet(const void *msg);
    void handleMission(const void *msg);
    void handleSerialControl(const void *msg);

    void sendStreams();
    void sendHeartbeat();
    void sendSysStatus();
    void sendAttitude();
    void sendGlobalPosition();
    void sendGpsRaw();
    void sendVfrHud();
    void sendHome();
    void sendBattery();
    void sendRc();
    void sendServo();
    void sendMissionCurrent();
    void sendAutopilotVersion();
    void sendCurrentMode();
    void sendAvailableModes(int index);   // 0 = all
    void sendParam(int index);
    void sendStatusText(uint8_t severity, const char *text);
    void sendAck(uint16_t command, uint8_t result, uint8_t sys, uint8_t comp);
    void sendMissionAck(uint8_t sys, uint8_t comp, uint8_t type);
    void sendMissionRequest(uint16_t seq);
    void sendMissionItem(uint16_t seq, uint8_t sys, uint8_t comp);
    void flushShell();
    void pollAcks();
    void drainLog();
    void sendFinal(const void *msg);
    bool setInterval(uint32_t msg_id, int32_t interval_us);

    static void shellOut(void *ctx, const char *line);
    static void textOut(void *ctx, const char *line);
    void textPrint(const char *s);
};
