#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <Arduino.h>
#include "driver/uart.h"
#include "../ahrs/madgwick.h"
#include "../io/ibus.h"
#include "../control/flight_control.h"
#include "../sensors/gps.h"

#define TELEMETRY_PACKET_SIZE 64

#define TELEMETRY_FLAG_MAG_HEALTHY  0x01
#define TELEMETRY_FLAG_HOME_SET     0x02
#define TELEMETRY_FLAG_GPS_FIX      0x04
#define TELEMETRY_FLAG_RC_FS        0x08
#define TELEMETRY_FLAG_GPS_FS       0x10
#define TELEMETRY_FLAG_ARMED        0x20
#define TELEMETRY_FLAG_IMU_HEALTHY  0x40

// Layout (little-endian), 64 bytes total:
//  0 header[2]=AA 55 | 2 version=2 | 3 heartbeat | 4 roll f32 | 8 pitch f32 | 12 yaw f32 (deg)
// 16 rc_channels[6] u16 | 28 mode u8 | 29 flags u8 | 30 checksum u16 = sum(bytes 0..29)
// 32 reserved[32]
struct __attribute__((packed)) TelemetryPacket {
    uint8_t header[2];
    uint8_t version;
    uint8_t heartbeat;
    float roll, pitch, yaw;
    uint16_t rc_channels[6];
    uint8_t mode;
    uint8_t flags;
    uint16_t checksum;
    uint8_t reserved[32];
};

static_assert(sizeof(TelemetryPacket) == TELEMETRY_PACKET_SIZE, "telemetry packet layout changed - update the GCS parser");

class Telemetry {
private:
    uart_port_t uart_num;
    TelemetryPacket packet;
    uint8_t heartbeat_count;
    
public:
    Telemetry(uart_port_t uart_num = TELEMETRY_UART_NUM);
    
    bool begin();
    void update(const AttitudeData &attitude, const IBUSData &rc_input,
                const ControlOutput &output, FlightMode mode, uint8_t flags);
    void sendPacket();
    
private:
    uint16_t calculateChecksum();
};

#endif
