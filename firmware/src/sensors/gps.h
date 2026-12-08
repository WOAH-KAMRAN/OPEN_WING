#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include "driver/uart.h"

struct GPSData {
    double latitude;      // Degrees, positive for North
    double longitude;     // Degrees, positive for East
    float altitude;       // Meters above MSL
    float ground_speed;   // m/s
    float course;         // Degrees true (held at last value when not moving)
    uint8_t fix_quality;  // GGA quality: 0=invalid, 1=GPS, 2=DGPS, 4/5=RTK, 6=estimated
    uint8_t satellites;   // Number of satellites in use
    bool fix_valid;       // true when position is a real fix (quality 1,2,4,5 and RMC status A)
    uint32_t timestamp;   // micros() of last accepted sentence
    bool new_data;
};

// Link state of the GPS serial port (baud detection and u-blox configuration).
enum class GpsLinkState : uint8_t {
    DETECT,     // listening at each candidate baud rate for valid NMEA
    CFG_BAUD,   // UBX "switch to 115200" sent, waiting for it to leave the UART
    VERIFY,     // at 115200, rate/message config sent, waiting for NMEA (+ ACK)
    RUNNING,    // NMEA arriving
};

// GPS_TYPE parameter values
enum GpsType : uint8_t {
    GPS_TYPE_NMEA = 0,    // module left as it is: only the baud rate is detected
    GPS_TYPE_UBLOX = 1,   // u-blox (M8 legacy CFG and M9/M10 VALSET): 115200 baud, GPS_RATE_HZ,
                          // only RMC + GGA, airborne dynamic model
};

class GPS {
public:
    static const uint32_t kBauds[];       // candidate baud rates, detection order
    static const int kBaudCount;
    static const uint32_t kConfigBaud = 115200;

private:
    uart_port_t uart_num;
    char buffer[128];
    uint16_t buffer_index;
    GPSData data;
    bool rmc_active;

    // Link management
    uint8_t type_ = GPS_TYPE_UBLOX;
    uint8_t rate_hz_ = 5;
    GpsLinkState state_ = GpsLinkState::DETECT;
    int baud_index_ = 0;
    int found_baud_index_ = 0;
    uint32_t baud_ = 9600;
    uint32_t state_since_ms_ = 0;
    uint32_t last_sentence_ms_ = 0;
    bool heard_in_state_ = false;      // a valid sentence arrived since the last state change    // any NMEA sentence with a valid checksum
    uint8_t cfg_attempts_ = 0;
    bool cfg_given_up_ = false;
    bool cfg_acked_ = false;           // module acknowledged the rate config
    uint8_t rate_retries_ = 0;
    // Measured RMC rate
    uint32_t rate_window_start_ms_ = 0;
    uint16_t rmc_in_window_ = 0;
    float rate_measured_ = 0.0f;
    // UBX receive (ACK/NAK only)
    uint8_t ubx_buf_[16];
    uint8_t ubx_len_ = 0;

    bool parseRMC(char **f, int n);
    bool parseGGA(char **f, int n);
    static bool validateChecksum(const char *sentence);
    static double parseDegrees(const char *str);
    static int splitFields(char *s, char **fields, int max_fields);

    void setBaud(uint32_t baud);
    void enterState(GpsLinkState s, uint32_t now);
    void sendUbx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len);
    void sendBaudConfig();
    void sendRateConfig();
    void ubxByte(uint8_t b);
    void onUbxAck(bool ack, uint8_t cls, uint8_t id);
    void onSentence(const char *sentence, uint32_t now);
    void manageLink(uint32_t now);

public:
    GPS(uart_port_t uart_num = UART_NUM_2);

    // type: GpsType. rate_hz: requested navigation rate (u-blox only, 1-10).
    bool begin(uint8_t type = GPS_TYPE_UBLOX, uint8_t rate_hz = 5);
    void update();

    GpsLinkState linkState() const { return state_; }
    const char *linkStateName() const;
    uint32_t baud() const { return baud_; }
    float measuredRateHz() const { return rate_measured_; }   // RMC sentences per second
    bool configAcked() const { return cfg_acked_; }

    // UBX frame (header, class, id, length, payload, checksum) into out. Returns its length,
    // 0 if out is too small. Public for host tests and the simulated module.
    static size_t buildUbx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len,
                           uint8_t *out, size_t out_size);
    // Feed received bytes (NMEA and UBX). update() calls it; public for host tests.
    void processBytes(const uint8_t *bytes, size_t n, uint32_t now_ms);
    GPSData getData() { return data; }
    bool hasNewData() { return data.new_data; }
    bool hasFix() { return data.fix_valid; }

    // Parse one NMEA sentence (no trailing CR/LF). Public for host tests.
    bool parseSentence(const char *sentence);
};

#endif
