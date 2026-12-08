#include "gps.h"
#include "../config/config.h"
#include "../config/pins.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

GPS::GPS(uart_port_t uart_num_param) : uart_num(uart_num_param),
                                         buffer_index(0),
                                         rmc_active(false) {
    data.latitude = 0.0;
    data.longitude = 0.0;
    data.altitude = 0.0f;
    data.ground_speed = 0.0f;
    data.course = 0.0f;
    data.fix_quality = 0;
    data.satellites = 0;
    data.fix_valid = false;
    data.timestamp = 0;
    data.new_data = false;
}

const uint32_t GPS::kBauds[] = {9600, 115200, 38400, 57600, 230400};
const int GPS::kBaudCount = sizeof(GPS::kBauds) / sizeof(GPS::kBauds[0]);

namespace {
const uint32_t kDetectWindowMs = 1500;   // per candidate baud (a 1 Hz module sends every 1000 ms)
const uint32_t kVerifyTimeoutMs = 2000;  // after reconfiguring, NMEA must come back at 115200
const uint32_t kRateRetryMs = 400;       // resend the rate config until the module ACKs it
const uint32_t kLinkLostMs = 2000;       // no sentence at all: module reset or unplugged -> detect
const uint8_t kMaxCfgAttempts = 2;       // then run as plain NMEA at whatever baud it speaks

// UBX ids
const uint8_t UBX_CLASS_ACK = 0x05, UBX_ACK_NAK = 0x00, UBX_ACK_ACK = 0x01;
const uint8_t UBX_CLASS_CFG = 0x06, UBX_CFG_PRT = 0x00, UBX_CFG_MSG = 0x01, UBX_CFG_RATE = 0x08,
              UBX_CFG_NAV5 = 0x24, UBX_CFG_VALSET = 0x8A;
const uint8_t NMEA_CLASS = 0xF0, NMEA_GGA = 0x00, NMEA_GLL = 0x01, NMEA_GSA = 0x02, NMEA_GSV = 0x03,
              NMEA_RMC = 0x04, NMEA_VTG = 0x05;
const uint8_t DYN_MODEL_AIRBORNE_4G = 8;

// M9/M10 configuration keys (CFG-VALSET)
const uint32_t KEY_UART1_BAUDRATE = 0x40520001;  // U4
const uint32_t KEY_RATE_MEAS = 0x30210001;       // U2, ms
const uint32_t KEY_NAVSPG_DYNMODEL = 0x20110021; // E1
const uint32_t KEY_MSGOUT_GGA_UART1 = 0x209100bb, KEY_MSGOUT_GLL_UART1 = 0x209100ca,
               KEY_MSGOUT_GSA_UART1 = 0x209100c0, KEY_MSGOUT_GSV_UART1 = 0x209100c5,
               KEY_MSGOUT_RMC_UART1 = 0x209100ac, KEY_MSGOUT_VTG_UART1 = 0x209100b1;

void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
void put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF; }

// VALSET payload builder (RAM + battery-backed RAM layers)
struct ValSet {
    uint8_t buf[96];
    uint16_t len = 4;
    ValSet() { buf[0] = 0; buf[1] = 0x01 | 0x02; buf[2] = buf[3] = 0; }
    void u1(uint32_t key, uint8_t v) { put32(buf + len, key); buf[len + 4] = v; len += 5; }
    void u2(uint32_t key, uint16_t v) { put32(buf + len, key); put16(buf + len + 4, v); len += 6; }
    void u4(uint32_t key, uint32_t v) { put32(buf + len, key); put32(buf + len + 4, v); len += 8; }
};
}  // namespace

bool GPS::begin(uint8_t type, uint8_t rate_hz) {
    type_ = type;
    rate_hz_ = rate_hz < 1 ? 1 : (rate_hz > 10 ? 10 : rate_hz);

    uart_config_t uart_config = {
        .baud_rate = (int)kBauds[0],
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err = uart_param_config(uart_num, &uart_config);
    if (err != ESP_OK) {
        return false;
    }

    err = uart_set_pin(uart_num, PIN_GPS_TX, PIN_GPS_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return false;
    }

    // TX buffer: configuration writes return at once instead of blocking the medium task.
    err = uart_driver_install(uart_num, 1024, 256, 0, NULL, 0);
    if (err != ESP_OK) {
        return false;
    }

    baud_index_ = 0;
    baud_ = kBauds[0];
    enterState(GpsLinkState::DETECT, millis());
    return true;
}

const char *GPS::linkStateName() const {
    switch (state_) {
        case GpsLinkState::DETECT: return "detect";
        case GpsLinkState::CFG_BAUD: return "config";
        case GpsLinkState::VERIFY: return "verify";
        case GpsLinkState::RUNNING: return "running";
    }
    return "?";
}

void GPS::setBaud(uint32_t baud) {
    baud_ = baud;
    uart_set_baudrate(uart_num, baud);
    uart_flush_input(uart_num);
    buffer_index = 0;
    ubx_len_ = 0;
}

void GPS::enterState(GpsLinkState s, uint32_t now) {
    state_ = s;
    state_since_ms_ = now;
    heard_in_state_ = false;
}

size_t GPS::buildUbx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len,
                     uint8_t *out, size_t out_size) {
    size_t total = 8u + len;
    if (out_size < total) return 0;
    out[0] = 0xB5;
    out[1] = 0x62;
    out[2] = cls;
    out[3] = id;
    put16(out + 4, len);
    if (len) memcpy(out + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6u + len; i++) { a += out[i]; b += a; }
    out[6 + len] = a;
    out[7 + len] = b;
    return total;
}

void GPS::sendUbx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    uint8_t frame[112];
    size_t n = buildUbx(cls, id, payload, len, frame, sizeof(frame));
    if (n) uart_write_bytes(uart_num, frame, n);
}

// Step 1, at the module's current baud: switch its UART1 to 115200.
void GPS::sendBaudConfig() {
    uint8_t prt[20] = {0};
    prt[0] = 1;                          // UART1
    put32(prt + 4, 0x000008D0);          // 8N1
    put32(prt + 8, kConfigBaud);
    put16(prt + 12, 0x0003);             // in: UBX + NMEA
    put16(prt + 14, 0x0002);             // out: NMEA
    sendUbx(UBX_CLASS_CFG, UBX_CFG_PRT, prt, sizeof(prt));

    ValSet v;                            // M9/M10 ignore CFG-PRT
    v.u4(KEY_UART1_BAUDRATE, kConfigBaud);
    sendUbx(UBX_CLASS_CFG, UBX_CFG_VALSET, v.buf, v.len);
}

// Step 2, at 115200: navigation rate, airborne model, only RMC + GGA.
void GPS::sendRateConfig() {
    uint16_t meas_ms = (uint16_t)(1000 / rate_hz_);

    uint8_t rate[6];
    put16(rate, meas_ms);
    put16(rate + 2, 1);                  // one solution per measurement
    put16(rate + 4, 1);                  // GPS time
    sendUbx(UBX_CLASS_CFG, UBX_CFG_RATE, rate, sizeof(rate));

    uint8_t nav5[36] = {0};
    put16(nav5, 0x0001);                 // apply dynamic model only
    nav5[2] = DYN_MODEL_AIRBORNE_4G;
    sendUbx(UBX_CLASS_CFG, UBX_CFG_NAV5, nav5, sizeof(nav5));

    const uint8_t msgs[][2] = {{NMEA_GGA, 1}, {NMEA_RMC, 1}, {NMEA_GLL, 0},
                               {NMEA_GSA, 0}, {NMEA_GSV, 0}, {NMEA_VTG, 0}};
    for (auto &m : msgs) {
        uint8_t p[3] = {NMEA_CLASS, m[0], m[1]};
        sendUbx(UBX_CLASS_CFG, UBX_CFG_MSG, p, sizeof(p));
    }

    ValSet v;
    v.u2(KEY_RATE_MEAS, meas_ms);
    v.u1(KEY_NAVSPG_DYNMODEL, DYN_MODEL_AIRBORNE_4G);
    v.u1(KEY_MSGOUT_GGA_UART1, 1);
    v.u1(KEY_MSGOUT_RMC_UART1, 1);
    v.u1(KEY_MSGOUT_GLL_UART1, 0);
    v.u1(KEY_MSGOUT_GSA_UART1, 0);
    v.u1(KEY_MSGOUT_GSV_UART1, 0);
    v.u1(KEY_MSGOUT_VTG_UART1, 0);
    sendUbx(UBX_CLASS_CFG, UBX_CFG_VALSET, v.buf, v.len);
}

void GPS::onUbxAck(bool ack, uint8_t cls, uint8_t id) {
    if (cls != UBX_CLASS_CFG) return;
    if (id == UBX_CFG_RATE || id == UBX_CFG_VALSET) {
        if (ack) cfg_acked_ = true;
    }
}

// Minimal UBX receiver: only ACK-ACK / ACK-NAK (10-byte frames) matter.
void GPS::ubxByte(uint8_t c) {
    if (ubx_len_ == 0) { if (c == 0xB5) ubx_buf_[ubx_len_++] = c; return; }
    if (ubx_len_ == 1) { if (c == 0x62) ubx_buf_[ubx_len_++] = c; else ubx_len_ = 0; return; }
    ubx_buf_[ubx_len_++] = c;
    if (ubx_len_ == 6) {
        uint16_t len = ubx_buf_[4] | (ubx_buf_[5] << 8);
        if (ubx_buf_[2] != UBX_CLASS_ACK || len != 2) { ubx_len_ = 0; return; }
    }
    if (ubx_len_ == 10) {
        uint8_t a = 0, b = 0;
        for (int i = 2; i < 8; i++) { a += ubx_buf_[i]; b += a; }
        if (a == ubx_buf_[8] && b == ubx_buf_[9]) onUbxAck(ubx_buf_[3] == UBX_ACK_ACK, ubx_buf_[6], ubx_buf_[7]);
        ubx_len_ = 0;
    }
}

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool GPS::validateChecksum(const char *sentence) {
    if (sentence[0] != '$') return false;
    const char *asterisk = strchr(sentence, '*');
    if (asterisk == NULL) return false;

    int hi = hexVal(asterisk[1]);
    int lo = (hi >= 0) ? hexVal(asterisk[2]) : -1;
    if (hi < 0 || lo < 0) return false;

    uint8_t calculated = 0;
    for (const char *p = sentence + 1; p < asterisk; p++) {
        calculated ^= (uint8_t)*p;
    }
    return calculated == (uint8_t)((hi << 4) | lo);
}

double GPS::parseDegrees(const char *str) {
    // NMEA: DDMM.MMMM / DDDMM.MMMM
    double value = atof(str);
    double degrees = floor(value / 100.0);
    double minutes = value - (degrees * 100.0);
    return degrees + (minutes / 60.0);
}

// Split on ',' keeping empty fields (strtok collapses them, which shifts every
// following field when the receiver has no fix). Terminates at '*'.
int GPS::splitFields(char *s, char **fields, int max_fields) {
    int n = 0;
    char *star = strchr(s, '*');
    if (star) *star = '\0';
    fields[n++] = s;
    for (char *p = s; *p && n < max_fields; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }
    return n;
}

// $xxRMC,time,status,lat,N,lon,E,speed_kn,course,date,magvar,E[,mode]
bool GPS::parseRMC(char **f, int n) {
    if (n < 10) return false;

    rmc_active = (f[2][0] == 'A');
    if (!rmc_active) {
        data.fix_valid = false;
        return true;  // sentence accepted, but no fix
    }
    if (f[3][0] == '\0' || f[5][0] == '\0') return false;

    double lat = parseDegrees(f[3]);
    if (f[4][0] == 'S') lat = -lat;
    double lon = parseDegrees(f[5]);
    if (f[6][0] == 'W') lon = -lon;

    data.latitude = lat;
    data.longitude = lon;
    if (f[7][0] != '\0') data.ground_speed = atof(f[7]) * 0.514444f;
    if (f[8][0] != '\0') data.course = atof(f[8]);  // empty when stationary: keep last
    data.fix_valid = rmc_active && (data.fix_quality == 1 || data.fix_quality == 2 ||
                                    data.fix_quality == 4 || data.fix_quality == 5);
    return true;
}

// $xxGGA,time,lat,N,lon,E,quality,sats,hdop,alt,M,geoid,M,age,station
bool GPS::parseGGA(char **f, int n) {
    if (n < 10) return false;

    data.fix_quality = (uint8_t)atoi(f[6]);
    data.satellites = (uint8_t)atoi(f[7]);

    bool quality_ok = (data.fix_quality == 1 || data.fix_quality == 2 ||
                       data.fix_quality == 4 || data.fix_quality == 5);
    if (!quality_ok || f[2][0] == '\0' || f[4][0] == '\0') {
        data.fix_valid = false;
        return true;
    }

    double lat = parseDegrees(f[2]);
    if (f[3][0] == 'S') lat = -lat;
    double lon = parseDegrees(f[4]);
    if (f[5][0] == 'W') lon = -lon;

    data.latitude = lat;
    data.longitude = lon;
    if (f[9][0] != '\0') data.altitude = atof(f[9]);
    data.fix_valid = true;
    return true;
}

bool GPS::parseSentence(const char *sentence) {
    if (!validateChecksum(sentence)) return false;
    if (strlen(sentence) < 7 || strlen(sentence) >= sizeof(buffer)) return false;

    char copy[sizeof(buffer)];
    strcpy(copy, sentence);
    char *fields[20];
    int n = splitFields(copy, fields, 20);

    // Accept any talker (GP, GN, GL, GA, GB, BD): match on the 3-letter type.
    const char *type = fields[0] + 3;
    bool ok = false;
    if (strcmp(type, "RMC") == 0) {
        ok = parseRMC(fields, n);
    } else if (strcmp(type, "GGA") == 0) {
        ok = parseGGA(fields, n);
    }
    if (ok) {
        data.new_data = true;
        data.timestamp = micros();
    }
    return ok;
}

void GPS::onSentence(const char *sentence, uint32_t now) {
    if (!validateChecksum(sentence)) return;
    last_sentence_ms_ = now;
    heard_in_state_ = true;
    if (strlen(sentence) > 6 && strncmp(sentence + 3, "RMC", 3) == 0) rmc_in_window_++;
    parseSentence(sentence);  // sets data.new_data on RMC/GGA
}

void GPS::processBytes(const uint8_t *bytes, size_t n, uint32_t now) {
    for (size_t i = 0; i < n; i++) {
        char c = (char)bytes[i];
        ubxByte(bytes[i]);

        if (c == '$') {
            buffer_index = 0;  // resync on every sentence start
        } else if (buffer_index == 0) {
            continue;
        }

        if (c == '\n' || c == '\r') {
            buffer[buffer_index] = '\0';
            onSentence(buffer, now);
            buffer_index = 0;
            continue;
        }

        if (buffer_index < sizeof(buffer) - 1) {
            buffer[buffer_index++] = c;
        } else {
            buffer_index = 0;  // overlong line, drop
        }
    }
}

void GPS::manageLink(uint32_t now) {
    // Measured output rate, 2 s windows
    if (now - rate_window_start_ms_ >= 2000) {
        rate_measured_ = rmc_in_window_ * 1000.0f / (float)(now - rate_window_start_ms_);
        rmc_in_window_ = 0;
        rate_window_start_ms_ = now;
    }

    bool heard = heard_in_state_;
    uint32_t in_state = now - state_since_ms_;
    bool want_config = type_ == GPS_TYPE_UBLOX && !cfg_given_up_;

    switch (state_) {
        case GpsLinkState::DETECT:
            if (heard) {
                if (want_config && !(baud_ == kConfigBaud && cfg_acked_)) {
                    cfg_attempts_++;
                    found_baud_index_ = baud_index_;
                    cfg_acked_ = false;
                    sendBaudConfig();
                    enterState(GpsLinkState::CFG_BAUD, now);
                } else {
                    enterState(GpsLinkState::RUNNING, now);
                }
            } else if (in_state >= kDetectWindowMs) {
                baud_index_ = (baud_index_ + 1) % kBaudCount;
                setBaud(kBauds[baud_index_]);
                enterState(GpsLinkState::DETECT, now);
            }
            break;

        case GpsLinkState::CFG_BAUD:
            // Wait until the frames have left the UART (plus margin), then follow the module.
            if (uart_wait_tx_done(uart_num, 0) == ESP_OK && in_state >= 50) {
                for (int i = 0; i < kBaudCount; i++) if (kBauds[i] == kConfigBaud) baud_index_ = i;
                setBaud(kConfigBaud);
                sendRateConfig();
                rate_retries_ = 0;
                enterState(GpsLinkState::VERIFY, now);
            } else if (in_state >= 500) {
                enterState(GpsLinkState::DETECT, now);  // TX stuck: start over
            }
            break;

        case GpsLinkState::VERIFY:
            // The module may still have been sending at the old baud when the rate config
            // went out: resend it until it is acknowledged.
            if (!cfg_acked_ && in_state >= kRateRetryMs * (uint32_t)(rate_retries_ + 1)) {
                rate_retries_++;
                sendRateConfig();
            }
            if (heard && (cfg_acked_ || in_state >= 1500)) {
                // NMEA at 115200. No ACK at all: not a u-blox that understood us; carry on.
                enterState(GpsLinkState::RUNNING, now);
            } else if (in_state >= kVerifyTimeoutMs) {
                // Module did not follow to 115200 (not a u-blox, or the switch was lost).
                // Back to the baud it was found at (not a full scan).
                if (cfg_attempts_ >= kMaxCfgAttempts) cfg_given_up_ = true;
                baud_index_ = found_baud_index_;
                setBaud(kBauds[baud_index_]);
                enterState(GpsLinkState::DETECT, now);
            }
            break;

        case GpsLinkState::RUNNING:
            if (now - last_sentence_ms_ >= kLinkLostMs) {
                // Silent: unplugged, or it restarted at its default baud without our settings.
                cfg_acked_ = false;
                cfg_attempts_ = 0;
                cfg_given_up_ = false;
                baud_index_ = 0;              // a power-cycled module is back at its default
                setBaud(kBauds[0]);
                enterState(GpsLinkState::DETECT, now);
            }
            break;
    }
}

void GPS::update() {
    data.new_data = false;
    uint32_t now = millis();

    uint8_t temp_buffer[128];
    while (true) {
        size_t bytes_available = 0;
        uart_get_buffered_data_len(uart_num, &bytes_available);
        if (bytes_available == 0) break;
        if (bytes_available > sizeof(temp_buffer)) bytes_available = sizeof(temp_buffer);

        int len = uart_read_bytes(uart_num, temp_buffer, bytes_available, 0);
        if (len <= 0) break;
        processBytes(temp_buffer, (size_t)len, now);
    }
    manageLink(now);
}
