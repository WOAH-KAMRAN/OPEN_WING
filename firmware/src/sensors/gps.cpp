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

bool GPS::begin() {
    uart_config_t uart_config = {
        .baud_rate = 9600,  // u-blox default. Consider configuring the module for 5-10 Hz output.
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

    err = uart_driver_install(uart_num, 1024, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return false;
    }

    return true;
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

void GPS::update() {
    data.new_data = false;

    uint8_t temp_buffer[128];
    while (true) {
        size_t bytes_available = 0;
        uart_get_buffered_data_len(uart_num, &bytes_available);
        if (bytes_available == 0) return;
        if (bytes_available > sizeof(temp_buffer)) bytes_available = sizeof(temp_buffer);

        int len = uart_read_bytes(uart_num, temp_buffer, bytes_available, 0);
        if (len <= 0) return;

        for (int i = 0; i < len; i++) {
            char c = (char)temp_buffer[i];

            if (c == '$') {
                buffer_index = 0;  // resync on every sentence start
            } else if (buffer_index == 0) {
                continue;
            }

            if (c == '\n' || c == '\r') {
                buffer[buffer_index] = '\0';
                parseSentence(buffer);  // sets data.new_data on success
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
}
