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

class GPS {
private:
    uart_port_t uart_num;
    char buffer[128];
    uint16_t buffer_index;
    GPSData data;
    bool rmc_active;

    bool parseRMC(char **f, int n);
    bool parseGGA(char **f, int n);
    static bool validateChecksum(const char *sentence);
    static double parseDegrees(const char *str);
    static int splitFields(char *s, char **fields, int max_fields);

public:
    GPS(uart_port_t uart_num = UART_NUM_2);

    bool begin();
    void update();
    GPSData getData() { return data; }
    bool hasNewData() { return data.new_data; }
    bool hasFix() { return data.fix_valid; }

    // Parse one NMEA sentence (no trailing CR/LF). Public for host tests.
    bool parseSentence(const char *sentence);
};

#endif
