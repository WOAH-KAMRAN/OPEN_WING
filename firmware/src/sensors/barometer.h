#ifndef BAROMETER_H
#define BAROMETER_H

#include <Arduino.h>
#include <Wire.h>

struct BarometerData {
    float pressure;      // Pa
    float temperature;   // C
    float altitude;      // Meters above ground reference (set at boot / arming)
    float vertical_speed; // m/s (positive up)
    uint32_t timestamp;
    bool valid;
};

class Barometer {
private:
    uint8_t i2c_addr;
    uint16_t dig_T1;
    int16_t dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

    float altitude;          // relative to ground_pressure
    float prev_altitude;
    float pressure_filt;     // Pa, low-pass filtered
    float ground_pressure;   // Pa, reference for altitude = 0
    float vert_speed;
    float vert_speed_filtered;
    uint32_t last_update;
    bool initialized;

    bool readCalibration();
    bool readRaw(int32_t &raw_T, int32_t &raw_P);
    float compensateTemperature(int32_t raw_T, int32_t &t_fine);
    float compensatePressure(int32_t raw_P, int32_t t_fine);
    float calculateAltitude(float pressure);

public:
    Barometer(uint8_t addr = 0x76);

    bool begin();
    bool read();
    // Make the current pressure the altitude zero (call at arming).
    void setGroundReference();
    BarometerData getData() const;

    float getAltitude() const { return altitude; }
    float getVerticalSpeed() const { return vert_speed_filtered; }
    uint32_t getTimestamp() const { return last_update; }
    bool isInitialized() const { return initialized; }
};

#endif
