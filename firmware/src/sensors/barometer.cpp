#include "barometer.h"
#include "../config/config.h"
#include <math.h>

#define BMP280_REG_ID       0xD0
#define BMP280_REG_RESET    0xE0
#define BMP280_REG_STATUS   0xF3
#define BMP280_REG_CTRL     0xF4
#define BMP280_REG_CONFIG   0xF5
#define BMP280_REG_DATA     0xF7

#define BMP280_CHIP_ID      0x58
#define BMP280_RESET_VALUE  0xB6

#define SEA_LEVEL_PRESSURE  101325.0f

Barometer::Barometer(uint8_t addr)
    : i2c_addr(addr),
      altitude(0.0f), prev_altitude(0.0f),
      pressure_filt(0.0f), ground_pressure(SEA_LEVEL_PRESSURE),
      vert_speed(0.0f), vert_speed_filtered(0.0f),
      last_update(0), initialized(false) {
}

bool Barometer::readCalibration() {
    uint8_t calib[26];
    Wire.beginTransmission(i2c_addr);
    Wire.write(0x88);
    if (Wire.endTransmission() != 0) return false;

    Wire.requestFrom(i2c_addr, (uint8_t)26);
    if (Wire.available() != 26) return false;

    for (int i = 0; i < 26; i++) {
        calib[i] = Wire.read();
    }

    dig_T1 = (calib[1] << 8) | calib[0];
    dig_T2 = (int16_t)((calib[3] << 8) | calib[2]);
    dig_T3 = (int16_t)((calib[5] << 8) | calib[4]);

    dig_P1 = (calib[7] << 8) | calib[6];
    dig_P2 = (int16_t)((calib[9] << 8) | calib[8]);
    dig_P3 = (int16_t)((calib[11] << 8) | calib[10]);
    dig_P4 = (int16_t)((calib[13] << 8) | calib[12]);
    dig_P5 = (int16_t)((calib[15] << 8) | calib[14]);
    dig_P6 = (int16_t)((calib[17] << 8) | calib[16]);
    dig_P7 = (int16_t)((calib[19] << 8) | calib[18]);
    dig_P8 = (int16_t)((calib[21] << 8) | calib[20]);
    dig_P9 = (int16_t)((calib[23] << 8) | calib[22]);

    return true;
}

bool Barometer::begin() {
    Wire.beginTransmission(i2c_addr);
    Wire.write(BMP280_REG_ID);
    if (Wire.endTransmission() != 0) return false;

    Wire.requestFrom(i2c_addr, (uint8_t)1);
    if (Wire.available() != 1) return false;

    uint8_t chip_id = Wire.read();
    if (chip_id != BMP280_CHIP_ID) return false;

    Wire.beginTransmission(i2c_addr);
    Wire.write(BMP280_REG_RESET);
    Wire.write(BMP280_RESET_VALUE);
    if (Wire.endTransmission() != 0) return false;

    delay(10);

    if (!readCalibration()) return false;

    Wire.beginTransmission(i2c_addr);
    Wire.write(BMP280_REG_CTRL);
    Wire.write(0x53);  // osrs_t=x2, osrs_p=x8, normal mode (~44 Hz with t_sb=0.5 ms)
    if (Wire.endTransmission() != 0) return false;

    Wire.beginTransmission(i2c_addr);
    Wire.write(BMP280_REG_CONFIG);
    Wire.write(0x08);  // t_sb=0.5ms, IIR filter=x4, spi3w_en=0
    if (Wire.endTransmission() != 0) return false;

    delay(100);

    // Average a few samples for the initial ground reference.
    float sum = 0.0f;
    int good = 0;
    for (int i = 0; i < 20; i++) {
        int32_t rT, rP, t_fine;
        if (readRaw(rT, rP)) {
            compensateTemperature(rT, t_fine);
            float p = compensatePressure(rP, t_fine);
            if (p > 30000.0f && p < 110000.0f) { sum += p; good++; }
        }
        delay(25);
    }
    if (good == 0) return false;
    pressure_filt = sum / good;
    ground_pressure = pressure_filt;

    initialized = true;
    return true;
}

// Burst-read pressure + temperature (0xF7..0xFC) in one transaction so the
// pair comes from the same conversion.
bool Barometer::readRaw(int32_t &raw_T, int32_t &raw_P) {
    Wire.beginTransmission(i2c_addr);
    Wire.write(BMP280_REG_DATA);
    if (Wire.endTransmission() != 0) return false;

    if (Wire.requestFrom(i2c_addr, (uint8_t)6) != 6) return false;
    uint8_t d[6];
    for (int i = 0; i < 6; i++) d[i] = Wire.read();

    raw_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
    raw_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
    return raw_P != 0x80000 && raw_T != 0x80000;  // 0x80000 = measurement skipped
}

float Barometer::compensateTemperature(int32_t raw_T, int32_t &t_fine) {
    int32_t var1, var2;
    var1 = ((((raw_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    var2 = (((((raw_T >> 4) - ((int32_t)dig_T1)) *
              ((raw_T >> 4) - ((int32_t)dig_T1))) >> 12) *
            ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) / 256;
}

float Barometer::compensatePressure(int32_t raw_P, int32_t t_fine) {
    int64_t var1, var2, p;
    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)dig_P6;
    var2 = var2 + ((var1 * (int64_t)dig_P5) << 17);
    var2 = var2 + (((int64_t)dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)dig_P3) >> 8) +
           ((var1 * (int64_t)dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)dig_P1) >> 33;

    if (var1 == 0) return 0;

    p = 1048576 - raw_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7) << 4);

    return (float)p / 256.0f;
}

float Barometer::calculateAltitude(float pressure) {
    return 44330.0f * (1.0f - powf(pressure / ground_pressure, 0.190284f));
}

bool Barometer::read() {
    if (!initialized) return false;

    int32_t raw_T, raw_P, t_fine;
    if (!readRaw(raw_T, raw_P)) return false;
    compensateTemperature(raw_T, t_fine);
    float press = compensatePressure(raw_P, t_fine);
    if (press < 30000.0f || press > 110000.0f) return false;

    pressure_filt = 0.7f * pressure_filt + 0.3f * press;
    altitude = calculateAltitude(pressure_filt);

    uint32_t now = millis();
    float dt = (now - last_update) / 1000.0f;
    if (last_update > 0 && dt > 0.005f && dt < 1.0f) {
        vert_speed = (altitude - prev_altitude) / dt;
        vert_speed_filtered = 0.9f * vert_speed_filtered + 0.1f * vert_speed;
    }
    prev_altitude = altitude;
    last_update = now;

    return true;
}

void Barometer::setGroundReference() {
    if (!initialized) return;
    ground_pressure = pressure_filt;
    altitude = 0.0f;
    prev_altitude = 0.0f;
}

BarometerData Barometer::getData() const {
    BarometerData d;
    d.altitude = altitude;
    d.vertical_speed = vert_speed_filtered;
    d.timestamp = last_update;
    d.valid = initialized && (last_update > 0);
    d.pressure = 0;
    d.temperature = 0;
    return d;
}
