#include "mpu6050.h"
#include "../config/config.h"
#include "../system/log.h"
#include "gyro_cal.h"
#include <math.h>
#include <string.h>

// MPU6050 register addresses
#define MPU6050_ADDR_AD0_LOW     0x68
#define MPU6050_ADDR_AD0_HIGH    0x69
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_GYRO_CONFIG  0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_TEMP_OUT_H   0x41
#define MPU6050_REG_GYRO_XOUT_H  0x43
#define MPU6050_REG_SMPLRT_DIV   0x19

// Scale factors
#define ACCEL_SCALE_2G   16384.0f
#define ACCEL_SCALE_4G   8192.0f
#define ACCEL_SCALE_8G   4096.0f
#define ACCEL_SCALE_16G  2048.0f

#define GYRO_SCALE_250DPS  131.0f
#define GYRO_SCALE_500DPS  65.5f
#define GYRO_SCALE_1000DPS 32.8f
#define GYRO_SCALE_2000DPS 16.4f

MPU6050::MPU6050(uint8_t addr) : device_address(addr), who_am_i(0),
                                   accel_scale(ACCEL_SCALE_2G),
                                   gyro_scale(GYRO_SCALE_250DPS),
                                   gyro_bias_x(0), gyro_bias_y(0), gyro_bias_z(0),
                                   sample_rate_hz(400), gyro_scale_sel(2), accel_scale_sel(2),
                                   last_fresh(true) {
    memset(last_raw, 0, sizeof(last_raw));
    memset(last_gyro_raw, 0, sizeof(last_gyro_raw));
}

bool MPU6050::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(device_address);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
}

bool MPU6050::readRegister(uint8_t reg, uint8_t &value) {
    Wire.beginTransmission(device_address);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return false;
    
    Wire.requestFrom(device_address, (uint8_t)1);
    if (Wire.available() < 1) return false;
    
    value = Wire.read();
    return true;
}

bool MPU6050::readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length) {
    Wire.beginTransmission(device_address);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return false;
    
    Wire.requestFrom(device_address, length);
    for (uint8_t i = 0; i < length; i++) {
        if (Wire.available()) {
            buffer[i] = Wire.read();
        } else {
            return false;
        }
    }
    return true;
}

bool MPU6050::begin() {
    // Wake up MPU6050 (the I2C bus is started by the caller with the board's pins)
    if (!writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00)) {
        return false;
    }
    
    delay(100);
    
    // Verify device ID
    if (!readRegister(0x75, who_am_i)) return false;
    // 0x68 MPU6050, 0x70 MPU6500, 0x71 MPU9250, 0x73 MPU9255: same accel/gyro register map.
    if (who_am_i != 0x68 && who_am_i != 0x70 && who_am_i != 0x71 && who_am_i != 0x73) {
        LOG_ERR("IMU: unexpected WHO_AM_I 0x%02X", who_am_i);
        return false;
    }
    return true;
}

bool MPU6050::wake() {
    if (!writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00)) return false;
    if (!writeRegister(MPU6050_REG_CONFIG, 0x03)) return false;
    uint16_t div = 1000 / sample_rate_hz - 1;
    if (!writeRegister(MPU6050_REG_SMPLRT_DIV, (uint8_t)(div > 255 ? 255 : div))) return false;
    return setGyroScale(gyro_scale_sel) && setAccelScale(accel_scale_sel);
}

bool MPU6050::configure(uint16_t sample_rate) {
    // DLPF config 3 = 44 Hz bandwidth. With the DLPF enabled (1..6) the gyro
    // output rate is 1 kHz, not 8 kHz; sample rate = 1 kHz / (1 + divider).
    if (!writeRegister(MPU6050_REG_CONFIG, 0x03)) return false;

    if (sample_rate == 0 || sample_rate > 1000) sample_rate = 1000;
    sample_rate_hz = sample_rate;
    uint16_t div = 1000 / sample_rate - 1;
    if (div > 255) div = 255;
    if (!writeRegister(MPU6050_REG_SMPLRT_DIV, (uint8_t)div)) return false;

    // Fixed-wing roll rates exceed 250 deg/s and turns/turbulence exceed 2 g:
    // use +/-1000 deg/s and +/-8 g so the sensors don't saturate.
    if (!setGyroScale(2)) return false;
    if (!setAccelScale(2)) return false;

    delay(10);
    return true;
}

bool MPU6050::setAccelScale(uint8_t scale) {
    // scale: 0=±2g, 1=±4g, 2=±8g, 3=±16g
    if (!writeRegister(MPU6050_REG_ACCEL_CONFIG, scale << 3)) return false;
    accel_scale_sel = scale;

    switch (scale) {
        case 0: accel_scale = ACCEL_SCALE_2G; break;
        case 1: accel_scale = ACCEL_SCALE_4G; break;
        case 2: accel_scale = ACCEL_SCALE_8G; break;
        case 3: accel_scale = ACCEL_SCALE_16G; break;
    }
    return true;
}

bool MPU6050::setGyroScale(uint8_t scale) {
    // scale: 0=±250dps, 1=±500dps, 2=±1000dps, 3=±2000dps
    if (!writeRegister(MPU6050_REG_GYRO_CONFIG, scale << 3)) return false;
    gyro_scale_sel = scale;

    switch (scale) {
        case 0: gyro_scale = GYRO_SCALE_250DPS; break;
        case 1: gyro_scale = GYRO_SCALE_500DPS; break;
        case 2: gyro_scale = GYRO_SCALE_1000DPS; break;
        case 3: gyro_scale = GYRO_SCALE_2000DPS; break;
    }
    return true;
}

bool MPU6050::calibrateGyro(uint16_t samples, float max_std_dps, uint8_t retries) {
    GyroCalAccumulator acc;
    float max_std_lsb = max_std_dps * gyro_scale;
    for (uint8_t attempt = 0; attempt <= retries; attempt++) {
        acc.reset();
        for (uint16_t i = 0; i < samples; i++) {
            int16_t ax, ay, az, gx, gy, gz;
            if (readRaw(ax, ay, az, gx, gy, gz)) acc.add(gx, gy, gz);
            delay(2);
        }
        if (acc.count() < samples / 2) {
            LOG_ERR("Gyro calibration: only %u of %u samples read", (unsigned)acc.count(), samples);
            continue;
        }
        if (!acc.still(max_std_lsb)) {
            LOG_WARN("Gyro calibration: aircraft moving (%.2f deg/s rms), retrying - keep it still",
                     acc.maxStd() / gyro_scale);
            continue;
        }
        gyro_bias_x = acc.mean(0);
        gyro_bias_y = acc.mean(1);
        gyro_bias_z = acc.mean(2);
        LOG_INFO("Gyro bias: %.1f %.1f %.1f LSB (noise %.2f deg/s)", gyro_bias_x, gyro_bias_y,
                 gyro_bias_z, acc.maxStd() / gyro_scale);
        return true;
    }
    LOG_ERR("Gyro calibration FAILED: never still");
    return false;
}

bool MPU6050::readRaw(int16_t &ax, int16_t &ay, int16_t &az,
                      int16_t &gx, int16_t &gy, int16_t &gz) {
    uint8_t buffer[14];
    
    if (!readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 14)) {
        return false;
    }
    last_fresh = memcmp(buffer, last_raw, sizeof(buffer)) != 0;
    memcpy(last_raw, buffer, sizeof(buffer));
    
    ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    az = (int16_t)((buffer[4] << 8) | buffer[5]);
    
    
    gx = (int16_t)((buffer[8] << 8) | buffer[9]);
    gy = (int16_t)((buffer[10] << 8) | buffer[11]);
    gz = (int16_t)((buffer[12] << 8) | buffer[13]);
    last_gyro_raw[0] = gx; last_gyro_raw[1] = gy; last_gyro_raw[2] = gz;

    return true;
}

bool MPU6050::readScaled(MPU6050Data &data) {
    int16_t ax, ay, az, gx, gy, gz;
    
    if (!readRaw(ax, ay, az, gx, gy, gz)) {
        return false;
    }
    
    // Convert to physical units
    data.accel_x = ax / accel_scale;
    data.accel_y = ay / accel_scale;
    data.accel_z = az / accel_scale;
    
    // Subtract gyro bias and convert to rad/s
    data.gyro_x = ((float)gx - gyro_bias_x) / gyro_scale * (M_PI / 180.0f);
    data.gyro_y = ((float)gy - gyro_bias_y) / gyro_scale * (M_PI / 180.0f);
    data.gyro_z = ((float)gz - gyro_bias_z) / gyro_scale * (M_PI / 180.0f);
    
    // Temperature (not used in AHRS but available)
    // data.temp = temp_raw / 340.0f + 36.53f;
    
    data.timestamp = micros();
    
    return true;
}
