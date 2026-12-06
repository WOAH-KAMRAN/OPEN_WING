#ifndef MPU6050_H
#define MPU6050_H

#include <Arduino.h>
#include <Wire.h>

struct MPU6050Data {
    float accel_x, accel_y, accel_z;  // g
    float gyro_x, gyro_y, gyro_z;     // rad/s
    float temp;                       // °C
    uint32_t timestamp;
};

class MPU6050 {
private:
    uint8_t device_address;
    uint8_t who_am_i;
    float accel_scale, gyro_scale;
    float gyro_bias_x, gyro_bias_y, gyro_bias_z;
    uint16_t sample_rate_hz;
    uint8_t gyro_scale_sel, accel_scale_sel;
    uint8_t last_raw[14];
    bool last_fresh;
    int16_t last_gyro_raw[3];
    
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegister(uint8_t reg, uint8_t &value);
    bool readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);
    
public:
    MPU6050(uint8_t addr = 0x68);
    
    // Accepts MPU6050 (0x68) and register-compatible MPU6500/9250/9255 clones.
    bool begin();
    bool configure(uint16_t sample_rate = 400);
    // Re-wake and re-configure without delays (recovery after a brown-out reset of the chip).
    bool wake();
    // Boot calibration: averages `samples` readings, retries while the aircraft moves.
    // Returns false if it never got a still window (bias is then left at zero).
    bool calibrateGyro(uint16_t samples, float max_std_dps, uint8_t retries);
    // Runtime calibration support: raw gyro of the last read, and setting the bias directly.
    void getLastGyroRaw(int16_t &gx, int16_t &gy, int16_t &gz) const {
        gx = last_gyro_raw[0]; gy = last_gyro_raw[1]; gz = last_gyro_raw[2];
    }
    void setGyroBiasRaw(float bx, float by, float bz) { gyro_bias_x = bx; gyro_bias_y = by; gyro_bias_z = bz; }
    float gyroLsbPerDps() const { return gyro_scale; }
    uint8_t whoAmI() const { return who_am_i; }
    // False when the last successful read returned exactly the same 14 bytes as the one
    // before (sensor registers no longer updating). Sensor noise makes this practically
    // impossible for a live sensor read at its output rate.
    bool lastSampleFresh() const { return last_fresh; }
    bool readRaw(int16_t &ax, int16_t &ay, int16_t &az,
                 int16_t &gx, int16_t &gy, int16_t &gz);
    bool readScaled(MPU6050Data &data);
    bool setAccelScale(uint8_t scale);
    bool setGyroScale(uint8_t scale);
    float getGyroBiasX() const { return gyro_bias_x; }
    float getGyroBiasY() const { return gyro_bias_y; }
    float getGyroBiasZ() const { return gyro_bias_z; }
};

#endif
