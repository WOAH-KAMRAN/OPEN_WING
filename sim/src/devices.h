#pragma once
// Register/byte-level models of the flight controller's peripherals. The firmware's
// real drivers talk to these through the simulated I2C bus / UARTs / LEDC.
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>
#include "hal_bridge.h"
#include "math3d.h"
#include "rng.h"

// Sensor board mounting: rotation from body FRD to the chip's axes.
// Default: chip X forward, Y left, Z up (breakout lying flat, components up).
Mat3 mountMatrix(double roll_deg, double pitch_deg, double yaw_deg);

// ---------------------------------------------------------------------------------
class MPU6050Device : public simhal::I2CDevice {
public:
    Mat3 mount = mountMatrix(0, 0, 0);
    double gyro_bias_sigma_dps = 1.0, gyro_noise_dps = 0.08, gyro_bias_walk_dps = 0.002;
    double accel_bias_sigma_mps2 = 0.08, accel_noise_mps2 = 0.04, accel_scale_err = 0.01;
    double vibration_g = 0.35;   // rms at full motor rpm (pre-DLPF)
    Vec3 accel_bias_fixed;       // m/s^2, sensor axes, added to the random bias (set imu_accel_error)
    Vec3 accel_scale_fixed = Vec3(1, 1, 1);
    bool frozen = false;         // fault: registers stop updating (sensor hang)
    uint64_t saturations = 0;

    void reset(Rng &rng);
    void update(double dt, const Vec3 &sf_body, const Vec3 &omega_body, double motor, double temp_c, Rng &rng);
    void i2cWrite(const uint8_t *d, size_t n) override;
    void i2cRead(uint8_t *out, size_t n) override;
    double sampleRateHz() const;
    Vec3 accelBias() const { return abias_; }    // m/s^2 (truth, for calibration checks)
    Vec3 accelScale() const { return ascale_; }

private:
    uint8_t reg_[128] = {0};
    uint8_t ptr_ = 0;
    Vec3 gbias_, abias_, ascale_, gfilt_, afilt_;
    int since_sample_ = 0;
};

// ---------------------------------------------------------------------------------
class BMP280Device : public simhal::I2CDevice {
public:
    double noise_scale = 1.0;
    bool frozen = false;
    void reset(Rng &rng);
    void update(double dt, double pressure_pa, double temp_c, Rng &rng);
    void i2cWrite(const uint8_t *d, size_t n) override;
    void i2cRead(uint8_t *out, size_t n) override;
    double lastPressure() const { return p_filt_; }

private:
    uint8_t reg_[256] = {0};
    uint8_t ptr_ = 0;
    double conv_timer_ = 0, p_filt_ = -1, t_filt_ = 25;
    void writeData(double p, double t);
};

// ---------------------------------------------------------------------------------
class QMC5883Device : public simhal::I2CDevice {
public:
    Mat3 mount = mountMatrix(0, 0, 0);
    double noise_gauss = 0.002;
    Vec3 hard_iron_gauss{0.02, -0.01, 0.03};
    Vec3 motor_interference_gauss_per_A{0.004, 0.0, -0.006};
    bool frozen = false;
    void reset(Rng &rng);
    void update(double dt, const Vec3 &field_body, double current_a, Rng &rng);
    void i2cWrite(const uint8_t *d, size_t n) override;
    void i2cRead(uint8_t *out, size_t n) override;

private:
    uint8_t reg_[16] = {0};
    uint8_t ptr_ = 0;
    double timer_ = 0;
};

// ---------------------------------------------------------------------------------
struct GeoOrigin {
    double lat = 47.397742, lon = 8.545594;  // launch point
    void toLatLon(double n, double e, double &lat_out, double &lon_out) const;
    void toNE(double lat_in, double lon_in, double &n, double &e) const;
};

// u-blox-like GPS module. Power-on defaults like a real u-blox: 9600 baud, 1 Hz, NMEA
// RMC GGA GSA GSV VTG GLL. Understands UBX configuration from the FC (model M8: CFG-PRT /
// CFG-RATE / CFG-MSG / CFG-NAV5; model M10: CFG-VALSET only) and answers ACK/NAK, or none
// of it (model NMEA).
class GPSDevice : public simhal::UartListener {
public:
    enum Mode { NORMAL, NO_FIX, SILENT };
    enum Model { UBLOX_M8, UBLOX_M10, NMEA_ONLY };
    int pin = 32;               // MCU RX pin the module's TX is wired to
    int baud = 9600;
    double rate_hz = 1.0;
    Model model = UBLOX_M8;
    bool out_extra = true;      // GSA/GSV/VTG/GLL enabled (u-blox default)
    int dyn_model = 0;          // 0 portable (default), 8 airborne <4g
    uint64_t ubx_frames = 0, ubx_bad = 0, rx_baud_mismatch = 0;
    double fix_time_s = 8.0;    // time to first fix after power-up
    int sats = 10;
    double hdop = 0.9;
    double latency_s = 0.12;
    double horiz_sigma = 1.2, vert_sigma = 2.5, vel_sigma = 0.08;
    std::string talker = "GN";
    Mode mode = NORMAL;
    GeoOrigin origin;
    double field_msl = 400;

    uint64_t bytes_sent = 0, bytes_delivered = 0, bytes_overflow = 0;

    void reset(Rng &rng);
    void glitch(double north_m, double east_m) { glitch_n_ = north_m; glitch_e_ = east_m; }
    void tick(double t, double dt, const Vec3 &pos, const Vec3 &vel, Rng &rng);
    std::string lastSentence() const { return last_sentence_; }
    void uartRx(const uint8_t *data, size_t n, int baud) override;   // FC -> module
    // Power cycle: back to the defaults (no battery-backed RAM).
    void powerCycle();

private:
    void handleUbx(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len);
    void sendUbxAck(bool ack, uint8_t cls, uint8_t id);
    std::vector<uint8_t> rxbuf_;
    int pending_baud_ = 0;      // applied once the ACK has been sent
    struct Sample { double t; Vec3 pos, vel; };
    std::deque<Sample> history_;
    std::deque<uint8_t> txq_;
    double next_epoch_ = 0, byte_credit_ = 0;
    GaussMarkov en_, ee_, ed_;
    double glitch_n_ = 0, glitch_e_ = 0;
    std::string last_sentence_;
    void emit(const std::string &body);
};

// ---------------------------------------------------------------------------------
class IBUSReceiver {
public:
    enum Failsafe { RXFS_SILENT, RXFS_THROTTLE, RXFS_HOLD };
    int pin = 16;
    int baud = 115200;
    bool link_up = true;
    Failsafe failsafe = RXFS_THROTTLE;
    uint16_t fs_throttle = 900;
    double byte_error_rate = 0.0;
    uint16_t channels[14];
    uint64_t frames_sent = 0, bytes_delivered = 0;

    IBUSReceiver();
    void tick(double t, double dt, Rng &rng);

private:
    double next_frame_ = 0;
    uint16_t last_[14];
    std::deque<uint8_t> txq_;
    double byte_credit_ = 0;
};

// ---------------------------------------------------------------------------------
// Telemetry radio on the FC's telemetry TX pin: decodes the 64-byte v2 packets.
class TelemetryRadio : public simhal::UartListener {
public:
    int expected_baud = 115200;
    uint64_t bytes = 0, packets_ok = 0, packets_bad = 0, baud_mismatch = 0;
    struct Packet { double t; float roll, pitch, yaw; uint16_t rc[6]; uint8_t mode, flags, heartbeat; };
    Packet last{};
    std::function<void(const uint8_t *, size_t)> on_raw;  // e.g. WebSocket bridge
    void uartRx(const uint8_t *data, size_t n, int baud) override;

private:
    std::vector<uint8_t> buf_;
};
