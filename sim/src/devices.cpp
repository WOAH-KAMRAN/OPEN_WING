#include "devices.h"
#include <cstdio>
#include <cstring>

Mat3 mountMatrix(double roll_deg, double pitch_deg, double yaw_deg) {
    Mat3 flu;  // FRD -> chip (X fwd, Y left, Z up)
    flu.m[1][1] = -1;
    flu.m[2][2] = -1;
    // Extra rotation of the board, expressed in chip axes
    Mat3 extra = Mat3::fromEuler(roll_deg * kDeg, pitch_deg * kDeg, yaw_deg * kDeg).transpose();
    return extra * flu;
}

static int16_t sat16(double v, uint64_t *sat_count) {
    if (v > 32767) { if (sat_count) (*sat_count)++; return 32767; }
    if (v < -32768) { if (sat_count) (*sat_count)++; return -32768; }
    return (int16_t)std::lround(v);
}

// =================================== MPU6050 ======================================
static const double kDlpfHz[8] = {260, 184, 94, 44, 21, 10, 5, 260};

void MPU6050Device::reset(Rng &rng) {
    memset(reg_, 0, sizeof reg_);
    reg_[0x6B] = 0x40;  // PWR_MGMT_1: SLEEP after power-up
    reg_[0x75] = 0x68;  // WHO_AM_I
    gbias_ = Vec3(rng.gauss(gyro_bias_sigma_dps), rng.gauss(gyro_bias_sigma_dps), rng.gauss(gyro_bias_sigma_dps)) * kDeg;
    abias_ = Vec3(rng.gauss(accel_bias_sigma_mps2), rng.gauss(accel_bias_sigma_mps2), rng.gauss(accel_bias_sigma_mps2)) + accel_bias_fixed;
    ascale_ = Vec3((1 + rng.gauss(accel_scale_err)) * accel_scale_fixed.x, (1 + rng.gauss(accel_scale_err)) * accel_scale_fixed.y,
                   (1 + rng.gauss(accel_scale_err)) * accel_scale_fixed.z);
    gfilt_ = afilt_ = Vec3();
    since_sample_ = 0;
    saturations = 0;
}

double MPU6050Device::sampleRateHz() const {
    int dlpf = reg_[0x1A] & 7;
    double base = (dlpf == 0 || dlpf == 7) ? 8000.0 : 1000.0;
    return base / (1 + reg_[0x19]);
}

void MPU6050Device::update(double dt, const Vec3 &sf_body, const Vec3 &omega_body, double motor, double temp_c, Rng &rng) {
    if (reg_[0x6B] & 0x40) return;  // asleep: data registers keep their old (zero) values
    // Sensor errors in chip frame
    Vec3 w = mount * omega_body;
    Vec3 a = mount * sf_body;
    gbias_ += Vec3(rng.gauss(1), rng.gauss(1), rng.gauss(1)) * (gyro_bias_walk_dps * kDeg * std::sqrt(dt));
    double vib = vibration_g * kG * motor * motor;
    Vec3 wm = w + gbias_ + Vec3(rng.gauss(gyro_noise_dps), rng.gauss(gyro_noise_dps), rng.gauss(gyro_noise_dps)) * (kDeg * 3.0);
    Vec3 am(a.x * ascale_.x, a.y * ascale_.y, a.z * ascale_.z);
    am += abias_ + Vec3(rng.gauss(accel_noise_mps2 * 3 + vib), rng.gauss(accel_noise_mps2 * 3 + vib),
                        rng.gauss(accel_noise_mps2 * 3 + vib));
    // Digital low-pass filter (first order approximation of the DLPF_CFG setting)
    double fc = kDlpfHz[reg_[0x1A] & 7];
    double k = dt / (dt + 1.0 / (2 * kPi * fc));
    gfilt_ = gfilt_ + (wm - gfilt_) * k;
    afilt_ = afilt_ + (am - afilt_) * k;

    // Output registers update at the configured sample rate
    int period_ticks = (int)std::lround(1000.0 / std::min(sampleRateHz(), 1000.0));
    if (++since_sample_ < period_ticks || frozen) return;
    since_sample_ = 0;
    static const double kGyroLsb[4] = {131.0, 65.5, 32.8, 16.4};
    static const double kAccelLsb[4] = {16384, 8192, 4096, 2048};
    double glsb = kGyroLsb[(reg_[0x1B] >> 3) & 3];
    double alsb = kAccelLsb[(reg_[0x1C] >> 3) & 3];
    int16_t v[7];
    v[0] = sat16(afilt_.x / kG * alsb, &saturations);
    v[1] = sat16(afilt_.y / kG * alsb, &saturations);
    v[2] = sat16(afilt_.z / kG * alsb, &saturations);
    v[3] = sat16((temp_c - 36.53) * 340.0, nullptr);
    v[4] = sat16(gfilt_.x / kDeg * glsb, &saturations);
    v[5] = sat16(gfilt_.y / kDeg * glsb, &saturations);
    v[6] = sat16(gfilt_.z / kDeg * glsb, &saturations);
    for (int i = 0; i < 7; i++) {
        reg_[0x3B + 2 * i] = (uint8_t)((uint16_t)v[i] >> 8);
        reg_[0x3C + 2 * i] = (uint8_t)(v[i] & 0xFF);
    }
}

void MPU6050Device::i2cWrite(const uint8_t *d, size_t n) {
    if (n == 0) return;
    ptr_ = d[0] & 0x7F;
    for (size_t i = 1; i < n; i++) {
        uint8_t r = ptr_++ & 0x7F;
        if (r == 0x75 || (r >= 0x3B && r <= 0x48)) continue;  // read-only
        if (r == 0x6B && (d[i] & 0x80)) {  // DEVICE_RESET
            memset(reg_, 0, sizeof reg_);
            reg_[0x6B] = 0x40;
            reg_[0x75] = 0x68;
            continue;
        }
        reg_[r] = d[i];
    }
}

void MPU6050Device::i2cRead(uint8_t *out, size_t n) {
    for (size_t i = 0; i < n; i++) out[i] = reg_[ptr_++ & 0x7F];
}

// =================================== BMP280 =======================================
namespace {
const uint16_t T1 = 27504; const int16_t T2 = 26435, T3 = -1000;
const uint16_t P1 = 36477; const int16_t P2 = -10685, P3 = 3024, P4 = 2855, P5 = 140, P6 = -7, P7 = 15500, P8 = -14600, P9 = 6000;

int32_t tfine_of(int32_t raw_T) {  // Bosch reference integer compensation
    int32_t var1 = ((((raw_T >> 3) - ((int32_t)T1 << 1))) * ((int32_t)T2)) >> 11;
    int32_t var2 = (((((raw_T >> 4) - ((int32_t)T1)) * ((raw_T >> 4) - ((int32_t)T1))) >> 12) * ((int32_t)T3)) >> 14;
    return var1 + var2;
}
double press_of(int32_t raw_P, int32_t t_fine) {
    int64_t var1 = ((int64_t)t_fine) - 128000;
    int64_t var2 = var1 * var1 * (int64_t)P6;
    var2 = var2 + ((var1 * (int64_t)P5) << 17);
    var2 = var2 + (((int64_t)P4) << 35);
    var1 = ((var1 * var1 * (int64_t)P3) >> 8) + ((var1 * (int64_t)P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)P1) >> 33;
    if (var1 == 0) return 0;
    int64_t p = 1048576 - raw_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)P7) << 4);
    return (double)p / 256.0;
}
}  // namespace

void BMP280Device::reset(Rng &) {
    memset(reg_, 0, sizeof reg_);
    const uint16_t cal[12] = {T1, (uint16_t)T2, (uint16_t)T3, P1, (uint16_t)P2, (uint16_t)P3,
                              (uint16_t)P4, (uint16_t)P5, (uint16_t)P6, (uint16_t)P7, (uint16_t)P8, (uint16_t)P9};
    for (int i = 0; i < 12; i++) {
        reg_[0x88 + 2 * i] = cal[i] & 0xFF;
        reg_[0x89 + 2 * i] = cal[i] >> 8;
    }
    reg_[0xD0] = 0x58;
    reg_[0xF7] = 0x80; reg_[0xFA] = 0x80;  // reset values: 0x80000 = "no measurement"
    p_filt_ = -1;
    conv_timer_ = 0;
}

void BMP280Device::writeData(double p, double t) {
    // Invert the compensation (monotonic) by bisection so the driver's own maths
    // recovers exactly the simulated temperature/pressure.
    int32_t lo = 0, hi = (1 << 20) - 1;
    int32_t target_tf = (int32_t)std::lround(t * 5120.0);
    while (lo < hi) { int32_t mid = (lo + hi) / 2; if (tfine_of(mid) < target_tf) lo = mid + 1; else hi = mid; }
    int32_t raw_T = lo;
    int32_t tf = tfine_of(raw_T);
    lo = 0; hi = (1 << 20) - 1;
    while (lo < hi) { int32_t mid = (lo + hi) / 2; if (press_of(mid, tf) > p) lo = mid + 1; else hi = mid; }
    int32_t raw_P = lo;
    reg_[0xF7] = (raw_P >> 12) & 0xFF; reg_[0xF8] = (raw_P >> 4) & 0xFF; reg_[0xF9] = (raw_P & 0xF) << 4;
    reg_[0xFA] = (raw_T >> 12) & 0xFF; reg_[0xFB] = (raw_T >> 4) & 0xFF; reg_[0xFC] = (raw_T & 0xF) << 4;
}

void BMP280Device::update(double dt, double pressure_pa, double temp_c, Rng &rng) {
    uint8_t ctrl = reg_[0xF4], cfg = reg_[0xF5];
    if ((ctrl & 3) != 3 || frozen) return;  // only normal mode is modelled
    int osrs_t = (ctrl >> 5) & 7, osrs_p = (ctrl >> 2) & 7;
    auto os = [](int v) { return v == 0 ? 0 : (v >= 5 ? 16 : 1 << (v - 1)); };
    static const double kStandbyMs[8] = {0.5, 62.5, 125, 250, 500, 1000, 2000, 4000};
    double t_meas = 1.25 + 2.3 * os(osrs_t) + (os(osrs_p) ? 2.3 * os(osrs_p) + 0.575 : 0);
    double period = (t_meas + kStandbyMs[(cfg >> 5) & 7]) / 1000.0;
    conv_timer_ += dt;
    if (conv_timer_ < period) return;
    conv_timer_ -= period;
    if (os(osrs_p) == 0) return;
    double noise = 2.62 / std::sqrt((double)os(osrs_p)) * noise_scale;
    double p = pressure_pa + rng.gauss(noise);
    double t = temp_c + rng.gauss(0.01);
    static const int kIIR[8] = {1, 2, 4, 8, 16, 16, 16, 16};
    int c = kIIR[(cfg >> 2) & 7];
    if (p_filt_ < 0) { p_filt_ = p; t_filt_ = t; }
    p_filt_ = (p_filt_ * (c - 1) + p) / c;
    t_filt_ = t;
    writeData(p_filt_, t_filt_);
}

void BMP280Device::i2cWrite(const uint8_t *d, size_t n) {
    if (n == 0) return;
    ptr_ = d[0];
    for (size_t i = 1; i < n; i++) {
        uint8_t r = ptr_++;
        if (r == 0xE0 && d[i] == 0xB6) {  // soft reset
            Rng dummy;
            reset(dummy);
            continue;
        }
        if (r == 0xF4 || r == 0xF5) reg_[r] = d[i];
    }
}

void BMP280Device::i2cRead(uint8_t *out, size_t n) {
    for (size_t i = 0; i < n; i++) out[i] = reg_[ptr_++];
}

// ================================== QMC5883L =======================================
void QMC5883Device::reset(Rng &) {
    memset(reg_, 0, sizeof reg_);
    reg_[0x0D] = 0xFF;  // chip id
    timer_ = 0;
}

void QMC5883Device::update(double dt, const Vec3 &field_body, double current_a, Rng &rng) {
    if ((reg_[0x09] & 3) != 1 || frozen) return;  // continuous mode only
    static const double kOdr[4] = {10, 50, 100, 200};
    timer_ += dt;
    double period = 1.0 / kOdr[(reg_[0x09] >> 2) & 3];
    if (timer_ < period) return;
    timer_ -= period;
    Vec3 b = field_body + hard_iron_gauss + motor_interference_gauss_per_A * current_a;
    Vec3 c = mount * b;
    double lsb = ((reg_[0x09] >> 4) & 3) == 0 ? 12000.0 : 3000.0;  // 2 G : 8 G
    uint64_t ovl = 0;
    int16_t v[3] = {sat16((c.x + rng.gauss(noise_gauss)) * lsb, &ovl), sat16((c.y + rng.gauss(noise_gauss)) * lsb, &ovl),
                    sat16((c.z + rng.gauss(noise_gauss)) * lsb, &ovl)};
    for (int i = 0; i < 3; i++) {  // little-endian: LSB first (datasheet register map)
        reg_[2 * i] = (uint8_t)(v[i] & 0xFF);
        reg_[2 * i + 1] = (uint8_t)((uint16_t)v[i] >> 8);
    }
    reg_[0x06] = (uint8_t)(0x01 | (ovl ? 0x02 : 0));  // DRDY (+OVL)
}

void QMC5883Device::i2cWrite(const uint8_t *d, size_t n) {
    if (n == 0) return;
    ptr_ = d[0] & 0x0F;
    for (size_t i = 1; i < n; i++) {
        uint8_t r = ptr_++ & 0x0F;
        if (r == 0x0A && (d[i] & 0x80)) { Rng dummy; reset(dummy); continue; }  // SOFT_RST
        if (r == 0x09 || r == 0x0A || r == 0x0B) reg_[r] = d[i];
    }
}

void QMC5883Device::i2cRead(uint8_t *out, size_t n) {
    for (size_t i = 0; i < n; i++) {
        uint8_t r = ptr_ & 0x0F;
        out[i] = reg_[r];
        if (r == 0x05) reg_[0x06] &= ~0x01;  // reading the data clears DRDY
        ptr_ = (r == 0x06) ? 0 : ptr_ + 1;    // roll-over pointer like the real part
    }
}

// =================================== GPS ===========================================
void GeoOrigin::toLatLon(double n, double e, double &lat_out, double &lon_out) const {
    const double a = 6378137.0, e2 = 6.69437999014e-3;
    double s = std::sin(lat * kDeg);
    double Rm = a * (1 - e2) / std::pow(1 - e2 * s * s, 1.5);
    double Rn = a / std::sqrt(1 - e2 * s * s);
    lat_out = lat + n / Rm / kDeg;
    lon_out = lon + e / (Rn * std::cos(lat * kDeg)) / kDeg;
}

void GeoOrigin::toNE(double lat_in, double lon_in, double &n, double &e) const {
    const double a = 6378137.0, e2 = 6.69437999014e-3;
    double s = std::sin(lat * kDeg);
    double Rm = a * (1 - e2) / std::pow(1 - e2 * s * s, 1.5);
    double Rn = a / std::sqrt(1 - e2 * s * s);
    n = (lat_in - lat) * kDeg * Rm;
    e = (lon_in - lon) * kDeg * Rn * std::cos(lat * kDeg);
}

void GPSDevice::reset(Rng &rng) {
    history_.clear();
    txq_.clear();
    next_epoch_ = 1.0 / rate_hz;
    en_ = {horiz_sigma, 30.0, 0}; ee_ = {horiz_sigma, 30.0, 0}; ed_ = {vert_sigma, 30.0, 0};
    en_.init(rng); ee_.init(rng); ed_.init(rng);
}

void GPSDevice::powerCycle() {
    baud = 9600;
    rate_hz = 1.0;
    out_extra = true;
    dyn_model = 0;
    pending_baud_ = 0;
    txq_.clear();
    rxbuf_.clear();
}

void GPSDevice::sendUbxAck(bool ack, uint8_t cls, uint8_t id) {
    uint8_t f[10] = {0xB5, 0x62, 0x05, (uint8_t)(ack ? 0x01 : 0x00), 2, 0, cls, id, 0, 0};
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 8; i++) { a += f[i]; b += a; }
    f[8] = a; f[9] = b;
    for (uint8_t c : f) txq_.push_back(c);
}

static uint32_t le32(const uint8_t *q) { return (uint32_t)q[0] | q[1] << 8 | q[2] << 16 | (uint32_t)q[3] << 24; }

void GPSDevice::handleUbx(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len) {
    ubx_frames++;
    if (model == NMEA_ONLY || cls != 0x06) return;
    if (id == 0x8A) {  // CFG-VALSET
        if (model != UBLOX_M10) { sendUbxAck(false, cls, id); return; }
        for (uint16_t i = 4; i + 4 < len;) {
            uint32_t key = le32(p + i);
            int size = (key >> 28) & 7;
            int nb = size == 4 ? 4 : size == 3 ? 2 : 1;
            if (i + 4 + nb > len) break;
            uint32_t v = nb == 4 ? le32(p + i + 4) : nb == 2 ? (uint32_t)(p[i + 4] | p[i + 5] << 8) : p[i + 4];
            if (key == 0x40520001) pending_baud_ = (int)v;
            else if (key == 0x30210001 && v > 0) rate_hz = 1000.0 / v;
            else if (key == 0x20110021) dyn_model = (int)v;
            else if (key == 0x209100c5 || key == 0x209100c0 || key == 0x209100ca || key == 0x209100b1) out_extra = v != 0;
            i += 4 + nb;
        }
        sendUbxAck(true, cls, id);
        return;
    }
    if (model == UBLOX_M10) { sendUbxAck(false, cls, id); return; }  // legacy CFG removed on M10
    if (id == 0x00 && len == 20 && p[0] == 1) { pending_baud_ = (int)le32(p + 8); sendUbxAck(true, cls, id); }
    else if (id == 0x08 && len == 6) {
        int meas = p[0] | p[1] << 8;
        if (meas >= 25) { rate_hz = 1000.0 / meas; sendUbxAck(true, cls, id); } else sendUbxAck(false, cls, id);
    } else if (id == 0x01 && len == 3 && p[0] == 0xF0) {
        if (p[1] == 0x01 || p[1] == 0x02 || p[1] == 0x03 || p[1] == 0x05) out_extra = p[2] != 0;
        sendUbxAck(true, cls, id);
    } else if (id == 0x24 && len == 36) {
        if ((p[0] | p[1] << 8) & 1) dyn_model = p[2];
        sendUbxAck(true, cls, id);
    } else {
        sendUbxAck(true, cls, id);
    }
}

void GPSDevice::uartRx(const uint8_t *data, size_t n, int fc_baud) {
    if (fc_baud != baud) { rx_baud_mismatch += n; rxbuf_.clear(); return; }
    rxbuf_.insert(rxbuf_.end(), data, data + n);
    size_t i = 0;
    while (i + 8 <= rxbuf_.size()) {
        if (rxbuf_[i] != 0xB5 || rxbuf_[i + 1] != 0x62) { i++; continue; }
        uint16_t len = rxbuf_[i + 4] | rxbuf_[i + 5] << 8;
        if (len > 512) { i++; continue; }
        if (i + 8 + len > rxbuf_.size()) break;
        uint8_t a = 0, b = 0;
        for (size_t k = i + 2; k < i + 6 + len; k++) { a += rxbuf_[k]; b += a; }
        if (a == rxbuf_[i + 6 + len] && b == rxbuf_[i + 7 + len]) handleUbx(rxbuf_[i + 2], rxbuf_[i + 3], &rxbuf_[i + 6], len);
        else ubx_bad++;
        i += 8 + len;
    }
    rxbuf_.erase(rxbuf_.begin(), rxbuf_.begin() + i);
}

void GPSDevice::emit(const std::string &body) {
    uint8_t cs = 0;
    for (char c : body) cs ^= (uint8_t)c;
    char tail[8];
    snprintf(tail, sizeof tail, "*%02X\r\n", cs);
    std::string s = "$" + body + tail;
    last_sentence_ = s.substr(0, s.size() - 2);
    if (txq_.size() + s.size() > 4096) { bytes_overflow += s.size(); return; }  // module TX buffer full
    for (char c : s) txq_.push_back((uint8_t)c);
}

static std::string fmtLat(double lat) {
    char b[32];
    double a = std::fabs(lat);
    int d = (int)a;
    snprintf(b, sizeof b, "%02d%08.5f,%c", d, (a - d) * 60.0, lat >= 0 ? 'N' : 'S');
    return b;
}
static std::string fmtLon(double lon) {
    char b[32];
    double a = std::fabs(lon);
    int d = (int)a;
    snprintf(b, sizeof b, "%03d%08.5f,%c", d, (a - d) * 60.0, lon >= 0 ? 'E' : 'W');
    return b;
}

void GPSDevice::tick(double t, double dt, const Vec3 &pos, const Vec3 &vel, Rng &rng) {
    history_.push_back({t, pos, vel});
    while (history_.size() > 2 && history_.front().t < t - 1.0) history_.pop_front();
    en_.step(rng, dt); ee_.step(rng, dt); ed_.step(rng, dt);
    glitch_n_ *= std::exp(-dt / 20.0);
    glitch_e_ *= std::exp(-dt / 20.0);

    if (t >= next_epoch_) {
        next_epoch_ += 1.0 / rate_hz;
        if (mode != SILENT) {
            // Solution from `latency_s` ago
            const Sample *s = &history_.front();
            for (const Sample &h : history_) { if (h.t <= t - latency_s) s = &h; else break; }
            double tod = 12 * 3600 + t;
            int hh = (int)(tod / 3600) % 24, mm = (int)(tod / 60) % 60;
            double ss = std::fmod(tod, 60.0);
            char timebuf[16];
            snprintf(timebuf, sizeof timebuf, "%02d%02d%05.2f", hh, mm, ss);
            bool fix = mode == NORMAL && t >= fix_time_s;
            char b[200];
            if (fix) {
                double lat, lon;
                origin.toLatLon(s->pos.x + en_.x + glitch_n_, s->pos.y + ee_.x + glitch_e_, lat, lon);
                double vn = s->vel.x + rng.gauss(vel_sigma), ve = s->vel.y + rng.gauss(vel_sigma);
                double sog = std::sqrt(vn * vn + ve * ve);
                double cog = std::fmod(std::atan2(ve, vn) / kDeg + 360.0, 360.0);
                char cogs[16] = "";
                if (sog > 0.5) snprintf(cogs, sizeof cogs, "%.2f", cog);  // receivers blank COG when slow
                snprintf(b, sizeof b, "%sRMC,%s,A,%s,%s,%.3f,%s,151126,,,A", talker.c_str(), timebuf,
                         fmtLat(lat).c_str(), fmtLon(lon).c_str(), sog / 0.514444, cogs);
                emit(b);
                snprintf(b, sizeof b, "%sGGA,%s,%s,%s,1,%02d,%.2f,%.1f,M,47.0,M,,", talker.c_str(), timebuf,
                         fmtLat(lat).c_str(), fmtLon(lon).c_str(), sats, hdop, field_msl - s->pos.z + ed_.x);
                emit(b);
            } else {
                snprintf(b, sizeof b, "%sRMC,%s,V,,,,,,,151126,,,N", talker.c_str(), timebuf);
                emit(b);
                int vis = mode == NORMAL ? (int)(sats * std::min(1.0, t / std::max(fix_time_s, 1.0))) : 2;
                snprintf(b, sizeof b, "%sGGA,%s,,,,,0,%02d,99.99,,,,,,", talker.c_str(), timebuf, vis);
                emit(b);
            }
            if (out_extra) {  // u-blox default extra sentences: only bytes on the wire for the FC
                snprintf(b, sizeof b, "%sGSA,A,%d,01,03,06,09,12,14,17,19,22,24,,,1.6,%.2f,1.3,1", talker.c_str(), fix ? 3 : 1, hdop);
                emit(b);
                for (int k = 1; k <= 3; k++) {
                    snprintf(b, sizeof b, "GPGSV,3,%d,%02d,%02d,45,120,38,%02d,30,200,35,%02d,60,300,41,%02d,15,050,29,1",
                             k, sats, k * 4, k * 4 + 1, k * 4 + 2, k * 4 + 3);
                    emit(b);
                }
                snprintf(b, sizeof b, "%sVTG,,T,,M,0.000,N,0.000,K,A", talker.c_str());
                emit(b);
                snprintf(b, sizeof b, "%sGLL,,,,,%s,V,N", talker.c_str(), timebuf);
                emit(b);
            }
        }
    }
    // Shift bytes out at the line rate (10 bits per byte)
    byte_credit_ += baud / 10.0 * dt;
    uint8_t chunk[256];
    size_t n = 0;
    while (byte_credit_ >= 1.0 && !txq_.empty() && n < sizeof chunk) {
        chunk[n++] = txq_.front();
        txq_.pop_front();
        byte_credit_ -= 1.0;
    }
    if (txq_.empty() && byte_credit_ > 1.0) byte_credit_ = 1.0;
    if (n) {
        bytes_sent += n;
        bytes_delivered += simhal::uart_inject(pin, chunk, n, baud);
    }
    if (pending_baud_ && txq_.empty()) {  // ACK is out: switch the port now
        baud = pending_baud_;
        pending_baud_ = 0;
        byte_credit_ = 0;
    }
}

// =================================== IBUS ==========================================
IBUSReceiver::IBUSReceiver() {
    for (int i = 0; i < 14; i++) channels[i] = last_[i] = 1500;
    channels[2] = last_[2] = 1000;
}

void IBUSReceiver::tick(double t, double dt, Rng &rng) {
    if (t >= next_frame_) {
        next_frame_ += 0.007;  // FlySky IBUS: one frame every 7 ms
        const uint16_t *src = channels;
        uint16_t fs[14];
        bool send = true;
        if (link_up) {
            memcpy(last_, channels, sizeof last_);
        } else if (failsafe == RXFS_SILENT) {
            send = false;
        } else if (failsafe == RXFS_HOLD) {
            src = last_;
        } else {
            for (int i = 0; i < 14; i++) fs[i] = 1500;
            fs[2] = fs_throttle;
            src = fs;
        }
        if (send && txq_.size() < 256) {
            uint8_t f[32];
            f[0] = 0x20; f[1] = 0x40;
            for (int i = 0; i < 14; i++) { f[2 + 2 * i] = src[i] & 0xFF; f[3 + 2 * i] = src[i] >> 8; }
            uint16_t sum = 0;
            for (int i = 0; i < 30; i++) sum += f[i];
            uint16_t cs = 0xFFFF - sum;
            f[30] = cs & 0xFF; f[31] = cs >> 8;
            if (byte_error_rate > 0)
                for (int i = 0; i < 32; i++) if (rng.uniform() < byte_error_rate) f[i] ^= (uint8_t)(1 << (rng.next() % 8));
            for (int i = 0; i < 32; i++) txq_.push_back(f[i]);
            frames_sent++;
        }
    }
    byte_credit_ += baud / 10.0 * dt;
    uint8_t chunk[64];
    size_t n = 0;
    while (byte_credit_ >= 1.0 && !txq_.empty() && n < sizeof chunk) {
        chunk[n++] = txq_.front();
        txq_.pop_front();
        byte_credit_ -= 1.0;
    }
    if (txq_.empty() && byte_credit_ > 1.0) byte_credit_ = 1.0;
    if (n) bytes_delivered += simhal::uart_inject(pin, chunk, n, baud);
}

// ================================ Telemetry radio ==================================
void TelemetryRadio::uartRx(const uint8_t *data, size_t n, int baud) {
    if (baud != expected_baud) { baud_mismatch += n; return; }
    bytes += n;
    if (on_raw) on_raw(data, n);
    buf_.insert(buf_.end(), data, data + n);
    while (buf_.size() >= 64) {
        if (buf_[0] != 0xAA || buf_[1] != 0x55) { buf_.erase(buf_.begin()); continue; }
        uint16_t sum = 0;
        for (int i = 0; i < 30; i++) sum += buf_[i];
        uint16_t rx = buf_[30] | (buf_[31] << 8);
        if (sum != rx) { packets_bad++; buf_.erase(buf_.begin()); continue; }
        Packet p;
        p.t = simhal::now_us() / 1e6;
        p.heartbeat = buf_[3];
        memcpy(&p.roll, &buf_[4], 4); memcpy(&p.pitch, &buf_[8], 4); memcpy(&p.yaw, &buf_[12], 4);
        for (int i = 0; i < 6; i++) p.rc[i] = buf_[16 + 2 * i] | (buf_[17 + 2 * i] << 8);
        p.mode = buf_[28]; p.flags = buf_[29];
        last = p;
        packets_ok++;
        buf_.erase(buf_.begin(), buf_.begin() + 64);
    }
}
