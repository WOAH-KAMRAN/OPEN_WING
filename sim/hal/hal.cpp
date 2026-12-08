// Simulated Arduino core + ESP-IDF peripherals (UART, LEDC, GPIO, I2C, NVS, Serial).
#include <cstdarg>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "Arduino.h"
#include "Preferences.h"
#include "Wire.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "../src/hal_bridge.h"
#include <mavlink/common/mavlink.h>

// ---- Time ---------------------------------------------------------------------
uint32_t millis() { return (uint32_t)(simhal::now_us() / 1000); }
uint32_t micros() { return (uint32_t)simhal::now_us(); }
void delay(uint32_t ms) { simhal::run_until(simhal::now_us() + (uint64_t)ms * 1000); }
void delayMicroseconds(uint32_t us) {
    // Sub-tick delays do not advance the 1 ms virtual clock (busy-wait on real HW).
    if (us >= 1000) delay(us / 1000);
}

// ---- GPIO ---------------------------------------------------------------------
static std::map<int, int> g_gpio;
void pinMode(int, int) {}
void digitalWrite(int pin, int v) { g_gpio[pin] = v; }
int digitalRead(int pin) { return g_gpio.count(pin) ? g_gpio[pin] : 0; }
esp_err_t gpio_set_direction(gpio_num_t, gpio_mode_t) { return ESP_OK; }
int simhal::gpio_level(int pin) { return digitalRead(pin); }

// ---- Serial (console) -----------------------------------------------------------
HardwareSerial Serial;
static std::function<void(const std::string &)> g_serial_out;
static std::string g_serial_line;
static std::deque<char> g_serial_in;

void simhal::serial_set_output(std::function<void(const std::string &)> f) { g_serial_out = std::move(f); }
void simhal::serial_input_line(const std::string &line) {
    for (char c : line) g_serial_in.push_back(c);
    g_serial_in.push_back('\n');
}
int HardwareSerial::available() { return (int)g_serial_in.size(); }
int HardwareSerial::read() {
    if (g_serial_in.empty()) return -1;
    char c = g_serial_in.front();
    g_serial_in.pop_front();
    return (unsigned char)c;
}
void simhal::serial_input_bytes(const uint8_t *d, size_t n) {
    for (size_t i = 0; i < n; i++) g_serial_in.push_back((char)d[i]);
}

// TX demultiplexer: MAVLink frames vs plain console text (the firmware shares one port).
static std::function<void(const uint8_t *, size_t)> g_mav_tap;
static mavlink_message_t g_tx_buf, g_tx_msg;
static mavlink_status_t g_tx_st, g_tx_rst;
static std::vector<uint8_t> g_tx_frame;
static uint16_t g_text_id = 0;      // STATUSTEXT reassembly (long lines arrive in 50-char chunks)
static std::string g_text_pending;

void simhal::serial_set_mavlink_tap(std::function<void(const uint8_t *, size_t)> tap) { g_mav_tap = std::move(tap); }

static void console_line(const std::string &l) { if (g_serial_out) g_serial_out(l); }

static void on_statustext(const mavlink_message_t &m) {
    mavlink_statustext_t t;
    mavlink_msg_statustext_decode(&m, &t);
    size_t n = strnlen(t.text, sizeof t.text);
    std::string chunk(t.text, n);
    if (g_text_id && t.id != g_text_id) { console_line(g_text_pending); g_text_pending.clear(); g_text_id = 0; }
    if (t.id == 0) { console_line(chunk); return; }
    g_text_id = t.id;
    g_text_pending += chunk;
    if (n < sizeof t.text) { console_line(g_text_pending); g_text_pending.clear(); g_text_id = 0; }
}

size_t HardwareSerial::write(uint8_t c) {
    bool in_frame = g_tx_st.parse_state > MAVLINK_PARSE_STATE_IDLE;
    if (in_frame || c == MAVLINK_STX || c == MAVLINK_STX_MAVLINK1) {
        g_tx_frame.push_back(c);
        uint8_t r = mavlink_frame_char_buffer(&g_tx_buf, &g_tx_st, c, &g_tx_msg, &g_tx_rst);
        if (g_tx_st.parse_state <= MAVLINK_PARSE_STATE_IDLE) {  // frame finished (or rejected)
            if (r == MAVLINK_FRAMING_OK) {
                if (g_mav_tap) g_mav_tap(g_tx_frame.data(), g_tx_frame.size());
                if (g_tx_msg.msgid == MAVLINK_MSG_ID_STATUSTEXT) on_statustext(g_tx_msg);
            }
            g_tx_frame.clear();
        }
        return 1;
    }
    if (c == '\n') {
        console_line(g_serial_line);
        g_serial_line.clear();
    } else if (c != '\r') {
        g_serial_line.push_back((char)c);
    }
    return 1;
}
size_t HardwareSerial::print(const char *s) {
    size_t n = 0;
    for (; s && *s; s++, n++) write((uint8_t)*s);
    return n;
}
size_t HardwareSerial::printf(const char *fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    print(buf);
    return n > 0 ? (size_t)n : 0;
}

// ---- ADC ---------------------------------------------------------------------------
static std::map<int, std::function<double()>> g_adc;
void simhal::adc_set_source(int pin, std::function<double()> volts) { g_adc[pin] = std::move(volts); }
uint32_t analogReadMilliVolts(int pin) {
    auto it = g_adc.find(pin);
    if (it == g_adc.end()) return 0;
    double v = it->second();
    if (v < 0) v = 0;
    if (v > 3.1) v = 3.1;  // ESP32 ADC at 11 dB saturates around 3.1 V
    return (uint32_t)(v * 1000.0 + 0.5);
}

// ---- I2C ------------------------------------------------------------------------
TwoWire Wire;
static std::map<uint8_t, simhal::I2CDevice *> g_i2c;
static uint64_t g_i2c_count = 0, g_i2c_errors = 0;
static bool g_i2c_begun = false;

void simhal::i2c_attach(uint8_t addr, I2CDevice *dev) { g_i2c[addr] = dev; }
uint64_t simhal::i2c_transaction_count() { return g_i2c_count; }
uint64_t simhal::i2c_error_count() { return g_i2c_errors; }

static simhal::I2CDevice *i2c_find(uint8_t addr) {
    auto it = g_i2c.find(addr);
    if (it == g_i2c.end() || it->second->nack || !g_i2c_begun) return nullptr;
    return it->second;
}

bool TwoWire::begin(int, int, uint32_t) { g_i2c_begun = true; return true; }
void TwoWire::beginTransmission(uint8_t addr) { tx_addr_ = addr; tx_len_ = 0; }
size_t TwoWire::write(uint8_t b) {
    if (tx_len_ >= sizeof tx_buf_) return 0;
    tx_buf_[tx_len_++] = b;
    return 1;
}
size_t TwoWire::write(const uint8_t *d, size_t n) {
    size_t k = 0;
    while (k < n && write(d[k])) k++;
    return k;
}
uint8_t TwoWire::endTransmission(bool) {
    g_i2c_count++;
    simhal::I2CDevice *dev = i2c_find(tx_addr_);
    if (!dev) { g_i2c_errors++; return 2; }  // address NACK
    dev->i2cWrite(tx_buf_, tx_len_);
    return 0;
}
uint8_t TwoWire::requestFrom(uint8_t addr, uint8_t len, bool) {
    g_i2c_count++;
    rx_len_ = rx_pos_ = 0;
    simhal::I2CDevice *dev = i2c_find(addr);
    if (!dev) { g_i2c_errors++; return 0; }
    if (len > sizeof rx_buf_) len = sizeof rx_buf_;
    dev->i2cRead(rx_buf_, len);
    rx_len_ = len;
    return len;
}
int TwoWire::available() { return (int)(rx_len_ - rx_pos_); }
int TwoWire::read() { return rx_pos_ < rx_len_ ? rx_buf_[rx_pos_++] : -1; }

// ---- UART -------------------------------------------------------------------------
namespace {
struct Port {
    bool configured = false, installed = false;
    int baud = 115200;
    int tx_pin = -1, rx_pin = -1;
    size_t rx_cap = 0;
    std::deque<uint8_t> rx;
    uint64_t rx_bytes = 0, rx_dropped = 0, install_errors = 0;
};
Port g_ports[UART_NUM_MAX];
// ESP32 default UART pins (used until uart_set_pin is called)
const int kDefaultTx[UART_NUM_MAX] = {1, 10, 17};
const int kDefaultRx[UART_NUM_MAX] = {3, 9, 16};
std::map<int, simhal::UartListener *> g_uart_listeners;
bool valid(uart_port_t p) { return p >= 0 && p < UART_NUM_MAX; }
}  // namespace

esp_err_t uart_param_config(uart_port_t p, const uart_config_t *cfg) {
    if (!valid(p) || !cfg) return ESP_ERR_INVALID_ARG;
    g_ports[p].configured = true;
    g_ports[p].baud = cfg->baud_rate;
    if (g_ports[p].tx_pin < 0) { g_ports[p].tx_pin = kDefaultTx[p]; g_ports[p].rx_pin = kDefaultRx[p]; }
    return ESP_OK;
}
esp_err_t uart_set_pin(uart_port_t p, int tx, int rx, int, int) {
    if (!valid(p)) return ESP_ERR_INVALID_ARG;
    if (g_ports[p].tx_pin < 0) { g_ports[p].tx_pin = kDefaultTx[p]; g_ports[p].rx_pin = kDefaultRx[p]; }
    if (tx != UART_PIN_NO_CHANGE) g_ports[p].tx_pin = tx;
    if (rx != UART_PIN_NO_CHANGE) g_ports[p].rx_pin = rx;
    return ESP_OK;
}
esp_err_t uart_driver_install(uart_port_t p, int rx_buf, int, int, void *, int) {
    if (!valid(p)) return ESP_ERR_INVALID_ARG;
    if (g_ports[p].installed) {  // ESP-IDF: "UART driver already installed"
        g_ports[p].install_errors++;
        return ESP_FAIL;
    }
    g_ports[p].installed = true;
    g_ports[p].rx_cap = rx_buf > 0 ? (size_t)rx_buf : 256;
    return ESP_OK;
}
esp_err_t uart_driver_delete(uart_port_t p) {
    if (!valid(p)) return ESP_ERR_INVALID_ARG;
    g_ports[p].installed = false;
    g_ports[p].rx.clear();
    return ESP_OK;
}
bool uart_is_driver_installed(uart_port_t p) { return valid(p) && g_ports[p].installed; }
esp_err_t uart_get_buffered_data_len(uart_port_t p, size_t *size) {
    if (!valid(p) || !g_ports[p].installed) { if (size) *size = 0; return ESP_FAIL; }
    *size = g_ports[p].rx.size();
    return ESP_OK;
}
int uart_read_bytes(uart_port_t p, void *buf, uint32_t len, TickType_t) {
    if (!valid(p) || !g_ports[p].installed) return -1;
    Port &port = g_ports[p];
    uint32_t n = 0;
    uint8_t *out = (uint8_t *)buf;
    while (n < len && !port.rx.empty()) { out[n++] = port.rx.front(); port.rx.pop_front(); }
    return (int)n;
}
int uart_write_bytes(uart_port_t p, const void *src, size_t size) {
    if (!valid(p) || !g_ports[p].installed) return -1;
    auto it = g_uart_listeners.find(g_ports[p].tx_pin);
    if (it != g_uart_listeners.end()) it->second->uartRx((const uint8_t *)src, size, g_ports[p].baud);
    return (int)size;
}
esp_err_t uart_flush_input(uart_port_t p) {
    if (!valid(p)) return ESP_ERR_INVALID_ARG;
    g_ports[p].rx.clear();
    return ESP_OK;
}

esp_err_t uart_set_baudrate(uart_port_t p, uint32_t baud) {
    if (!valid(p) || baud == 0) return ESP_ERR_INVALID_ARG;
    g_ports[p].baud = (int)baud;
    return ESP_OK;
}
esp_err_t uart_get_baudrate(uart_port_t p, uint32_t *baud) {
    if (!valid(p) || !baud) return ESP_ERR_INVALID_ARG;
    *baud = (uint32_t)g_ports[p].baud;
    return ESP_OK;
}
// Writes reach the listener at once (no line-time model on the MCU side).
esp_err_t uart_wait_tx_done(uart_port_t p, TickType_t) { return valid(p) ? ESP_OK : ESP_ERR_INVALID_ARG; }

size_t simhal::uart_inject(int pin, const uint8_t *data, size_t n, int baud) {
    for (Port &port : g_ports) {
        if (!port.installed || port.rx_pin != pin) continue;
        if (port.baud != baud) {  // framing errors: bytes are garbage, firmware gets nothing useful
            port.rx_dropped += n;
            return 0;
        }
        size_t k = 0;
        for (; k < n; k++) {
            if (port.rx.size() >= port.rx_cap) { port.rx_dropped += n - k; break; }
            port.rx.push_back(data[k]);
        }
        port.rx_bytes += k;
        return k;
    }
    return 0;
}
void simhal::uart_attach_listener(int pin, UartListener *l) { g_uart_listeners[pin] = l; }
simhal::UartPortInfo simhal::uart_port_info(int p) {
    const Port &port = g_ports[p];
    return {port.installed, port.baud, port.tx_pin, port.rx_pin, port.rx_bytes, port.rx_dropped, port.install_errors};
}

// ---- LEDC (PWM) --------------------------------------------------------------------
namespace {
struct LedcTimer { bool configured = false; uint32_t freq = 0; int bits = 0; };
struct LedcChannel { bool configured = false; int gpio = -1; int timer = 0; uint32_t duty_pending = 0, duty = 0; };
LedcTimer g_timers[LEDC_SPEED_MODE_MAX][LEDC_TIMER_MAX];
LedcChannel g_channels[LEDC_SPEED_MODE_MAX][LEDC_CHANNEL_MAX];
}  // namespace

esp_err_t ledc_timer_config(const ledc_timer_config_t *c) {
    if (!c || c->speed_mode >= LEDC_SPEED_MODE_MAX || c->timer_num >= LEDC_TIMER_MAX) return ESP_ERR_INVALID_ARG;
    if (c->duty_resolution < 1 || c->duty_resolution > 20) return ESP_ERR_INVALID_ARG;
    // ESP32: 80 MHz APB; freq * 2^bits must not exceed it
    if ((uint64_t)c->freq_hz << c->duty_resolution > 80000000ULL) return ESP_FAIL;
    LedcTimer &t = g_timers[c->speed_mode][c->timer_num];
    t.configured = true;
    t.freq = c->freq_hz;
    t.bits = c->duty_resolution;
    return ESP_OK;
}
esp_err_t ledc_channel_config(const ledc_channel_config_t *c) {
    if (!c || c->speed_mode >= LEDC_SPEED_MODE_MAX || c->channel >= LEDC_CHANNEL_MAX) return ESP_ERR_INVALID_ARG;
    LedcChannel &ch = g_channels[c->speed_mode][c->channel];
    ch.configured = true;
    ch.gpio = c->gpio_num;
    ch.timer = c->timer_sel;
    ch.duty = ch.duty_pending = c->duty;
    return ESP_OK;
}
esp_err_t ledc_set_duty(ledc_mode_t m, ledc_channel_t c, uint32_t duty) {
    if (m >= LEDC_SPEED_MODE_MAX || c >= LEDC_CHANNEL_MAX) return ESP_ERR_INVALID_ARG;
    g_channels[m][c].duty_pending = duty;
    return ESP_OK;
}
esp_err_t ledc_update_duty(ledc_mode_t m, ledc_channel_t c) {
    if (m >= LEDC_SPEED_MODE_MAX || c >= LEDC_CHANNEL_MAX) return ESP_ERR_INVALID_ARG;
    g_channels[m][c].duty = g_channels[m][c].duty_pending;
    return ESP_OK;
}
static const LedcChannel *ledc_on_pin(int pin, const LedcTimer **timer) {
    for (int m = 0; m < LEDC_SPEED_MODE_MAX; m++)
        for (int c = 0; c < LEDC_CHANNEL_MAX; c++) {
            const LedcChannel &ch = g_channels[m][c];
            if (ch.configured && ch.gpio == pin) {
                *timer = &g_timers[m][ch.timer];
                return &ch;
            }
        }
    return nullptr;
}
double simhal::pwm_pulse_us(int pin) {
    const LedcTimer *t = nullptr;
    const LedcChannel *ch = ledc_on_pin(pin, &t);
    if (!ch || !t->configured || t->freq == 0) return 0.0;
    double period_us = 1e6 / t->freq;
    return period_us * (double)ch->duty / (double)(1u << t->bits);
}
double simhal::pwm_frequency_hz(int pin) {
    const LedcTimer *t = nullptr;
    const LedcChannel *ch = ledc_on_pin(pin, &t);
    return (ch && t->configured) ? t->freq : 0.0;
}

// ---- NVS (Preferences) ----------------------------------------------------------
static std::map<std::string, std::vector<uint8_t>> g_nvs;
static std::string g_nvs_file;
static bool g_nvs_loaded = false;

static void nvs_load() {
    if (g_nvs_loaded) return;
    g_nvs_loaded = true;
    if (g_nvs_file.empty()) return;
    std::ifstream f(g_nvs_file, std::ios::binary);
    std::string key;
    uint32_t len;
    while (std::getline(f, key, '\0') && f.read((char *)&len, 4)) {
        std::vector<uint8_t> v(len);
        f.read((char *)v.data(), len);
        g_nvs[key] = v;
    }
}
static void nvs_save() {
    if (g_nvs_file.empty()) return;
    std::ofstream f(g_nvs_file, std::ios::binary | std::ios::trunc);
    for (auto &kv : g_nvs) {
        f.write(kv.first.c_str(), kv.first.size() + 1);
        uint32_t len = (uint32_t)kv.second.size();
        f.write((const char *)&len, 4);
        f.write((const char *)kv.second.data(), len);
    }
}
void simhal::nvs_set_backing_file(const std::string &path) { g_nvs_file = path; g_nvs_loaded = false; }

bool Preferences::begin(const char *, bool) { nvs_load(); return true; }
size_t Preferences::getBytes(const char *key, void *buf, size_t len) {
    auto it = g_nvs.find(key);
    if (it == g_nvs.end()) return 0;
    size_t n = it->second.size() < len ? it->second.size() : len;
    memcpy(buf, it->second.data(), n);
    return n;
}
size_t Preferences::putBytes(const char *key, const void *buf, size_t len) {
    g_nvs[key].assign((const uint8_t *)buf, (const uint8_t *)buf + len);
    nvs_save();
    return len;
}
bool Preferences::clear() { g_nvs.clear(); nvs_save(); return true; }
