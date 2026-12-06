// Simulated I2C bus: transactions are routed to register-level device models.
#pragma once
#include <cstddef>
#include <cstdint>

class TwoWire {
public:
    bool begin(int sda = -1, int scl = -1, uint32_t freq = 0);
    void setClock(uint32_t freq) { (void)freq; }
    void end() {}
    void setTimeOut(uint16_t ms) { (void)ms; }
    void beginTransmission(uint8_t addr);
    void beginTransmission(int addr) { beginTransmission((uint8_t)addr); }
    size_t write(uint8_t b);
    size_t write(const uint8_t *data, size_t n);
    uint8_t endTransmission(bool stop = true);
    uint8_t requestFrom(uint8_t addr, uint8_t len, bool stop = true);
    uint8_t requestFrom(int addr, int len) { return requestFrom((uint8_t)addr, (uint8_t)len); }
    int available();
    int read();

private:
    uint8_t tx_addr_ = 0;
    uint8_t tx_buf_[64];
    size_t tx_len_ = 0;
    uint8_t rx_buf_[64];
    size_t rx_len_ = 0, rx_pos_ = 0;
};
extern TwoWire Wire;
