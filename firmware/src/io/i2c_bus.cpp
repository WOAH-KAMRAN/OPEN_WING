#include "i2c_bus.h"
#include <Arduino.h>
#include <Wire.h>

namespace {
int g_sda = -1, g_scl = -1;
uint32_t g_freq = 400000, g_recoveries = 0;
uint16_t g_timeout = 3;
}

namespace i2c_bus {

void begin(int sda, int scl, uint32_t freq, uint16_t timeout_ms) {
    g_sda = sda; g_scl = scl; g_freq = freq; g_timeout = timeout_ms;
    Wire.begin(sda, scl, freq);
    Wire.setTimeOut(timeout_ms);
}

void recover() {
    g_recoveries++;
    Wire.end();
#ifdef ARDUINO
    pinMode(g_sda, INPUT_PULLUP);
    pinMode(g_scl, OUTPUT_OPEN_DRAIN);
    for (int i = 0; i < 9 && digitalRead(g_sda) == LOW; i++) {
        digitalWrite(g_scl, LOW);
        delayMicroseconds(5);
        digitalWrite(g_scl, HIGH);
        delayMicroseconds(5);
    }
    // STOP: SDA low -> high while SCL high
    pinMode(g_sda, OUTPUT_OPEN_DRAIN);
    digitalWrite(g_sda, LOW);
    delayMicroseconds(5);
    digitalWrite(g_scl, HIGH);
    delayMicroseconds(5);
    digitalWrite(g_sda, HIGH);
    delayMicroseconds(5);
#endif
    Wire.begin(g_sda, g_scl, g_freq);
    Wire.setTimeOut(g_timeout);
}

uint32_t recoveries() { return g_recoveries; }

}  // namespace i2c_bus
