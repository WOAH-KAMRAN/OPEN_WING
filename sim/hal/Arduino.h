// Host replacement for the Arduino-ESP32 core, driven by the simulator's virtual clock.
#pragma once
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
int digitalRead(int pin);
uint32_t analogReadMilliVolts(int pin);

class String : public std::string {
public:
    String() = default;
    String(const char *s) : std::string(s ? s : "") {}
    String(const std::string &s) : std::string(s) {}
    String(int v) : std::string(std::to_string(v)) {}
    String(unsigned v) : std::string(std::to_string(v)) {}
    String(long v) : std::string(std::to_string(v)) {}
    String(float v, int dec = 2) { char b[32]; snprintf(b, sizeof b, "%.*f", dec, v); assign(b); }
    String(double v, int dec = 2) { char b[32]; snprintf(b, sizeof b, "%.*f", dec, v); assign(b); }
};

class HardwareSerial {
public:
    void begin(unsigned long baud) { (void)baud; }
    void end() {}
    int available();
    int read();
    size_t write(uint8_t c);
    size_t write(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
    size_t print(const char *s);
    size_t print(const String &s) { return print(s.c_str()); }
    size_t print(char c) { char b[2] = {c, 0}; return print(b); }
    size_t print(int v) { return printf("%d", v); }
    size_t print(unsigned v) { return printf("%u", v); }
    size_t print(long v) { return printf("%ld", v); }
    size_t print(unsigned long v) { return printf("%lu", v); }
    size_t print(double v, int d = 2) { return printf("%.*f", d, v); }
    size_t println() { return print("\n"); }
    template <typename T> size_t println(const T &v) { size_t n = print(v); return n + print("\n"); }
    size_t println(double v, int d) { size_t n = print(v, d); return n + print("\n"); }
    size_t printf(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
    void flush() {}
    operator bool() const { return true; }
};
extern HardwareSerial Serial;
