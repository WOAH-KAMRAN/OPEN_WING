// I2C bus start-up and recovery. A slave stuck mid-byte holds SDA low forever; clocking SCL
// nine times and sending a STOP releases it (NXP UM10204 section 3.1.16).
#pragma once
#include <stdint.h>

namespace i2c_bus {
void begin(int sda, int scl, uint32_t freq, uint16_t timeout_ms);
// Re-initialises the bus after clocking out a stuck slave. Takes about 0.2 ms.
void recover();
uint32_t recoveries();
}
