#ifndef PINS_H
#define PINS_H

// All pin numbers live in the board header (src/boards/). This file only keeps the
// older names used across the code base.
#include "../boards/board.h"

#define SERVO_AILERON_PIN    PIN_SERVO_AILERON
#define SERVO_ELEVATOR_PIN   PIN_SERVO_ELEVATOR
#define SERVO_THROTTLE_PIN   PIN_SERVO_THROTTLE
#define I2C_SDA_PIN          PIN_I2C_SDA
#define I2C_SCL_PIN          PIN_I2C_SCL
#define IBUS_RX_PIN          PIN_IBUS_RX
#define IBUS_TX_PIN          PIN_IBUS_TX
#define GPS_RX_PIN           PIN_GPS_RX
#define GPS_TX_PIN           PIN_GPS_TX

#endif
