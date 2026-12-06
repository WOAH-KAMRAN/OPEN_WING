// Seeed XIAO ESP32-S3. Every GPIO on the castellations is used; the MAVLink link is the
// native USB port (no UART needed, no DTR auto-reset circuit).
#pragma once

#define BOARD_NAME            "xiao-esp32s3"

#define PIN_SERVO_AILERON     2    // D1
#define PIN_SERVO_ELEVATOR    4    // D3
#define PIN_SERVO_THROTTLE    7    // D8
#define PIN_SERVO_RUDDER      8    // D9

#define PIN_I2C_SDA           5    // D4
#define PIN_I2C_SCL           6    // D5

#define PIN_IBUS_RX           44   // D7
#define PIN_IBUS_TX           -1   // not used

#define PIN_GPS_RX            9    // D10 <- GPS TX
#define PIN_GPS_TX            43   // D6  -> GPS RX

#define PIN_LINK_TX           -1   // native USB
#define PIN_LINK_RX           -1

#define PIN_BATT_VOLTAGE      1    // D0 (ADC1)
#define PIN_BATT_CURRENT      3    // D2 (ADC1)

#define PIN_LED_STATUS        21   // on-board user LED (active low; used as plain status output)
