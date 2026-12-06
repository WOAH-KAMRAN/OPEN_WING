// Classic ESP32 (WROOM-32 devkit). Pin map validated against the ESP32 pin database:
// no servo/ESC output on a strapping pin (GPIO 0, 2, 5, 12, 15), battery sense on ADC1 only
// (ADC2 is unusable while Wi-Fi runs). Free for later: 5, 14, 17*, 19, 23, 36, 39
// (*17 is driven idle-high as the unused IBUS UART TX). 5/14/19/23 are reserved for an SD card.
#pragma once

#define BOARD_NAME            "esp32-devkit"

// Servo / ESC outputs (LEDC, 50 Hz)
#define PIN_SERVO_AILERON     4
#define PIN_SERVO_ELEVATOR    27   // was 12: GPIO12 is the flash-voltage strap (can stop the board booting)
#define PIN_SERVO_THROTTLE    18   // was 15: GPIO15 is a strap and toggles during boot (ESC twitch)
#define PIN_SERVO_RUDDER      13

// I2C: MPU6050, compass, BMP280
#define PIN_I2C_SDA           21
#define PIN_I2C_SCL           22

// RC receiver, FlySky IBUS (UART1, receive only)
#define PIN_IBUS_RX           16
#define PIN_IBUS_TX           17   // not wired

// GPS (UART2)
#define PIN_GPS_RX            32   // ESP32 RX  <- GPS TX
#define PIN_GPS_TX            33   // ESP32 TX  -> GPS RX

// MAVLink link to the companion computer (SBC) or a telemetry radio.
// The flight build moves UART0 (the USB console) onto these pins at startup; the ROM
// bootloader still uses GPIO1/3 at reset, so USB flashing keeps working.
#define PIN_LINK_TX           25   // ESP32 TX  -> SBC RX
#define PIN_LINK_RX           26   // ESP32 RX  <- SBC TX

// Battery monitor (ADC1, input-only pins, external divider / power module)
#define PIN_BATT_VOLTAGE      34
#define PIN_BATT_CURRENT      35

#define PIN_LED_STATUS        2    // strap pin, but only an LED: fine
