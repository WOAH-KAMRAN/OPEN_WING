// Interface between the simulated Arduino/ESP-IDF/FreeRTOS layer (sim/hal) and the
// simulated hardware (sensors, receiver, servos). Firmware code never sees this file.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace simhal {

// ---- Virtual clock / scheduler --------------------------------------------
uint64_t now_us();
// Advance virtual time to t_us, 1 ms tick at a time: tick hook (physics, devices,
// scenario) then every ready firmware task runs until it blocks.
void run_until(uint64_t t_us);
void set_tick_hook(std::function<void(uint64_t)> hook);
// Start the Arduino loop() as a low-priority task (call after setup()).
void start_loop_task(void (*loop_fn)());
int task_count();
// Per-task run statistics (for the report)
struct TaskStats { std::string name; int priority; uint64_t runs; uint64_t overruns; };
TaskStats task_stats(int i);

// ---- I2C ----------------------------------------------------------------------
struct I2CDevice {
    virtual ~I2CDevice() = default;
    bool nack = false;  // fault injection: device stops acknowledging
    // First byte of a write is the register pointer; further bytes are register writes.
    virtual void i2cWrite(const uint8_t *data, size_t n) = 0;
    // Read n bytes from the current register pointer (auto-increment).
    virtual void i2cRead(uint8_t *out, size_t n) = 0;
};
void i2c_attach(uint8_t addr, I2CDevice *dev);
uint64_t i2c_transaction_count();
uint64_t i2c_error_count();

// ---- UART (routed by GPIO pin, like real wiring) --------------------------------
struct UartListener {
    virtual ~UartListener() = default;
    virtual void uartRx(const uint8_t *data, size_t n, int baud) = 0;
};
// Device TX line wired to MCU pin `mcu_rx_pin`. Returns bytes accepted by the MCU
// (0 when no UART listens on that pin, wrong baud, or FIFO full).
size_t uart_inject(int mcu_rx_pin, const uint8_t *data, size_t n, int baud);
// Device RX line wired to MCU pin `mcu_tx_pin`.
void uart_attach_listener(int mcu_tx_pin, UartListener *l);
struct UartPortInfo { bool installed; int baud; int tx_pin; int rx_pin; uint64_t rx_bytes; uint64_t rx_dropped; uint64_t install_errors; };
UartPortInfo uart_port_info(int port);

// ---- PWM ---------------------------------------------------------------------
// Pulse width currently generated on `pin` (0 when no LEDC channel drives it).
double pwm_pulse_us(int pin);
double pwm_frequency_hz(int pin);

// ---- Serial console (UART0 / USB) -------------------------------------------
void serial_set_output(std::function<void(const std::string &line)> on_line);
void serial_input_line(const std::string &line);
// MAVLink frames the firmware writes to Serial go to the tap whole, one frame per call
// (text bytes keep going to serial_set_output). STATUSTEXT frames are also turned back
// into console lines, so log asserts and the console keep working once a GCS is attached.
void serial_set_mavlink_tap(std::function<void(const uint8_t *frame, size_t n)> tap);
void serial_input_bytes(const uint8_t *data, size_t n);

// ---- ADC (volts on an MCU pin) ----------------------------------------------
void adc_set_source(int pin, std::function<double()> volts);

// ---- GPIO --------------------------------------------------------------------
int gpio_level(int pin);

// ---- NVS ---------------------------------------------------------------------
void nvs_set_backing_file(const std::string &path);

}  // namespace simhal
