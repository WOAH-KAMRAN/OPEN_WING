#pragma once
#include <cstddef>
#include <cstdint>
typedef int uart_port_t;
typedef int esp_err_t;
#define ESP_OK 0
#define UART_NUM_0 0
#define UART_NUM_1 1
#define UART_NUM_2 2
#define UART_PIN_NO_CHANGE (-1)
enum { UART_DATA_8_BITS, UART_PARITY_DISABLE, UART_STOP_BITS_1, UART_HW_FLOWCTRL_DISABLE, UART_SCLK_APB };
struct uart_config_t { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; };
inline esp_err_t uart_param_config(uart_port_t, const uart_config_t *) { return ESP_OK; }
inline esp_err_t uart_set_pin(uart_port_t, int, int, int, int) { return ESP_OK; }
inline esp_err_t uart_driver_install(uart_port_t, int, int, int, void *, int) { return ESP_OK; }
inline esp_err_t uart_get_buffered_data_len(uart_port_t, size_t *n) { *n = 0; return ESP_OK; }
inline int uart_read_bytes(uart_port_t, void *, size_t, int) { return 0; }
