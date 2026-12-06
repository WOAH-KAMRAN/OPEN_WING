#include "ibus.h"
#include "../config/config.h"
#include "../config/pins.h"

// IBUS frame: 0x20 0x40, 14 x uint16 LE channels, uint16 LE checksum
// checksum = 0xFFFF - sum(bytes[0..29])
#define IBUS_HEADER_0      0x20
#define IBUS_HEADER_1      0x40

IBUS::IBUS(uart_port_t uart_num_param) : uart_num(uart_num_param),
                                          buffer_index(0),
                                          last_packet_ms(0),
                                          ever_received(false) {
    for (int i = 0; i < IBUS_CHANNELS; i++) {
        data.channels[i] = 1500;
    }
    data.channels[2] = 1000;  // throttle low until real data arrives
    data.failsafe = true;
    data.new_data = false;
    data.timestamp = 0;
    data.checksum = 0;
}

bool IBUS::begin() {
    uart_config_t uart_config = {
        .baud_rate = IBUS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err = uart_param_config(uart_num, &uart_config);
    if (err != ESP_OK) {
        return false;
    }

    err = uart_set_pin(uart_num, IBUS_TX_PIN, IBUS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return false;
    }

    err = uart_driver_install(uart_num, 1024, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return false;
    }

    return true;
}

bool IBUS::frameValid(const uint8_t *packet) {
    if (packet[0] != IBUS_HEADER_0 || packet[1] != IBUS_HEADER_1) {
        return false;
    }
    uint16_t sum = 0;
    for (int i = 0; i < IBUS_PACKET_SIZE - 2; i++) {
        sum += packet[i];
    }
    uint16_t expected = 0xFFFF - sum;
    uint16_t received = packet[IBUS_PACKET_SIZE - 2] | (packet[IBUS_PACKET_SIZE - 1] << 8);
    return expected == received;
}

void IBUS::decodeFrame(const uint8_t *packet, IBUSData &out) {
    bool out_of_range = false;
    for (int ch = 0; ch < IBUS_CHANNELS; ch++) {
        int i = 2 + ch * 2;
        // Low 12 bits carry the channel value; the high nibble is used by
        // some receivers to pack channels 15-18.
        uint16_t v = (packet[i] | (packet[i + 1] << 8)) & 0x0FFF;
        out.channels[ch] = v;
        if (ch < 6 && (v < RC_VALID_MIN_US || v > RC_VALID_MAX_US)) {
            out_of_range = true;
        }
    }
    // Receiver failsafe: configure the RX failsafe so throttle drops below
    // RC_FS_THROTTLE_US on signal loss (many FlySky RX keep sending frames).
    out.failsafe = out_of_range || out.channels[2] < RC_FS_THROTTLE_US;
    out.checksum = packet[IBUS_PACKET_SIZE - 2] | (packet[IBUS_PACKET_SIZE - 1] << 8);
}

bool IBUS::parsePacket() {
    if (!frameValid(buffer)) {
        return false;
    }
    decodeFrame(buffer, data);
    data.new_data = true;
    data.timestamp = micros();
    last_packet_ms = millis();
    ever_received = true;
    return true;
}

bool IBUS::isFailsafe() {
    if (!ever_received) return true;
    if (millis() - last_packet_ms > IBUS_SIGNAL_TIMEOUT_MS) return true;
    return data.failsafe;
}

void IBUS::update() {
    data.new_data = false;

    uint8_t temp_buffer[128];
    while (true) {
        size_t bytes_available = 0;
        uart_get_buffered_data_len(uart_num, &bytes_available);
        if (bytes_available == 0) {
            return;
        }
        if (bytes_available > sizeof(temp_buffer)) {
            bytes_available = sizeof(temp_buffer);
        }

        int len = uart_read_bytes(uart_num, temp_buffer, bytes_available, 0);
        if (len <= 0) {
            return;
        }

        for (int i = 0; i < len; i++) {
            uint8_t byte = temp_buffer[i];

            if (buffer_index == 0 && byte != IBUS_HEADER_0) {
                continue;
            }
            if (buffer_index == 1 && byte != IBUS_HEADER_1) {
                buffer_index = (byte == IBUS_HEADER_0) ? 1 : 0;
                if (buffer_index == 1) buffer[0] = byte;
                continue;
            }

            buffer[buffer_index++] = byte;

            if (buffer_index >= IBUS_PACKET_SIZE) {
                parsePacket();
                buffer_index = 0;
            }
        }
    }
}

uint16_t IBUS::getChannel(uint8_t channel) {
    if (channel >= IBUS_CHANNELS) {
        return 1500;
    }
    return data.channels[channel];
}
