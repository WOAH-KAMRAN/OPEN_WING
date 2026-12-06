#ifndef IBUS_H
#define IBUS_H

#include <Arduino.h>
#include "driver/uart.h"

#define IBUS_CHANNELS  14
#define IBUS_PACKET_SIZE 32

struct IBUSData {
    uint16_t channels[IBUS_CHANNELS];
    bool failsafe;      // receiver-reported failsafe (throttle below RC_FS_THROTTLE_US / out of range)
    bool new_data;
    uint32_t timestamp;
    uint16_t checksum;
};

class IBUS {
private:
    uart_port_t uart_num;
    uint8_t buffer[IBUS_PACKET_SIZE];
    uint8_t buffer_index;
    IBUSData data;
    uint32_t last_packet_ms;
    bool ever_received;

public:
    IBUS(uart_port_t uart_num = UART_NUM_1);

    bool begin();
    void update();
    IBUSData getData() { return data; }
    uint16_t getChannel(uint8_t channel);
    // True if the link is lost (no valid frame within IBUS_SIGNAL_TIMEOUT_MS, or never received)
    // or the receiver is outputting its failsafe values.
    bool isFailsafe();
    bool hasNewData() { return data.new_data; }

    // Exposed for host tests: validates header + checksum of a 32-byte frame.
    static bool frameValid(const uint8_t *packet);
    // Exposed for host tests: decode a valid frame into data (does not validate).
    static void decodeFrame(const uint8_t *packet, IBUSData &out);

private:
    bool parsePacket();
};

#endif
