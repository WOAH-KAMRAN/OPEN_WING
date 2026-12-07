#pragma once
// MAVLink over UDP for a ground station (QGroundControl, MAVProxy, pymavlink), the way
// ArduPilot SITL does it: the simulator sends to the GCS port (default 127.0.0.1:14550)
// and replies go back into the firmware's Serial port, the same port a telemetry radio
// or companion computer is wired to on the aircraft.
#include <netinet/in.h>
#include <cstdint>
#include <string>
#include <vector>

class MavlinkUdp {
public:
    ~MavlinkUdp();
    // spec: "PORT" or "HOST:PORT" of the GCS.
    bool start(const std::string &spec, std::string &err);
    bool active() const { return fd_ >= 0; }
    void queueFrame(const uint8_t *frame, size_t n);  // from the Serial TX tap (firmware thread)
    // Call between firmware time slices: sends queued frames, feeds received bytes to Serial,
    // and keeps the firmware's link in MAVLink mode while no GCS is talking (see .cpp).
    void poll(uint64_t sim_us);
    bool gcsSeen() const { return gcs_seen_; }
    uint64_t framesOut() const { return frames_out_; }
    uint64_t bytesIn() const { return bytes_in_; }
private:
    int fd_ = -1;
    sockaddr_in dst_{};
    std::vector<uint8_t> out_;
    bool gcs_seen_ = false;
    uint64_t last_rx_us_ = 0, next_keepalive_us_ = 0;
    uint64_t frames_out_ = 0, bytes_in_ = 0;
};
