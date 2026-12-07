#include "mavlink_udp.h"
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <mavlink/common/mavlink.h>
#include "hal_bridge.h"

MavlinkUdp::~MavlinkUdp() { if (fd_ >= 0) close(fd_); }

bool MavlinkUdp::start(const std::string &spec, std::string &err) {
    std::string host = "127.0.0.1", port = spec;
    size_t c = spec.rfind(':');
    if (c != std::string::npos) { host = spec.substr(0, c); port = spec.substr(c + 1); }
    int p = atoi(port.c_str());
    if (p <= 0 || p > 65535) { err = "bad port '" + port + "'"; return false; }
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons((uint16_t)p);
    if (inet_pton(AF_INET, host.c_str(), &dst_.sin_addr) != 1) { err = "bad IPv4 address '" + host + "'"; return false; }
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) { err = "socket() failed"; return false; }
    fcntl(fd_, F_SETFL, fcntl(fd_, F_GETFL) | O_NONBLOCK);
    // Local port: any. The GCS answers to whatever address our datagrams come from.
    sockaddr_in me{};
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd_, (sockaddr *)&me, sizeof me) != 0) { err = "bind() failed"; close(fd_); fd_ = -1; return false; }
    return true;
}

void MavlinkUdp::queueFrame(const uint8_t *frame, size_t n) {
    out_.insert(out_.end(), frame, frame + n);
    frames_out_++;
}

void MavlinkUdp::poll(uint64_t sim_us) {
    if (fd_ < 0) return;

    // Send: batched into datagrams of at most 1400 bytes (a GCS parses a UDP link as a stream).
    size_t off = 0;
    while (off < out_.size()) {
        size_t n = std::min<size_t>(1400, out_.size() - off);
        sendto(fd_, out_.data() + off, n, 0, (sockaddr *)&dst_, sizeof dst_);
        off += n;
    }
    out_.clear();

    // Receive: everything goes into the firmware's Serial RX, from the GCS that sent it.
    uint8_t buf[2048];
    sockaddr_in from{};
    socklen_t fl = sizeof from;
    ssize_t n;
    while ((n = recvfrom(fd_, buf, sizeof buf, 0, (sockaddr *)&from, &fl)) > 0) {
        simhal::serial_input_bytes(buf, (size_t)n);
        bytes_in_ += (uint64_t)n;
        last_rx_us_ = sim_us;
        if (!gcs_seen_) {
            char a[INET_ADDRSTRLEN];
            inet_ntop(AF_INET, &from.sin_addr, a, sizeof a);
            printf("MAVLink: ground station connected from %s:%d\n", a, ntohs(from.sin_port));
            fflush(stdout);
        }
        gcs_seen_ = true;
        dst_ = from;  // reply where the GCS talks from
        fl = sizeof from;
    }

    // Keepalive. The firmware only starts MAVLink after it hears a peer HEARTBEAT, but a GCS
    // on UDP only talks to a vehicle it has heard: a deadlock. So, while no GCS datagram has
    // arrived for 2 s of sim time (the firmware drops a peer after 5 s), the simulator plays the role of a telemetry bridge and injects a GCS
    // HEARTBEAT (sys 255) into the firmware's Serial RX once a second. Once the real GCS is
    // talking its own heartbeats take over.
    bool gcs_quiet = !gcs_seen_ || sim_us - last_rx_us_ > 2000000;
    if (gcs_quiet && sim_us >= next_keepalive_us_) {
        next_keepalive_us_ = sim_us + 1000000;
        mavlink_message_t m;
        mavlink_msg_heartbeat_pack_chan(255, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_1, &m, MAV_TYPE_GCS,
                                        MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        uint8_t b[MAVLINK_MAX_PACKET_LEN];
        uint16_t len = mavlink_msg_to_send_buffer(b, &m);
        simhal::serial_input_bytes(b, len);
    }
}
