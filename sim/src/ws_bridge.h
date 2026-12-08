#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// Minimal WebSocket server (RFC 6455, binary frames) so the web GCS can talk MAVLink to the
// simulated flight controller: the FC's link bytes go to every client, client frames go into
// the FC's serial port (as from a telemetry radio).
class WsBridge {
public:
    ~WsBridge();
    bool start(int port, std::string &err);
    void poll();                                  // accept / handshake / receive / drop clients
    void broadcast(const uint8_t *data, size_t n);
    std::function<void(const uint8_t *, size_t)> on_rx;   // payload of client binary frames
    size_t clients() const { return clients_.size(); }
private:
    struct Client { int fd; bool open; std::string inbuf; };
    int listen_fd_ = -1;
    std::vector<Client> clients_;
    std::vector<uint8_t> pending_;
    void handshake(Client &c);
    void parseFrames(Client &c);
};
