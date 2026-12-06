#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// Minimal WebSocket server (RFC 6455, binary frames, server->client only) so the GCS can
// connect to the simulator like it would to the aircraft and display live telemetry.
class WsBridge {
public:
    ~WsBridge();
    bool start(int port, std::string &err);
    void poll();                                  // accept / handshake / drop clients
    void broadcast(const uint8_t *data, size_t n);
    size_t clients() const { return clients_.size(); }
private:
    struct Client { int fd; bool open; std::string inbuf; };
    int listen_fd_ = -1;
    std::vector<Client> clients_;
    std::vector<uint8_t> pending_;
    void handshake(Client &c);
};
