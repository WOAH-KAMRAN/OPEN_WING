#pragma once
// Live state stream for external visualisers (RViz2 via ros2_ws/src/openwing_viz, or any tool
// that reads JSON over UDP). One datagram per log row: `--viz [HOST:]PORT`.
//
// Frame conventions in the message: positions in metres NED relative to the launch point
// (n, e) plus height above ground (alt, up positive); attitudes in degrees, aerospace
// convention (roll right +, pitch up +, yaw from north clockwise).
#include <netinet/in.h>
#include <string>

class Simulation;

class VizUdp {
public:
    ~VizUdp();
    bool start(const std::string &spec, std::string &err);  // "PORT" or "HOST:PORT"
    void send(const std::string &msg);
    bool active() const { return fd_ >= 0; }
private:
    int fd_ = -1;
    sockaddr_in dst_{};
};

std::string vizJson(Simulation &sim);
