#include "ws_bridge.h"
#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {
// SHA-1 (FIPS 180-1), only used for the WebSocket handshake.
std::string sha1(const std::string &msg) {
    uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    std::string m = msg;
    uint64_t bits = (uint64_t)msg.size() * 8;
    m.push_back((char)0x80);
    while (m.size() % 64 != 56) m.push_back(0);
    for (int i = 7; i >= 0; i--) m.push_back((char)(bits >> (i * 8)));
    auto rol = [](uint32_t v, int s) { return (v << s) | (v >> (32 - s)); };
    for (size_t off = 0; off < m.size(); off += 64) {
        uint32_t w[80];
        for (int i = 0; i < 16; i++)
            w[i] = (uint32_t)(uint8_t)m[off + 4 * i] << 24 | (uint32_t)(uint8_t)m[off + 4 * i + 1] << 16 |
                   (uint32_t)(uint8_t)m[off + 4 * i + 2] << 8 | (uint32_t)(uint8_t)m[off + 4 * i + 3];
        for (int i = 16; i < 80; i++) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for (int i = 0; i < 80; i++) {
            uint32_t f, k;
            if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999; }
            else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
            else { f = b ^ c ^ d; k = 0xCA62C1D6; }
            uint32_t tmp = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = tmp;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    }
    std::string out;
    for (uint32_t v : h) for (int i = 3; i >= 0; i--) out.push_back((char)(v >> (i * 8)));
    return out;
}

std::string base64(const std::string &in) {
    static const char *t = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string o;
    size_t i = 0;
    for (; i + 2 < in.size(); i += 3) {
        uint32_t v = (uint8_t)in[i] << 16 | (uint8_t)in[i + 1] << 8 | (uint8_t)in[i + 2];
        o += t[v >> 18]; o += t[(v >> 12) & 63]; o += t[(v >> 6) & 63]; o += t[v & 63];
    }
    if (i + 1 == in.size()) {
        uint32_t v = (uint8_t)in[i] << 16;
        o += t[v >> 18]; o += t[(v >> 12) & 63]; o += "==";
    } else if (i + 2 == in.size()) {
        uint32_t v = (uint8_t)in[i] << 16 | (uint8_t)in[i + 1] << 8;
        o += t[v >> 18]; o += t[(v >> 12) & 63]; o += t[(v >> 6) & 63]; o += '=';
    }
    return o;
}
}  // namespace

WsBridge::~WsBridge() {
    for (auto &c : clients_) close(c.fd);
    if (listen_fd_ >= 0) close(listen_fd_);
}

bool WsBridge::start(int port, std::string &err) {
    listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) { err = strerror(errno); return false; }
    int one = 1;
    setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // local GCS only
    if (bind(listen_fd_, (sockaddr *)&a, sizeof a) < 0 || listen(listen_fd_, 4) < 0) { err = strerror(errno); return false; }
    fcntl(listen_fd_, F_SETFL, O_NONBLOCK);
    return true;
}

void WsBridge::handshake(Client &c) {
    size_t end = c.inbuf.find("\r\n\r\n");
    if (end == std::string::npos) return;
    std::string req = c.inbuf.substr(0, end);
    std::string key;
    size_t k = req.find("Sec-WebSocket-Key:");
    if (k == std::string::npos) k = req.find("sec-websocket-key:");
    if (k != std::string::npos) {
        size_t s = k + 18, e = req.find("\r\n", s);
        key = req.substr(s, e - s);
        key.erase(0, key.find_first_not_of(' '));
        key.erase(key.find_last_not_of(' ') + 1);
    }
    if (key.empty()) { close(c.fd); c.fd = -1; return; }
    std::string accept = base64(sha1(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"));
    std::string resp = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                       "Sec-WebSocket-Accept: " + accept + "\r\n\r\n";
    if (send(c.fd, resp.data(), resp.size(), MSG_NOSIGNAL) < 0) { close(c.fd); c.fd = -1; return; }
    c.open = true;
    c.inbuf.clear();
}

void WsBridge::poll() {
    if (listen_fd_ < 0) return;
    int fd;
    while ((fd = accept(listen_fd_, nullptr, nullptr)) >= 0) {
        fcntl(fd, F_SETFL, O_NONBLOCK);
        clients_.push_back({fd, false, ""});
    }
    for (auto &c : clients_) {
        char b[1024];
        ssize_t n;
        while (c.fd >= 0 && (n = recv(c.fd, b, sizeof b, 0)) > 0) c.inbuf.append(b, (size_t)n);
        if (c.fd >= 0 && n == 0) { close(c.fd); c.fd = -1; }
        if (c.fd >= 0 && !c.open) handshake(c);
        if (c.fd >= 0 && c.open) parseFrames(c);
    }
    if (!pending_.empty()) {
        std::vector<uint8_t> frame;
        frame.push_back(0x82);  // FIN + binary
        size_t n = pending_.size();
        if (n < 126) frame.push_back((uint8_t)n);
        else if (n < 65536) { frame.push_back(126); frame.push_back((uint8_t)(n >> 8)); frame.push_back((uint8_t)n); }
        else { frame.push_back(127); for (int i = 7; i >= 0; i--) frame.push_back((uint8_t)((uint64_t)n >> (8 * i))); }
        frame.insert(frame.end(), pending_.begin(), pending_.end());
        for (auto &c : clients_)
            if (c.fd >= 0 && c.open && send(c.fd, frame.data(), frame.size(), MSG_NOSIGNAL) < 0) { close(c.fd); c.fd = -1; }
        pending_.clear();
    }
    for (size_t i = 0; i < clients_.size();) {
        if (clients_[i].fd < 0) clients_.erase(clients_.begin() + i);
        else i++;
    }
}

// Client frames are always masked (RFC 6455 5.3).
void WsBridge::parseFrames(Client &c) {
    std::string &in = c.inbuf;
    while (in.size() >= 2) {
        uint8_t b0 = (uint8_t)in[0], b1 = (uint8_t)in[1];
        size_t hdr = 2;
        uint64_t len = b1 & 0x7F;
        if (len == 126) { if (in.size() < 4) return; len = (uint8_t)in[2] << 8 | (uint8_t)in[3]; hdr = 4; }
        else if (len == 127) {
            if (in.size() < 10) return;
            len = 0;
            for (int i = 0; i < 8; i++) len = len << 8 | (uint8_t)in[2 + i];
            hdr = 10;
        }
        bool masked = b1 & 0x80;
        if (len > 1 << 20) { close(c.fd); c.fd = -1; return; }
        size_t need = hdr + (masked ? 4 : 0) + (size_t)len;
        if (in.size() < need) return;
        std::vector<uint8_t> payload(len);
        const uint8_t *mask = (const uint8_t *)in.data() + hdr;
        const uint8_t *p = (const uint8_t *)in.data() + hdr + (masked ? 4 : 0);
        for (size_t i = 0; i < len; i++) payload[i] = masked ? p[i] ^ mask[i & 3] : p[i];
        in.erase(0, need);
        uint8_t op = b0 & 0x0F;
        if (op == 0x8) { close(c.fd); c.fd = -1; return; }
        if ((op == 0x1 || op == 0x2 || op == 0x0) && on_rx && !payload.empty()) on_rx(payload.data(), payload.size());
    }
}

void WsBridge::broadcast(const uint8_t *d, size_t n) {
    if (clients_.empty()) return;
    pending_.insert(pending_.end(), d, d + n);
    if (pending_.size() > 65536) pending_.clear();
}
