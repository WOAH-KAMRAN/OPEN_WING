#pragma once
#include "Arduino.h"
class WebServer {
public:
    explicit WebServer(int port = 80) { (void)port; }
    void begin() {}
    void stop() {}
    void handleClient() {}
};
