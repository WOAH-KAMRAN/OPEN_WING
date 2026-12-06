#ifndef OPENWING_WEBSERVER_H
#define OPENWING_WEBSERVER_H

#include <Arduino.h>
// Bench build only (OW_WIFI): the 2.4 GHz AP shares the band with the RC receiver, so it is
// switched off for good when the aircraft is armed.
#include <WiFi.h>
#include <WebServer.h>
#include "../config/config.h"
#include "../ahrs/madgwick.h"
#include "../control/flight_control.h"

class WebServerHandler {
private:
    WebServer server;
    bool running;
    
    // Pointers to shared data
    const AttitudeData* attitude_data;
    const FlightControl* flight_control;
    const FlightMode* flight_mode;
    
    // attitude_mutex guards *attitude_data; control_mutex guards flight_control and *flight_mode
    SemaphoreHandle_t attitude_mutex;
    SemaphoreHandle_t data_mutex;
    
public:
    WebServerHandler();
    
    void begin(const AttitudeData* attitude, const FlightControl* fc, const FlightMode* mode,
               SemaphoreHandle_t control_mutex, SemaphoreHandle_t attitude_mutex);
    void start();
    void stop();
    bool isRunning() const { return running; }
    void handleClient();
    
private:
    void setupRoutes();
    void handleRoot();
    void handleData();
    void handleNotFound();
    
    String getHTMLPage();
};

#endif
