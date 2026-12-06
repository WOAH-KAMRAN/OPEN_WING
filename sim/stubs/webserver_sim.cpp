// Replaces firmware/src/io/webserver.cpp: Wi-Fi is not simulated.
// (Telemetry can be viewed live in the GCS via the simulator's WebSocket bridge.)
#include "io/webserver.h"

WebServerHandler::WebServerHandler() : server(WEBSERVER_PORT), running(false),
    attitude_data(nullptr), flight_control(nullptr), flight_mode(nullptr), attitude_mutex(nullptr), data_mutex(nullptr) {}
void WebServerHandler::begin(const AttitudeData *a, const FlightControl *fc, const FlightMode *m, SemaphoreHandle_t mu, SemaphoreHandle_t am) {
    attitude_data = a; flight_control = fc; flight_mode = m; data_mutex = mu; attitude_mutex = am;
}
void WebServerHandler::start() { running = true; Serial.println("[sim] Wi-Fi/web server not simulated"); }
void WebServerHandler::stop() { running = false; }
void WebServerHandler::handleClient() {}
void WebServerHandler::setupRoutes() {}
void WebServerHandler::handleRoot() {}
void WebServerHandler::handleData() {}
void WebServerHandler::handleNotFound() {}
String WebServerHandler::getHTMLPage() { return String(""); }
