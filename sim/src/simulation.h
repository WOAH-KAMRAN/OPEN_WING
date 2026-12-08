#pragma once
#include "fdm_jsbsim.h"
#include <functional>
#include <map>
#include <string>
#include <vector>
#include "aircraft.h"
#include "devices.h"
#include "environment.h"
#include "scenario.h"

// Virtual pilot: produces the transmitter stick/switch positions (IBUS channels).
struct Pilot {
    struct Stick { double value = 1500, target = 1500, rate = 0; };  // rate us/s (0 = instant)
    Stick ch[14];
    enum Assist { OFF, HEADING } assist = OFF;
    double hdg_target = 0, alt_target = -1;
    double alt_i = 0;
    Pilot() { ch[2].value = ch[2].target = 1000; ch[5].value = ch[5].target = 1400; }
    void set(int i, double us, double over_s);
};

struct LogEvent { double t; std::string kind, text; };

class Simulation {
public:
    Environment env;
    Aircraft ac;
    MPU6050Device imu;
    BMP280Device baro;
    QMC5883Device mag;
    GPSDevice gps;
    IBUSReceiver rx;
    TelemetryRadio radio;
    Rng rng;
    Pilot pilot;
    Scenario scn;
    // Simulated GCS joystick (QGC virtual joystick / gamepad): MANUAL_CONTROL at 10 Hz
    struct Joystick { bool on = false; int x = 0, y = 0, z = 0, r = 0; double next = 0, next_hb = 0; } joy;

    double t = 0;
    double log_rate_hz = 25;
    double launch_heading_deg = 0;
    double baro_qbar_coef = -0.03;   // static-port error: Pa per Pa of dynamic pressure
    bool stop_on_crash = true;
    std::string fdm = "inhouse";             // set fdm inhouse|jsbsim
    std::string jsbsim_aircraft = "openwing_trainer";  // set aircraft <JSBSim model>
    JsbsimFdm jsb;
    bool stop_requested = false;
    bool echo_console = false;
    int exit_code = 0;

    // ---- recorded data ----
    std::vector<std::string> columns;
    std::vector<std::vector<double>> rows;
    std::vector<LogEvent> events;
    std::vector<std::pair<double, std::string>> console;
    std::vector<std::string> warnings;

    bool configure(std::string &err);       // apply scenario `set` lines, reset devices
    void attachHardware();                  // wire devices to the simulated MCU
    void tick(uint64_t now_us);             // called by the scheduler every 1 ms
    bool doAction(const std::string &action, std::string &err);
    bool applySetting(const std::string &setting, std::string &err);
    void onConsoleLine(const std::string &line);
    void finish();                          // final assertion evaluation + diagnostics
    double var(const std::string &name, bool &ok);
    double circleDistance();
    bool evalCondition(const std::string &cond, bool &ok, std::string *detail = nullptr);
    std::string statusLine();
    bool passed() const;

private:
    size_t next_event_ = 0;
    double next_log_t_ = 0;
    int last_mode_ = -1, last_armed_ = -1, last_flags_ = -1, last_wp_ = -1;
    bool crash_logged_ = false;
    std::vector<std::pair<double, std::string>> deferred_;  // (time, action) from macros
    void runActions(const std::string &actions, const char *source);
    void updatePilot(double dt);
    void evalAsserts();
    void record();
    void detectFirmwareChanges();
    void addEvent(const std::string &kind, const std::string &text);
    int firmwareFlags();
};

const char *modeName(int m);
int modeFromName(const std::string &s);
