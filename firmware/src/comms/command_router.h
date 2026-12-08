// CommandRouter: the single gate for commands that change the vehicle state.
//
// Every source (text CLI, MAVLink from a GCS or the companion computer / ROS 2, calibration
// scripts) posts here. Only the medium-rate task takes commands out and acts on them, so mode
// changes, arming and calibration are decided in one place with one set of checks.
// The RC mode switch and the failsafes are evaluated by the medium task directly and win over
// queued commands (see the arbitration order in main.cpp).
#pragma once
#include <stdint.h>

enum class CmdType : uint8_t {
    NONE,
    SET_MODE,       // arg = FlightMode
    ARM,
    DISARM,         // arg = 1: force (skip the "moving" check)
    CAL_GYRO,
    CAL_LEVEL,
    CAL_ACCEL,      // six-position accelerometer calibration (completes when all faces are done)
    CAL_BATT,       // farg = measured pack voltage
    PARAMS_SAVE,    // write params to NVS (disarmed only)
    PARAMS_LOAD,
    PARAMS_RESET,
    RTL_LAND,       // land at home now (only in RTL)
};

enum class CmdSource : uint8_t { CLI, MAVLINK };

enum class CmdResult : uint8_t { PENDING, ACCEPTED, DENIED, FAILED, UNKNOWN };

struct Command {
    uint32_t ticket;
    CmdType type;
    int32_t arg;
    float farg;
    CmdSource source;
};

class CommandRouter {
public:
    static const int kQueueLen = 8;
    static const int kResultLen = 16;

    void begin();
    // Returns a ticket (>0), or 0 if the queue is full.
    uint32_t post(CmdType type, int32_t arg = 0, float farg = 0.0f, CmdSource src = CmdSource::CLI);
    // Medium task: next command, oldest first.
    bool take(Command &out);
    // Medium task: report the outcome. Calibration may complete later than take().
    void complete(uint32_t ticket, CmdResult result);
    // PENDING until complete() is called; UNKNOWN for tickets too old to remember.
    CmdResult result(uint32_t ticket);

private:
    void *lock_ = nullptr;
    Command queue_[kQueueLen];
    int head_ = 0, count_ = 0;
    uint32_t next_ticket_ = 1;
    struct Res { uint32_t ticket; CmdResult result; } results_[kResultLen] = {};
    bool lock();
    void unlock();
};

extern CommandRouter g_commands;

const char *cmdResultText(CmdResult r);
