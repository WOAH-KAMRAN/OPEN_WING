#ifndef FLIGHT_CONTROL_H
#define FLIGHT_CONTROL_H

#include <Arduino.h>
#include "../config/config.h"
#include "pid.h"
#include "../ahrs/madgwick.h"
#include "../sensors/mpu6050.h"
#include "../io/ibus.h"

struct ControlOutput {
    float aileron;
    float elevator;
    float throttle;
    float rudder;
    uint32_t timestamp;
};

// Inner attitude/rate loops. Not thread-safe: every call must be made while
// holding control_mutex (see main.cpp). Navigation runs elsewhere and feeds
// setpoints in through setNavOutputs().
class FlightControl {
private:
    PID roll_rate_pid;
    PID pitch_rate_pid;
    PID roll_angle_pid;
    PID pitch_angle_pid;

    FlightMode current_mode;
    AttitudeData attitude;
    ControlOutput output;

    float max_roll_angle;
    float max_pitch_angle;
    float max_roll_rate;
    float max_pitch_rate;

    bool armed;
    bool failsafe_override;
    float prev_throttle;

    float nav_desired_roll;
    float nav_desired_pitch;
    float nav_desired_throttle;

public:
    FlightControl();

    void begin();
    void resetGainsToDefaults();
    void setMode(FlightMode mode);
    // rc_lost: link currently lost (raw, not debounced). dt in seconds.
    void update(const AttitudeData &attitude_data, const MPU6050Data &imu_data,
                const IBUSData &rc_data, bool rc_lost, float dt);
    ControlOutput getOutput() const { return output; }
    FlightMode getMode() const { return current_mode; }

    void setArmed(bool a);
    bool isArmed() const { return armed; }

    void setRollRateGains(float kp, float ki, float kd);
    void setPitchRateGains(float kp, float ki, float kd);
    void setRollAngleGains(float kp, float ki, float kd);
    void setPitchAngleGains(float kp, float ki, float kd);
    // Bank limit (rad) for the stick in FBWA/STABILIZE and for navigation setpoints.
    void setMaxRoll(float rad) { max_roll_angle = rad; }

    const PID& getRollRatePID() const { return roll_rate_pid; }
    const PID& getPitchRatePID() const { return pitch_rate_pid; }
    const PID& getRollAnglePID() const { return roll_angle_pid; }
    const PID& getPitchAnglePID() const { return pitch_angle_pid; }

    // When active in FBWA/STABILIZE, RC is ignored and the aircraft flies a
    // gentle circle (FS_ROLL_RAD / FS_PITCH_RAD / FS_THROTTLE).
    void setFailsafeOverride(bool active) { failsafe_override = active; }
    bool getFailsafeOverride() const { return failsafe_override; }

    void setNavOutputs(float roll, float pitch, float throttle);

private:
    void runAttitude(float desired_roll, float desired_pitch,
                     const MPU6050Data &imu, float dt);
    float stallLimitedMaxRoll() const;
    void applyThrottleSlew(float dt);
    void applyLimits();
    static float mapRC(float rc_value, float in_min, float in_max, float out_min, float out_max);
};

#endif
