#include "flight_control.h"
#include <math.h>

#define ROLL_RATE_KP  0.15f
#define ROLL_RATE_KI  0.0f
#define ROLL_RATE_KD  0.005f

#define PITCH_RATE_KP 0.15f
#define PITCH_RATE_KI 0.0f
#define PITCH_RATE_KD 0.005f

#define ROLL_ANGLE_KP 4.5f
#define ROLL_ANGLE_KI 0.0f
#define ROLL_ANGLE_KD 0.0f

#define PITCH_ANGLE_KP 5.0f
#define PITCH_ANGLE_KI 0.0f
#define PITCH_ANGLE_KD 0.0f

#define MAX_ROLL_ANGLE  0.5236f
#define MAX_PITCH_ANGLE 0.5236f
#define MAX_ROLL_RATE   3.1416f
#define MAX_PITCH_RATE  3.1416f

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

FlightControl::FlightControl() : current_mode(MANUAL),
                                  max_roll_angle(MAX_ROLL_ANGLE),
                                  max_pitch_angle(MAX_PITCH_ANGLE),
                                  max_roll_rate(MAX_ROLL_RATE),
                                  max_pitch_rate(MAX_PITCH_RATE),
                                  armed(false),
                                  failsafe_override(false),
                                  prev_throttle(0.0f),
                                  nav_desired_roll(0.0f),
                                  nav_desired_pitch(0.0f),
                                  nav_desired_throttle(NAV_CRUISE_THROTTLE) {
    output = {0.0f, 0.0f, 0.0f, 0.0f, 0};
}

void FlightControl::begin() {
    resetGainsToDefaults();

    roll_rate_pid.setOutputLimit(1.0f);    // rate loop output is a surface command
    pitch_rate_pid.setOutputLimit(1.0f);
    roll_angle_pid.setOutputLimit(max_roll_rate);
    pitch_angle_pid.setOutputLimit(max_pitch_rate);

    output = {0.0f, 0.0f, 0.0f, 0.0f, 0};
    prev_throttle = 0.0f;
}

void FlightControl::resetGainsToDefaults() {
    roll_rate_pid.setGains(ROLL_RATE_KP, ROLL_RATE_KI, ROLL_RATE_KD);
    pitch_rate_pid.setGains(PITCH_RATE_KP, PITCH_RATE_KI, PITCH_RATE_KD);
    roll_angle_pid.setGains(ROLL_ANGLE_KP, ROLL_ANGLE_KI, ROLL_ANGLE_KD);
    pitch_angle_pid.setGains(PITCH_ANGLE_KP, PITCH_ANGLE_KI, PITCH_ANGLE_KD);
    roll_rate_pid.reset();
    pitch_rate_pid.reset();
    roll_angle_pid.reset();
    pitch_angle_pid.reset();
}

void FlightControl::loadFromFlash(FlashManager &flash) {
    PersistentConfig &cfg = flash.getConfig();
    setRollRateGains(cfg.roll_rate_kp, cfg.roll_rate_ki, cfg.roll_rate_kd);
    setPitchRateGains(cfg.pitch_rate_kp, cfg.pitch_rate_ki, cfg.pitch_rate_kd);
    setRollAngleGains(cfg.roll_angle_kp, cfg.roll_angle_ki, cfg.roll_angle_kd);
    setPitchAngleGains(cfg.pitch_angle_kp, cfg.pitch_angle_ki, cfg.pitch_angle_kd);
}

void FlightControl::saveToFlash(FlashManager &flash) {
    PersistentConfig &cfg = flash.getConfig();
    cfg.roll_rate_kp = roll_rate_pid.getKp();
    cfg.roll_rate_ki = roll_rate_pid.getKi();
    cfg.roll_rate_kd = roll_rate_pid.getKd();
    cfg.pitch_rate_kp = pitch_rate_pid.getKp();
    cfg.pitch_rate_ki = pitch_rate_pid.getKi();
    cfg.pitch_rate_kd = pitch_rate_pid.getKd();
    cfg.roll_angle_kp = roll_angle_pid.getKp();
    cfg.roll_angle_ki = roll_angle_pid.getKi();
    cfg.roll_angle_kd = roll_angle_pid.getKd();
    cfg.pitch_angle_kp = pitch_angle_pid.getKp();
    cfg.pitch_angle_ki = pitch_angle_pid.getKi();
    cfg.pitch_angle_kd = pitch_angle_pid.getKd();
    flash.save();
}

void FlightControl::setRollRateGains(float kp, float ki, float kd) { roll_rate_pid.setGains(kp, ki, kd); }
void FlightControl::setPitchRateGains(float kp, float ki, float kd) { pitch_rate_pid.setGains(kp, ki, kd); }
void FlightControl::setRollAngleGains(float kp, float ki, float kd) { roll_angle_pid.setGains(kp, ki, kd); }
void FlightControl::setPitchAngleGains(float kp, float ki, float kd) { pitch_angle_pid.setGains(kp, ki, kd); }

void FlightControl::setMode(FlightMode mode) {
    if (mode != current_mode) {
        roll_rate_pid.reset();
        pitch_rate_pid.reset();
        roll_angle_pid.reset();
        pitch_angle_pid.reset();
        current_mode = mode;
    }
}

void FlightControl::setArmed(bool a) {
    armed = a;
    if (!armed) prev_throttle = 0.0f;
}

void FlightControl::setNavOutputs(float roll, float pitch, float throttle) {
    nav_desired_roll = roll;
    nav_desired_pitch = pitch;
    nav_desired_throttle = throttle;
}

float FlightControl::mapRC(float rc_value, float in_min, float in_max, float out_min, float out_max) {
    float v = (rc_value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    float lo = out_min < out_max ? out_min : out_max;
    float hi = out_min < out_max ? out_max : out_min;
    return clampf(v, lo, hi);
}

void FlightControl::update(const AttitudeData &attitude_data, const MPU6050Data &imu,
                           const IBUSData &rc, bool rc_lost, float dt) {
    attitude = attitude_data;

    float rc_roll  = mapRC(rc.channels[0], 1000.0f, 2000.0f, -1.0f, 1.0f);
    float rc_pitch = mapRC(rc.channels[1], 1000.0f, 2000.0f, -1.0f, 1.0f);
    float rc_thr   = mapRC(rc.channels[2], 1000.0f, 2000.0f, 0.0f, 1.0f);
    float rc_yaw   = mapRC(rc.channels[3], 1000.0f, 2000.0f, -1.0f, 1.0f);

    switch (current_mode) {
        case MANUAL:
            if (rc_lost) {
                // Only reachable with a dead IMU: nothing better to do than neutral + motor off.
                output.aileron = output.elevator = output.rudder = 0.0f;
                output.throttle = 0.0f;
            } else {
                output.aileron = rc_roll;
                output.elevator = rc_pitch;
                output.throttle = rc_thr;
                output.rudder = rc_yaw;
            }
            break;

        case FBWA:
        case STABILIZE:
            if (failsafe_override || rc_lost) {
                runAttitude(FS_ROLL_RAD, FS_PITCH_RAD, imu, dt);
                output.throttle = FS_THROTTLE;
                output.rudder = 0.0f;
            } else {
                runAttitude(rc_roll * max_roll_angle, rc_pitch * max_pitch_angle, imu, dt);
                output.throttle = rc_thr;
                output.rudder = (current_mode == FBWA) ? rc_yaw : 0.0f;
            }
            break;

        case RTL:
        case AUTO:
        case LOITER:
            runAttitude(nav_desired_roll, nav_desired_pitch, imu, dt);
            output.throttle = nav_desired_throttle;
            output.rudder = 0.0f;
            break;
    }

    if (!armed) {
        output.throttle = 0.0f;
    } else if (current_mode != MANUAL) {
        applyThrottleSlew(dt);
    }
    prev_throttle = output.throttle;

    applyLimits();
    output.timestamp = micros();
}

// Bank limit shrinks (to 30% at STALL_MAX_PITCH_DEG) when the nose is high.
float FlightControl::stallLimitedMaxRoll() const {
    float pitch_deg = attitude.pitch * 180.0f / (float)M_PI;
    if (pitch_deg <= STALL_PITCH_THRESHOLD_DEG) return max_roll_angle;
    float reduction = (pitch_deg - STALL_PITCH_THRESHOLD_DEG) /
                      (STALL_MAX_PITCH_DEG - STALL_PITCH_THRESHOLD_DEG);
    if (reduction > 1.0f) reduction = 1.0f;
    return max_roll_angle * (1.0f - 0.7f * reduction);
}

void FlightControl::runAttitude(float desired_roll, float desired_pitch,
                                const MPU6050Data &imu, float dt) {
    float roll_lim = stallLimitedMaxRoll();
    desired_roll = clampf(desired_roll, -roll_lim, roll_lim);
    desired_pitch = clampf(desired_pitch, -max_pitch_angle, max_pitch_angle);

    float desired_roll_rate = roll_angle_pid.update(desired_roll, attitude.roll, dt);
    float desired_pitch_rate = pitch_angle_pid.update(desired_pitch, attitude.pitch, dt);

    output.aileron = roll_rate_pid.update(desired_roll_rate, imu.gyro_x, dt);
    output.elevator = pitch_rate_pid.update(desired_pitch_rate, imu.gyro_y, dt);
}

// Limits throttle *increases* only; cuts are always immediate.
void FlightControl::applyThrottleSlew(float dt) {
    float max_up = THROTTLE_SLEW_RATE * dt;
    if (output.throttle > prev_throttle + max_up) {
        output.throttle = prev_throttle + max_up;
    }
}

void FlightControl::applyLimits() {
    output.aileron = clampf(output.aileron, -1.0f, 1.0f);
    output.elevator = clampf(output.elevator, -1.0f, 1.0f);
    output.throttle = clampf(output.throttle, 0.0f, 1.0f);
    output.rudder = clampf(output.rudder, -1.0f, 1.0f);
}
