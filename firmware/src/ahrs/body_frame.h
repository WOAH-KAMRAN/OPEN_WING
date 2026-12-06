#ifndef BODY_FRAME_H
#define BODY_FRAME_H

#include "madgwick.h"
#include "../sensors/mpu6050.h"

// Sensor board frame -> aircraft body frame.
//
// The IMU board is mounted flat, X arrow pointing forward, components up, so the
// sensor axes are X forward, Y left, Z up ("FLU"). The Madgwick filter runs in that
// frame (it expects +1 g on Z when level). In FLU, positive pitch is nose DOWN and
// positive yaw is counter-clockwise.
//
// Everything downstream (FBWA stick mapping, rate loops, stall limit, navigation,
// telemetry/GCS) uses the aerospace body frame FRD: roll right +, pitch nose-up +,
// yaw clockwise +. Convert exactly once, here. For a different board orientation,
// change these two functions (and keep the AHRS fed with raw sensor-frame data).
inline AttitudeData attitudeToBody(const AttitudeData &a) {
    AttitudeData b = a;  // quaternion stays in the sensor frame
    b.pitch = -a.pitch;
    b.yaw = -a.yaw;
    return b;
}

inline MPU6050Data imuToBody(const MPU6050Data &s) {
    MPU6050Data b = s;
    b.gyro_y = -s.gyro_y;   // pitch rate, nose-up +
    b.gyro_z = -s.gyro_z;   // yaw rate, nose-right +
    b.accel_y = -s.accel_y;
    b.accel_z = -s.accel_z;
    return b;
}

// Centripetal compensation (sensor frame, call before the AHRS update).
//
// In a coordinated turn the accelerometer measures gravity PLUS the turn's centripetal
// acceleration, so the vector it reports stays roughly along the body Z axis. A filter
// that trusts it as "down" slowly levels its estimate while the aircraft is actually
// banked (FBWA then over-banks and spirals). For forward speed V along X the turn
// acceleration is omega x v = (0, wz*V, -wy*V); subtract it so the accelerometer
// reference is gravity again. speed_ms: GPS ground speed (airspeed would be better).
inline void removeCentripetal(MPU6050Data &s, float speed_ms) {
    if (speed_ms <= 0.0f) return;
    const float k = speed_ms / 9.80665f;  // accel is in g
    s.accel_y -= s.gyro_z * k;
    s.accel_z += s.gyro_y * k;
}

#endif
