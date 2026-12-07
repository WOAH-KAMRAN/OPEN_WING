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

// Motion-acceleration compensation (sensor frame, call before the AHRS update).
//
// The accelerometer measures gravity PLUS the aircraft's own acceleration, and the AHRS
// takes it as "down". Two parts matter in flight:
//  - turns: the centripetal acceleration omega x v = (0, wz*V, -wy*V) for airspeed V along X.
//    Uncorrected, the vector stays near body Z in a coordinated turn and the filter slowly
//    levels its estimate while the aircraft is banked.
//  - speed changes: dV/dt along X. Uncorrected, accelerating after launch reads as nose-up
//    (0.3 g is 17 degrees) and FBWA pushes the nose into the ground.
// speed_ms must be AIRSPEED (ground speed is wrong by the wind in turns); dvdt_mss the rate
// of change of airspeed. Both come from WindEstimator.
inline void compensateAcceleration(MPU6050Data &s, float speed_ms, float dvdt_mss) {
    const float inv_g = 1.0f / 9.80665f;  // accel is in g
    s.accel_x -= dvdt_mss * inv_g;
    if (speed_ms <= 0.0f) return;
    const float k = speed_ms * inv_g;
    s.accel_y -= s.gyro_z * k;
    s.accel_z += s.gyro_y * k;
}

#endif
