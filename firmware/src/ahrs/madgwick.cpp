#include "madgwick.h"
#include <math.h>
#include <string.h>

// 1 within +/-0.15 g of 1 g, fading to 0 at +/-0.5 g.
static float accelWeight(float a_g) {
    float e = fabsf(a_g - 1.0f);
    if (e <= 0.15f) return 1.0f;
    if (e >= 0.5f) return 0.0f;
    return 1.0f - (e - 0.15f) / 0.35f;
}

MadgwickAHRS::MadgwickAHRS(float beta_param) : beta(beta_param),
                                                 q0(1.0f), q1(0.0f), q2(0.0f), q3(0.0f),
                                                 last_update_us(0) {
}

void MadgwickAHRS::reset() {
    q0 = 1.0f;
    q1 = 0.0f;
    q2 = 0.0f;
    q3 = 0.0f;
    last_update_us = micros();
}

// Fast inverse square root. memcpy + int32_t instead of *(long*)&y: the pointer cast is
// undefined behaviour (strict aliasing) and assumes a 32-bit long (false on 64-bit hosts).
float MadgwickAHRS::invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    int32_t i;
    memcpy(&i, &y, sizeof i);
    i = 0x5f3759df - (i >> 1);
    memcpy(&y, &i, sizeof y);
    y = y * (1.5f - (halfx * y * y));
    return y;
}

// Madgwick gradient-descent orientation filter (S. Madgwick, 2010).
//
// q rotates sensor -> earth; earth frame: x = magnetic north, z = up (gravity reads
// +1 g on a level, upright sensor). Each update: integrate the gyro, then step along
// the normalised gradient of the error between measured and predicted gravity
// (and magnetic field), scaled by beta.
//
// Predicted gravity in sensor frame:
//   g = [2(q1q3 - q0q2), 2(q0q1 + q2q3), q0^2 - q1^2 - q2^2 + q3^2]
// Predicted field for earth reference b = [bx, 0, bz]:
//   m = [2bx(0.5 - q2^2 - q3^2) + 2bz(q1q3 - q0q2),
//        2bx(q1q2 - q0q3)       + 2bz(q0q1 + q2q3),
//        2bx(q0q2 + q1q3)       + 2bz(0.5 - q1^2 - q2^2)]
// The gradient is J^T f, with f = predicted - measured and J = df/dq.
static void gravityGradient(float q0, float q1, float q2, float q3,
                            float ax, float ay, float az, float s[4]) {
    float f1 = 2.0f * (q1 * q3 - q0 * q2) - ax;
    float f2 = 2.0f * (q0 * q1 + q2 * q3) - ay;
    float f3 = 2.0f * (0.5f - q1 * q1 - q2 * q2) - az;
    s[0] += -2.0f * q2 * f1 + 2.0f * q1 * f2;
    s[1] +=  2.0f * q3 * f1 + 2.0f * q0 * f2 - 4.0f * q1 * f3;
    s[2] += -2.0f * q0 * f1 + 2.0f * q3 * f2 - 4.0f * q2 * f3;
    s[3] +=  2.0f * q1 * f1 + 2.0f * q2 * f2;
}

void MadgwickAHRS::update(float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float mx, float my, float mz,
                         uint32_t timestamp_us) {
    float a_norm2 = ax * ax + ay * ay + az * az;
    float m_norm2 = mx * mx + my * my + mz * mz;
    if (m_norm2 < 1e-12f) {
        updateIMU(gx, gy, gz, ax, ay, az, timestamp_us);  // no usable mag sample
        return;
    }

    float dt = (last_update_us == 0) ? 0.0f : (float)(timestamp_us - last_update_us) * 1e-6f;
    last_update_us = timestamp_us;
    if (dt <= 0.0f || dt > 0.1f) {
        return;  // Invalid time step
    }

    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    if (a_norm2 > 1e-12f) {
        float n = invSqrt(a_norm2);
        ax *= n; ay *= n; az *= n;
        n = invSqrt(m_norm2);
        mx *= n; my *= n; mz *= n;

        // Earth-frame direction of the measured field: h = q m q*, reference b = [|h_xy|, 0, h_z]
        float hx = mx * (q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) + 2.0f * my * (q1 * q2 - q0 * q3) + 2.0f * mz * (q1 * q3 + q0 * q2);
        float hy = 2.0f * mx * (q1 * q2 + q0 * q3) + my * (q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3) + 2.0f * mz * (q2 * q3 - q0 * q1);
        float bz = 2.0f * mx * (q1 * q3 - q0 * q2) + 2.0f * my * (q2 * q3 + q0 * q1) + mz * (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
        float bx = sqrtf(hx * hx + hy * hy);

        float s[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        gravityGradient(q0, q1, q2, q3, ax, ay, az, s);

        float f1 = 2.0f * bx * (0.5f - q2 * q2 - q3 * q3) + 2.0f * bz * (q1 * q3 - q0 * q2) - mx;
        float f2 = 2.0f * bx * (q1 * q2 - q0 * q3) + 2.0f * bz * (q0 * q1 + q2 * q3) - my;
        float f3 = 2.0f * bx * (q0 * q2 + q1 * q3) + 2.0f * bz * (0.5f - q1 * q1 - q2 * q2) - mz;
        s[0] += -2.0f * bz * q2 * f1 + (-2.0f * bx * q3 + 2.0f * bz * q1) * f2 + 2.0f * bx * q2 * f3;
        s[1] +=  2.0f * bz * q3 * f1 + ( 2.0f * bx * q2 + 2.0f * bz * q0) * f2 + (2.0f * bx * q3 - 4.0f * bz * q1) * f3;
        s[2] += (-4.0f * bx * q2 - 2.0f * bz * q0) * f1 + (2.0f * bx * q1 + 2.0f * bz * q3) * f2 + (2.0f * bx * q0 - 4.0f * bz * q2) * f3;
        s[3] += (-4.0f * bx * q3 + 2.0f * bz * q1) * f1 + (-2.0f * bx * q0 + 2.0f * bz * q2) * f2 + 2.0f * bx * q1 * f3;

        float s_norm2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2] + s[3] * s[3];
        if (s_norm2 > 1e-12f) {  // at the optimum the gradient vanishes: don't normalise noise
            float n2 = invSqrt(s_norm2);
            qDot0 -= beta * s[0] * n2;
            qDot1 -= beta * s[1] * n2;
            qDot2 -= beta * s[2] * n2;
            qDot3 -= beta * s[3] * n2;
        }
    }

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;
    float n = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

void MadgwickAHRS::updateIMU(float gx, float gy, float gz,
                            float ax, float ay, float az,
                            uint32_t timestamp_us) {
    float dt = (last_update_us == 0) ? 0.0f : (float)(timestamp_us - last_update_us) * 1e-6f;
    last_update_us = timestamp_us;
    if (dt <= 0.0f || dt > 0.1f) {
        return;  // Invalid time step
    }

    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    float a_norm2 = ax * ax + ay * ay + az * az;
    if (a_norm2 > 1e-12f) {
        float n = invSqrt(a_norm2);
        // Gate the gravity correction: while the measured specific force is far from 1 g
        // (gusts, pull-ups) the accelerometer does not point "down", so trust the gyro.
        float w = accelWeight(1.0f / n);
        ax *= n; ay *= n; az *= n;
        float s[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        gravityGradient(q0, q1, q2, q3, ax, ay, az, s);
        float s_norm2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2] + s[3] * s[3];
        if (s_norm2 > 1e-12f && w > 0.0f) {
            float n2 = invSqrt(s_norm2) * beta * w;
            qDot0 -= s[0] * n2;
            qDot1 -= s[1] * n2;
            qDot2 -= s[2] * n2;
            qDot3 -= s[3] * n2;
        }
    }

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;
    float n = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

void MadgwickAHRS::getQuaternion(float &q0_out, float &q1_out, float &q2_out, float &q3_out) {
    q0_out = q0;
    q1_out = q1;
    q2_out = q2;
    q3_out = q3;
}

void MadgwickAHRS::quaternionToEuler(float q0, float q1, float q2, float q3,
                                     float &roll, float &pitch, float &yaw) {
    // Roll (x-axis rotation)
    roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    
    // Pitch (y-axis rotation)
    pitch = asinf(2.0f * (q0 * q2 - q3 * q1));
    
    // Yaw (z-axis rotation)
    yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

void MadgwickAHRS::getEulerAngles(float &roll, float &pitch, float &yaw) {
    quaternionToEuler(q0, q1, q2, q3, roll, pitch, yaw);
}

AttitudeData MadgwickAHRS::getAttitude() {
    AttitudeData data;
    data.q0 = q0;
    data.q1 = q1;
    data.q2 = q2;
    data.q3 = q3;
    quaternionToEuler(q0, q1, q2, q3, data.roll, data.pitch, data.yaw);
    data.timestamp = last_update_us;
    return data;
}
