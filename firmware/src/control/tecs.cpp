#include "tecs.h"
#include <math.h>

TECS::TECS()
    : time_constant(TECS_TIME_CONST),
      thr_damp(TECS_THR_DAMP),
      ptch_damp(TECS_PTCH_DAMP),
      cruise_speed(TECS_CRUISE_SPEED_MS),
      integ_gain(TECS_INTEG_GAIN),
      integ_thr(0.0f),
      integ_pitch(0.0f),
      desired_pitch(0.0f),
      desired_throttle(0.5f) {
}

void TECS::reset() {
    integ_thr = 0.0f;
    integ_pitch = 0.0f;
    desired_pitch = 0.0f;
    desired_throttle = 0.5f;
}

void TECS::update(float target_alt, float current_alt,
                    float vert_speed, float pitch_angle, float dt) {
    if (dt <= 0.0f) return;

    const float GRAVITY = 9.81f;

    float SPE_dem = target_alt * GRAVITY;
    float SPE_est = current_alt * GRAVITY;
    float SPE_error = SPE_dem - SPE_est;

    float TAS_est = cruise_speed;
    float SKE_est = 0.5f * TAS_est * TAS_est;

    float STE_error = SPE_error;

    float SPEdot_dem = SPE_error / time_constant;
    float SPEdot_est = vert_speed * GRAVITY;
    float STEdot_error = SPEdot_dem - SPEdot_est;

    float K_thr2STE = (TECS_CLIMB_MAX_MS * GRAVITY + TECS_SINK_MAX_MS * GRAVITY) / 1.0f;
    float K_STE2Thr = 1.0f / (time_constant * K_thr2STE);

    float nom_thr = 0.5f;
    float ff_throttle = nom_thr + STEdot_error / K_thr2STE;

    float thr_dem = (STE_error * K_STE2Thr) +
                    (STEdot_error * thr_damp * K_STE2Thr) +
                    ff_throttle +
                    integ_thr;

    if (thr_dem > 1.0f) thr_dem = 1.0f;
    if (thr_dem < 0.2f) thr_dem = 0.2f;

    integ_thr += STE_error * integ_gain * dt * 0.01f;
    if (integ_thr > 0.1f) integ_thr = 0.1f;
    if (integ_thr < -0.1f) integ_thr = -0.1f;

    float SEB_error = SPE_error;
    float SEBdot_dem = SEB_error / time_constant;
    float SEBdot_est = SPEdot_est;

    float gain_inv = TAS_est * GRAVITY;
    if (gain_inv < 1.0f) gain_inv = 1.0f;

    float ptch_dem = (SEBdot_dem + SEBdot_est * ptch_damp + integ_pitch) / gain_inv;

    if (ptch_dem > 0.2618f) ptch_dem = 0.2618f;
    if (ptch_dem < -0.2618f) ptch_dem = -0.2618f;

    integ_pitch += SEB_error * 0.01f * dt;
    if (integ_pitch > 0.5f) integ_pitch = 0.5f;
    if (integ_pitch < -0.5f) integ_pitch = -0.5f;

    desired_throttle = thr_dem;
    desired_pitch = ptch_dem;
}
