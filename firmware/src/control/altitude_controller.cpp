#include "altitude_controller.h"
#include <math.h>

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

AltitudeController::AltitudeController()
    : desired_pitch(0.0f),
      desired_throttle(NAV_CRUISE_THROTTLE),
      vs_integrator(0.0f) {
}

void AltitudeController::reset() {
    desired_pitch = 0.0f;
    desired_throttle = NAV_CRUISE_THROTTLE;
    vs_integrator = 0.0f;
}

void AltitudeController::update(float target_alt, float current_alt,
                                float vert_speed, float dt) {
    if (dt <= 0.0f) return;

    float desired_vs = clampf(ALT_HOLD_KP * (target_alt - current_alt),
                              -ALT_HOLD_MAX_DESCENT_MS, ALT_HOLD_MAX_CLIMB_MS);

    float vs_err = desired_vs - vert_speed;
    vs_integrator = clampf(vs_integrator + vs_err * ALT_VS_KI * dt, -0.1f, 0.1f);

    // Flight-path-angle feed-forward + PI on climb-rate error.
    float pitch_ff = asinf(clampf(desired_vs / NAV_CRUISE_SPEED_MS, -0.5f, 0.5f));
    desired_pitch = clampf(pitch_ff + ALT_VS_KP * vs_err + vs_integrator,
                           NAV_PITCH_MIN_RAD, NAV_PITCH_MAX_RAD);

    desired_throttle = clampf(NAV_CRUISE_THROTTLE + ALT_THR_PER_MS * desired_vs,
                              NAV_THR_MIN, NAV_THR_MAX);
}
