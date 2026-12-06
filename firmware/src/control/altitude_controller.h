#ifndef ALTITUDE_CONTROLLER_H
#define ALTITUDE_CONTROLLER_H

#include <Arduino.h>
#include "../config/config.h"

// Altitude -> climb-rate demand -> pitch + throttle, for nav modes.
// No airspeed sensor: pitch feed-forward assumes NAV_CRUISE_SPEED_MS.
class AltitudeController {
private:
    float desired_pitch;
    float desired_throttle;
    float vs_integrator;

public:
    AltitudeController();

    void update(float target_alt, float current_alt,
                float vert_speed, float dt);

    float getDesiredPitch() const { return desired_pitch; }
    float getDesiredThrottle() const { return desired_throttle; }

    void reset();
};

#endif
