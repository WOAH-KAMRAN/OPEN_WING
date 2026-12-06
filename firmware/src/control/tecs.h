#ifndef TECS_H
#define TECS_H

#include <Arduino.h>
#include "../config/config.h"

class TECS {
private:
    float time_constant;
    float thr_damp;
    float ptch_damp;
    float cruise_speed;
    float integ_gain;

    float integ_thr;
    float integ_pitch;

    float desired_pitch;
    float desired_throttle;

public:
    TECS();

    void update(float target_alt, float current_alt,
                float vert_speed, float pitch_angle, float dt);

    float getDesiredPitch() const { return desired_pitch; }
    float getDesiredThrottle() const { return desired_throttle; }

    void reset();
};

#endif
