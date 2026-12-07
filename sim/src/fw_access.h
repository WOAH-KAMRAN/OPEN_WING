#pragma once
// Read-only access to the firmware's globals (defined in firmware/src/main.cpp).
// Only touched from the simulator thread while every firmware task is blocked.
#include <atomic>
#include "ahrs/madgwick.h"
#include "control/flight_control.h"
#include "navigation/navigation.h"
#include "navigation/auto_mode.h"
#include "navigation/loiter.h"
#include "navigation/rtl.h"
#include "navigation/wind_estimator.h"

extern FlightControl flight_control;
extern Navigation navigation;
extern MadgwickAHRS ahrs;
extern RTLMode rtl_mode;
extern AutoMode auto_mode;
extern LoiterMode loiter_mode;
extern WindEstimator wind_est;
extern std::atomic<float> g_ahrs_speed, g_ahrs_dvdt;
extern std::atomic<bool> g_imu_healthy, g_mag_healthy, g_baro_healthy, g_armed, g_rc_lost,
    g_rc_failsafe, g_gps_valid, g_gps_failsafe, g_home_set;

void setup();
void loop();
