// Vehicle interface for the communication side (MAVLink link, CLI).
//
// The link and CLI never touch the flight globals directly: they read a consistent snapshot
// and change things only through the CommandRouter, params, or the mission functions below.
// (Phase 1 replaces the snapshot with the internal topics bus; callers stay the same.)
// Implemented in main.cpp (firmware) and by fakes in the host tests.
#pragma once
#include <stdint.h>
#include "../config/config.h"
#include "../navigation/navigation.h"

struct VehicleSnapshot {
    uint32_t time_ms;
    // Attitude (body frame FRD, rad) and body rates (rad/s)
    float roll, pitch, yaw;
    float roll_rate, pitch_rate, yaw_rate;
    FlightMode mode;
    bool armed;
    // Position
    GPSData gps;
    bool gps_valid, gps_failsafe;
    uint8_t gps_link_state;      // GpsLinkState
    uint32_t gps_baud;
    float gps_rate_hz;           // measured RMC rate
    bool gps_cfg_ok;             // u-blox acknowledged the rate config
    HomePosition home;
    float home_alt_msl;          // GPS altitude at home (for MSL outputs), 0 if unknown
    float alt_rel;               // m above home (baro)
    float climb_rate;            // m/s up
    // Outputs (normalised: surfaces -1..1, throttle 0..1)
    float out_aileron, out_elevator, out_throttle, out_rudder;
    float target_alt;            // nav modes, m above home
    // RC
    uint16_t rc[8];
    bool rc_lost, rc_failsafe;
    // Battery
    float batt_v, batt_a, batt_mah;
    int8_t batt_remaining;       // %, -1 unknown
    uint8_t batt_state;          // BatteryState
    uint8_t batt_cells;
    bool batt_has_current;
    // Health
    bool imu_ok, mag_ok, baro_ok, gyro_calibrated, rc_fs_verified;
    // Navigation
    uint8_t wp_current, wp_count;
    uint8_t rtl_state;
};

namespace vehicle {
void snapshot(VehicleSnapshot &out);

// Mission (waypoints, RAM only). Altitudes in metres above home.
int missionCount();
bool missionGet(int index, Waypoint &out);
// Replaces the whole list. Refused in AUTO (returns false, reason in *why).
bool missionReplace(const Waypoint *wps, int n, const char **why);
bool missionSetCurrent(int index);

// GCS joystick (MANUAL_CONTROL): axes -1000..1000 (z throttle 0..1000, INT16_MAX = invalid).
// Flies the aircraft only with RC_GCS_JOY = 1 while the receiver has no link.
void manualControl(int16_t x, int16_t y, int16_t z, int16_t r, uint16_t buttons);

// Restart the flight controller (disarmed only; the caller checks).
void reboot();
}  // namespace vehicle
