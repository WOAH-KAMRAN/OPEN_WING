#pragma once
#include <vector>
#include "math3d.h"
#include "rng.h"

// Atmosphere, wind (steady + shear + Dryden-style turbulence + discrete gusts + thermals)
// and Earth's magnetic field. NED frame, origin at the home/launch point on the ground.
class Environment {
public:
    // --- configuration ---
    double field_elevation_m = 400.0;   // MSL height of the launch site
    double qnh_pa = 101325.0;           // sea-level pressure
    double pressure_drift_pa_per_min = 0.0;  // weather change (shows up as baro altitude drift)
    double temperature_offset_c = 0.0;  // ISA deviation

    double wind_speed = 0.0;            // m/s, steady
    double wind_from_deg = 0.0;         // meteorological: direction the wind blows FROM
    bool wind_shear = false;            // power-law profile, wind_speed is the value at 50 m
    double turbulence_w20 = 0.0;        // m/s: 0 none, 7.7 light, 15.4 moderate, 23 severe

    double mag_strength_gauss = 0.48;
    double mag_inclination_deg = 63.0;  // positive = field points down (northern hemisphere)
    double mag_declination_deg = 3.0;

    void setTurbulence(const char *level);
    void addGust(double t_start, double speed, double from_deg, double duration, double vertical);
    void addThermal(double n, double e, double radius, double strength);
    void clearThermals() { thermals_.clear(); }

    void reset(Rng &rng);
    // Advance turbulence filters (call once per physics step).
    void step(double t, double dt, const Vec3 &pos_ned, double airspeed, Rng &rng);

    // --- queries ---
    Vec3 windNED(double t, const Vec3 &pos_ned) const;       // air velocity incl. turbulence
    Vec3 steadyWindNED(double height) const;
    double pressurePa(double t, double height_agl) const;     // static pressure at height above field
    double temperatureC(double height_agl) const;
    double density(double t, double height_agl) const;
    Vec3 magFieldNED() const;                                 // gauss

private:
    struct Gust { double t0, speed, from_deg, duration, vertical; };
    struct Thermal { double n, e, radius, strength; };
    std::vector<Gust> gusts_;
    std::vector<Thermal> thermals_;
    Vec3 turb_;  // NED turbulence velocity
};
