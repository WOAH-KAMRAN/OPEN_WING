#include "environment.h"
#include <cstring>

void Environment::setTurbulence(const char *level) {
    if (!strcmp(level, "none") || !strcmp(level, "off")) turbulence_w20 = 0.0;
    else if (!strcmp(level, "light")) turbulence_w20 = 7.7;
    else if (!strcmp(level, "moderate")) turbulence_w20 = 15.4;
    else if (!strcmp(level, "severe")) turbulence_w20 = 23.0;
    else turbulence_w20 = atof(level);
}

void Environment::addGust(double t0, double speed, double from_deg, double duration, double vertical) {
    gusts_.push_back({t0, speed, from_deg, duration > 0.1 ? duration : 0.1, vertical});
}

void Environment::addThermal(double n, double e, double radius, double strength) {
    thermals_.push_back({n, e, radius > 1 ? radius : 1, strength});
}

void Environment::reset(Rng &) { turb_ = Vec3(); }

Vec3 Environment::steadyWindNED(double h) const {
    double s = wind_speed;
    if (wind_shear) {
        double hh = h < 1.0 ? 1.0 : h;
        s *= std::pow(hh / 50.0, 1.0 / 7.0);
    }
    // Wind FROM 270 (west) blows TOWARD east: velocity = -s * (cos, sin)(from)
    double a = wind_from_deg * kDeg;
    return Vec3(-s * std::cos(a), -s * std::sin(a), 0.0);
}

// MIL-F-8785C low-altitude Dryden scales, first-order (Gauss-Markov) shaping per axis.
void Environment::step(double, double dt, const Vec3 &pos, double airspeed, Rng &rng) {
    if (turbulence_w20 <= 0.0) { turb_ = Vec3(); return; }
    double h_ft = std::fmax(-pos.z, 3.0) / 0.3048;
    double sigma_w = 0.1 * turbulence_w20;
    double k = std::pow(0.177 + 0.000823 * h_ft, 0.4);
    double sigma_uv = sigma_w / k;
    double L_w = h_ft * 0.3048;
    double L_uv = h_ft / std::pow(0.177 + 0.000823 * h_ft, 1.2) * 0.3048;
    double V = std::fmax(airspeed, 5.0);
    auto gm = [&](double x, double sigma, double L) {
        double a = std::exp(-V * dt / L);
        return a * x + std::sqrt(1 - a * a) * rng.gauss(sigma);
    };
    turb_.x = gm(turb_.x, sigma_uv, L_uv);
    turb_.y = gm(turb_.y, sigma_uv, L_uv);
    turb_.z = gm(turb_.z, sigma_w, L_w);
}

Vec3 Environment::windNED(double t, const Vec3 &pos) const {
    Vec3 w = steadyWindNED(-pos.z) + turb_;
    for (const Gust &g : gusts_) {
        double tau = t - g.t0;
        if (tau < 0 || tau > g.duration) continue;
        double f = 0.5 * (1 - std::cos(2 * kPi * tau / g.duration));
        double a = g.from_deg * kDeg;
        w += Vec3(-g.speed * f * std::cos(a), -g.speed * f * std::sin(a), -g.vertical * f);
    }
    for (const Thermal &th : thermals_) {
        double dn = pos.x - th.n, de = pos.y - th.e;
        double r2 = (dn * dn + de * de) / (th.radius * th.radius);
        double fade = std::fmin(1.0, -pos.z / 20.0);  // thermals build up above ~20 m
        if (fade > 0) w.z -= th.strength * std::exp(-r2) * fade;
    }
    return w;
}

double Environment::temperatureC(double h) const {
    return 15.0 + temperature_offset_c - 0.0065 * (field_elevation_m + h);
}

double Environment::pressurePa(double t, double h) const {
    double qnh = qnh_pa + pressure_drift_pa_per_min * t / 60.0;
    return qnh * std::pow(1.0 - 2.25577e-5 * (field_elevation_m + h), 5.25588);
}

double Environment::density(double t, double h) const {
    return pressurePa(t, h) / (287.05 * (temperatureC(h) + 273.15));
}

Vec3 Environment::magFieldNED() const {
    double inc = mag_inclination_deg * kDeg, dec = mag_declination_deg * kDeg;
    double hz = mag_strength_gauss * std::cos(inc);
    return Vec3(hz * std::cos(dec), hz * std::sin(dec), mag_strength_gauss * std::sin(inc));
}
