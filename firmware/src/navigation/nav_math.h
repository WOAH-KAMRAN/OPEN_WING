#ifndef NAV_MATH_H
#define NAV_MATH_H

#include <Arduino.h>
#include "../sensors/gps.h"

namespace nav_math {

// Local tangent-plane vector, metres. n = north, e = east.
struct Vec2 {
    float n;
    float e;
};

// Position of (lat, lon) relative to origin (lat0, lon0) in metres (equirectangular;
// accurate to well under 1% over the few-km ranges this firmware flies).
Vec2 offsetNE(double lat0, double lon0, double lat, double lon);
// Inverse of offsetNE.
void applyOffset(double lat0, double lon0, const Vec2 &v, double &lat, double &lon);

inline float dot(const Vec2 &a, const Vec2 &b) { return a.n * b.n + a.e * b.e; }
// Positive when b points to the right (clockwise) of a.
inline float cross(const Vec2 &a, const Vec2 &b) { return a.n * b.e - a.e * b.n; }
inline float length(const Vec2 &a) { return sqrtf(a.n * a.n + a.e * a.e); }

float getDistance(double lat1, double lon1, float alt1,
                  double lat2, double lon2, float alt2);

float getDistance2D(double lat1, double lon1,
                    double lat2, double lon2);

// Radians, clockwise from true north, range (-pi, pi]
float getBearing(double lat1, double lon1,
                 double lat2, double lon2);

// Signed distance from track 1->2, positive when pos is RIGHT of the track.
float crossTrackError(const GPSData &pos,
                      double track_lat1, double track_lon1,
                      double track_lat2, double track_lon2);

float alongTrackDistance(const GPSData &pos,
                         double track_lat1, double track_lon1,
                         double track_lat2, double track_lon2);

} // namespace nav_math

#endif
