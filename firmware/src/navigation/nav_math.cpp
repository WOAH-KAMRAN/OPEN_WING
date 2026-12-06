#include "nav_math.h"
#include <math.h>

namespace nav_math {

static const double EARTH_RADIUS_M = 6371000.0;
static const double DEG2RAD = M_PI / 180.0;

static double wrap180(double deg) {
    while (deg > 180.0) deg -= 360.0;
    while (deg < -180.0) deg += 360.0;
    return deg;
}

Vec2 offsetNE(double lat0, double lon0, double lat, double lon) {
    Vec2 v;
    v.n = (float)((lat - lat0) * DEG2RAD * EARTH_RADIUS_M);
    v.e = (float)(wrap180(lon - lon0) * DEG2RAD * EARTH_RADIUS_M * cos(lat0 * DEG2RAD));
    return v;
}

void applyOffset(double lat0, double lon0, const Vec2 &v, double &lat, double &lon) {
    lat = lat0 + (v.n / EARTH_RADIUS_M) / DEG2RAD;
    lon = lon0 + (v.e / (EARTH_RADIUS_M * cos(lat0 * DEG2RAD))) / DEG2RAD;
}

float getDistance2D(double lat1, double lon1, double lat2, double lon2) {
    double dLat = (lat2 - lat1) * DEG2RAD;
    double dLon = wrap180(lon2 - lon1) * DEG2RAD;
    double a = sin(dLat / 2) * sin(dLat / 2) +
               cos(lat1 * DEG2RAD) * cos(lat2 * DEG2RAD) * sin(dLon / 2) * sin(dLon / 2);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return (float)(EARTH_RADIUS_M * c);
}

float getDistance(double lat1, double lon1, float alt1,
                  double lat2, double lon2, float alt2) {
    float h = getDistance2D(lat1, lon1, lat2, lon2);
    float v = alt2 - alt1;
    return sqrtf(h * h + v * v);
}

float getBearing(double lat1, double lon1, double lat2, double lon2) {
    double dLon = wrap180(lon2 - lon1) * DEG2RAD;
    double lat1r = lat1 * DEG2RAD;
    double lat2r = lat2 * DEG2RAD;
    double y = sin(dLon) * cos(lat2r);
    double x = cos(lat1r) * sin(lat2r) - sin(lat1r) * cos(lat2r) * cos(dLon);
    return (float)atan2(y, x);
}

float crossTrackError(const GPSData &pos,
                      double lat1, double lon1, double lat2, double lon2) {
    Vec2 ab = offsetNE(lat1, lon1, lat2, lon2);
    Vec2 ap = offsetNE(lat1, lon1, pos.latitude, pos.longitude);
    float len = length(ab);
    if (len < 0.1f) return 0.0f;
    Vec2 u = {ab.n / len, ab.e / len};
    return cross(u, ap);
}

float alongTrackDistance(const GPSData &pos,
                         double lat1, double lon1, double lat2, double lon2) {
    Vec2 ab = offsetNE(lat1, lon1, lat2, lon2);
    Vec2 ap = offsetNE(lat1, lon1, pos.latitude, pos.longitude);
    float len = length(ab);
    if (len < 0.1f) return 0.0f;
    Vec2 u = {ab.n / len, ab.e / len};
    return dot(u, ap);
}

} // namespace nav_math
