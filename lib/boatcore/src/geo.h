// Angle and distance helpers. No hardware dependencies.
#pragma once
#include <math.h>

namespace geo {
constexpr double kPi = 3.14159265358979323846;
inline double rad(double d) { return d * kPi / 180.0; }
inline double deg(double r) { return r * 180.0 / kPi; }

inline float wrap360(float a) {
  a = fmodf(a, 360.0f);
  if (a < 0) a += 360.0f;
  return a >= 360.0f ? 0.0f : a;
}

// Shortest-way angle, -180 to +180 (PID-1).
inline float wrap180(float a) {
  a = wrap360(a);
  return a > 180.0f ? a - 360.0f : a;
}

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

inline double distanceM(double lat1, double lng1, double lat2, double lng2) {
  const double sLat = sin(rad(lat2 - lat1) / 2), sLng = sin(rad(lng2 - lng1) / 2);
  const double a = sLat * sLat + cos(rad(lat1)) * cos(rad(lat2)) * sLng * sLng;
  return 6371000.0 * 2 * atan2(sqrt(a), sqrt(1 - a));
}

// True bearing from point 1 to point 2, 0-360, clockwise from north.
inline float bearingDeg(double lat1, double lng1, double lat2, double lng2) {
  const double dLng = rad(lng2 - lng1);
  const double x = sin(dLng) * cos(rad(lat2));
  const double y = cos(rad(lat1)) * sin(rad(lat2)) - sin(rad(lat1)) * cos(rad(lat2)) * cos(dLng);
  return wrap360((float)deg(atan2(x, y)));
}
}  // namespace geo
