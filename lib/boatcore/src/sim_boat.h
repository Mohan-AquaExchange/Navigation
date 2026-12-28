// Simulated boat and GPS for testing without a fix. The motor outputs push the boat along
// the real heading; momentum, water drag, a steady current and GPS error do the rest.
#pragma once
#include <random>
#include "geo.h"
#include "navigator.h"
#include "ubx.h"

struct SimBoat {
  struct Params {
    float cruiseMps = 1.4f;          // speed through the water at cruise output
    float speedUpS = 2.5f;           // time from rest to 95 % of cruise speed
    float currentMps = 0.2f;         // water current or wind drift
    float currentTowardsDeg = 90;    // true direction it pushes towards
    float gpsErrorM = 1.0f;          // typical position error, north and east each
  };

  Params p;
  LatLng pos{0, 0};              // where the boat really is
  float north = 0, east = 0;     // velocity through the water, m/s
  std::minstd_rand rng{1};

  void step(const MotorCommand& m, float headingDeg, float dt) {
    const float h = (float)geo::rad(headingDeg), c = cosf(h), s = sinf(h);
    float ahead = north * c + east * s, side = -north * s + east * c;
    // Thrust grows with output squared and drag with speed squared, so steady speed is
    // proportional to output, and the boat loses speed gradually when the motors stop.
    // The small linear part lets it come to rest.
    const float length = p.cruiseMps * p.speedUpS / kTanh95;  // m; heavier boat, longer
    const float l = target(m.left), r = target(m.right);
    const float thrust = (l * fabsf(l) + r * fabsf(r)) / 2 / length + kLinear * (l + r) / 2;
    ahead += (thrust - ahead * fabsf(ahead) / length - kLinear * ahead) * dt;
    // A hull resists sliding sideways far more, so it skids a little in a turn.
    side -= side * geo::clampf((fabsf(side) * kSideDrag / length + kSideLinear) * dt, 0, 1);
    north = ahead * c - side * s;
    east = ahead * s + side * c;
    move(pos, groundNorth() * dt, groundEast() * dt);
  }

  // What the GPS reports; dt is the time since the last call.
  GpsFix gps(float dt) {
    // The error wanders slowly, as real GPS error does, instead of jumping about.
    const float keep = started_ ? expf(-dt / kErrorTimeS) : 0;
    const float fresh = p.gpsErrorM * sqrtf(1 - keep * keep);
    errNorth_ = errNorth_ * keep + fresh * noise();
    errEast_ = errEast_ * keep + fresh * noise();
    started_ = true;
    LatLng seen = pos;
    move(seen, errNorth_, errEast_);
    const float jitter = kSpeedNoise * p.gpsErrorM;
    const float n = groundNorth() + jitter * noise(), e = groundEast() + jitter * noise();
    GpsFix f;
    f.valid = f.simulated = true;
    f.sats = 12;
    f.lat = seen.lat;
    f.lng = seen.lng;
    f.speed = hypotf(n, e);
    f.course = geo::wrap360((float)geo::deg(atan2f(e, n)));
    return f;
  }

 private:
  static constexpr float kTanh95 = 1.83f;      // tanh(1.83) = 0.95
  static constexpr float kLinear = 0.05f, kSideDrag = 5, kSideLinear = 0.5f;  // 1/s, -, 1/s
  static constexpr float kErrorTimeS = 60, kSpeedNoise = 0.05f;  // s, m/s per m of position error

  float target(float percent) const { return percent / Navigator::kCruise * p.cruiseMps; }
  float groundNorth() const { return north + p.currentMps * cosf((float)geo::rad(p.currentTowardsDeg)); }
  float groundEast() const { return east + p.currentMps * sinf((float)geo::rad(p.currentTowardsDeg)); }
  float noise() { return std::normal_distribution<float>()(rng); }
  static void move(LatLng& at, double n, double e) {
    at.lat += geo::deg(n / 6371000);
    at.lng += geo::deg(e / 6371000) / cos(geo::rad(at.lat));
  }

  float errNorth_ = 0, errEast_ = 0;
  bool started_ = false;
};
