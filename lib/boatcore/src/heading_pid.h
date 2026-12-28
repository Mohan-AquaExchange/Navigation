// Heading PID. Output is a steering correction in % of full motor output;
// positive means turn right (left motor faster).
#pragma once
#include "geo.h"

struct PidGains { float kp = 0.45f, ki = 0.02f, kd = 0.15f; };  // PID-2

class HeadingPid {
 public:
  static constexpr float kDeadband = 5.0f;        // deg (PID-3)
  static constexpr float kMaxCorrection = 17.0f;  // % (PID-4)
  static constexpr float kMaxIntegral = 8.0f;     // % contributed by the integral term (PID-4)

  void reset() { integral_ = 0; havePrev_ = false; }  // PID-6

  float update(float target, float heading, const PidGains& g, float dt) {
    const float error = geo::wrap180(target - heading);
    // Derivative on heading, not error, so bearing updates don't cause a kick.
    const float rate = havePrev_ ? geo::wrap180(heading - prev_) / dt : 0;
    prev_ = heading;
    havePrev_ = true;
    if (fabsf(error) < kDeadband) return 0;  // integral is held for steady wind or current
    integral_ = geo::clampf(integral_ + g.ki * error * dt, -kMaxIntegral, kMaxIntegral);
    return geo::clampf(g.kp * error + integral_ - g.kd * rate, -kMaxCorrection, kMaxCorrection);
  }

 private:
  float integral_ = 0, prev_ = 0;
  bool havePrev_ = false;
};
