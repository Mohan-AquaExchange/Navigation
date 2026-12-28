// Converts -100..+100 % into ESC or plain PWM signals. No hardware dependencies.
#pragma once
#include "geo.h"

namespace motor_math {
constexpr float kEscStopUs = 1500, kEscSpanUs = 333;  // 1167 / 1500 / 1833 us

// Applies direction and trim, then limits to the safe range (MOT-3, MOT-5).
// Trim scales the command, so 0 % is always a full stop.
inline float condition(float percent, bool reversed, float trimPercent) {
  if (!isfinite(percent)) return 0;
  const float v = percent * (1 + trimPercent / 100) * (reversed ? -1 : 1);
  return geo::clampf(v, -100, 100);
}
inline float escPulseUs(float percent) { return kEscStopUs + percent * kEscSpanUs / 100; }
// VESC firmware's default pulse range: 1000 / 1500 / 2000 us
inline float fsescPulseUs(float percent) { return kEscStopUs + percent * 5; }
constexpr float kFsescMaxDuty = 0.95f;
inline float fsescDuty(float percent) { return percent / 100 * kFsescMaxDuty; }
inline float pwmDuty(float percent) { return fabsf(percent) / 100; }  // 0..1

// Limits how fast an output may change (MOT-8). Call stop() for an immediate stop.
class Ramp {
 public:
  float update(float target, float maxStep) {
    value_ += geo::clampf(target - value_, -maxStep, maxStep);
    return value_;
  }
  void stop() { value_ = 0; }

 private:
  float value_ = 0;
};
}  // namespace motor_math
