// True heading from the BNO085, slowly corrected by GPS course (SEN-3, SEN-5).
#pragma once
#include "geo.h"

class HeadingEstimator {
 public:
  static constexpr float kMinSpeed = 0.5f;        // m/s
  static constexpr float kMaxTurnRate = 5.0f;     // deg/s that still counts as straight
  static constexpr float kStraightTime = 2.0f;    // s of straight driving before correcting
  static constexpr float kTimeConstant = 20.0f;   // s, how gradually to correct
  static constexpr float kMaxCorrection = 45.0f;  // deg

  // Forgets everything learned from the sensors; keeps the offsets.
  void reset() { rate_ = straight_ = correction_ = 0; havePrev_ = false; }

  void setOffsets(float declination, float mount) { offsets_ = declination + mount; }

  // Magnetic heading of the sensor's Y axis, from its rotation vector
  // (world frame: X east, Y north, Z up).
  static float fromQuaternion(float w, float x, float y, float z) {
    const float east = 2 * (x * y - w * z), north = 1 - 2 * (x * x + z * z);
    return geo::wrap360((float)geo::deg(atan2f(east, north)));
  }

  // Call at a fixed rate. forwardDrive: navigator is driving a leg, not turning on the spot.
  void tick(float sensorHeading, bool valid, bool forwardDrive, float dt) {
    if (!valid) { havePrev_ = false; straight_ = 0; return; }
    if (havePrev_) {
      const float r = geo::wrap180(sensorHeading - raw_) / dt;
      rate_ += 0.2f * (r - rate_);
    } else {
      rate_ = 0;
    }
    raw_ = sensorHeading;
    havePrev_ = true;
    straight_ = (forwardDrive && fabsf(rate_) < kMaxTurnRate) ? straight_ + dt : 0;
  }

  // Call once per new GPS fix.
  void onFix(float speed, float course, float dt) {
    if (!havePrev_ || straight_ < kStraightTime || speed < kMinSpeed) return;
    const float d = geo::wrap180(course - heading());
    if (fabsf(d) > 90) return;  // drifting backwards: course says nothing about the bow
    correction_ = geo::clampf(correction_ + d * geo::clampf(dt, 0, 1) / kTimeConstant,
                              -kMaxCorrection, kMaxCorrection);
  }

  float heading() const { return geo::wrap360(raw_ + offsets_ + correction_); }
  float uncorrected() const { return geo::wrap360(raw_ + offsets_); }
  float correction() const { return correction_; }

 private:
  float raw_ = 0, rate_ = 0, straight_ = 0, offsets_ = 0, correction_ = 0;
  bool havePrev_ = false;
};
