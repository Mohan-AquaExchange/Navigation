// Mission logic: waypoints, legs, return home. No hardware dependencies.
// Not thread-safe; the firmware guards it with a mutex.
#pragma once
#include <stdint.h>
#include "heading_pid.h"

struct LatLng { double lat, lng; };
struct MotorCommand { float left = 0, right = 0; };  // -100..+100 %

struct NavInputs {
  bool gpsValid = false;
  LatLng pos{0, 0};
  bool headingValid = false;
  float heading = 0;               // true, deg
  uint32_t dashboardSilentMs = 0;  // time since any dashboard was last heard
  bool motorsOk = true;            // false: driver fault or driver not answering
};

class Navigator {
 public:
  enum class State { Stopped, Navigating, Returning, Manual };

  static constexpr int kMaxWaypoints = 20;             // NAV-1
  static constexpr float kArriveM = 3, kSlowM = 6;     // NAV-5
  static constexpr float kMaxTurnS = 5;                // NAV-3
  static constexpr float kFacingDeg = 5;
  static constexpr uint32_t kDashboardLostMs = 5000;   // NAV-9
  static constexpr float kCruise = 47, kSlow = 37;     // % (MOT-6)
  static constexpr float kTurnGain = 0.75f, kMinTurn = 13;  // % per deg, %

  static constexpr float kManualMax = 47;              // %, joystick at full travel
  static constexpr float kManualTimeoutS = 0.5f;       // no joystick message: stop

  // Commands return nullptr on success, or a message for the user.
  const char* addWaypoint(LatLng p);
  const char* deleteWaypoint(int idx);
  void clearWaypoints();
  void clearHome() { homeSet_ = false; }  // the next START sets it again
  const char* start();
  void stop();
  // Joystick, each -1..1: throttle + is forward, turn + is right. Takes over from a mission.
  // Repeat it while the stick is held. After any stop, the stick must be centred (0, 0)
  // before it works again, so STOP wins over a held stick.
  const char* joystick(float throttle, float turn);

  // Call at a fixed rate; dt is the period in seconds.
  MotorCommand tick(const NavInputs& in, const PidGains& gains, float dt);

  State state() const { return state_; }
  bool waiting() const { return waiting_; }  // mission active, GPS or heading lost
  bool drivingForward() const { return missionActive() && !waiting_ && !turning_; }
  bool missionActive() const { return state_ == State::Navigating || state_ == State::Returning; }
  int count() const { return count_; }
  int active() const { return active_; }
  const LatLng& waypoint(int i) const { return wps_[i]; }
  bool homeSet() const { return homeSet_; }
  LatLng home() const { return home_; }
  float distance() const { return distance_; }
  float bearing() const { return bearing_; }

 private:
  void beginLeg();

  LatLng wps_[kMaxWaypoints];
  int count_ = 0, active_ = 0;
  LatLng home_{0, 0};
  bool homeSet_ = false;
  State state_ = State::Stopped;
  bool waiting_ = false, turning_ = false;
  bool stickLocked_ = true;
  float throttle_ = 0, turn_ = 0, stickAge_ = 0;
  float turnTime_ = 0, distance_ = 0, bearing_ = 0;
  HeadingPid pid_;
  NavInputs last_;
};
