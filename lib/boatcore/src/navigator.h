// Driving modes: by hand, route, cover, hold and return home. No hardware dependencies.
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
  // The dashboard uses these numbers. Cover drives a route like Route, but always ends at home.
  enum class State { Stopped, Manual, Route, Cover, Hold, Returning };
  enum class AtEnd { Home, Hold, Loop };     // after the last waypoint
  enum class IfLost { Home, Hold, Finish };  // no dashboard for kDashboardLostMs

  static constexpr int kMaxWaypoints = 150;            // NAV-1
  static constexpr float kArriveM = 3, kSlowM = 6;     // NAV-5; Hold drives back from kSlowM
  static constexpr float kMaxTurnS = 5;                // NAV-3
  static constexpr float kFacingDeg = 5;
  static constexpr uint32_t kDashboardLostMs = 5000;   // NAV-9
  static constexpr float kCruise = 47, kSlow = 37;     // %, upper limits (MOT-6)
  static constexpr float kMinCruise = 5;               // %
  static constexpr float kTurnGain = 0.75f, kMinTurn = 13;  // % per deg, %
  static constexpr float kManualMax = 47;              // %, joystick at full travel
  static constexpr float kManualTimeoutS = 0.5f;       // no joystick message: motors off

  // Commands return nullptr on success, or a message for the user.
  const char* setRoute(const LatLng* points, int count);  // ends a job that is running
  void clearRoute();                                      // also stops
  const char* startJob(bool cover);
  const char* hold();
  const char* returnHome();
  const char* manual();
  const char* setHome();
  void stop();
  // Joystick, each -1..1: throttle + is forward, turn + is right. Ignored outside Manual,
  // so STOP wins over a held stick. Repeat it while the stick is held.
  const char* drive(float throttle, float turn);

  void setCruise(float percent) { cruise_ = geo::clampf(percent, kMinCruise, kCruise); }
  void setAtEnd(AtEnd v) { atEnd_ = v; }
  void setIfLost(IfLost v) { ifLost_ = v; }
  void clearHome() { homeSet_ = false; }

  // Call at a fixed rate; dt is the period in seconds.
  MotorCommand tick(const NavInputs& in, const PidGains& gains, float dt);

  State state() const { return state_; }
  bool automatic() const { return state_ > State::Manual; }
  bool onJob() const { return state_ == State::Route || state_ == State::Cover; }
  bool waiting() const { return waiting_; }  // automatic, GPS or heading lost
  bool resting() const { return state_ == State::Hold && resting_; }
  bool drivingForward() const { return automatic() && !waiting_ && !turning_ && !resting(); }
  int count() const { return count_; }
  int active() const { return active_; }
  const LatLng& waypoint(int i) const { return wps_[i]; }
  uint32_t routeVersion() const { return routeVersion_; }  // changes with every new route
  bool homeSet() const { return homeSet_; }
  LatLng home() const { return home_; }
  AtEnd atEnd() const { return atEnd_; }
  IfLost ifLost() const { return ifLost_; }
  float cruise() const { return cruise_; }
  float distance() const { return distance_; }
  float bearing() const { return bearing_; }
  float offTrack() const;  // m, + is right of the line. In Hold: distance from the point.

 private:
  const char* notReady() const;
  LatLng target() const;
  void measure();
  void beginLeg(LatLng from);
  void beginHold();
  void beginReturn();
  void onDashboardLost();

  LatLng wps_[kMaxWaypoints];
  int count_ = 0, active_ = 0;
  uint32_t routeVersion_ = 0;
  LatLng home_{0, 0}, hold_{0, 0}, from_{0, 0};
  bool homeSet_ = false;
  State state_ = State::Stopped;
  AtEnd atEnd_ = AtEnd::Home;
  IfLost ifLost_ = IfLost::Home;
  float cruise_ = kCruise;
  bool waiting_ = false, turning_ = false, resting_ = false, lost_ = false;
  float throttle_ = 0, turn_ = 0, stickAge_ = 0;
  float turnTime_ = 0, distance_ = 0, bearing_ = 0;
  HeadingPid pid_;
  NavInputs last_;
};
