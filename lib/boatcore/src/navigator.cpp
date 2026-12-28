#include "navigator.h"

const char* Navigator::addWaypoint(LatLng p) {
  if (!isfinite(p.lat) || !isfinite(p.lng) || fabs(p.lat) > 90 || fabs(p.lng) > 180 ||
      (p.lat == 0 && p.lng == 0))
    return "Invalid waypoint position";
  if (count_ >= kMaxWaypoints) return "Route is full (20 waypoints)";
  wps_[count_++] = p;
  return nullptr;
}

const char* Navigator::deleteWaypoint(int idx) {
  if (idx < 0 || idx >= count_) return "No such waypoint";
  for (int i = idx; i < count_ - 1; i++) wps_[i] = wps_[i + 1];
  count_--;
  if (idx < active_) {
    active_--;
  } else if (idx == active_ && state_ == State::Navigating) {  // NAV-7
    if (active_ >= count_) stop();
    else beginLeg();
  }
  return nullptr;
}

void Navigator::clearWaypoints() {
  count_ = 0;
  stop();
}

const char* Navigator::start() {  // NAV-2
  if (count_ == 0) return "Add a waypoint first";
  if (!last_.gpsValid) return "No GPS fix";
  if (!last_.headingValid) return "No reliable compass heading";
  if (!last_.motorsOk) return "Motor driver not ready";
  if (!homeSet_) {  // NAV-10
    home_ = last_.pos;
    homeSet_ = true;
  }
  state_ = State::Navigating;
  active_ = 0;
  beginLeg();
  return nullptr;
}

void Navigator::stop() {
  state_ = State::Stopped;
  active_ = 0;
  waiting_ = turning_ = false;
  stickLocked_ = true;
}

const char* Navigator::joystick(float throttle, float turn) {
  if (!isfinite(throttle) || !isfinite(turn)) return "Invalid joystick position";
  if (throttle == 0 && turn == 0) {  // centred; must not disturb a mission
    if (state_ == State::Manual) stop();
    stickLocked_ = false;
    return nullptr;
  }
  if (stickLocked_) return nullptr;
  if (!last_.motorsOk) return "Motor driver not ready";
  if (state_ != State::Manual) stop();
  stickLocked_ = false;
  state_ = State::Manual;
  throttle_ = geo::clampf(throttle, -1, 1);
  turn_ = geo::clampf(turn, -1, 1);
  stickAge_ = 0;
  return nullptr;
}

void Navigator::beginLeg() {
  turning_ = true;
  turnTime_ = 0;
  pid_.reset();
}

MotorCommand Navigator::tick(const NavInputs& in, const PidGains& gains, float dt) {
  last_ = in;
  if (state_ == State::Stopped) return {};

  if (!in.motorsOk) {  // MOT-10
    stop();
    return {};
  }

  if (state_ == State::Manual) {
    stickAge_ += dt;
    if (stickAge_ > kManualTimeoutS) {
      stop();
      return {};
    }
    const float l = throttle_ + turn_, r = throttle_ - turn_;
    const float scale = kManualMax / fmaxf(1, fmaxf(fabsf(l), fabsf(r)));  // keeps the turn ratio
    return {l * scale, r * scale};
  }

  if (state_ == State::Navigating && in.dashboardSilentMs >= kDashboardLostMs) {  // NAV-9
    state_ = State::Returning;
    beginLeg();
  }

  const LatLng target = state_ == State::Returning ? home_ : wps_[active_];
  if (in.gpsValid) {  // NAV-4: every tick
    distance_ = (float)geo::distanceM(in.pos.lat, in.pos.lng, target.lat, target.lng);
    bearing_ = geo::bearingDeg(in.pos.lat, in.pos.lng, target.lat, target.lng);
  }

  waiting_ = !in.gpsValid || !in.headingValid;  // NAV-8
  if (waiting_) {
    pid_.reset();
    return {};
  }

  if (distance_ <= kArriveM) {
    if (state_ == State::Returning || active_ + 1 >= count_) {
      stop();  // NAV-6
      return {};
    }
    active_++;
    beginLeg();
    return tick(in, gains, dt);  // straight on to the next leg, without a stop in between
  }

  if (turning_) {  // NAV-3
    const float error = geo::wrap180(bearing_ - in.heading);
    turnTime_ += dt;
    if (fabsf(error) >= kFacingDeg && turnTime_ <= kMaxTurnS) {
      const float s = geo::clampf(fabsf(error) * kTurnGain, kMinTurn, kSlow);
      return error > 0 ? MotorCommand{s, -s} : MotorCommand{-s, s};  // PID-5
    }
    turning_ = false;
    pid_.reset();
  }

  const float speed = distance_ <= kSlowM ? kSlow : kCruise;
  const float corr = pid_.update(bearing_, in.heading, gains, dt);
  return {speed + corr, speed - corr};  // PID-5: right turn = left motor faster
}
