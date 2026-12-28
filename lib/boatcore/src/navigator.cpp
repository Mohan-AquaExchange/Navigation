#include "navigator.h"

static bool validPoint(LatLng p) {
  return isfinite(p.lat) && isfinite(p.lng) && fabs(p.lat) <= 90 && fabs(p.lng) <= 180 &&
         !(p.lat == 0 && p.lng == 0);
}

const char* Navigator::setRoute(const LatLng* points, int count) {
  if (count > kMaxWaypoints) return "Route is full (150 waypoints)";
  for (int i = 0; i < count; i++)
    if (!validPoint(points[i])) return "Invalid waypoint position";
  if (onJob()) stop();  // a new route must not replace the one being driven
  for (int i = 0; i < count; i++) wps_[i] = points[i];
  count_ = count;
  active_ = 0;
  routeVersion_++;
  return nullptr;
}

void Navigator::clearRoute() {
  stop();
  setRoute(nullptr, 0);
}

const char* Navigator::notReady() const {
  if (!last_.gpsValid) return "No GPS fix";
  if (!last_.headingValid) return "No reliable compass heading";
  if (!last_.motorsOk) return "Motor driver not ready";
  return nullptr;
}

const char* Navigator::startJob(bool cover) {  // NAV-2
  if (count_ == 0) return "Add a waypoint first";
  if (const char* problem = notReady()) return problem;
  if (!homeSet_) setHome();  // NAV-10
  state_ = cover ? State::Cover : State::Route;
  active_ = 0;
  beginLeg(last_.pos);
  return nullptr;
}

const char* Navigator::hold() {
  if (const char* problem = notReady()) return problem;
  beginHold();
  return nullptr;
}

const char* Navigator::returnHome() {
  if (!homeSet_) return "Set the home point first";
  if (const char* problem = notReady()) return problem;
  beginReturn();
  return nullptr;
}

const char* Navigator::manual() {
  if (!last_.motorsOk) return "Motor driver not ready";
  stop();
  state_ = State::Manual;
  throttle_ = turn_ = stickAge_ = 0;
  return nullptr;
}

const char* Navigator::setHome() {
  if (!last_.gpsValid) return "No GPS fix";
  home_ = last_.pos;
  homeSet_ = true;
  return nullptr;
}

void Navigator::stop() {
  state_ = State::Stopped;
  active_ = 0;
  waiting_ = turning_ = resting_ = false;
}

const char* Navigator::drive(float throttle, float turn) {
  if (!isfinite(throttle) || !isfinite(turn)) return "Invalid joystick position";
  if (state_ != State::Manual) return nullptr;
  throttle_ = geo::clampf(throttle, -1, 1);
  turn_ = geo::clampf(turn, -1, 1);
  stickAge_ = 0;
  return nullptr;
}

void Navigator::beginLeg(LatLng from) {
  from_ = from;
  turning_ = true;
  turnTime_ = 0;
  pid_.reset();
}

void Navigator::beginHold() {
  hold_ = last_.pos;
  state_ = State::Hold;
  resting_ = true;
  turning_ = false;
}

void Navigator::beginReturn() {
  state_ = State::Returning;
  beginLeg(last_.pos);
}

void Navigator::onDashboardLost() {  // NAV-9
  if (state_ == State::Stopped || state_ == State::Returning) return;
  if (state_ == State::Manual && notReady()) return stop();  // never knew where it was going
  if (ifLost_ == IfLost::Home && homeSet_) return beginReturn();
  if (ifLost_ == IfLost::Finish && onJob()) return;
  if (state_ != State::Hold) beginHold();
}

LatLng Navigator::target() const {
  if (state_ == State::Returning) return home_;
  if (state_ == State::Hold) return hold_;
  return wps_[active_];
}

void Navigator::measure() {
  const LatLng t = target();
  distance_ = (float)geo::distanceM(last_.pos.lat, last_.pos.lng, t.lat, t.lng);
  bearing_ = geo::bearingDeg(last_.pos.lat, last_.pos.lng, t.lat, t.lng);
}

float Navigator::offTrack() const {
  if (state_ == State::Hold) return distance_;
  const LatLng t = target();
  const float line = geo::bearingDeg(from_.lat, from_.lng, t.lat, t.lng);
  const float now = geo::bearingDeg(from_.lat, from_.lng, last_.pos.lat, last_.pos.lng);
  const float d = (float)geo::distanceM(from_.lat, from_.lng, last_.pos.lat, last_.pos.lng);
  return d * sinf((float)geo::rad(now - line));
}

MotorCommand Navigator::tick(const NavInputs& in, const PidGains& gains, float dt) {
  last_ = in;
  const bool wasLost = lost_;
  lost_ = in.dashboardSilentMs >= kDashboardLostMs;
  if (state_ == State::Stopped) return {};

  if (!in.motorsOk) {  // MOT-10
    stop();
    return {};
  }
  if (lost_ && !wasLost) {
    onDashboardLost();
    if (state_ == State::Stopped) return {};
  }

  if (state_ == State::Manual) {
    stickAge_ += dt;
    if (stickAge_ > kManualTimeoutS) throttle_ = turn_ = 0;
    const float l = throttle_ + turn_, r = throttle_ - turn_;
    const float scale = kManualMax / fmaxf(1, fmaxf(fabsf(l), fabsf(r)));  // keeps the turn ratio
    return {l * scale, r * scale};
  }

  if (in.gpsValid) measure();  // NAV-4: every tick
  waiting_ = !in.gpsValid || !in.headingValid;  // NAV-8
  if (waiting_) {
    pid_.reset();
    return {};
  }

  if (state_ == State::Hold) {
    if (resting_ && distance_ <= kSlowM) return {};
    if (distance_ <= kArriveM) {
      resting_ = true;
      return {};
    }
    if (resting_) {
      resting_ = false;
      beginLeg(in.pos);
    }
  }

  // Straight on to the next leg, without a stop in between.
  for (int reached = 0; state_ != State::Hold && distance_ <= kArriveM; reached++) {
    if (state_ == State::Returning) {
      stop();
      return {};
    }
    if (reached >= count_) return {};  // a repeated route with every point right here
    const LatLng from = wps_[active_];
    if (active_ + 1 < count_) {
      active_++;
      beginLeg(from);
    } else if (state_ == State::Cover || atEnd_ == AtEnd::Home) {  // NAV-6
      beginReturn();
    } else if (atEnd_ == AtEnd::Loop) {
      active_ = 0;
      beginLeg(from);
    } else {
      beginHold();
      measure();
      return {};
    }
    measure();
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

  const float speed = distance_ <= kSlowM ? fminf(cruise_, kSlow) : cruise_;
  const float corr = pid_.update(bearing_, in.heading, gains, dt);
  return {speed + corr, speed - corr};  // PID-5: right turn = left motor faster
}
