// Log on the USB serial port: events as they happen and a status line every second.
// Runs in loop(), the lowest-priority task, so it can't delay driving.
#include "app.h"
#include "config.h"

namespace {
const char* const kModes[] = {"motors off", "manual", "waypoints", "cover pond", "hold", "return home"};

struct Snapshot {
  int mode, waypoint, waypoints;
  bool gps, compass, fresh, waiting, dashboard;
  GpsFix fix;
  float heading, distance;
  MotorCommand wanted, motors;
  char problem[sizeof App::driverProblem];
};

Snapshot take() {
  Snapshot s;
  Lock l;
  s.mode = (int)app.nav.state();
  s.waypoint = app.nav.active() + 1;
  s.waypoints = app.nav.count();
  s.gps = app.gpsValid();
  s.compass = app.headingValid();
  s.fresh = app.headingFresh();
  s.waiting = app.nav.waiting();
  s.dashboard = dashboardSeenMs && ageMs(dashboardSeenMs) < Navigator::kDashboardLostMs;
  s.fix = app.fix;
  s.heading = app.heading.heading();
  s.distance = app.nav.automatic() ? app.nav.distance() : -1;
  s.wanted = app.wanted;
  s.motors = app.motors;
  strlcpy(s.problem, app.driverProblem, sizeof s.problem);
  return s;
}

const char* compassText(const Snapshot& s) {
  return s.compass ? "ready" : s.fresh ? "not calibrated" : "no data";
}

void event(const char* what, const char* detail) {
  Serial.printf("[%8.1f] %s: %s\n", millis() / 1000.0, what, detail);
}

void printStatus(const Snapshot& s) {
  char line[240], compass[24], job[48] = "";
  if (s.compass) snprintf(compass, sizeof compass, "%.0f deg", s.heading);
  else strlcpy(compass, compassText(s), sizeof compass);
  if (s.mode == (int)Navigator::State::Route || s.mode == (int)Navigator::State::Cover)
    snprintf(job, sizeof job, " %d/%d", s.waypoint, s.waypoints);
  int n = snprintf(line, sizeof line, "[%8.1f] %s%s%s", millis() / 1000.0, kModes[s.mode], job,
                   s.waiting ? " (waiting)" : "");
  if (s.distance >= 0) n += snprintf(line + n, sizeof line - n, ", %.0f m to go", s.distance);
  n += snprintf(line + n, sizeof line - n, " | %s %s, %d sats", s.fix.simulated ? "SIMULATED GPS" : "GPS",
                s.gps ? "fix" : "no fix", s.fix.sats);
  if (s.gps)
    n += snprintf(line + n, sizeof line - n, ", %.7f,%.7f, %.2f m/s", s.fix.lat, s.fix.lng, s.fix.speed);
  snprintf(line + n, sizeof line - n, " | compass %s | PWM L %.0f R %.0f (wanted %.0f %.0f)", compass,
           s.motors.left, s.motors.right, s.wanted.left, s.wanted.right);
  Serial.println(line);
}
}  // namespace

void logPoll() {
  static uint32_t lastCheck = 0, lastStatus = 0;
  static bool started = false;
  static Snapshot old;
  if (millis() - lastCheck < 100) return;
  lastCheck = millis();
  const Snapshot s = take();
  if (started) {
    if (s.mode != old.mode) event("mode", kModes[s.mode]);
    if (s.gps != old.gps) event("GPS", s.gps ? "fix" : "no fix");
    if (s.compass != old.compass || s.fresh != old.fresh) event("compass", compassText(s));
    if (s.dashboard != old.dashboard) event("dashboard", s.dashboard ? "connected" : "not heard for 5 s");
    if (s.problem[0] && strcmp(s.problem, old.problem)) event("motors", s.problem);
  }
  started = true;
  old = s;
  if (millis() - lastStatus >= config::kLogPeriodMs) {
    lastStatus = millis();
    printStatus(s);
  }
}

void logCommands(const std::string& body, const char* problem) {
  for (size_t a = 0; a < body.size();) {
    size_t b = body.find('\n', a);
    if (b == std::string::npos) b = body.size();
    // The joystick sends ten a second; its effect shows in the PWM.
    if (body.compare(a, 6, "drive ") != 0)
      event("command", (body.substr(a, min<size_t>(b - a, 60)) + (b - a > 60 ? "..." : "")).c_str());
    a = b + 1;
  }
  if (problem) event("refused", problem);
}
