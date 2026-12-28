// What the dashboard and the boat say to each other: commands in, state out.
#pragma once
#include <ArduinoJson.h>
#include <stdlib.h>
#include <string.h>
#include "navigator.h"
#include "ubx.h"

namespace protocol {
using SetSimulation = const char* (*)(bool on);

constexpr size_t kMaxBody = 48 * Navigator::kMaxWaypoints + 256;

// "lat,lng;lat,lng;..." An empty route is not accepted.
inline const char* readRoute(Navigator& nav, const char* s) {
  static LatLng points[Navigator::kMaxWaypoints];  // too big for a task's stack
  int n = 0;
  while (*s) {
    char* e;
    const double lat = strtod(s, &e);
    if (e == s || *e != ',') return "Bad route";
    s = e + 1;
    const double lng = strtod(s, &e);
    if (e == s || (*e && *e != ';')) return "Bad route";
    if (n >= Navigator::kMaxWaypoints) return "Route is full (150 waypoints)";
    points[n++] = {lat, lng};
    s = *e ? e + 1 : e;
  }
  return n ? nav.setRoute(points, n) : "Bad route";
}

// Runs the commands in body, one "name value" per line. Changes body.
// Returns nullptr if all succeeded, or the first message for the user (WEB-4).
// cruiseMps is the boat's speed at Navigator::kCruise.
inline const char* handleCommands(Navigator& nav, char* body, float cruiseMps,
                                  SetSimulation setSimulation) {
  const char* problem = nullptr;
  bool routeOk = true;
  for (char *line = body, *next; line && *line; line = next) {
    next = strchr(line, '\n');
    if (next) *next++ = 0;
    char* v = strchr(line, ' ');
    if (v) *v++ = 0;
    else v = line + strlen(line);
    auto cmd = [line](const char* s) { return strcmp(line, s) == 0; };
    auto is = [v](const char* s) { return strcmp(v, s) == 0; };
    const char* error = nullptr;
    if (cmd("stop")) nav.stop();
    else if (cmd("drive")) {  // throttle,turn in %
      char *e, *e2;
      const float throttle = strtof(v, &e);
      if (e == v || *e != ',') error = "Invalid joystick position";
      else {
        const float turn = strtof(e + 1, &e2);
        error = e2 == e + 1 ? "Invalid joystick position" : nav.drive(throttle / 100, turn / 100);
      }
    } else if (cmd("mode")) {
      if (is("idle")) nav.stop();
      else if (is("manual")) error = nav.manual();
      else if (is("hold")) error = nav.hold();
      else if (is("home")) error = nav.returnHome();
      else if (is("route") || is("cover")) {
        if (routeOk) error = nav.startJob(is("cover"));  // else: never drive an older route
      } else error = "Unknown command";
    } else if (cmd("route")) {
      error = readRoute(nav, v);
      routeOk = !error;
    } else if (cmd("cruise")) {
      const float mps = strtof(v, nullptr);
      if (mps > 0) nav.setCruise(mps / cruiseMps * Navigator::kCruise);
      else error = "Invalid speed";
    } else if (cmd("end")) {
      nav.setAtEnd(is("loop") ? Navigator::AtEnd::Loop : is("hold") ? Navigator::AtEnd::Hold
                                                                    : Navigator::AtEnd::Home);
    } else if (cmd("lost")) {
      nav.setIfLost(is("go") ? Navigator::IfLost::Finish : is("hold") ? Navigator::IfLost::Hold
                                                                      : Navigator::IfLost::Home);
    } else if (cmd("home")) error = nav.setHome();
    else if (cmd("sim")) error = setSimulation(is("1"));
    else if (strncmp(line, "pay", 3) == 0) error = "The boat has no payload outputs set up";
    else error = "Unknown command";
    if (!problem) problem = error;
  }
  return problem;
}

struct Status {
  GpsFix fix;
  bool gpsValid = false, headingValid = false;
  bool headingUncalibrated = false;   // the sensor works but needs calibrating
  float heading = 0;
  MotorCommand wanted, motors;        // %, from navigation; sent to the motors
  const char* driverProblem = "";
  float cruiseMps = 1;                // speed at Navigator::kCruise
  uint32_t routeVersionBase = 0;      // different after each restart
  const char* message = nullptr;      // answer to a command that was refused
};

// The names are short because this is sent up to ten times a second. A value the boat does
// not have is left out, and the page shows a dash: there is no battery or feed sensor.
template <typename Out>
size_t writeState(Out& out, const Navigator& nav, const Status& s) {
  auto rounded = [](double v, double scale) { return round(v * scale) / scale; };
  JsonDocument d;
  d["m"] = (int)nav.state();
  d["wp"] = nav.active();
  d["n"] = nav.count();
  d["rv"] = s.routeVersionBase + nav.routeVersion();
  d["max"] = Navigator::kMaxWaypoints;
  d["g"] = (int)s.gpsValid;
  d["i"] = (int)s.headingValid;
  if (s.headingUncalibrated) d["iu"] = 1;
  d["w"] = (int)nav.waiting();
  d["sim"] = (int)s.fix.simulated;
  d["s"] = s.fix.sats;
  if (s.fix.lat != 0 || s.fix.lng != 0) {
    d["la"] = s.fix.lat;
    d["lo"] = s.fix.lng;
    d["v"] = rounded(s.fix.speed, 100);
    d["c"] = rounded(s.fix.course, 10);
  }
  if (nav.homeSet()) {
    d["hla"] = nav.home().lat;
    d["hlo"] = nav.home().lng;
  }
  if (s.headingValid) d["h"] = rounded(s.heading, 10);
  const float mps = s.cruiseMps / Navigator::kCruise;  // per %
  if (nav.automatic() && !nav.waiting()) {
    if (!nav.resting()) {
      d["dh"] = rounded(nav.bearing(), 10);
      d["dc"] = rounded(nav.bearing(), 10);
    }
    d["dv"] = rounded((s.wanted.left + s.wanted.right) / 2 * mps, 100);
    d["x"] = rounded(nav.offTrack(), 10);
  }
  d["dl"] = (int)lroundf(s.wanted.left);
  d["dr"] = (int)lroundf(s.wanted.right);
  d["l"] = (int)lroundf(s.motors.left);
  d["r"] = (int)lroundf(s.motors.right);
  d["cr"] = rounded(nav.cruise() * mps, 100);
  for (const char* k : {"p", "dp"}) {  // payloads: none fitted
    JsonArray a = d[k].to<JsonArray>();
    for (int i = 0; i < 3; i++) a.add(0);
  }
  d["end"] = nav.atEnd() == Navigator::AtEnd::Loop ? "loop" : nav.atEnd() == Navigator::AtEnd::Hold ? "hold" : "home";
  d["lost"] = nav.ifLost() == Navigator::IfLost::Finish ? "go" : nav.ifLost() == Navigator::IfLost::Hold ? "hold" : "home";
  if (s.driverProblem && s.driverProblem[0]) d["e"] = s.driverProblem;
  if (s.message) d["msg"] = s.message;
  return serializeJson(d, out);
}

// The route on the boat, as readRoute takes it.
template <typename Out>
void writeRoute(Out& out, const Navigator& nav) {
  char b[48];
  for (int i = 0; i < nav.count(); i++) {
    snprintf(b, sizeof b, "%s%.7f,%.7f", i ? ";" : "", nav.waypoint(i).lat, nav.waypoint(i).lng);
    out += b;
  }
}
}  // namespace protocol
