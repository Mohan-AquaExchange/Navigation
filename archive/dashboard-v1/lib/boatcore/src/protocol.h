// Dashboard JSON: the five commands in, telemetry out.
#pragma once
#include <ArduinoJson.h>
#include "driver_status.h"
#include "navigator.h"
#include "ubx.h"

namespace protocol {
using SetSimulation = const char* (*)(bool on);

// Runs one command. Returns nullptr on success, or a message for the user (WEB-4).
inline const char* handleCommand(Navigator& nav, const char* json, size_t len,
                                 SetSimulation setSimulation) {
  JsonDocument doc;
  if (deserializeJson(doc, json, len)) return "Bad message";
  const char* cmd = doc["cmd"] | "";
  auto is = [cmd](const char* s) { return strcmp(cmd, s) == 0; };
  if (is("stop_nav")) { nav.stop(); return nullptr; }
  if (is("start_nav")) return nav.start();
  if (is("clear_waypoints")) { nav.clearWaypoints(); return nullptr; }
  if (is("add_wp_coords")) {
    if (!doc["lat"].is<double>() || !doc["lng"].is<double>()) return "Invalid waypoint position";
    return nav.addWaypoint({doc["lat"].as<double>(), doc["lng"].as<double>()});
  }
  if (is("delete_waypoint")) {
    if (!doc["idx"].is<int>()) return "No such waypoint";
    return nav.deleteWaypoint(doc["idx"].as<int>());
  }
  if (is("joystick")) {
    if (!doc["throttle"].is<float>() || !doc["turn"].is<float>()) return "Invalid joystick position";
    return nav.joystick(doc["throttle"].as<float>(), doc["turn"].as<float>());
  }
  if (is("set_simulation")) {
    if (!doc["on"].is<bool>()) return "Bad message";
    return setSimulation(doc["on"].as<bool>());
  }
  return "Unknown command";
}

template <typename Out>
size_t writeTelemetry(Out& out, const Navigator& nav, const GpsFix& fix, bool gpsValid,
                      float heading, bool headingValid, const MotorCommand& motors,
                      const DriverStatus& driver, const char* driverProblem) {
  JsonDocument d;
  d["type"] = "telemetry";
  JsonObject g = d["gps"].to<JsonObject>();
  g["valid"] = gpsValid;
  g["simulated"] = fix.simulated;
  g["sats"] = fix.sats;
  g["lat"] = fix.lat;
  g["lng"] = fix.lng;
  g["speed"] = fix.speed;
  g["course"] = fix.course;
  JsonObject h = d["heading"].to<JsonObject>();
  h["valid"] = headingValid;
  h["deg"] = heading;
  JsonObject m = d["mission"].to<JsonObject>();
  const auto s = nav.state();
  m["state"] = s == Navigator::State::Stopped      ? "stopped"
               : s == Navigator::State::Navigating ? "navigating"
               : s == Navigator::State::Manual     ? "manual"
                                                   : "returning";
  m["waiting"] = nav.waiting();
  if (nav.homeSet()) {
    m["home"]["lat"] = nav.home().lat;
    m["home"]["lng"] = nav.home().lng;
  } else {
    m["home"] = nullptr;
  }
  JsonArray w = m["waypoints"].to<JsonArray>();
  for (int i = 0; i < nav.count(); i++) {
    JsonObject p = w.add<JsonObject>();
    p["lat"] = nav.waypoint(i).lat;
    p["lng"] = nav.waypoint(i).lng;
  }
  if (s == Navigator::State::Navigating) m["active"] = nav.active();
  else m["active"] = nullptr;
  if (nav.missionActive()) {
    m["distance"] = nav.distance();
    m["bearing"] = nav.bearing();
  }
  d["motors"]["left"] = motors.left;  // %, + is forward
  d["motors"]["right"] = motors.right;
  JsonObject v = d["driver"].to<JsonObject>();
  v["type"] = driver.type;
  if (driver.hasFeedback) {
    v["left"]["answering"] = driver.left.answering;
    v["left"]["fault"] = driver.left.fault;
    v["right"]["answering"] = driver.right.answering;
    v["right"]["fault"] = driver.right.fault;
  }
  if (driverProblem && driverProblem[0]) v["problem"] = driverProblem;
  else v["problem"] = nullptr;
  return serializeJson(d, out);
}
}  // namespace protocol
