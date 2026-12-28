// Settings kept in flash through a restart (SEN-3), changed over USB serial.
#include <Preferences.h>
#include "app.h"
#include "config.h"

namespace {
Preferences prefs;
struct Item { const char* name; float* value; };
Item items[] = {
    {"declination", &app.settings.declination},
    {"mount", &app.settings.mount},
    {"kp", &app.settings.pid.kp},
    {"ki", &app.settings.pid.ki},
    {"kd", &app.settings.pid.kd},
};

void show() {
  Lock l;
  for (auto& i : items) Serial.printf("%s = %.3f\n", i.name, *i.value);
  Serial.printf("heading: %s, true %.1f, sensor %.1f, GPS correction %.1f, accuracy %d/3\n",
                app.headingValid() ? "ok" : "none", app.heading.heading(), app.sensorHeading,
                app.heading.correction(), app.headingAccuracy);
  Serial.printf("gps: %s, %d sats, %.7f, %.7f\n", app.gpsValid() ? "ok" : "no fix", app.fix.sats,
                app.fix.lat, app.fix.lng);
  Serial.printf("motor driver: %s, %s\n", app.driver.type,
                app.driverProblem[0] ? app.driverProblem : "ok");
}

void run(const String& line) {
  if (line == "show") return show();
  char name[16];
  float value;
  if (sscanf(line.c_str(), "set %15s %f", name, &value) == 2 && isfinite(value)) {
    for (auto& i : items) {
      if (strcmp(name, i.name)) continue;
      const bool angle = i.value == &app.settings.declination || i.value == &app.settings.mount;
      if (angle ? fabsf(value) > 360 : (value < 0 || value > 100)) break;
      {
        Lock l;
        *i.value = value;
        app.heading.setOffsets(app.settings.declination, app.settings.mount);
      }
      Serial.println(prefs.putFloat(i.name, value) ? "saved" : "SAVE FAILED");
      return;
    }
  }
  Serial.println("Commands: show | set declination|mount|kp|ki|kd <value>");
}
}  // namespace

void settingsLoad() {
  app.settings.declination = config::kDefaultDeclination;
  app.settings.mount = config::kDefaultMount;
  prefs.begin("boat");
  for (auto& i : items) *i.value = prefs.getFloat(i.name, *i.value);
  app.heading.setOffsets(app.settings.declination, app.settings.mount);
}

void consolePoll() {
  static String line;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.length()) run(line);
      line = "";
    } else if (line.length() < 64) {
      line += c;
    }
  }
}
