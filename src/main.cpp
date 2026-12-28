// Waypoint boat firmware. See README.md.
//
// Tasks, highest priority first:
//   control  25 Hz: navigation, heading PID, motors
//   gps      reads the NEO-M9N
//   httpd    dashboard page, commands and state
//   imu      reads the BNO085
//   loop     serial log and console
#include <Arduino.h>
#include <esp_task_wdt.h>
#include "app.h"
#include "config.h"

App app;
SemaphoreHandle_t appMutex;
std::atomic<uint32_t> dashboardSeenMs{0};

bool App::gpsValid() const { return fixCount && ageMs(fixMs) <= config::kGpsStaleMs; }
bool App::headingFresh() const {
  return headingCount && ageMs(headingMs) <= config::kHeadingStaleMs;
}
// The simulated boat moves along whatever heading the sensor gives, so true north, and with
// it calibration, only matters with the real GPS.
bool App::headingValid() const { return headingFresh() && (headingAccuracy > 0 || simulating); }

const char* setSimulation(bool on) {
  if (on == app.simulating) return nullptr;
  if (on && app.nav.state() != Navigator::State::Stopped) return "Stop the motors first";
  if (on) {
    app.simBoat = SimBoat();
    app.simBoat.p = {config::kCruiseMps, config::kSimSpeedUpS, config::kSimCurrentMps,
                     config::kSimCurrentTowardsDeg, config::kSimGpsErrorM};
    app.simBoat.rng.seed(esp_random());
    app.simBoat.pos = app.fixCount ? LatLng{app.fix.lat, app.fix.lng}
                                   : LatLng{config::kSimLat, config::kSimLng};
  } else {
    app.nav.clearRoute();  // also stops; the real boat must never follow a simulated route
  }
  // Nothing from one mode may be used in the other: positions, or the compass correction
  // learned from GPS course.
  app.nav.clearHome();
  app.heading.reset();
  app.fix = GpsFix();
  app.fixCount = 0;
  app.simulating = on;
  Serial.println(on ? "[SIM] GPS simulated, motors are real" : "[SIM] Real GPS");
  return nullptr;
}

static void simulateGps(float dt) {
  static float sinceFix = 0;
  // Uncorrected: the correction is learned from this simulation, so it must not steer it.
  app.simBoat.step(app.motors, app.heading.uncorrected(), dt);
  sinceFix += dt;
  if (app.fixCount && sinceFix < config::kGpsPeriodMs / 1000.0f) return;
  app.fix = app.simBoat.gps(sinceFix);
  app.fixMs = millis();
  app.fixCount++;
  sinceFix = 0;
}

// Keeps showing the problem that ended a mission until the next START, because the
// driver clears most fault codes by itself after about half a second (MOT-10).
static void updateDriverProblem(bool wasActive) {
  static bool latched = false;
  if (!app.driver.ok()) {
    app.driver.describe(app.driverProblem, sizeof app.driverProblem);
    if (wasActive) latched = true;
  } else if (!latched || app.nav.state() != Navigator::State::Stopped) {
    latched = false;
    app.driverProblem[0] = 0;
  }
}

static MotorCommand controlStep(float dt, const DriverStatus& driver) {
  static uint32_t usedFix = 0, usedFixMs = 0;
  Lock l;
  if (app.simulating) simulateGps(dt);
  NavInputs in;
  in.gpsValid = app.gpsValid();
  in.pos = {app.fix.lat, app.fix.lng};
  in.headingValid = app.headingValid();
  in.dashboardSilentMs = ageMs(dashboardSeenMs);
  app.driver = driver;
  in.motorsOk = driver.ok();

  app.heading.tick(app.sensorHeading, in.headingValid, app.nav.drivingForward(), dt);
  if (app.fixCount != usedFix) {
    app.heading.onFix(app.fix.speed, app.fix.course, (app.fixMs - usedFixMs) / 1000.0f);
    usedFix = app.fixCount;
    usedFixMs = app.fixMs;
  }
  in.heading = app.heading.heading();
  const bool wasActive = app.nav.state() != Navigator::State::Stopped;
  const MotorCommand cmd = app.nav.tick(in, app.settings.pid, dt);
  updateDriverProblem(wasActive);
  return cmd;
}

static void controlTask(void*) {
  esp_task_wdt_add(nullptr);  // if this task ever hangs, restart with the motors stopped
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(config::kControlPeriodMs));
    const DriverStatus driver = motorsPoll();
    const MotorCommand wanted = controlStep(config::kControlPeriodMs / 1000.0f, driver);
    const MotorCommand applied = motorsWrite(wanted);
    {
      Lock l;
      app.wanted = wanted;
      app.motors = applied;
    }
    esp_task_wdt_reset();
  }
}

void setup() {
  motorsBegin();  // first, so ESCs see a stop signal as early as possible
  Serial.setTxBufferSize(1024);  // so that logging doesn't wait for the port
  Serial.begin(115200);
  Serial.println("\nWaypoint boat");
  appMutex = xSemaphoreCreateMutex();
  settingsLoad();

  const esp_task_wdt_config_t wdt = {.timeout_ms = 2000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);

  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(gpsTask, "gps", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(imuTask, "imu", 6144, nullptr, 1, nullptr, 1);
  webBegin();
}

void loop() {
  consolePoll();
  logPoll();
  delay(10);
}
