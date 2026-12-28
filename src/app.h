// State shared between tasks. Hold a Lock while touching anything in App.
#pragma once
#include <Arduino.h>
#include <atomic>
#include <string>
#include "driver_status.h"
#include "heading.h"
#include "navigator.h"
#include "sim_boat.h"
#include "ubx.h"

struct Settings {
  float declination, mount;
  PidGains pid;
};

struct App {
  Navigator nav;
  Settings settings;
  HeadingEstimator heading;

  GpsFix fix;               // latest message from the GPS
  uint32_t fixMs = 0;       // when the last valid fix arrived
  uint32_t fixCount = 0;    // valid fixes so far

  float sensorHeading = 0;  // magnetic, straight from the BNO085
  uint32_t headingMs = 0;
  uint32_t headingCount = 0;
  int headingAccuracy = 0;  // BNO085 calibration status, 0 (poor) to 3 (good)

  MotorCommand wanted;      // %, what navigation or the joystick asks for
  MotorCommand motors;      // %, what the motors are really being given, + is forward
  // Simulated GPS: position comes from simBoat. Heading and motors stay real.
  // Always off after power-up.
  bool simulating = false;
  SimBoat simBoat;

  DriverStatus driver;
  char driverProblem[64] = "";  // current problem, or the one that ended the last mission

  bool gpsValid() const;
  bool headingFresh() const;  // the BNO085 is sending, calibrated or not
  bool headingValid() const;
};

extern App app;
extern SemaphoreHandle_t appMutex;
extern std::atomic<uint32_t> dashboardSeenMs;  // last time any dashboard was heard

struct Lock {
  Lock() { xSemaphoreTake(appMutex, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(appMutex); }
};

// Milliseconds since t; 0 if another task stamped t just after we read the clock.
inline uint32_t ageMs(uint32_t t) {
  const int32_t d = (int32_t)(millis() - t);
  return d < 0 ? 0 : (uint32_t)d;
}

const char* setSimulation(bool on);  // call with a Lock held; returns nullptr or an error

void motorsBegin();
// Call at the control rate. Returns the output after trim, ramp and arming, + is forward.
MotorCommand motorsWrite(const MotorCommand& cmd);
DriverStatus motorsPoll();                    // reads driver feedback, never blocks
void gpsTask(void*);
void imuTask(void*);
void webBegin();       // joins WiFi or starts the access point, then starts the server
void settingsLoad();
void consolePoll();
void logPoll();        // events and status on the serial port
void logCommands(const std::string& body, const char* problem);
