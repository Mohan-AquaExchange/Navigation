// BNO085 over I2C. The driver can block for long periods if the sensor stops
// responding, so it runs in its own low-priority task.
#include <Adafruit_BNO08x.h>
#include <Wire.h>
#include "app.h"
#include "config.h"

using namespace config;

namespace {
// The library has one session. Left open, every retry fails; closed when it was never
// opened, it crashes. So note when begin_I2C() gets far enough to open it.
class Bno : public Adafruit_BNO08x {
 public:
  using Adafruit_BNO08x::Adafruit_BNO08x;
  void close() {
    if (open_) sh2_close();
    open_ = false;
  }

 protected:
  bool _init(int32_t id) override {
    open_ = true;
    return Adafruit_BNO08x::_init(id);
  }

 private:
  bool open_ = false;
};

void beginBus() { Wire.begin(kImuSda, kImuScl, kImuI2cHz); }

// 0x4A or 0x4B, depending on the sensor's address pin; 0 if neither answers.
uint8_t findSensor() {
  for (uint8_t address : {0x4A, 0x4B}) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) return address;
  }
  return 0;
}
}  // namespace

void imuTask(void*) {
  static Bno bno(kImuRst);
  static sh2_SensorValue_t v;
  bool reported = false;
  beginBus();

  for (;;) {
    const uint8_t address = findSensor();
    if (!address || !bno.begin_I2C(address, &Wire) ||
        !bno.enableReport(SH2_ROTATION_VECTOR, kImuPeriodUs)) {
      if (!reported)
        Serial.printf("[IMU] BNO085 %s on SDA %d, SCL %d, retrying\n",
                      address ? "found but not starting" : "not found", kImuSda, kImuScl);
      reported = true;
      bno.close();
      Wire.end();  // frees a stuck bus
      vTaskDelay(pdMS_TO_TICKS(1000));
      beginBus();
      continue;
    }
    reported = false;
    bno.wasReset();  // clear the flag set by the start-up reset
    Serial.printf("[IMU] BNO085 ready on I2C, address 0x%02X\n", address);
    uint32_t last = millis();
    while (ageMs(last) < 1000) {
      if (bno.getSensorEvent(&v) && v.sensorId == SH2_ROTATION_VECTOR) {
        const auto& q = v.un.rotationVector;
        const float h = HeadingEstimator::fromQuaternion(q.real, q.i, q.j, q.k);
        if (isfinite(h)) {
          last = millis();
          Lock l;
          app.sensorHeading = h;
          app.headingMs = last;
          app.headingCount++;
          app.headingAccuracy = v.status & 3;
        }
      }
      if (bno.wasReset() && !bno.enableReport(SH2_ROTATION_VECTOR, kImuPeriodUs)) break;
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    Serial.println("[IMU] BNO085 went quiet, restarting it");
    bno.close();
  }
}
