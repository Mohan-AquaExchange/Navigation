// NEO-M9N on UART2: switched from its power-on default (38400 baud, NMEA text) to
// UBX NAV-PVT messages at 115200 baud. Settings go to the GPS's RAM only.
#include "app.h"
#include "config.h"

namespace {
constexpr uint32_t kDefaultBaud = 38400, kFastBaud = 115200;
UbxParser parser;
uint32_t lastMsg = 0;

// Handles everything received so far.
void pump() {
  while (Serial2.available()) {
    if (!parser.feed(Serial2.read())) continue;
    lastMsg = millis();
    Lock l;
    if (app.simulating) continue;
    const GpsFix& f = parser.fix();
    if (f.valid) {
      app.fix = f;
      app.fixMs = millis();
      app.fixCount++;
    } else {
      app.fix.sats = f.sats;  // keep the last good position
    }
  }
}

void setBaud(uint32_t baud) {
  Serial2.flush();  // let the last frame go out at the old rate
  Serial2.updateBaudRate(baud);
  while (Serial2.available()) Serial2.read();
  parser = UbxParser();
}

// Sends the message settings at the current baud rate; true if the GPS accepted them.
bool sendConfig() {
  uint8_t frame[64];
  parser.takeAck();
  Serial2.write(frame, ubxConfigFrame(frame, config::kGpsPeriodMs));
  const uint32_t start = millis();
  while (millis() - start < 1000) {
    vTaskDelay(pdMS_TO_TICKS(10));
    pump();
    if (parser.takeAck()) return true;
  }
  return false;
}

bool configure() {
  // Still at 115200 if only the ESP32 restarted.
  setBaud(kFastBaud);
  if (sendConfig()) return true;
  setBaud(kDefaultBaud);
  if (!sendConfig()) return false;
  uint8_t frame[64];
  Serial2.write(frame, ubxBaudFrame(frame, kFastBaud));
  setBaud(kFastBaud);
  vTaskDelay(pdMS_TO_TICKS(100));  // give the GPS time to switch
  return sendConfig();             // proves the link works at the new rate
}
}  // namespace

void gpsTask(void*) {
  Serial2.setRxBufferSize(1024);
  Serial2.begin(kFastBaud, SERIAL_8N1, config::kGpsRx, config::kGpsTx);
  bool configured = false, reported = false;

  for (;;) {
    // Also when the GPS goes quiet: it has lost its settings if it lost power.
    if (!configured || ageMs(lastMsg) > 1500) {
      configured = configure();
      if (configured) {
        lastMsg = millis();
        Serial.printf("[GPS] NEO-M9N ready on UART, %lu baud\n", (unsigned long)kFastBaud);
      } else if (!reported) {
        Serial.printf("[GPS] NEO-M9N not responding on RX %d, TX %d, retrying\n", config::kGpsRx,
                      config::kGpsTx);
      }
      reported = !configured;
    }
    pump();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
