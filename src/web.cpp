#include <ESPmDNS.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include "app.h"
#include "config.h"
#include "protocol.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy include/secrets.example.h to include/secrets.h and fill it in"
#endif

static_assert(sizeof(AP_PASSWORD) - 1 >= 8, "AP_PASSWORD needs at least 8 characters (WEB-6)");

#define EMBEDDED(var, file)                                              \
  extern const uint8_t var##_start[] asm("_binary_web_" file "_start");  \
  extern const uint8_t var##_end[] asm("_binary_web_" file "_end");
EMBEDDED(html, "index_html")
EMBEDDED(leafletJs, "leaflet_js_gz")
EMBEDDED(leafletCss, "leaflet_css_gz")

namespace {
constexpr uint32_t kPingMs = 1000;
constexpr uint32_t kQuietMs = 1500;  // stop sending telemetry to a client this silent
constexpr uint32_t kDropMs = 5000;   // disconnect it

WebServer http(80);
WebSocketsServer ws(81);
uint32_t seenMs[WEBSOCKETS_SERVER_CLIENT_MAX];

void onEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
    case WStype_PONG:
      seenMs[num] = dashboardSeenMs = millis();
      break;
    case WStype_DISCONNECTED:
      // A clean close counts as connected until now; a dropped, silent client does not.
      if (ageMs(seenMs[num]) < kQuietMs) dashboardSeenMs = millis();
      break;
    case WStype_TEXT: {
      seenMs[num] = dashboardSeenMs = millis();
      const char* error;
      {
        Lock l;
        error = protocol::handleCommand(app.nav, (const char*)payload, len, setSimulation);
      }
      if (error) ws.sendTXT(num, String("{\"type\":\"error\",\"message\":\"") + error + "\"}");
      break;
    }
    default: break;
  }
}

void sendTelemetry() {
  String out;
  {
    Lock l;
    protocol::writeTelemetry(out, app.nav, app.fix, app.gpsValid(), app.heading.heading(),
                             app.headingValid(), app.motors, app.driver, app.driverProblem);
  }
  // Writing to a phone that has gone out of range can block, so skip silent clients.
  for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++)
    if (ws.clientIsConnected(i) && ageMs(seenMs[i]) < kQuietMs) ws.sendTXT(i, out);
}

// Separate from the page server, so a slow page download can't hold up STOP or
// make the dashboard look disconnected.
void wsTask(void*) {
  uint32_t lastTelemetry = 0, lastPing = 0;
  for (;;) {
    ws.loop();
    if (millis() - lastTelemetry >= config::kTelemetryPeriodMs) {
      lastTelemetry = millis();
      sendTelemetry();
    }
    if (millis() - lastPing >= kPingMs) {
      lastPing = millis();
      for (uint8_t i = 0; i < WEBSOCKETS_SERVER_CLIENT_MAX; i++) {
        if (!ws.clientIsConnected(i)) continue;
        if (ageMs(seenMs[i]) > kDropMs) ws.disconnect(i);
        else ws.sendPing(i);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void serveGzip(const char* path, const char* type, const uint8_t* start, const uint8_t* end) {
  http.on(path, [=]() {
    http.sendHeader("Content-Encoding", "gzip");
    http.sendHeader("Cache-Control", "max-age=604800");
    http.send_P(200, type, (const char*)start, end - start);
  });
}

void startWifi() {
  WiFi.persistent(false);
  WiFi.setHostname("boat");
  if (strlen(WIFI_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("[WIFI] Joining %s\n", WIFI_SSID);
    const uint32_t t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < config::kWifiTimeoutMs) delay(100);
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[WIFI] Dashboard: http://%s\n", WiFi.localIP().toString().c_str());
      return;
    }
    WiFi.disconnect(true);
  }
  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(AP_SSID, AP_PASSWORD))
    Serial.printf("[WIFI] Access point %s, dashboard: http://%s\n", AP_SSID,
                  WiFi.softAPIP().toString().c_str());
  else
    Serial.println("[WIFI] Access point failed to start");
}
}  // namespace

void webBegin() {
  startWifi();
  if (MDNS.begin("boat")) MDNS.addService("http", "tcp", 80);  // http://boat.local

  http.on("/", []() {
    http.sendHeader("Cache-Control", "no-store");
    http.send_P(200, "text/html; charset=utf-8", (const char*)html_start, html_end - html_start);
  });
  serveGzip("/leaflet.js", "application/javascript", leafletJs_start, leafletJs_end);
  serveGzip("/leaflet.css", "text/css", leafletCss_start, leafletCss_end);
  http.begin();

  ws.begin();
  ws.onEvent(onEvent);
  xTaskCreatePinnedToCore(wsTask, "ws", 8192, nullptr, 2, nullptr, 1);
}

void webHandleHttp() { http.handleClient(); }
