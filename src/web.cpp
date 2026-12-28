// Serves the dashboard page, takes its commands and reports the boat's state over HTTP.
#include <ESPmDNS.h>
#include <WiFi.h>
#include <esp_http_server.h>
#include <string>
#include "app.h"
#include "config.h"
#include "protocol.h"
#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy include/secrets.example.h to include/secrets.h and fill it in"
#endif

static_assert(sizeof(AP_PASSWORD) - 1 >= 8, "AP_PASSWORD needs at least 8 characters (WEB-6)");

extern const uint8_t pageStart[] asm("_binary_web_index_html_start");
extern const uint8_t pageEnd[] asm("_binary_web_index_html_end");

namespace {
uint32_t routeVersionBase;  // random, so a page left open notices that the boat restarted

esp_err_t sendText(httpd_req_t* r, const char* type, const std::string& s) {
  httpd_resp_set_type(r, type);
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_send(r, s.data(), s.size());
}

esp_err_t sendState(httpd_req_t* r, const char* message) {
  std::string out;
  out.reserve(640);
  {
    Lock l;
    protocol::Status s;
    s.fix = app.fix;
    s.gpsValid = app.gpsValid();
    s.headingValid = app.headingValid();
    s.headingUncalibrated = !s.headingValid && app.headingFresh();
    s.heading = app.heading.heading();
    s.wanted = app.wanted;
    s.motors = app.motors;
    s.driverProblem = app.driverProblem;
    s.cruiseMps = config::kCruiseMps;
    s.routeVersionBase = routeVersionBase;
    s.message = message;
    protocol::writeState(out, app.nav, s);
  }
  return sendText(r, "application/json", out);
}

esp_err_t onPage(httpd_req_t* r) {
  httpd_resp_set_type(r, "text/html; charset=utf-8");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_send(r, (const char*)pageStart, pageEnd - pageStart);
}

esp_err_t onState(httpd_req_t* r) {
  dashboardSeenMs = millis();
  return sendState(r, nullptr);
}

esp_err_t onRoute(httpd_req_t* r) {
  dashboardSeenMs = millis();
  std::string out;
  out.reserve(protocol::kMaxBody);
  {
    Lock l;
    protocol::writeRoute(out, app.nav);
  }
  return sendText(r, "text/plain", out);
}

esp_err_t onCommand(httpd_req_t* r) {
  // Other websites can't send this header, so they can't drive the boat.
  if (!httpd_req_get_hdr_value_len(r, "X-Aquabot"))
    return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Missing header");
  if (r->content_len > protocol::kMaxBody)
    return httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Too long");
  std::string body(r->content_len, 0);
  for (size_t got = 0; got < body.size();) {
    const int n = httpd_req_recv(r, &body[got], body.size() - got);
    if (n <= 0) return ESP_FAIL;  // incomplete: run none of it
    got += n;
  }
  dashboardSeenMs = millis();
  const std::string sent = body;  // running the commands changes body
  const char* problem;
  {
    Lock l;
    problem = protocol::handleCommands(app.nav, &body[0], config::kCruiseMps, setSimulation);
  }
  logCommands(sent, problem);
  return sendState(r, problem);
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

  routeVersionBase = 1 + esp_random() % 1000000000;
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.task_priority = 2;  // below control and GPS
  c.core_id = 1;
  c.stack_size = 8192;
  c.lru_purge_enable = true;  // drop the oldest connection when all are in use
  // A phone going out of range mid-message must not hold up STOP from another one for long.
  c.recv_wait_timeout = c.send_wait_timeout = 2;
  httpd_handle_t server = nullptr;
  if (httpd_start(&server, &c) != ESP_OK) {
    Serial.println("[WEB] Dashboard failed to start");
    return;
  }
  const httpd_uri_t pages[] = {{"/", HTTP_GET, onPage, nullptr},
                               {"/api", HTTP_GET, onState, nullptr},
                               {"/api", HTTP_POST, onCommand, nullptr},
                               {"/api/route", HTTP_GET, onRoute, nullptr}};
  for (const auto& p : pages) httpd_register_uri_handler(server, &p);
}
