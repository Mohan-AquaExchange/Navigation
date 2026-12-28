// Unit tests and a simple boat simulation for the hardware-free code.
#include <string>
#include <string.h>
#include <unity.h>
#include "heading.h"
#include "motor_math.h"
#include "navigator.h"
#include "protocol.h"
#include "sim_boat.h"
#include "ubx.h"

using State = Navigator::State;
static const float DT = 0.04f;
static const LatLng O{12.9, 80.1};

static LatLng offset(LatLng p, double north, double east) {
  return {p.lat + geo::deg(north / 6371000.0),
          p.lng + geo::deg(east / 6371000.0) / cos(geo::rad(p.lat))};
}
static NavInputs at(LatLng p, float hdg) { return {true, p, true, hdg, 0}; }

struct Fixture {
  Navigator nav;
  PidGains g;
  NavInputs in = at(O, 0);
  MotorCommand out;
  void tick(int n = 1) { while (n--) out = nav.tick(in, g, DT); }
};
static void assertStopped(const MotorCommand& m) {
  TEST_ASSERT_EQUAL_FLOAT(0, m.left);
  TEST_ASSERT_EQUAL_FLOAT(0, m.right);
}

void setUp() {}
void tearDown() {}

void test_geo() {
  TEST_ASSERT_FLOAT_WITHIN(0.01, 20, geo::wrap180(10 - 350));
  TEST_ASSERT_FLOAT_WITHIN(0.01, -20, geo::wrap180(350 - 10));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 180, geo::wrap180(-180));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 90, geo::bearingDeg(O.lat, O.lng, O.lat, O.lng + 0.001));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 180, geo::bearingDeg(O.lat, O.lng, O.lat - 0.001, O.lng));
  const LatLng p = offset(O, 30, -40);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 50, geo::distanceM(O.lat, O.lng, p.lat, p.lng));
}

void test_waypoint_validation() {
  Navigator n;
  TEST_ASSERT_NOT_NULL(n.addWaypoint({91, 0}));
  TEST_ASSERT_NOT_NULL(n.addWaypoint({0, 181}));
  TEST_ASSERT_NOT_NULL(n.addWaypoint({0, 0}));
  TEST_ASSERT_NOT_NULL(n.addWaypoint({NAN, 1}));
  for (int i = 0; i < 20; i++) TEST_ASSERT_NULL(n.addWaypoint(O));
  TEST_ASSERT_NOT_NULL(n.addWaypoint(O));
  TEST_ASSERT_NOT_NULL(n.deleteWaypoint(20));
  TEST_ASSERT_NOT_NULL(n.deleteWaypoint(-1));
  TEST_ASSERT_EQUAL(20, n.count());
}

void test_start_conditions() {
  Fixture f;
  f.tick();
  TEST_ASSERT_NOT_NULL(f.nav.start());  // no waypoint
  f.nav.addWaypoint(offset(O, 50, 0));
  f.in.gpsValid = false; f.tick();
  TEST_ASSERT_NOT_NULL(f.nav.start());
  f.in.gpsValid = true; f.in.headingValid = false; f.tick();
  TEST_ASSERT_NOT_NULL(f.nav.start());
  TEST_ASSERT_FALSE(f.nav.homeSet());
  f.in.headingValid = true; f.tick();
  assertStopped(f.out);
  TEST_ASSERT_NULL(f.nav.start());
  TEST_ASSERT_TRUE(f.nav.homeSet());
  // Home stays where the first START was.
  f.nav.stop();
  f.in.pos = offset(O, 20, 0); f.tick();
  f.nav.start();
  TEST_ASSERT_EQUAL_DOUBLE(O.lat, f.nav.home().lat);
}

void test_turn_direction_and_limits() {
  Fixture f;
  f.nav.addWaypoint(offset(O, 0, 50));  // east: must turn right from north
  f.tick(); f.nav.start(); f.tick();
  TEST_ASSERT_EQUAL_FLOAT(37, f.out.left);
  TEST_ASSERT_EQUAL_FLOAT(-37, f.out.right);
  f.in.heading = 180; f.tick();  // now must turn left
  TEST_ASSERT_TRUE(f.out.left < 0 && f.out.right > 0);
  f.in.heading = 0; f.tick(126);  // 5 s limit passed: drives, still steering right
  TEST_ASSERT_FLOAT_WITHIN(0.01, 47 + 17, f.out.left);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 47 - 17, f.out.right);
}

void test_straight_and_slow() {
  Fixture f;
  f.nav.addWaypoint(offset(O, 50, 0));
  f.in.heading = 4; f.tick(); f.nav.start(); f.tick();
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.left);
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.right);
  f.in.pos = offset(O, 44.5, 0); f.tick();
  TEST_ASSERT_EQUAL_FLOAT(37, f.out.left);
  f.in.pos = offset(O, 47.5, 0); f.tick();
  assertStopped(f.out);
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);
}

void test_sensor_loss() {
  Fixture f;
  f.nav.addWaypoint(offset(O, 50, 0));
  f.tick(); f.nav.start(); f.tick();
  f.in.gpsValid = false; f.tick();
  assertStopped(f.out);
  TEST_ASSERT_TRUE(f.nav.waiting() && f.nav.state() == State::Navigating);
  f.in.gpsValid = true; f.in.headingValid = false; f.tick();
  assertStopped(f.out);
  f.in.headingValid = true; f.tick();
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.left);
}

void test_delete_active() {
  Fixture f;
  for (int i = 1; i <= 3; i++) f.nav.addWaypoint(offset(O, 50 * i, 0));
  f.tick(); f.nav.start();
  f.in.pos = offset(O, 50, 0); f.tick();
  TEST_ASSERT_EQUAL(1, f.nav.active());
  f.nav.deleteWaypoint(0);  // earlier one: same target
  TEST_ASSERT_EQUAL(0, f.nav.active());
  f.tick(); TEST_ASSERT_FLOAT_WITHIN(0.1, 50, f.nav.distance());
  f.nav.deleteWaypoint(0);  // active: go to the next
  f.tick(); TEST_ASSERT_FLOAT_WITHIN(0.1, 100, f.nav.distance());
  f.nav.deleteWaypoint(0);  // none left
  f.tick(); assertStopped(f.out);
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);
}

void test_dashboard_loss() {
  Fixture f;
  f.nav.addWaypoint(offset(O, 100, 0));
  f.tick(); f.nav.start();
  f.in.pos = offset(O, 40, 0);
  f.in.dashboardSilentMs = 4999; f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Navigating);
  f.in.dashboardSilentMs = 5000; f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Returning);
  TEST_ASSERT_FLOAT_WITHIN(0.1, 180, f.nav.bearing());
  f.in.dashboardSilentMs = 0; f.tick();  // reconnect: keeps returning
  TEST_ASSERT_TRUE(f.nav.state() == State::Returning);
  f.nav.deleteWaypoint(0);
  TEST_ASSERT_TRUE(f.nav.state() == State::Returning);
  f.nav.addWaypoint(offset(O, 100, 0));
  f.in.pos = offset(O, 2.5, 0); f.tick();
  assertStopped(f.out);
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);
  TEST_ASSERT_EQUAL(1, f.nav.count());
  // STOP and START both interrupt a return.
  f.in.pos = offset(O, 40, 0); f.nav.start();
  f.in.dashboardSilentMs = 6000; f.tick();
  f.in.dashboardSilentMs = 0; f.tick();
  TEST_ASSERT_NULL(f.nav.start());
  TEST_ASSERT_TRUE(f.nav.state() == State::Navigating);
  f.nav.stop(); f.tick();
  assertStopped(f.out);
}

void test_heading_quaternion() {
  // Rotation about Z (up): counter-clockwise yaw lowers a compass heading.
  const float s = sinf(geo::rad(45)), c = cosf(geo::rad(45));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 0, HeadingEstimator::fromQuaternion(1, 0, 0, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 270, HeadingEstimator::fromQuaternion(c, 0, 0, s));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 90, HeadingEstimator::fromQuaternion(c, 0, 0, -s));
}

void test_heading_correction() {
  HeadingEstimator h;
  h.setOffsets(-1, 5);
  h.tick(100, true, false, DT);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 104, h.heading());
  auto run = [&](bool drive, float speed, float course, int seconds) {
    for (int i = 0; i < seconds * 5; i++) {
      for (int k = 0; k < 5; k++) h.tick(100, true, drive, DT);
      h.onFix(speed, course, 0.2f);
    }
  };
  run(false, 1, 114, 30);  // not driving
  run(true, 0.4f, 114, 30);  // too slow
  run(true, 1, 284, 30);  // going backwards
  TEST_ASSERT_FLOAT_WITHIN(0.01, 104, h.heading());
  run(true, 1, 114, 5);
  TEST_ASSERT_TRUE(h.heading() > 104.5f && h.heading() < 108);  // gradual
  run(true, 1, 114, 100);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 114, h.heading());
}

void test_motor_math() {
  using namespace motor_math;
  TEST_ASSERT_FLOAT_WITHIN(0.1, 1500, escPulseUs(0));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 1833, escPulseUs(100));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 1167, escPulseUs(-100));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 1500, fsescPulseUs(0));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 2000, fsescPulseUs(100));
  TEST_ASSERT_FLOAT_WITHIN(0.1, 1000, fsescPulseUs(-100));
  TEST_ASSERT_EQUAL_FLOAT(1, pwmDuty(-100));
  TEST_ASSERT_EQUAL_FLOAT(100, condition(150, false, 0));
  TEST_ASSERT_EQUAL_FLOAT(-50, condition(50, true, 0));
  TEST_ASSERT_EQUAL_FLOAT(45, condition(50, false, -10));
  TEST_ASSERT_EQUAL_FLOAT(0, condition(0, true, 10));
  TEST_ASSERT_EQUAL_FLOAT(0, condition(NAN, false, 0));
}

void test_ubx() {
  uint8_t f[100] = {0xB5, 0x62, 0x01, 0x07, 92, 0};
  auto put = [&](int o, int32_t v) { for (int i = 0; i < 4; i++) f[6 + o + i] = (uint32_t)v >> (8 * i); };
  f[6 + 20] = 3; f[6 + 21] = 1; f[6 + 23] = 14;
  put(24, 801000000); put(28, -129000000); put(60, 1250); put(64, 27012345);
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 98; i++) { a += f[i]; b += a; }
  f[98] = a; f[99] = b;
  UbxParser p;
  int got = 0;
  for (char c : std::string("$GNGGA,junk\r\n\xB5")) p.feed(c);
  for (uint8_t c : f) got += p.feed(c);
  TEST_ASSERT_EQUAL(1, got);
  TEST_ASSERT_TRUE(p.fix().valid);
  TEST_ASSERT_EQUAL(14, p.fix().sats);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, 80.1, p.fix().lng);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, -12.9, p.fix().lat);
  TEST_ASSERT_FLOAT_WITHIN(0.001, 1.25, p.fix().speed);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 270.12, p.fix().course);
  f[40] ^= 1; got = 0;
  for (uint8_t c : f) got += p.feed(c);
  TEST_ASSERT_EQUAL(0, got);  // bad checksum
  uint8_t cfg[64];
  const size_t n = ubxConfigFrame(cfg, 200);
  TEST_ASSERT_TRUE(n <= sizeof cfg);
  TEST_ASSERT_EQUAL(n - 8, cfg[4]);
  TEST_ASSERT_EQUAL_HEX8(0x06, cfg[2]);
  TEST_ASSERT_EQUAL_HEX8(0x8A, cfg[3]);
  const uint8_t payload[] = {0, 1, 0, 0,  0x01, 0, 0x74, 0x10, 1,  0x02, 0, 0x74, 0x10, 0,
                             0x07, 0, 0x91, 0x20, 1,  0x01, 0, 0x21, 0x30, 200, 0,
                             0x02, 0, 0x21, 0x30, 1, 0};
  TEST_ASSERT_EQUAL(sizeof payload + 8, n);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, cfg + 6, sizeof payload);

  const uint8_t baud[] = {0xB5, 0x62, 0x06, 0x8A, 12, 0, 0, 1, 0, 0, 0x01, 0, 0x52, 0x40, 0, 0xC2, 1, 0};
  TEST_ASSERT_EQUAL(sizeof baud + 2, ubxBaudFrame(cfg, 115200));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(baud, cfg, sizeof baud);


  // Acknowledgements: ACK-ACK counts once, ACK-NAK does not.
  const uint8_t ack[] = {0xB5, 0x62, 0x05, 0x01, 2, 0, 0x06, 0x8A, 0x98, 0xC1};
  const uint8_t nak[] = {0xB5, 0x62, 0x05, 0x00, 2, 0, 0x06, 0x8A, 0x97, 0xBC};
  for (uint8_t c : nak) p.feed(c);
  TEST_ASSERT_FALSE(p.takeAck());
  for (uint8_t c : ack) TEST_ASSERT_FALSE(p.feed(c));
  TEST_ASSERT_TRUE(p.takeAck());
  TEST_ASSERT_FALSE(p.takeAck());
}

void test_protocol() {
  Fixture f; f.tick();
  auto cmd = [&](const char* s) { return protocol::handleCommand(f.nav, s, strlen(s), [](bool on) -> const char* { return on ? "on" : "off"; }); };
  TEST_ASSERT_EQUAL_STRING("on", cmd("{\"cmd\":\"set_simulation\",\"on\":true}"));
  TEST_ASSERT_EQUAL_STRING("off", cmd("{\"cmd\":\"set_simulation\",\"on\":false}"));
  TEST_ASSERT_EQUAL_STRING("Bad message", cmd("{\"cmd\":\"set_simulation\"}"));
  TEST_ASSERT_NULL(cmd("{\"cmd\":\"joystick\",\"throttle\":0,\"turn\":0}"));
  TEST_ASSERT_NOT_NULL(cmd("{\"cmd\":\"joystick\",\"throttle\":\"x\",\"turn\":0}"));
  TEST_ASSERT_NULL(cmd("{\"cmd\":\"add_wp_coords\",\"lat\":12.9004,\"lng\":80.1}"));
  TEST_ASSERT_NOT_NULL(cmd("{\"cmd\":\"add_wp_coords\",\"lat\":\"x\",\"lng\":80.1}"));
  TEST_ASSERT_NOT_NULL(cmd("{\"cmd\":\"add_wp_coords\",\"lat\":12}"));
  TEST_ASSERT_NOT_NULL(cmd("{\"cmd\":\"delete_waypoint\"}"));
  TEST_ASSERT_NOT_NULL(cmd("{\"cmd\":\"delete_waypoint\",\"idx\":0.5}"));
  TEST_ASSERT_NOT_NULL(cmd("{\"cmd\":\"nope\"}"));
  TEST_ASSERT_NOT_NULL(cmd("{bad"));
  TEST_ASSERT_NOT_NULL(cmd("[]"));
  TEST_ASSERT_EQUAL(1, f.nav.count());
  TEST_ASSERT_NULL(cmd("{\"cmd\":\"start_nav\"}"));
  f.tick();
  std::string out;
  protocol::writeTelemetry(out, f.nav, GpsFix{true, false, 9, 12.9000001, 80.1}, true, 12, true, MotorCommand{47, -13.5f}, DriverStatus{}, "");
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "\"motors\":{\"left\":47,\"right\":-13.5}"));
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "\"state\":\"navigating\""));
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "12.9000001"));
  TEST_ASSERT_NOT_NULL(strstr(out.c_str(), "\"active\":0"));
  TEST_ASSERT_NULL(cmd("{\"cmd\":\"stop_nav\"}"));
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);
  TEST_ASSERT_NULL(cmd("{\"cmd\":\"clear_waypoints\"}"));
  TEST_ASSERT_EQUAL(0, f.nav.count());
}

void test_vesc_frames() {
  uint8_t f[vesc::kMaxFrame];
  // Known VESC packet: SET_DUTY 0.2
  const uint8_t duty[] = {2, 5, 5, 0, 0, 0x4E, 0x20};
  TEST_ASSERT_EQUAL(10, vesc::dutyFrame(f, vesc::kLocal, 0.2f));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(duty, f, 7);
  TEST_ASSERT_EQUAL_HEX8(3, f[9]);
  const uint8_t reverse[] = {2, 7, 34, 2, 5, 0xFF, 0xFE, 0x8C, 0xE8};  // -95000
  TEST_ASSERT_EQUAL(12, vesc::dutyFrame(f, 2, motor_math::fsescDuty(-100)));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(reverse, f, 9);
  const uint8_t release[] = {2, 7, 34, 2, 6, 0, 0, 0, 0};
  vesc::releaseFrame(f, 2);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(release, f, 9);
}

// Independent CRC-16/XMODEM, checked against its published test value.
static uint16_t xmodem(const uint8_t* p, size_t n) {
  uint32_t r = 0;
  for (size_t i = 0; i < n * 8 + 16; i++) {
    const int bit = i < n * 8 ? p[i / 8] >> (7 - i % 8) & 1 : 0;
    r = r << 1 | bit;
    if (r & 0x10000) r ^= 0x11021;
  }
  return (uint16_t)r;
}

void test_vesc_replies() {
  TEST_ASSERT_EQUAL_HEX16(0x31C3, xmodem((const uint8_t*)"123456789", 9));
  uint8_t f[vesc::kMaxFrame];
  const size_t len = vesc::statusRequestFrame(f, 2);
  TEST_ASSERT_EQUAL_HEX16(xmodem(f + 2, len - 5), f[len - 3] << 8 | f[len - 2]);

  uint8_t r[12] = {2, 7, 50, 0, 2, 0x80, 0, 5, 2};
  const uint16_t c = xmodem(r + 2, 7);
  r[9] = c >> 8; r[10] = (uint8_t)c; r[11] = 3;
  vesc::Parser p;
  int got = 0;
  for (uint8_t b : {0x00, 0xFF, 0x03}) got += p.feed(b);
  for (int k = 0; k < 2; k++) for (uint8_t b : r) got += p.feed(b);
  TEST_ASSERT_EQUAL(2, got);
  TEST_ASSERT_EQUAL(2, p.status().id);
  TEST_ASSERT_EQUAL(5, p.status().fault);
  r[7] = 0;
  for (uint8_t b : r) got += p.feed(b);
  TEST_ASSERT_EQUAL(2, got);  // bad checksum
}

void test_ramp() {
  motor_math::Ramp r;
  const float step = 100 * DT / 1.2f;
  int n = 0;
  while (r.update(100, step) < 100) n++;
  TEST_ASSERT_TRUE(n * DT >= 1.0f);
  TEST_ASSERT_TRUE(r.update(-100, step) > 90);
  r.stop();
  TEST_ASSERT_FLOAT_WITHIN(0.01, step, r.update(100, step));
}

void test_driver_problem() {
  Fixture f;
  f.nav.addWaypoint(offset(O, 100, 0));
  f.in.motorsOk = false; f.tick();
  TEST_ASSERT_NOT_NULL(f.nav.start());
  f.in.motorsOk = true; f.tick();
  TEST_ASSERT_NULL(f.nav.start());
  f.tick(); TEST_ASSERT_TRUE(f.out.left > 0);
  f.in.motorsOk = false; f.tick();
  assertStopped(f.out);
  f.in.motorsOk = true; f.tick();  // recovery does not restart the mission
  assertStopped(f.out);
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);
  f.nav.start();
  f.in.pos = offset(O, 50, 0); f.in.dashboardSilentMs = 6000; f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Returning);
  f.in.motorsOk = false; f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);

  DriverStatus d;
  char s[64];
  TEST_ASSERT_TRUE(d.ok());  // no feedback: never a problem
  d.hasFeedback = true;
  d.describe(s, sizeof s); TEST_ASSERT_EQUAL_STRING("Motor driver not answering", s);
  d.left.answering = true;
  d.describe(s, sizeof s); TEST_ASSERT_EQUAL_STRING("Right motor driver not answering", s);
  d.right.answering = true;
  TEST_ASSERT_TRUE(d.ok());
  d.right.fault = 2;
  d.describe(s, sizeof s); TEST_ASSERT_EQUAL_STRING("Right motor driver fault: under voltage", s);
  d.left.fault = 21;
  d.describe(s, sizeof s); TEST_ASSERT_EQUAL_STRING("Left motor driver fault: code 21", s);
}

void test_no_stop_between_legs() {
  Fixture f;
  f.nav.addWaypoint(offset(O, 20, 0));
  f.nav.addWaypoint(offset(O, 60, 0));
  f.tick(); f.nav.start(); f.tick();
  f.in.pos = offset(O, 18, 0); f.tick();
  TEST_ASSERT_EQUAL(1, f.nav.active());
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.left);
}

// Differential-drive boat with inertia, sideways current, GPS error and a compass error.
static float simulate(float turnRate, double curN, double curE, float compassErr) {
  Fixture f;
  HeadingEstimator est;
  double n = 0, e = 0, v = 0, w = 0, hdg = 200;
  const double route[4][2] = {{40, 0}, {40, 30}, {0, 30}, {5, 5}};
  for (auto& r : route) f.nav.addWaypoint(offset(O, r[0], r[1]));
  int reached = 0, prev = 0;
  uint32_t rnd = 1;
  auto noise = [&] { rnd = rnd * 1664525 + 1013904223; return ((rnd >> 16) / 65535.0 - 0.5) * 1.0; };
  float t = 0;
  for (int i = 0; t < 600; i++, t += DT) {
    est.tick(geo::wrap360(hdg + compassErr), true, f.nav.drivingForward(), DT);
    if (i % 5 == 0) {
      const double vn = v * cos(geo::rad(hdg)) + curN, ve = v * sin(geo::rad(hdg)) + curE;
      est.onFix(sqrt(vn * vn + ve * ve), geo::wrap360(geo::deg(atan2(ve, vn))), 0.2f);
      f.in.pos = offset(O, n + noise(), e + noise());
    }
    f.in.heading = est.heading();
    f.tick();
    if (i == 0) TEST_ASSERT_NULL(f.nav.start());
    if (f.nav.active() != prev || f.nav.state() == State::Stopped) {
      TEST_ASSERT_TRUE(hypot(n - route[prev][0], e - route[prev][1]) < 4.0);
      prev = f.nav.active();
      reached++;
      if (f.nav.state() == State::Stopped) break;
    }
    v += (1.5 * (f.out.left + f.out.right) / 94 - v) * DT / 1.0;
    w += (turnRate * (f.out.left - f.out.right) / 74 - w) * DT / 0.4;
    hdg += w * DT;
    n += (v * cos(geo::rad(hdg)) + curN) * DT;
    e += (v * sin(geo::rad(hdg)) + curE) * DT;
  }
  TEST_ASSERT_EQUAL(4, reached);
  printf("  sim turn=%.0f deg/s current=%.1f,%.1f compass %+.0f: route done in %.0f s\n", turnRate,
         curN, curE, compassErr, t);
  return t;
}
void test_simulated_route() {
  simulate(60, 0, 0, 0);
  simulate(60, 0.3, -0.3, 0);
  simulate(60, 0, 0, 20);
  simulate(30, 0, 0.4, -20);
}

void test_joystick() {
  Fixture f;
  f.in.gpsValid = f.in.headingValid = false;  // neither is needed
  f.tick();
  TEST_ASSERT_NULL(f.nav.joystick(1, 0));  // not centred yet: ignored
  f.tick(); assertStopped(f.out);
  f.nav.joystick(0, 0);
  f.nav.joystick(1, 0); f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Manual);
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.left); TEST_ASSERT_EQUAL_FLOAT(47, f.out.right);
  f.nav.joystick(-0.5f, 0); f.tick();
  TEST_ASSERT_EQUAL_FLOAT(-23.5f, f.out.left);
  f.nav.joystick(0, 1); f.tick();  // right: left motor forward, right motor back
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.left); TEST_ASSERT_EQUAL_FLOAT(-47, f.out.right);
  f.nav.joystick(5, 5); f.tick();
  TEST_ASSERT_EQUAL_FLOAT(47, f.out.left); TEST_ASSERT_EQUAL_FLOAT(0, f.out.right);
  f.tick(10); TEST_ASSERT_TRUE(f.out.left > 0);
  f.tick(4); assertStopped(f.out);  // silent for over 0.5 s
  TEST_ASSERT_TRUE(f.nav.state() == State::Stopped);
  // STOP beats a stick that is still held.
  f.nav.joystick(0, 0); f.nav.joystick(1, 0); f.tick();
  f.nav.stop();
  f.nav.joystick(1, 0); f.tick(); assertStopped(f.out);
  // Release stops at once.
  f.nav.joystick(0, 0); f.nav.joystick(1, 0); f.tick();
  f.nav.joystick(0, 0); f.tick(); assertStopped(f.out);
  // Touching the stick leaves a mission alone; moving it takes over.
  f.in = at(O, 0); f.tick();
  f.nav.addWaypoint(offset(O, 50, 0));
  TEST_ASSERT_NULL(f.nav.start());
  f.nav.joystick(0, 0); f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Navigating);
  f.nav.joystick(0.5f, 0); f.tick();
  TEST_ASSERT_TRUE(f.nav.state() == State::Manual);
  TEST_ASSERT_FALSE(f.nav.drivingForward());
  f.nav.joystick(0, 0); f.tick(); assertStopped(f.out);
  TEST_ASSERT_EQUAL(1, f.nav.count());
  // A driver fault stops manual driving too.
  f.nav.joystick(1, 0); f.in.motorsOk = false; f.tick(); assertStopped(f.out);
  f.nav.joystick(0, 0); TEST_ASSERT_NOT_NULL(f.nav.joystick(1, 0));
}

static double metres(LatLng a, LatLng b) { return geo::distanceM(a.lat, a.lng, b.lat, b.lng); }

void test_sim_boat() {
  const MotorCommand cruise{47, 47};
  SimBoat b;
  b.pos = O;
  b.p.currentMps = 0;
  // Up to speed in about 2.5 s, then steady.
  float t = 0;
  for (; b.east < 0.95f * 1.4f && t < 10; t += DT) b.step(cruise, 90, DT);
  TEST_ASSERT_FLOAT_WITHIN(0.4, 2.5, t);
  for (int i = 0; i < 500; i++) b.step(cruise, 90, DT);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.4, b.east);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 0, b.north);
  // Coasts a few metres after the motors stop, then comes to rest.
  LatLng from = b.pos;
  for (int i = 0; i < 25; i++) b.step({}, 90, DT);
  TEST_ASSERT_TRUE(b.east > 0.5f && b.east < 1.0f);
  for (int i = 0; i < 25 * 120; i++) b.step({}, 90, DT);
  TEST_ASSERT_TRUE(b.east < 0.01f);
  TEST_ASSERT_TRUE(metres(from, b.pos) > 2 && metres(from, b.pos) < 10);
  // Turning on the spot goes nowhere; reverse goes backwards; half output is half speed.
  b.north = b.east = 0;
  b.step({37, -37}, 90, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0, b.east);
  for (int i = 0; i < 1000; i++) b.step({-23.5f, -23.5f}, 90, DT);
  TEST_ASSERT_FLOAT_WITHIN(0.02, -0.7, b.east);
  // After a sudden 90 deg turn it skids: old motion fades instead of vanishing.
  b.north = 0; b.east = 1.4f;
  b.step(cruise, 0, DT);
  TEST_ASSERT_TRUE(b.east > 1.0f);
  for (int i = 0; i < 250; i++) b.step(cruise, 0, DT);
  TEST_ASSERT_TRUE(fabsf(b.east) < 0.05f && b.north > 1.3f);
  // Drifts with the current when stopped, and the GPS reports that motion.
  SimBoat d;
  d.pos = O;
  d.p.gpsErrorM = 0;
  for (int i = 0; i < 250; i++) d.step({}, 0, DT);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 2, metres(O, d.pos));
  TEST_ASSERT_TRUE(d.pos.lng > O.lng);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 0, metres(d.pos, {d.gps(0.1f).lat, d.gps(0.1f).lng}));
}

void test_sim_gps_error() {
  SimBoat b;
  b.pos = O;
  double sum = 0, jump = 0;
  GpsFix last = b.gps(0.1f);
  const int n = 100000;
  for (int i = 0; i < n; i++) {
    const GpsFix f = b.gps(0.1f);
    TEST_ASSERT_TRUE(f.valid && f.simulated && isfinite(f.course));
    const double e = metres(O, {f.lat, f.lng});
    sum += e * e;
    jump = fmax(jump, metres({last.lat, last.lng}, {f.lat, f.lng}));
    last = f;
  }
  TEST_ASSERT_DOUBLE_WITHIN(0.3, sqrt(2), sqrt(sum / n));  // 1 m each way
  TEST_ASSERT_TRUE(jump < 0.5);                            // wanders, does not jump
}

// With current and GPS error off, the GPS reports exactly what the boat does.
void test_sim_ideal() {
  SimBoat b;
  b.pos = O;
  b.p.currentMps = b.p.gpsErrorM = 0;
  GpsFix f = b.gps(0.1f);
  TEST_ASSERT_EQUAL_FLOAT(0, f.speed);
  for (int i = 0; i < 500; i++) b.step({47, 47}, 30, DT);
  f = b.gps(0.1f);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0, metres(b.pos, {f.lat, f.lng}));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.4, f.speed);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 30, f.course);
  const LatLng stopped = (b.north = b.east = 0, b.pos);
  for (int i = 0; i < 250; i++) b.step({}, 30, DT);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0, metres(stopped, b.pos));
}

// Whole missions with current, momentum, GPS error and the real heading correction.
void test_sim_mission() {
  for (int seed = 1; seed <= 20; seed++) {
    SimBoat b;
    b.pos = O;
    b.rng.seed(seed);
    HeadingEstimator est;
    Navigator nav;
    PidGains g;
    float compass = 0;  // stands in for turning the BNO085
    const LatLng wp = offset(O, -30, 20);
    GpsFix f = b.gps(0.1f);
    est.tick(compass, true, false, DT);
    nav.tick({true, {f.lat, f.lng}, true, est.heading(), 0}, g, DT);
    nav.addWaypoint(wp);
    TEST_ASSERT_NULL(nav.start());
    for (int i = 1; i < 25 * 180 && nav.state() == State::Navigating; i++) {
      if (i % 3 == 0) { f = b.gps(3 * DT); est.onFix(f.speed, f.course, 3 * DT); }
      est.tick(compass, true, nav.drivingForward(), DT);
      const MotorCommand m = nav.tick({true, {f.lat, f.lng}, true, est.heading(), 0}, g, DT);
      compass = geo::wrap360(compass + (m.left - m.right) * 0.8f * DT);
      b.step(m, est.uncorrected(), DT);
    }
    TEST_ASSERT_TRUE(nav.state() == State::Stopped);
    TEST_ASSERT_TRUE(metres(b.pos, wp) < 8);  // 3 m arrival radius plus GPS error
    TEST_ASSERT_TRUE(fabsf(est.correction()) < 20);
    est.reset();
    TEST_ASSERT_EQUAL_FLOAT(0, est.correction());
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_geo);
  RUN_TEST(test_waypoint_validation);
  RUN_TEST(test_start_conditions);
  RUN_TEST(test_turn_direction_and_limits);
  RUN_TEST(test_straight_and_slow);
  RUN_TEST(test_sensor_loss);
  RUN_TEST(test_delete_active);
  RUN_TEST(test_dashboard_loss);
  RUN_TEST(test_heading_quaternion);
  RUN_TEST(test_heading_correction);
  RUN_TEST(test_motor_math);
  RUN_TEST(test_ubx);
  RUN_TEST(test_protocol);
  RUN_TEST(test_vesc_frames);
  RUN_TEST(test_vesc_replies);
  RUN_TEST(test_ramp);
  RUN_TEST(test_driver_problem);
  RUN_TEST(test_no_stop_between_legs);
  RUN_TEST(test_simulated_route);
  RUN_TEST(test_sim_boat);
  RUN_TEST(test_sim_gps_error);
  RUN_TEST(test_sim_mission);
  RUN_TEST(test_sim_ideal);
  RUN_TEST(test_joystick);
  return UNITY_END();
}
