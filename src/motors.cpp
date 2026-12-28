// Motor output layer: the only code that knows which motor hardware is fitted.
#include "app.h"
#include "config.h"
#include "motor_math.h"

using namespace config;

static_assert(kFsescRampS >= 1.0f, "MOT-8: ramp must take at least 1 s");
constexpr float kRampStep = 100.0f * kControlPeriodMs / 1000 / kFsescRampS;  // % per call

#if MOTOR_OUTPUT == MOTOR_FSESC
// ---- Dual FSESC75100: VESC commands over UART, right side forwarded over CAN ----
namespace {
struct Side {
  int canId;        // vesc::kLocal for the side on the UART
  uint8_t replyId;  // ID it reports in status replies
  bool reversed;
  float trim;
  motor_math::Ramp ramp;
  uint32_t seenMs = 0;
  bool seen = false;
  int fault = 0;
};
Side left{vesc::kLocal, kFsescLeftId, kLeftReversed, kLeftTrim};
Side right{kFsescRightId, kFsescRightId, kRightReversed, kRightTrim};
vesc::Parser parser;

// Returns the output, + is forward.
float command(Side& s, float percent, bool stop) {
  uint8_t f[vesc::kMaxFrame];
  if (stop) {  // at once, no ramp
    s.ramp.stop();
    Serial1.write(f, vesc::releaseFrame(f, s.canId));
    return 0;
  }
  const float v = s.ramp.update(motor_math::condition(percent, s.reversed, s.trim), kRampStep);
  Serial1.write(f, vesc::dutyFrame(f, s.canId, motor_math::fsescDuty(v)));
  return s.reversed ? -v : v;
}
}  // namespace

static_assert(kFsescLeftId != kFsescRightId, "The two sides need different CAN IDs");

void motorsBegin() {
  Serial1.begin(kFsescBaud, SERIAL_8N1, kFsescRx, kFsescTx);
  motorsWrite({});
}

MotorCommand motorsWrite(const MotorCommand& cmd) {  // MOT-7: called 25 times per second
  const bool stop = cmd.left == 0 && cmd.right == 0;
  const MotorCommand applied{command(left, cmd.left, stop), command(right, cmd.right, stop)};

  // Ask one side per call for its status, so each is polled 12.5 times per second.
  static bool turn = false;
  turn = !turn;
  uint8_t f[vesc::kMaxFrame];
  Serial1.write(f, vesc::statusRequestFrame(f, turn ? left.canId : right.canId));
  return applied;
}

DriverStatus motorsPoll() {
  while (Serial1.available()) {
    if (!parser.feed(Serial1.read())) continue;
    for (Side* s : {&left, &right}) {
      if (parser.status().id != s->replyId) continue;
      s->seen = true;
      s->seenMs = millis();
      s->fault = parser.status().fault;
    }
  }
  auto status = [](const Side& s) {
    return DriverStatus::Side{s.seen && ageMs(s.seenMs) < kFsescTimeoutMs, s.fault};
  };
  DriverStatus d;
  d.type = "fsesc75100";
  d.hasFeedback = true;
  d.left = status(left);
  d.right = status(right);
  return d;
}

#elif MOTOR_OUTPUT == MOTOR_ESC || MOTOR_OUTPUT == MOTOR_PWM || MOTOR_OUTPUT == MOTOR_FSESC_PWM || \
    MOTOR_OUTPUT == MOTOR_HW039
// ---- One signal per motor, no feedback: servo pulses (ESCs, FSESC75100) or plain PWM ----
// HW-039: a single motor with one PWM pin per direction, driven as the left motor.
namespace {
constexpr bool kFsesc = MOTOR_OUTPUT == MOTOR_FSESC_PWM;
constexpr bool kHw039 = MOTOR_OUTPUT == MOTOR_HW039;
constexpr bool kPulse = MOTOR_OUTPUT != MOTOR_PWM && !kHw039;
constexpr bool kRamped = kFsesc || kHw039;  // a sudden reversal draws a very high current
constexpr uint32_t kFreq = kPulse ? 50 : 20000;
constexpr uint8_t kBits = kPulse ? 16 : 10;
uint32_t startMs;
motor_math::Ramp leftRamp, rightRamp;

void writeOne(uint8_t pin, uint8_t dirPin, float percent) {
  if (kPulse) {
    const float us = kFsesc ? motor_math::fsescPulseUs(percent) : motor_math::escPulseUs(percent);
    ledcWrite(pin, lroundf(us * 65536 / 20000));
  } else {
    if (percent != 0) digitalWrite(dirPin, percent > 0 ? HIGH : LOW);
    ledcWrite(pin, lroundf(motor_math::pwmDuty(percent) * 1023));
  }
}

void writeHw039(float percent) {
  const uint32_t duty = lroundf(motor_math::pwmDuty(percent) * 1023);
  const uint8_t on = percent > 0 ? kHw039Rpwm : kHw039Lpwm;
  const uint8_t off = percent > 0 ? kHw039Lpwm : kHw039Rpwm;
  ledcWrite(off, 0);  // never both at once
  ledcWrite(on, duty);
}
}  // namespace

void motorsBegin() {
  constexpr uint8_t pinA = kHw039 ? kHw039Rpwm : kLeftPin, pinB = kHw039 ? kHw039Lpwm : kRightPin;
  if (!kPulse && !kHw039) {
    pinMode(kLeftDirPin, OUTPUT);
    pinMode(kRightDirPin, OUTPUT);
  }
  if (!ledcAttach(pinA, kFreq, kBits) || !ledcAttach(pinB, kFreq, kBits))
    Serial.println("[MOTOR] PWM setup failed");
  startMs = millis();
  motorsWrite({});
}

MotorCommand motorsWrite(const MotorCommand& cmd) {
  const bool armed = millis() - startMs >= kArmMs;  // MOT-4
  float l = 0, r = 0;
  if (armed && (cmd.left != 0 || cmd.right != 0)) {
    l = motor_math::condition(cmd.left, kLeftReversed, kLeftTrim);
    r = motor_math::condition(cmd.right, kRightReversed, kRightTrim);
    if (kRamped) {
      l = leftRamp.update(l, kRampStep);
      r = rightRamp.update(r, kRampStep);
    }
  } else {  // at once, no ramp
    leftRamp.stop();
    rightRamp.stop();
  }
  if (kHw039) {
    writeHw039(l);
  } else {
    writeOne(kLeftPin, kLeftDirPin, l);
    writeOne(kRightPin, kRightDirPin, r);
  }
  return {kLeftReversed ? -l : l, kRightReversed ? -r : r};
}

DriverStatus motorsPoll() {
  DriverStatus d;
  d.type = kFsesc ? "fsesc75100_pwm" : kHw039 ? "hw039" : kPulse ? "servo_esc" : "pwm";
  return d;
}

#else
#error "MOTOR_OUTPUT must be MOTOR_HW039, MOTOR_FSESC_PWM, MOTOR_FSESC, MOTOR_ESC or MOTOR_PWM"
#endif
