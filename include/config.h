// All hardware and tuning settings in one place.
#pragma once
#include <stdint.h>

// ---- Motor output (MOT-2): the one setting that selects the hardware ----
#define MOTOR_ESC 0    // one bidirectional ESC per motor, servo pulse on the signal pin
#define MOTOR_PWM 1    // one PWM and direction driver per motor, 20 kHz
#define MOTOR_FSESC 2  // dual FSESC75100 over UART, drives both motors, reports faults
#define MOTOR_FSESC_PWM 3  // dual FSESC75100, one servo-style PWM signal per side, no fault reports
#define MOTOR_HW039 4  // bench test: one brushed motor on an HW-039 (BTS7960), acts as the left motor
#ifndef MOTOR_OUTPUT
#define MOTOR_OUTPUT MOTOR_HW039
#endif

namespace config {
// ---- Motors ----
constexpr bool kLeftReversed = false, kRightReversed = false;  // MOT-5
constexpr float kLeftTrim = 0, kRightTrim = 0;  // %, e.g. -5 makes that motor 5 % weaker (MOT-3)
// Signal pins: every mode except FSESC over UART. Direction pins: plain PWM only.
constexpr uint8_t kLeftPin = 13, kLeftDirPin = 25;
constexpr uint8_t kRightPin = 27, kRightDirPin = 26;
constexpr uint8_t kHw039Rpwm = 23, kHw039Lpwm = 19;  // forward, reverse
constexpr uint32_t kArmMs = 2000;  // pulse modes: hold stopped after power-up, at least 1500

constexpr float kFsescRampS = 1.2f;  // FSESC (both modes) and HW-039: 0 to 100 %, at least 1 s (MOT-8)

// Dual FSESC75100 over UART: ESP32 to the left side, CAN from there to the right side
constexpr uint8_t kFsescTx = 25, kFsescRx = 26;
constexpr uint32_t kFsescBaud = 115200;
constexpr uint8_t kFsescLeftId = 1, kFsescRightId = 2;  // CAN IDs set in VESC Tool
constexpr uint32_t kFsescTimeoutMs = 1000;              // no answer (MOT-10)

// ---- BNO085, I2C (default pins). RST is optional but recommended; INT is not used. ----
constexpr uint8_t kImuSda = 21, kImuScl = 22, kImuRst = 33;
constexpr uint32_t kImuI2cHz = 100000;
constexpr uint32_t kImuPeriodUs = 20000;  // 50 Hz (SEN-1 needs 25)
constexpr uint32_t kHeadingStaleMs = 500;

// ---- NEO-M9N, UART2 (standard WROOM pins; the Arduino core's RX2/TX2 differ) ----
constexpr uint8_t kGpsRx = 16, kGpsTx = 17;
constexpr uint16_t kGpsPeriodMs = 100;     // 10 Hz (SEN-2 needs 5)
constexpr uint32_t kGpsStaleMs = 2000;     // SEN-4

// ---- Boat speed. Measure it on the water: the dashboard's cruise speed depends on it. ----
constexpr float kCruiseMps = 1.4f;            // m/s at 47 % PWM, the highest cruise power

// ---- Simulated GPS ----
constexpr float kSimSpeedUpS = 2.5f;          // s from rest to cruise speed; more with a heavy load
constexpr float kSimCurrentMps = 0;           // water current or wind drift, e.g. 0.2f; 0 for none
constexpr float kSimCurrentTowardsDeg = 90;   // direction it pushes the boat: 0 north, 90 east
constexpr float kSimGpsErrorM = 0;            // typical error north and east, e.g. 1.0f; 0 for none
// Start position if the GPS has had no fix:
constexpr double kSimLat = 12.900000, kSimLng = 80.100000;

// ---- Defaults for values saved on the boat; change them over serial, see README ----
constexpr float kDefaultDeclination = 0;  // deg, east positive
constexpr float kDefaultMount = 0;        // deg

// ---- Timing ----
constexpr uint32_t kLogPeriodMs = 1000;       // status line on the serial port
constexpr uint32_t kControlPeriodMs = 40;     // 25 Hz (PID-7)
constexpr uint32_t kWifiTimeoutMs = 15000;    // then start the access point (WEB-2)
}  // namespace config
