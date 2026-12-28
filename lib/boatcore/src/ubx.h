// Minimal u-blox UBX protocol: parses NAV-PVT and builds the M9N configuration.
#pragma once
#include <stddef.h>
#include <stdint.h>

struct GpsFix {
  bool valid = false;
  bool simulated = false;
  int sats = 0;
  double lat = 0, lng = 0;
  float speed = 0;   // m/s
  float course = 0;  // deg true
};

class UbxParser {
 public:
  // Returns true when a complete NAV-PVT message has been decoded into fix().
  bool feed(uint8_t b);
  const GpsFix& fix() const { return fix_; }
  // True once after the receiver accepts a CFG-VALSET (UBX-ACK-ACK).
  bool takeAck() { const bool a = ack_; ack_ = false; return a; }

 private:
  void decodePvt();
  static constexpr int kPvtLen = 92;
  uint8_t buf_[kPvtLen];
  uint8_t cls_ = 0, id_ = 0, ckA_ = 0, ckB_ = 0;
  uint16_t len_ = 0, n_ = 0;
  int state_ = 0;
  bool ack_ = false;
  GpsFix fix_;
};

// UBX-CFG-VALSET (RAM), UART1: NAV-PVT every fix, NMEA off, one fix per periodMs.
// Returns the frame length; out needs at least 64 bytes.
size_t ubxConfigFrame(uint8_t* out, uint16_t periodMs);

// UBX-CFG-VALSET (RAM): UART1 baud rate. Same buffer size.
size_t ubxBaudFrame(uint8_t* out, uint32_t baud);
