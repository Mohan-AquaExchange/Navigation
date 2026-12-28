// VESC UART protocol for the dual FSESC75100: builds commands, parses status replies.
// Formats checked against VESC firmware 5.02, 5.03 and 2026 master.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace vesc {
constexpr size_t kMaxFrame = 32;
constexpr int kLocal = -1;  // the side wired to the UART; other sides use their CAN ID

// Each returns the frame length written to out (at least kMaxFrame bytes).
size_t dutyFrame(uint8_t* out, int canId, float duty);  // duty -1..+1
size_t releaseFrame(uint8_t* out, int canId);           // 0 A, motor coasts
size_t statusRequestFrame(uint8_t* out, int canId);     // asks for fault code and ID

struct Status { int id = -1; int fault = 0; };

class Parser {
 public:
  // Returns true when a complete status reply has been decoded into status().
  bool feed(uint8_t b);
  const Status& status() const { return status_; }

 private:
  uint8_t buf_[64];
  int state_ = 0;
  uint8_t len_ = 0, n_ = 0;
  uint16_t crc_ = 0;
  Status status_;
};

const char* faultName(int code);  // nullptr if not one of the common codes
}  // namespace vesc
