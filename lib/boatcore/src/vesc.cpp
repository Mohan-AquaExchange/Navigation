#include "vesc.h"

namespace vesc {
namespace {
enum : uint8_t { kSetDuty = 5, kSetCurrent = 6, kForwardCan = 34, kGetValuesSelective = 50 };
constexpr uint32_t kStatusMask = (1u << 15) | (1u << 17);  // fault code, controller ID

uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t c = 0;
  while (n--) {
    c ^= (uint16_t)(*p++ << 8);
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)(c << 1 ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

size_t frame(uint8_t* out, int canId, uint8_t command, uint32_t value) {
  size_t n = 2;
  if (canId != kLocal) {
    out[n++] = kForwardCan;
    out[n++] = (uint8_t)canId;
  }
  out[n++] = command;
  for (int s = 24; s >= 0; s -= 8) out[n++] = (uint8_t)(value >> s);
  out[0] = 2;
  out[1] = (uint8_t)(n - 2);
  const uint16_t c = crc16(out + 2, n - 2);
  out[n++] = c >> 8;
  out[n++] = (uint8_t)c;
  out[n++] = 3;
  return n;
}
}  // namespace

size_t dutyFrame(uint8_t* out, int canId, float duty) {
  return frame(out, canId, kSetDuty, (uint32_t)(int32_t)(duty * 100000.0f));
}
size_t releaseFrame(uint8_t* out, int canId) { return frame(out, canId, kSetCurrent, 0); }
size_t statusRequestFrame(uint8_t* out, int canId) {
  return frame(out, canId, kGetValuesSelective, kStatusMask);
}

bool Parser::feed(uint8_t b) {
  switch (state_) {
    case 0: if (b == 2) state_ = 1; break;
    case 1:
      len_ = b;
      n_ = 0;
      state_ = (b >= 1 && b <= sizeof buf_) ? 2 : 0;
      break;
    case 2:
      buf_[n_++] = b;
      if (n_ == len_) state_ = 3;
      break;
    case 3: crc_ = (uint16_t)(b << 8); state_ = 4; break;
    case 4: crc_ |= b; state_ = 5; break;
    case 5: {
      state_ = 0;
      if (b != 3 || crc16(buf_, len_) != crc_) break;
      if (len_ != 7 || buf_[0] != kGetValuesSelective) break;
      const uint32_t mask = (uint32_t)buf_[1] << 24 | (uint32_t)buf_[2] << 16 |
                            (uint32_t)buf_[3] << 8 | buf_[4];
      if (mask != kStatusMask) break;
      status_.fault = buf_[5];
      status_.id = buf_[6];
      return true;
    }
  }
  return false;
}

const char* faultName(int code) {
  // Later codes differ between firmware versions, so they are shown by number.
  static const char* const names[] = {"none", "over voltage", "under voltage", "gate driver",
                                      "over current", "driver too hot", "motor too hot"};
  return code >= 0 && code < 7 ? names[code] : nullptr;
}
}  // namespace vesc
