#include "ubx.h"

bool UbxParser::feed(uint8_t b) {
  if (state_ >= 2 && state_ <= 6) { ckA_ += b; ckB_ += ckA_; }
  switch (state_) {
    case 0: if (b == 0xB5) state_ = 1; break;
    case 1:
      if (b == 0x62) { state_ = 2; ckA_ = ckB_ = 0; }
      else if (b != 0xB5) state_ = 0;
      break;
    case 2: cls_ = b; state_ = 3; break;
    case 3: id_ = b; state_ = 4; break;
    case 4: len_ = b; state_ = 5; break;
    case 5:
      len_ |= (uint16_t)b << 8;
      n_ = 0;
      state_ = len_ > 1024 ? 0 : (len_ ? 6 : 7);  // absurd length: resync
      break;
    case 6:
      if (n_ < kPvtLen) buf_[n_] = b;
      if (++n_ >= len_) state_ = 7;
      break;
    case 7: state_ = b == ckA_ ? 8 : 0; break;
    case 8:
      state_ = 0;
      if (b == ckB_ && cls_ == 0x01 && id_ == 0x07 && len_ == kPvtLen) {
        decodePvt();
        return true;
      }
      if (b == ckB_ && cls_ == 0x05 && id_ == 0x01 && len_ == 2 && buf_[0] == 0x06 && buf_[1] == 0x8A)
        ack_ = true;
      break;
  }
  return false;
}

void UbxParser::decodePvt() {
  auto i32 = [this](int o) {
    return (int32_t)((uint32_t)buf_[o] | (uint32_t)buf_[o + 1] << 8 | (uint32_t)buf_[o + 2] << 16 |
                     (uint32_t)buf_[o + 3] << 24);
  };
  const uint8_t type = buf_[20];
  fix_.valid = (buf_[21] & 1) && type >= 2 && type <= 4 && !(buf_[78] & 1);
  fix_.sats = buf_[23];
  fix_.lng = i32(24) * 1e-7;
  fix_.lat = i32(28) * 1e-7;
  fix_.speed = i32(60) * 1e-3f;
  fix_.course = i32(64) * 1e-5f;
}

namespace {
// Builds one UBX-CFG-VALSET frame for the RAM layer.
struct Valset {
  uint8_t* out;
  size_t n = 0;
  explicit Valset(uint8_t* o) : out(o) {
    put(0x62B5, 2);
    put(0x8A06, 2);
    put(0, 2);  // length, filled in by finish()
    put(0x00000100, 4);  // version 0, layer RAM
  }
  void put(uint32_t v, int bytes) { while (bytes--) { out[n++] = (uint8_t)v; v >>= 8; } }
  void set(uint32_t key, uint32_t value, int bytes) { put(key, 4); put(value, bytes); }
  size_t finish() {
    out[4] = (uint8_t)(n - 6);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < n; i++) { a += out[i]; b += a; }
    out[n++] = a;
    out[n++] = b;
    return n;
  }
};
}  // namespace

size_t ubxConfigFrame(uint8_t* out, uint16_t periodMs) {
  Valset v(out);
  v.set(0x10740001, 1, 1);         // CFG-UART1OUTPROT-UBX
  v.set(0x10740002, 0, 1);         // CFG-UART1OUTPROT-NMEA
  v.set(0x20910007, 1, 1);         // CFG-MSGOUT-UBX_NAV_PVT_UART1
  v.set(0x30210001, periodMs, 2);  // CFG-RATE-MEAS
  v.set(0x30210002, 1, 2);         // CFG-RATE-NAV
  return v.finish();
}

size_t ubxBaudFrame(uint8_t* out, uint32_t baud) {
  Valset v(out);
  v.set(0x40520001, baud, 4);  // CFG-UART1-BAUDRATE
  return v.finish();
}
