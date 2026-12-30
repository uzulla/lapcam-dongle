// Values a car broadcasts on its CAN bus by itself (no request needed), described per car as a
// table: which frame, which bytes, how to scale. Reading them needs no transmission at all, and
// they come far more often than OBD-II polling can ask (100 times a second on the cars below).
// No I/O here; unit-tested on the host.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "obd.h"

namespace obd {

struct Signal {
  const char* key;     // JSON member; the same name as the OBD-II value where there is one
  uint16_t id;         // 11-bit CAN id of the frame
  uint8_t pos;         // first byte
  uint8_t bytes;       // 1 or 2 (big-endian)
  bool isSigned;
  int32_t mul, div;    // value = raw * mul / div + offsetMilli / 1000
  int32_t offsetMilli;
  uint8_t decimals;    // in the JSON
  bool clamp = false;  // keep the value within minMilli..maxMilli
  int32_t minMilli = 0, maxMilli = 0;
};

struct Profile {
  const char* name;    // what `car-set` takes
  const char* title;
  uint32_t bitrate;
  const Signal* signals;
  size_t count;
};

extern const Profile kProfiles[];
extern const size_t kProfileCount;
const Profile* findProfile(const char* name);

// True if a frame with this id carries one of the profile's signals.
bool profileWants(const Profile& p, uint32_t id);

class Decoder {
 public:
  // A value that has not been seen for this long is left out of the JSON.
  static constexpr uint32_t kStaleMs = 500;
  static constexpr size_t kMaxSignals = 32;

  explicit Decoder(const Profile& p) : profile_(p) {}
  void onFrame(const CanFrame& f, uint32_t nowMs);
  // True if at least one value is fresh.
  bool fresh(uint32_t nowMs) const;
  bool valueMilli(const char* key, uint32_t nowMs, int64_t& out) const;
  // {"type":"obd","seq":..,"proto":"can11/500","car":"mazda-nc","rpm":3250,...}
  // Returns the length, or 0 if the buffer is too small.
  size_t toJson(uint32_t nowMs, uint32_t seq, int battMv, char* buf, size_t size) const;

 private:
  struct Value {
    int32_t raw;
    uint32_t atMs;
    bool have;
  };
  int64_t milli(size_t i) const;
  const Profile& profile_;
  Value values_[kMaxSignals] = {};
};

}  // namespace obd
