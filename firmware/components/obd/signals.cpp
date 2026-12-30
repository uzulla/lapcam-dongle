#include "signals.h"

#include <stdio.h>
#include <string.h>

namespace obd {

// Mazda MX-5 / Roadster NC (2005-2015), HS-CAN on the OBD-II connector, 500 kbit/s.
// From the community database for RaceChrono:
//   https://github.com/timurrrr/RaceChronoDiyBleDevice/blob/master/can_db/mazda_mx5_nc.md
// 0x081 and 0x085 come from the DSC unit (cars with DSC only). Not every scale there is certain:
// pedal_pct (the source gives both "/2" and "*2"; /2 matches its "0.5 % steps"), brake_pct
// (0.2 % per count above the resting 102) and steer_raw (unit unknown) need checking on the car.
static const Signal kMazdaNc[] = {
    {"rpm", 0x201, 0, 2, false, 1, 4, 0, 0},
    {"speed_kmh", 0x201, 4, 2, false, 1, 100, -100000, 1},
    {"pedal_pct", 0x201, 6, 1, false, 1, 2, 0, 1},
    {"throttle_pct", 0x215, 6, 1, false, 100, 255, 0, 1},
    {"brake_pct", 0x085, 0, 2, false, 1, 5, -20400, 1, true, 0, 100000},
    {"steer_raw", 0x081, 2, 2, true, 1, 1, 0, 0},
    {"wheel_fl_kmh", 0x4B0, 0, 2, false, 1, 100, -100000, 1},
    {"wheel_fr_kmh", 0x4B0, 2, 2, false, 1, 100, -100000, 1},
    {"wheel_rl_kmh", 0x4B0, 4, 2, false, 1, 100, -100000, 1},
    {"wheel_rr_kmh", 0x4B0, 6, 2, false, 1, 100, -100000, 1},
    {"load_pct", 0x240, 0, 1, false, 100, 255, 0, 1},
    {"coolant_c", 0x240, 1, 1, false, 1, 1, -40000, 0},
    {"intake_c", 0x240, 4, 1, false, 1, 1, -40000, 0},
};

const Profile kProfiles[] = {
    {"mazda-nc", "Mazda MX-5 / Roadster NC", 500000, kMazdaNc, sizeof(kMazdaNc) / sizeof(kMazdaNc[0])},
};
const size_t kProfileCount = sizeof(kProfiles) / sizeof(kProfiles[0]);

const Profile* findProfile(const char* name) {
  for (size_t i = 0; i < kProfileCount; i++) {
    if (strcmp(kProfiles[i].name, name) == 0) return &kProfiles[i];
  }
  return nullptr;
}

bool profileWants(const Profile& p, uint32_t id) {
  for (size_t i = 0; i < p.count; i++) {
    if (p.signals[i].id == id) return true;
  }
  return false;
}

void Decoder::onFrame(const CanFrame& f, uint32_t nowMs) {
  if (f.ext) return;
  for (size_t i = 0; i < profile_.count && i < kMaxSignals; i++) {
    const Signal& s = profile_.signals[i];
    if (s.id != f.id || s.pos + s.bytes > f.len) continue;
    int32_t raw = f.data[s.pos];
    if (s.bytes == 2) {
      raw = raw << 8 | f.data[s.pos + 1];
      if (s.isSigned) raw = static_cast<int16_t>(raw);
    } else if (s.isSigned) {
      raw = static_cast<int8_t>(raw);
    }
    values_[i] = {raw, nowMs, true};
  }
}

int64_t Decoder::milli(size_t i) const {
  const Signal& s = profile_.signals[i];
  int64_t v = static_cast<int64_t>(values_[i].raw) * 1000 * s.mul / s.div + s.offsetMilli;
  if (s.clamp) {
    if (v < s.minMilli) v = s.minMilli;
    if (v > s.maxMilli) v = s.maxMilli;
  }
  return v;
}

bool Decoder::fresh(uint32_t nowMs) const {
  for (size_t i = 0; i < profile_.count && i < kMaxSignals; i++) {
    if (values_[i].have && nowMs - values_[i].atMs <= kStaleMs) return true;
  }
  return false;
}

bool Decoder::valueMilli(const char* key, uint32_t nowMs, int64_t& out) const {
  for (size_t i = 0; i < profile_.count && i < kMaxSignals; i++) {
    if (strcmp(profile_.signals[i].key, key) != 0) continue;
    if (!values_[i].have || nowMs - values_[i].atMs > kStaleMs) return false;
    out = milli(i);
    return true;
  }
  return false;
}

size_t Decoder::toJson(uint32_t nowMs, uint32_t seq, int battMv, char* buf, size_t size) const {
  int w = snprintf(buf, size, "{\"type\":\"obd\",\"seq\":%lu,\"proto\":\"can11/%lu\",\"car\":\"%s\"",
                   static_cast<unsigned long>(seq), static_cast<unsigned long>(profile_.bitrate / 1000),
                   profile_.name);
  if (w <= 0 || static_cast<size_t>(w) >= size) return 0;
  size_t n = w;
  for (size_t i = 0; i < profile_.count && i < kMaxSignals; i++) {
    if (!values_[i].have || nowMs - values_[i].atMs > kStaleMs) continue;
    w = snprintf(buf + n, size - n, ",\"%s\":", profile_.signals[i].key);
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, milli(i), profile_.signals[i].decimals);
    if (!n) return 0;
  }
  if (battMv >= 0) {
    w = snprintf(buf + n, size - n, ",\"batt_v\":");
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, battMv, 1);
    if (!n) return 0;
  }
  if (n + 2 > size) return 0;
  buf[n++] = '}';
  buf[n] = '\0';
  return n;
}

}  // namespace obd
