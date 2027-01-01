#include "signals.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace obd {

// Mazda MX-5 / Roadster NC (2005-2015), HS-CAN on the OBD-II connector, 500 kbit/s.
// From the community database for RaceChrono:
//   https://github.com/timurrrr/RaceChronoDiyBleDevice/blob/master/can_db/mazda_mx5_nc.md
// Only what lapcam uses. The same source also has the throttle valve (0x215), brake pressure
// (0x085), steering angle (0x081) and wheel speeds (0x4B0); the brake and steering frames exist
// only on cars with DSC. pedal_pct needs checking on the car: the source gives both "/2" and
// "*2" (/2 matches its "0.5 % steps").
static const Signal kMazdaNc[] = {
    {"rpm", 0x201, 0, 2, false, 1, 4, 0, 0},
    {"speed_kmh", 0x201, 4, 2, false, 1, 100, -100000, 1},
    {"pedal_pct", 0x201, 6, 1, false, 1, 2, 0, 1},
    {"load_pct", 0x240, 0, 1, false, 100, 255, 0, 1},
    {"coolant_c", 0x240, 1, 1, false, 1, 1, -40000, 0},
    {"intake_c", 0x240, 4, 1, false, 1, 1, -40000, 0},
};

// Not broadcast, so asked from the engine ECU (7E0 / 7E8). From the community PID list
// "NC_MX5_OBD_PIDS_REV_160602A" (and the Torque "Mazda MX5 NC" set for the pulse width).
// With maf_gps and lambda, the decoder adds fuel_lph (see Decoder::fuelFlowMilli).
static const Poll kMazdaNcPolls[] = {
    {"inj_ms", 0x22, 0x1410, 2, 8, 1000, 0, 2, 100},   // injector pulse width, 0.008 ms per count
    {"maf_gps", 0x01, 0x10, 2, 1, 100, 0, 2, 100},     // mass air flow
    {"lambda", 0x01, 0x34, 2, 1, 32768, 0, 3, 200},    // actual equivalence ratio (wide-band sensor)
};

// Five-speed manual: 3.136 / 1.888 / 1.330 / 1.000 / 0.814, final drive 4.100 (the maker's
// figures for the NCEC 5MT). Tyres 205/50R16 (205/45R17 is within 1 %).
static const uint16_t kMazdaNc5mtGears[] = {12858, 7741, 5453, 4100, 3337};

// VW Golf 7 / 7.5 GTI (MQB, EA888 gen 3, 2013-2020). The diagnostic socket sits behind the
// gateway (J533) and carries none of the car's own frames, so nothing can be listened to:
// everything is asked from the engine ECU (7E0 / 7E8), with standard OBD-II PIDs (service 01)
// whose scaling the standard fixes. Which of them this ECU answers is not checked on a car; one
// it refuses is simply left out (and asked again only now and then).
//  - pedal_pct is made from PID 49 ("accelerator pedal position D"), which on this car reads
//    14.9 % released and 80 % floored (seen on a Golf 7.5 GTI): 15 and below is 0, 80 is 100.
//    The reading itself is pedal_raw_pct. PID 5A (relative pedal position) is no use on this
//    car: pedal_pct from it stayed at zero.
//  - fuel_lph is worked out from maf_gps and lambda. fuel_lph_ecu is PID 5E, the ECU's own fuel
//    rate; it is still asked for and shown, but on this car nothing came of it, so it is used
//    only when there is no air flow. Without either, the air is estimated from map_kpa, rpm and
//    intake_c (speed-density, 1984 cc filling to 90 %): rough, and marked "fuel_src":"map".
//  - map_kpa is the absolute manifold pressure (the PID tops out at 255) and baro_kpa the air
//    pressure; the decoder adds boost_kpa, the one minus the other (negative off boost).
// The periods ask for about 75 answers a second, about what one ECU gives; when it is slower,
// the values wait their turn (the one overdue the longest goes first).
static const Poll kVwGolf7GtiPolls[] = {
    {"rpm", 0x01, 0x0C, 2, 1, 4, 0, 0, 50},
    {"pedal_raw_pct", 0x01, 0x49, 1, 100, 255, 0, 1, 50, "pedal_pct", 15000, 80000},
    {"throttle_pct", 0x01, 0x11, 1, 100, 255, 0, 1, 200},
    {"speed_kmh", 0x01, 0x0D, 1, 1, 1, 0, 0, 200},
    {"map_kpa", 0x01, 0x0B, 1, 1, 1, 0, 0, 100},
    {"maf_gps", 0x01, 0x10, 2, 1, 100, 0, 2, 100},
    {"lambda", 0x01, 0x34, 2, 1, 32768, 0, 3, 200},
    {"fuel_lph_ecu", 0x01, 0x5E, 2, 1, 20, 0, 2, 500},
    {"coolant_c", 0x01, 0x05, 1, 1, 1, -40000, 0, 1000},
    {"oil_c", 0x01, 0x5C, 1, 1, 1, -40000, 0, 2000},
    {"intake_c", 0x01, 0x0F, 1, 1, 1, -40000, 0, 1000},
    {"baro_kpa", 0x01, 0x33, 1, 1, 1, 0, 0, 2000},
};

// Six-speed DSG (DQ250): 2.923 / 1.791 / 1.142 / 0.777 / 0.800 / 0.638, final drive 4.769 for
// first to fourth and 3.444 for fifth and sixth (the maker's figures for the Golf 7 GTI).
// Tyres 225/45R17 or 225/40R18 (the same to within 1 %).
static const uint16_t kVwGolf7Gti6dsgGears[] = {13940, 8541, 5446, 3706, 2755, 2197};

const Profile kProfiles[] = {
    {"mazda-nc", "Mazda MX-5 / Roadster NC", 500000, kMazdaNc, sizeof(kMazdaNc) / sizeof(kMazdaNc[0]),
     kMazdaNcPolls, sizeof(kMazdaNcPolls) / sizeof(kMazdaNcPolls[0]), 0x7E0, 0x7E8, 0, 0,
     kMazdaNc5mtGears, sizeof(kMazdaNc5mtGears) / sizeof(kMazdaNc5mtGears[0]), 1870},
    {"vw-golf7-gti", "VW Golf 7 / 7.5 GTI (MQB)", 500000, nullptr, 0,
     kVwGolf7GtiPolls, sizeof(kVwGolf7GtiPolls) / sizeof(kVwGolf7GtiPolls[0]), 0x7E0, 0x7E8, 1984, 90,
     kVwGolf7Gti6dsgGears, sizeof(kVwGolf7Gti6dsgGears) / sizeof(kVwGolf7Gti6dsgGears[0]), 1940},
};
const size_t kProfileCount = sizeof(kProfiles) / sizeof(kProfiles[0]);

const Profile* findProfile(const char* name) {
  for (size_t i = 0; i < kProfileCount; i++) {
    if (strcmp(kProfiles[i].name, name) == 0) return &kProfiles[i];
  }
  return nullptr;
}

bool profileWants(const Profile& p, uint32_t id) {
  if (p.pollCount && id == p.respId) return true;
  for (size_t i = 0; i < p.count; i++) {
    if (p.signals[i].id == id) return true;
  }
  return false;
}

int gearFor(const Profile& p, int64_t rpmMilli, int64_t kmhMilli) {
  if (!p.gearCount || !p.tyreMm) return 0;
  if (kmhMilli < Decoder::kGearMinKmhMilli || rpmMilli < Decoder::kGearMinRpmMilli) return 0;
  // Engine turns per wheel turn, in thousandths: rpm / (metres a minute / metres a turn).
  const int64_t ratio = rpmMilli * p.tyreMm * 60 / (kmhMilli * 1000);
  for (size_t i = 0; i < p.gearCount; i++) {
    const int64_t r = p.gearsMilli[i];
    int64_t up = i > 0 ? (p.gearsMilli[i - 1] - r) * 2 / 5 : -1;
    int64_t down = i + 1 < p.gearCount ? (r - p.gearsMilli[i + 1]) * 2 / 5 : -1;
    // Top gear has one neighbour: as much room on the open side as towards it. Above first
    // gear there is a quarter: that is the clutch slipping a little, or a speed reading that
    // is coarse and late while the car gathers speed (the Golf's is in whole km/h, 5 a second).
    if (down < 0) down = up < 0 ? r / 10 : up;
    if (up < 0) up = r / 4;
    if (ratio >= r - down && ratio <= r + up) return i + 1;
  }
  return 0;
}

void Decoder::updateGear(uint32_t nowMs) {
  int64_t rpm, kmh;
  const int now = valueMilli("rpm", nowMs, rpm) && valueMilli("speed_kmh", nowMs, kmh)
                      ? gearFor(profile_, rpm, kmh) : 0;
  if (now != gearSeen_) {
    gearSeen_ = now;
    gearSeenMs_ = nowMs;
  }
  if (gear_ != gearSeen_ && nowMs - gearSeenMs_ >= kGearSettleMs) gear_ = gearSeen_;
}

void Decoder::onFrame(const CanFrame& f, uint32_t nowMs) {
  if (f.ext) return;
  if (waiting_ >= 0 && f.id == profile_.respId && f.len >= 4) {
    // Single frame: [length][service + 0x40][id ...][value ...], or [03][7F][service][reason].
    const Poll& p = profile_.polls[waiting_];
    const uint8_t n = f.data[0];
    const uint8_t idLen = p.service == 0x22 ? 2 : 1;
    if (n >= 3 && n <= 7 && n < f.len && f.data[1] == 0x7F && f.data[2] == p.service) {
      if (f.data[3] != 0x78) pollDone(nowMs, false);  // 0x78 = "wait, still working on it"
    } else if (n >= 1 + idLen + p.bytes && n <= 7 && n < f.len && f.data[1] == p.service + 0x40 &&
               (idLen == 2 ? (f.data[2] << 8 | f.data[3]) : f.data[2]) == p.id) {
      const uint8_t* v = &f.data[1 + idLen + 1];
      PollState& st = polls_[waiting_];
      st.raw = p.bytes == 2 ? (v[0] << 8 | v[1]) : v[0];
      st.atMs = nowMs;
      st.have = true;
      pollDone(nowMs, true);
    }
    return;
  }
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

// The request that is out has been answered, refused or given up on.
void Decoder::pollDone(uint32_t nowMs, bool answered) {
  PollState& st = polls_[waiting_];
  if (answered) {
    st.misses = 0;
    st.dueMs = nowMs + profile_.polls[waiting_].periodMs;
  } else {
    // Refused or silent three times in a row: this car does not have it; ask rarely.
    if (st.misses < 3) st.misses++;
    st.dueMs = nowMs + (st.misses >= 3 ? kPollBackoffMs : profile_.polls[waiting_].periodMs);
  }
  waiting_ = -1;
}

bool Decoder::nextRequest(uint32_t nowMs, CanFrame& out) {
  if (waiting_ >= 0) {
    if (static_cast<int32_t>(nowMs - deadline_) < 0) return false;
    pollDone(nowMs, false);
  }
  // The one that has been due the longest.
  int pick = -1;
  int32_t worst = -1;
  for (size_t i = 0; i < profile_.pollCount && i < kMaxPolls; i++) {
    const int32_t late = polls_[i].started ? static_cast<int32_t>(nowMs - polls_[i].dueMs) : INT32_MAX;
    if (late >= 0 && late > worst) {
      worst = late;
      pick = i;
    }
  }
  if (pick < 0) return false;
  const Poll& p = profile_.polls[pick];
  out = {};
  out.id = profile_.reqId;
  out.len = 8;
  if (p.service == 0x22) {
    out.data[0] = 0x03;
    out.data[1] = 0x22;
    out.data[2] = p.id >> 8;
    out.data[3] = p.id & 0xFF;
  } else {
    out.data[0] = 0x02;
    out.data[1] = p.service;
    out.data[2] = p.id & 0xFF;
  }
  polls_[pick].started = true;
  waiting_ = pick;
  deadline_ = nowMs + kPollTimeoutMs;
  return true;
}

void Decoder::onTxFailed(uint32_t nowMs) {
  if (waiting_ >= 0) pollDone(nowMs, false);
}

int64_t Decoder::pollMilli(size_t i) const {
  const Poll& p = profile_.polls[i];
  return static_cast<int64_t>(polls_[i].raw) * 1000 * p.mul / p.div + p.offsetMilli;
}

int64_t Decoder::scaledMilli(size_t i) const {
  const Poll& p = profile_.polls[i];
  int64_t v = (pollMilli(i) - p.zeroMilli) * 100000 / (p.fullMilli - p.zeroMilli);
  if (v < 0) v = 0;
  if (v > 100000) v = 100000;
  return v;
}

bool Decoder::pollFresh(size_t i, uint32_t nowMs) const {
  return polls_[i].have && nowMs - polls_[i].atMs <= kPollStaleMs;
}

bool Decoder::fresh(uint32_t nowMs) const {
  for (size_t i = 0; i < profile_.count && i < kMaxSignals; i++) {
    if (values_[i].have && nowMs - values_[i].atMs <= kStaleMs) return true;
  }
  return false;
}

bool Decoder::answering(uint32_t nowMs) const {
  for (size_t i = 0; i < profile_.pollCount && i < kMaxPolls; i++) {
    if (pollFresh(i, nowMs)) return true;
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
  for (size_t i = 0; i < profile_.pollCount && i < kMaxPolls; i++) {
    const Poll& p = profile_.polls[i];
    const bool scaled = p.scaledKey && strcmp(p.scaledKey, key) == 0;
    if (!scaled && strcmp(p.key, key) != 0) continue;
    if (!pollFresh(i, nowMs)) return false;
    out = scaled ? scaledMilli(i) : pollMilli(i);
    return true;
  }
  return false;
}

// Fuel flow worked out from the air: fuel = air / (14.7 * lambda), petrol at 0.745 kg/L.
//   L/h = maf[g/s] / (14.7 * lambda) * 3600 / 745
// Without an air flow value, the air is what the cylinders take in (speed-density):
//   g/s = map[kPa] * displacement[L] * rpm / 120 * fill / (0.287 * T[K])
bool Decoder::fuelFlowMilli(uint32_t nowMs, int64_t& out, const char** src) const {
  int64_t maf = -1, lambda = -1, ecu = -1, map = -1, rpm = -1, intake = 0;
  bool haveIntake = false;
  for (size_t i = 0; i < profile_.pollCount && i < kMaxPolls; i++) {
    if (!pollFresh(i, nowMs)) continue;
    const char* key = profile_.polls[i].key;
    if (strcmp(key, "fuel_lph_ecu") == 0) ecu = pollMilli(i);
    if (strcmp(key, "maf_gps") == 0) maf = pollMilli(i);
    if (strcmp(key, "lambda") == 0) lambda = pollMilli(i);
    if (strcmp(key, "map_kpa") == 0) map = pollMilli(i);
    if (strcmp(key, "rpm") == 0) rpm = pollMilli(i);
    if (strcmp(key, "intake_c") == 0) {
      intake = pollMilli(i);
      haveIntake = true;
    }
  }
  int64_t fromMaf = -1, fromMap = -1;
  if (lambda > 0) {
    if (maf >= 0) fromMaf = maf * 7200000 / (lambda * 21903);
    if (profile_.displacementMl && map >= 0 && rpm >= 0 && haveIntake && intake > -273000) {
      const int64_t air = map * profile_.displacementMl * (rpm / 1000) * profile_.fillPct /
                          (3444 * (intake + 273000));
      fromMap = air * 7200000 / (lambda * 21903);
    }
  }
  const int64_t flows[] = {fromMaf, ecu, fromMap};
  static const char* const kNames[] = {"maf", "ecu", "map"};
  int pick = -1;
  for (int i = 0; i < 3; i++) {
    if (flows[i] > 0) {
      pick = i;
      break;
    }
    if (flows[i] == 0 && pick < 0) pick = i;
  }
  if (pick < 0) return false;
  out = flows[pick];
  if (src) *src = kNames[pick];
  return true;
}

size_t Decoder::toJson(uint32_t nowMs, uint32_t seq, int battMv, char* buf, size_t size,
                       const FuelMeter* meter) const {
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
  for (size_t i = 0; i < profile_.pollCount && i < kMaxPolls; i++) {
    if (!pollFresh(i, nowMs)) continue;
    const Poll& p = profile_.polls[i];
    w = snprintf(buf + n, size - n, ",\"%s\":", p.key);
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, pollMilli(i), p.decimals);
    if (!n) return 0;
    if (!p.scaledKey) continue;
    w = snprintf(buf + n, size - n, ",\"%s\":", p.scaledKey);
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, scaledMilli(i), 1);
    if (!n) return 0;
  }
  int64_t map, baro;
  if (valueMilli("map_kpa", nowMs, map) && valueMilli("baro_kpa", nowMs, baro)) {
    w = snprintf(buf + n, size - n, ",\"boost_kpa\":");
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, map - baro, 0);
    if (!n) return 0;
  }
  if (profile_.gearCount) {
    w = gear_ > 0 ? snprintf(buf + n, size - n, ",\"gear\":\"%d\"", gear_)
                  : snprintf(buf + n, size - n, ",\"gear\":\"N\"");
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n += w;
  }
  int64_t flow;
  const char* src = nullptr;
  if (fuelFlowMilli(nowMs, flow, &src)) {
    w = snprintf(buf + n, size - n, meter ? ",\"fuel_lph_raw\":" : ",\"fuel_lph\":");
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, flow, 2);
    if (!n) return 0;
    w = snprintf(buf + n, size - n, ",\"fuel_src\":\"%s\"", src);
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n += w;
  }
  if (meter) {
    n = meter->appendJson(buf, size, n);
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
