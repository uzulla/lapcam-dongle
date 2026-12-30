#include "obd.h"

#include <stdio.h>
#include <string.h>

namespace obd {

// SAE J1979 service 01. value = raw * mul / div + offset.
const PidDef kPids[] = {
    {0x0C, 2, Tier::Fast, "rpm", 1, 4, 0, 0},
    {0x11, 1, Tier::Fast, "throttle_pct", 100, 255, 0, 1},   // throttle valve
    {0x49, 1, Tier::Fast, "pedal_pct", 100, 255, 0, 1},      // accelerator pedal position D
    {0x0D, 1, Tier::Medium, "speed_kmh", 1, 1, 0, 0},
    {0x04, 1, Tier::Medium, "load_pct", 100, 255, 0, 1},
    {0x0B, 1, Tier::Medium, "map_kpa", 1, 1, 0, 0},
    {0x05, 1, Tier::Slow, "coolant_c", 1, 1, -40, 0},
    {0x0F, 1, Tier::Slow, "intake_c", 1, 1, -40, 0},
    {0x5C, 1, Tier::Slow, "oil_c", 1, 1, -40, 0},
    {0x0E, 1, Tier::Slow, "timing_deg", 1, 2, -64, 1},
    {0x10, 2, Tier::Slow, "maf_gps", 1, 100, 0, 2},
    {0x2F, 1, Tier::Slow, "fuel_pct", 100, 255, 0, 1},
    {0x33, 1, Tier::Slow, "baro_kpa", 1, 1, 0, 0},
    {0x42, 2, Tier::Slow, "ecu_v", 1, 1000, 0, 2},
    {0x46, 1, Tier::Slow, "ambient_c", 1, 1, -40, 0},
};
const size_t kPidCount = sizeof(kPids) / sizeof(kPids[0]);

static constexpr uint32_t kFunctional11 = 0x7DF;
static constexpr uint32_t kFunctional29 = 0x18DB33F1;

bool parseResponse(const CanFrame& f, bool ext, Response& out) {
  if (f.ext != ext) return false;
  if (ext) {
    if ((f.id & 0x1FFFFF00) != 0x18DAF100) return false;
  } else if (f.id < 0x7E8 || f.id > 0x7EF) {
    return false;
  }
  if (f.len < 3) return false;
  // Single frame only: high nibble 0, low nibble = number of bytes that follow.
  const uint8_t n = f.data[0];
  if (n < 2 || n > 7 || n > f.len - 1) return false;
  out = {};
  out.id = f.id;
  if (f.data[1] == 0x7F) {
    if (n < 3 || f.data[2] != 0x01) return false;
    out.negative = true;
    out.nrc = f.data[3];
    return true;
  }
  if (f.data[1] != 0x41) return false;
  out.pid = f.data[2];
  out.dataLen = n - 2;
  memcpy(out.data, &f.data[3], out.dataLen);
  return true;
}

uint32_t requestIdFor(uint32_t responseId, bool ext) {
  if (!ext) return responseId - 8;
  return 0x18DA00F1 | ((responseId & 0xFF) << 8);
}

CanFrame buildRequest(uint8_t pid, bool ext, uint32_t id) {
  CanFrame f = {};
  f.ext = ext;
  f.id = id ? id : (ext ? kFunctional29 : kFunctional11);
  f.len = 8;
  f.data[0] = 0x02;
  f.data[1] = 0x01;
  f.data[2] = pid;
  return f;
}

// ---------------------------------------------------------------------------

void Engine::start() {
  phase_ = Phase::Probe;
  ext_ = false;
  waiting_ = false;
  cycleDone_ = false;
  respId_ = reqId_ = 0;
  timeouts_ = 0;
  memset(sup_, 0, sizeof(sup_));
  memset(values_, 0, sizeof(values_));
  nFast_ = nOther_[0] = nOther_[1] = 0;
}

void Engine::stop() {
  phase_ = Phase::Stopped;
  waiting_ = false;
  cycleDone_ = false;
  respId_ = 0;
  memset(values_, 0, sizeof(values_));
}

bool Engine::supported(uint8_t pid) const {
  if (pid < 1 || pid > 0x60) return false;
  return sup_[(pid - 1) / 8] & (0x80 >> ((pid - 1) % 8));
}

// `bits` is the answer to PID `base` (0x00, 0x20, 0x40): which of base+1 .. base+0x20 exist.
void Engine::setMask(uint8_t base, const uint8_t* bits) { memcpy(&sup_[base / 8], bits, 4); }

bool Engine::nextTx(uint32_t nowMs, CanFrame& out) {
  if (waiting_) return false;
  switch (phase_) {
    case Phase::Stopped:
      return false;
    case Phase::Probe:
      reqPid_ = 0x00;
      out = buildRequest(reqPid_, ext_, 0);
      deadline_ = nowMs + kProbeWindowMs;
      break;
    case Phase::Discover:
      reqPid_ = discoverBase_;
      out = buildRequest(reqPid_, ext_, reqId_);
      deadline_ = nowMs + kTimeoutMs;
      break;
    case Phase::Run: {
      if (pos_ < nFast_) {
        reqIndex_ = fast_[pos_];
      } else {
        // Three Medium, then one Slow; whichever tier is empty gives its turn to the other.
        int t = cycles_ % 4 == 3 ? 1 : 0;
        if (!nOther_[t]) t ^= 1;
        reqIndex_ = other_[t][otherPos_[t]];
        otherPos_[t] = (otherPos_[t] + 1) % nOther_[t];
      }
      reqPid_ = kPids[reqIndex_].pid;
      out = buildRequest(reqPid_, ext_, reqId_);
      deadline_ = nowMs + kTimeoutMs;
      break;
    }
  }
  waiting_ = true;
  return true;
}

void Engine::afterProbe() {
  reqId_ = requestIdFor(respId_, ext_);
  setMask(0x00, probeMask_);
  discoverBase_ = 0x00;
  nextDiscover();
}

// Ask for the next range (0x20, 0x40) only if the previous one says it exists.
void Engine::nextDiscover() {
  if (discoverBase_ < 0x40 && supported(discoverBase_ + 0x20)) {
    discoverBase_ += 0x20;
    phase_ = Phase::Discover;
  } else {
    enterRun();
  }
}

void Engine::enterRun() {
  nFast_ = nOther_[0] = nOther_[1] = 0;
  for (size_t i = 0; i < kPidCount; i++) {
    if (!supported(kPids[i].pid)) continue;
    if (kPids[i].tier == Tier::Fast) {
      fast_[nFast_++] = i;
    } else {
      const int t = kPids[i].tier == Tier::Medium ? 0 : 1;
      other_[t][nOther_[t]++] = i;
    }
  }
  // An ECU that claims to have none of them: ask for the RPM anyway, to notice when it goes away.
  if (!nFast_ && !nOther_[0] && !nOther_[1]) fast_[nFast_++] = 0;
  pos_ = 0;
  otherPos_[0] = otherPos_[1] = 0;
  cycles_ = 0;
  timeouts_ = 0;
  phase_ = Phase::Run;
}

// A Run request has been answered or given up on: move to the next one.
void Engine::requestDone() {
  const uint8_t perCycle = nFast_ + ((nOther_[0] || nOther_[1]) ? 1 : 0);
  if (++pos_ >= perCycle) {
    pos_ = 0;
    cycles_++;
    cycleDone_ = true;
  }
}

void Engine::tick(uint32_t nowMs) {
  if (!waiting_ || static_cast<int32_t>(nowMs - deadline_) < 0) return;
  waiting_ = false;
  switch (phase_) {
    case Phase::Probe:
      if (respId_) {
        afterProbe();
      } else if (!ext_) {
        ext_ = true;  // nobody answered on 11-bit ids: try 29-bit
      } else {
        stop();
      }
      break;
    case Phase::Discover:
      nextDiscover();  // no answer: treat that range as absent
      break;
    case Phase::Run:
      timeoutsTotal_++;
      if (++timeouts_ >= kMaxTimeouts) {
        stop();
      } else {
        requestDone();
      }
      break;
    case Phase::Stopped:
      break;
  }
}

void Engine::onTxFailed(uint32_t nowMs) {
  if (!waiting_) return;
  if (phase_ == Phase::Probe) {
    stop();  // nothing acknowledged the frame: no bus, or the wrong bitrate
    return;
  }
  deadline_ = nowMs;  // counts as a timeout
  tick(nowMs);
}

void Engine::onRx(const CanFrame& f, uint32_t nowMs) {
  if (!waiting_) return;
  Response r;
  if (!parseResponse(f, ext_, r)) return;
  switch (phase_) {
    case Phase::Probe:
      // Several ECUs may answer; keep the lowest id (the engine ECU by convention) and wait out
      // the window so the others' answers are not mistaken for answers to the next request.
      if (r.negative || r.pid != 0x00 || r.dataLen < 4) return;
      if (!respId_ || r.id < respId_) {
        respId_ = r.id;
        memcpy(probeMask_, r.data, 4);
      }
      return;
    case Phase::Discover:
      if (r.id != respId_) return;
      if (r.negative) {
        if (r.nrc == 0x78) return;  // "response pending": keep waiting
      } else if (r.pid != reqPid_ || r.dataLen < 4) {
        return;
      } else {
        setMask(reqPid_, r.data);
      }
      waiting_ = false;
      responses_++;
      nextDiscover();
      return;
    case Phase::Run: {
      if (r.id != respId_) return;
      const PidDef& def = kPids[reqIndex_];
      if (r.negative) {
        if (r.nrc == 0x78) return;
        // The ECU refuses this PID after all. It keeps its place in the cycle; the answer still
        // shows the ECU is alive.
      } else if (r.pid != reqPid_ || r.dataLen < def.bytes) {
        return;
      } else {
        Value& v = values_[reqIndex_];
        v.raw = def.bytes == 2 ? (r.data[0] << 8 | r.data[1]) : r.data[0];
        v.atMs = nowMs;
        v.have = true;
      }
      waiting_ = false;
      timeouts_ = 0;
      responses_++;
      requestDone();
      return;
    }
    case Phase::Stopped:
      return;
  }
}

bool Engine::takeCycle() {
  const bool done = cycleDone_;
  cycleDone_ = false;
  return done;
}

static int64_t toMilli(const PidDef& d, uint16_t raw) {
  return static_cast<int64_t>(raw) * 1000 * d.mul / d.div + static_cast<int64_t>(d.offset) * 1000;
}

bool Engine::valueMilli(uint8_t pid, uint32_t nowMs, int64_t& out) const {
  for (size_t i = 0; i < kPidCount; i++) {
    if (kPids[i].pid != pid) continue;
    const Value& v = values_[i];
    if (!v.have || nowMs - v.atMs > kStaleMs) return false;
    out = toMilli(kPids[i], v.raw);
    return true;
  }
  return false;
}

// Appends `milli` / 1000 rounded to `decimals` places. Returns the new length, or 0 if it does not fit.
static size_t appendFixed(char* buf, size_t size, size_t n, int64_t milli, int decimals) {
  int64_t scale = 1;
  for (int i = decimals; i < 3; i++) scale *= 10;
  int64_t r = (milli >= 0 ? milli + scale / 2 : milli - scale / 2) / scale;
  const bool neg = r < 0;
  if (neg) r = -r;
  int64_t unit = 1;
  for (int i = 0; i < decimals; i++) unit *= 10;
  int w;
  if (decimals) {
    w = snprintf(buf + n, size - n, "%s%lld.%0*lld", neg ? "-" : "", static_cast<long long>(r / unit),
                 decimals, static_cast<long long>(r % unit));
  } else {
    w = snprintf(buf + n, size - n, "%s%lld", neg ? "-" : "", static_cast<long long>(r));
  }
  return w > 0 && static_cast<size_t>(w) < size - n ? n + w : 0;
}

size_t Engine::toJson(uint32_t nowMs, uint32_t seq, uint32_t bitrate, int battMv, char* buf,
                      size_t size) const {
  int w = snprintf(buf, size, "{\"type\":\"obd\",\"seq\":%lu,\"proto\":\"can%d/%lu\",\"ecu\":\"%lX\"",
                   static_cast<unsigned long>(seq), ext_ ? 29 : 11,
                   static_cast<unsigned long>(bitrate / 1000), static_cast<unsigned long>(respId_));
  if (w <= 0 || static_cast<size_t>(w) >= size) return 0;
  size_t n = w;
  for (size_t i = 0; i < kPidCount; i++) {
    const Value& v = values_[i];
    if (!v.have || nowMs - v.atMs > kStaleMs) continue;
    w = snprintf(buf + n, size - n, ",\"%s\":", kPids[i].key);
    if (w <= 0 || static_cast<size_t>(w) >= size - n) return 0;
    n = appendFixed(buf, size, n + w, toMilli(kPids[i], v.raw), kPids[i].decimals);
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
