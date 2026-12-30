// OBD-II over CAN (ISO 15765-4), service 01 (current data): which PIDs to ask for, in what order,
// how to read the answers, and the JSON that goes out. No I/O and no ESP-IDF here: the caller
// moves CAN frames and tells the time, so all of this is unit-tested on the host.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace obd {

struct CanFrame {
  uint32_t id;
  bool ext;         // 29-bit identifier
  uint8_t len;      // data bytes (requests are always 8)
  uint8_t data[8];
};

// One service 01 answer in a single frame (every PID used here fits in one).
struct Response {
  uint32_t id;       // CAN id it came from
  bool negative;     // 7F 01 <nrc>
  uint8_t nrc;
  uint8_t pid;
  uint8_t dataLen;   // bytes after the PID
  uint8_t data[5];
};

// False if `f` is not a service 01 answer from an ECU in the format given by `ext`
// (11-bit: 7E8-7EF, 29-bit: 18DAF1xx).
bool parseResponse(const CanFrame& f, bool ext, Response& out);

// The id an ECU listens on, from the id it answers with (7E8 -> 7E0, 18DAF110 -> 18DA10F1).
uint32_t requestIdFor(uint32_t responseId, bool ext);

// Request for one PID, padded to 8 bytes. `id` 0 = functional (all ECUs: 7DF / 18DB33F1).
CanFrame buildRequest(uint8_t pid, bool ext, uint32_t id);

// Appends `milli` / 1000 rounded to `decimals` places at buf[n]. Returns the new length, or 0 if it
// does not fit in `size`.
size_t appendFixed(char* buf, size_t size, size_t n, int64_t milli, int decimals);

// How often a PID is asked for. Each cycle asks for every Fast PID and one of the others
// (three Medium, then one Slow, and so on).
enum class Tier : uint8_t { Fast, Medium, Slow };

struct PidDef {
  uint8_t pid;
  uint8_t bytes;      // 1 or 2 (A, or 256A+B)
  Tier tier;
  const char* key;    // JSON member
  int32_t mul, div;   // value = raw * mul / div + offset
  int32_t offset;
  uint8_t decimals;   // in the JSON
};

extern const PidDef kPids[];
extern const size_t kPidCount;

// The poller: finds an ECU, learns which PIDs it has, then asks for them in turn. Driven by the
// caller:
//
//   engine.start();
//   loop:
//     engine.tick(now);                       // handles timeouts
//     if (engine.nextTx(now, frame)) send it; // if sending fails: engine.onTxFailed(now)
//     for each received frame: engine.onRx(frame, now);
//     if (engine.takeCycle()) send engine.toJson(...);
//     if (engine.stopped()) back off, then start() again (possibly at another bitrate)
class Engine {
 public:
  // An answer has to arrive within this (ISO 15765-4 gives the ECU 50 ms).
  static constexpr uint32_t kTimeoutMs = 150;
  // After the first request to all ECUs, wait this long so that every one of them has answered.
  static constexpr uint32_t kProbeWindowMs = 150;
  // This many requests in a row without an answer = the ECU is gone (ignition off).
  static constexpr uint8_t kMaxTimeouts = 8;
  // A value older than this is left out of the JSON.
  static constexpr uint32_t kStaleMs = 20000;

  void start();
  void tick(uint32_t nowMs);
  bool nextTx(uint32_t nowMs, CanFrame& out);
  void onTxFailed(uint32_t nowMs);
  void onRx(const CanFrame& f, uint32_t nowMs);

  bool stopped() const { return phase_ == Phase::Stopped; }
  bool running() const { return phase_ == Phase::Run; }
  // True while a request is out; deadlineMs() is then when tick() will give up on it.
  bool waiting() const { return waiting_; }
  uint32_t deadlineMs() const { return deadline_; }
  // True once after each completed cycle (time to send the JSON).
  bool takeCycle();

  bool ext() const { return ext_; }
  uint32_t ecuId() const { return respId_; }  // 0 until an ECU has answered
  bool supported(uint8_t pid) const;
  // PIDs 0x01-0x60 the ECU says it has: bit 7 of byte 0 = PID 0x01.
  const uint8_t* supportMask() const { return sup_; }
  uint32_t responses() const { return responses_; }
  uint32_t timeouts() const { return timeoutsTotal_; }

  // Latest value of a PID in thousandths (rpm 3250 -> 3250000). False if unknown or stale.
  bool valueMilli(uint8_t pid, uint32_t nowMs, int64_t& out) const;

  // {"type":"obd","seq":..,"proto":"can11/500","ecu":"7E8","rpm":3250,"throttle_pct":45.1,...}
  // Only PIDs with a fresh value appear. `battMv` < 0 leaves out "batt_v".
  // Returns the length, or 0 if the buffer is too small.
  size_t toJson(uint32_t nowMs, uint32_t seq, uint32_t bitrate, int battMv, char* buf, size_t size) const;

 private:
  enum class Phase : uint8_t { Stopped, Probe, Discover, Run };
  struct Value {
    uint16_t raw;
    uint32_t atMs;
    bool have;
  };
  static constexpr size_t kMaxPids = 24;

  void setMask(uint8_t base, const uint8_t* bits);
  void afterProbe();
  void nextDiscover();
  void enterRun();
  void advance();
  void stop();
  void requestDone();

  Phase phase_ = Phase::Stopped;
  bool ext_ = false;
  bool waiting_ = false;
  bool cycleDone_ = false;
  uint8_t reqPid_ = 0;
  uint32_t deadline_ = 0;
  uint32_t respId_ = 0, reqId_ = 0;
  uint8_t probeMask_[4] = {};
  uint8_t sup_[12] = {};       // PIDs 0x01-0x60, bit 7 of byte 0 = PID 0x01
  uint8_t discoverBase_ = 0;
  uint8_t timeouts_ = 0;
  uint32_t responses_ = 0, timeoutsTotal_ = 0;

  // Indexes into kPids of the PIDs this ECU has, by tier.
  uint8_t fast_[kMaxPids], other_[2][kMaxPids];
  uint8_t nFast_ = 0, nOther_[2] = {};
  uint8_t pos_ = 0;            // position in the current cycle
  uint8_t otherPos_[2] = {};
  uint8_t cycles_ = 0;
  int8_t reqIndex_ = -1;       // kPids index of the request that is out
  Value values_[kMaxPids] = {};
};

}  // namespace obd
