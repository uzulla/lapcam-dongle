// Values a car broadcasts on its CAN bus by itself (no request needed), described per car as a
// table: which frame, which bytes, how to scale. Reading them needs no transmission at all, and
// they come far more often than OBD-II polling can ask (100 times a second on the cars below).
// A profile may add values the car does not broadcast, asked for one at a time from one ECU
// (`polls`); only then does the dongle transmit while following a profile. A profile may also be
// polls only: for cars whose diagnostic socket carries no broadcast frames at all (a gateway
// sits in between, as in the VW group's cars), everything has to be asked for.
// No I/O here; unit-tested on the host.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "fuel.h"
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

// A value that has to be asked for: OBD-II service 01 (`id` = PID) or the manufacturer's
// service 22 (`id` = data identifier). The answer must fit in one frame.
struct Poll {
  const char* key;
  uint8_t service;     // 0x01 or 0x22
  uint16_t id;
  uint8_t bytes;       // 1 or 2 (big-endian, unsigned)
  int32_t mul, div;
  int32_t offsetMilli;
  uint8_t decimals;
  uint16_t periodMs;   // how often to ask
  // Optional: the same reading again under this name, stretched so that zeroMilli becomes 0 and
  // fullMilli becomes 100 (and kept within 0-100). For a pedal sensor that does not use the
  // whole range.
  const char* scaledKey = nullptr;
  int32_t zeroMilli = 0, fullMilli = 0;
};

struct Profile {
  const char* name;    // what `car-set` takes
  const char* title;
  uint32_t bitrate;
  const Signal* signals;
  size_t count;
  // Optional. Requests go to `reqId`, answers come from `respId` (11-bit ids).
  const Poll* polls = nullptr;
  size_t pollCount = 0;
  uint32_t reqId = 0, respId = 0;
  // Optional, for working out the air (and from it the fuel) from the manifold pressure when
  // the ECU gives no air flow: the engine's displacement and how well it fills (percent).
  uint16_t displacementMl = 0;
  uint8_t fillPct = 0;
};

extern const Profile kProfiles[];
extern const size_t kProfileCount;
const Profile* findProfile(const char* name);

// True if a frame with this id carries one of the profile's signals, or an answer to its polls.
bool profileWants(const Profile& p, uint32_t id);

class Decoder {
 public:
  // A value that has not been seen for this long is left out of the JSON.
  static constexpr uint32_t kStaleMs = 500;
  static constexpr size_t kMaxSignals = 32;
  // The same for polled values, and how long an answer may take.
  static constexpr uint32_t kPollStaleMs = 1500;
  static constexpr uint32_t kPollTimeoutMs = 100;
  // A poll the ECU refuses (or does not answer) is asked again only after this.
  static constexpr uint32_t kPollBackoffMs = 5000;
  static constexpr size_t kMaxPolls = 12;

  explicit Decoder(const Profile& p) : profile_(p) {}
  void onFrame(const CanFrame& f, uint32_t nowMs);
  // True if at least one broadcast value is fresh (the car is awake, and the bitrate is right).
  bool fresh(uint32_t nowMs) const;
  // True if at least one polled value is fresh (the ECU is answering).
  bool answering(uint32_t nowMs) const;
  // Polls: true and fills `out` when a request should be sent now. For a profile with broadcast
  // values, call only while fresh().
  bool nextRequest(uint32_t nowMs, CanFrame& out);
  void onTxFailed(uint32_t nowMs);
  bool valueMilli(const char* key, uint32_t nowMs, int64_t& out) const;
  // Fuel flow in thousandths of L/h as it is right now (not smoothed), from the first of these
  // that gives more than nothing; `src` says which:
  //   "maf": maf_gps and lambda
  //   "ecu": the ECU's own figure (a poll named fuel_lph_ecu)
  //   "map": an estimate from map_kpa, rpm, intake_c and lambda (needs the profile's displacement)
  // If all that are there read zero, the flow is zero (from the first of them).
  // False when the profile has no such values or they are not fresh.
  bool fuelFlowMilli(uint32_t nowMs, int64_t& out, const char** src = nullptr) const;
  // {"type":"obd","seq":..,"proto":"can11/500","car":"mazda-nc","rpm":3250,...}
  // With a fuel flow: "fuel_lph" as it is right now, or, given a meter, "fuel_lph_raw" as it is
  // right now and the meter's smoothed "fuel_lph", totals and fuel economy. "fuel_src" says
  // where the flow comes from (see fuelFlowMilli).
  // Returns the length, or 0 if the buffer is too small.
  size_t toJson(uint32_t nowMs, uint32_t seq, int battMv, char* buf, size_t size,
                const FuelMeter* meter = nullptr) const;

 private:
  struct Value {
    int32_t raw;
    uint32_t atMs;
    bool have;
  };
  struct PollState {
    int32_t raw;
    uint32_t atMs;
    bool have;
    uint32_t dueMs;
    bool started;
    uint8_t misses;
  };
  int64_t milli(size_t i) const;
  int64_t pollMilli(size_t i) const;
  int64_t scaledMilli(size_t i) const;
  bool pollFresh(size_t i, uint32_t nowMs) const;
  void pollDone(uint32_t nowMs, bool answered);
  const Profile& profile_;
  Value values_[kMaxSignals] = {};
  PollState polls_[kMaxPolls] = {};
  int waiting_ = -1;         // poll whose answer is awaited
  uint32_t deadline_ = 0;
};

}  // namespace obd
