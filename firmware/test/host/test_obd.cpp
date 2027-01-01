// Host tests for components/obd: a fake ECU answers the Engine's requests.
#include <string.h>

#include <map>
#include <string>
#include <vector>

#include "obd.h"
#include "signals.h"
#include "unity.h"

using obd::CanFrame;
using obd::Engine;

void setUp() {}
void tearDown() {}

static CanFrame frame(uint32_t id, bool ext, std::vector<uint8_t> data) {
  CanFrame f = {};
  f.id = id;
  f.ext = ext;
  f.len = 8;
  memcpy(f.data, data.data(), data.size());
  return f;
}

// An ECU with a table of PID -> answer bytes. PIDs 0x00/0x20/0x40 are derived from the table.
struct FakeEcu {
  uint32_t respId = 0x7E8;
  bool ext = false;
  std::map<uint8_t, std::vector<uint8_t>> pids;
  bool alive = true;
  std::vector<uint8_t> asked;

  std::vector<uint8_t> mask(uint8_t base) const {
    std::vector<uint8_t> m(4, 0);
    for (const auto& [pid, _] : pids) {
      if (pid > base && pid <= base + 0x20) m[(pid - base - 1) / 8] |= 0x80 >> ((pid - base - 1) % 8);
    }
    // The last bit says "the next range exists".
    for (const auto& [pid, _] : pids) {
      if (pid > base + 0x20) m[3] |= 0x01;
    }
    return m;
  }

  // Returns true and fills `out` if this ECU answers `req`.
  bool answer(const CanFrame& req, CanFrame& out) {
    if (!alive || req.ext != ext) return false;
    const uint32_t functional = ext ? 0x18DB33F1 : 0x7DF;
    if (req.id != functional && req.id != obd::requestIdFor(respId, ext)) return false;
    if (req.data[0] != 2 || req.data[1] != 1) return false;
    const uint8_t pid = req.data[2];
    asked.push_back(pid);
    std::vector<uint8_t> body;
    if (pid % 0x20 == 0) {
      body = mask(pid);
    } else if (pids.count(pid)) {
      body = pids[pid];
    } else {
      return false;
    }
    std::vector<uint8_t> d = {static_cast<uint8_t>(2 + body.size()), 0x41, pid};
    d.insert(d.end(), body.begin(), body.end());
    out = frame(respId, ext, d);
    return true;
  }
};

// Runs the engine against the ECUs for `ms` milliseconds (1 ms steps, answers after 5 ms).
// Returns the number of completed cycles.
static int run(Engine& e, std::vector<FakeEcu*> ecus, uint32_t& now, uint32_t ms) {
  int cycles = 0;
  std::vector<std::pair<uint32_t, CanFrame>> pending;
  for (const uint32_t end = now + ms; now < end; now++) {
    e.tick(now);
    CanFrame tx;
    if (e.nextTx(now, tx)) {
      TEST_ASSERT_EQUAL(8, tx.len);
      for (FakeEcu* ecu : ecus) {
        CanFrame rx;
        if (ecu->answer(tx, rx)) pending.push_back({now + 5, rx});
      }
    }
    for (size_t i = 0; i < pending.size();) {
      if (pending[i].first <= now) {
        e.onRx(pending[i].second, now);
        pending.erase(pending.begin() + i);
      } else {
        i++;
      }
    }
    if (e.takeCycle()) cycles++;
  }
  return cycles;
}

static FakeEcu typicalEcu() {
  FakeEcu ecu;
  ecu.pids[0x0C] = {0x32, 0xC8};  // (0x32C8)/4 = 3250 rpm
  ecu.pids[0x11] = {0x73};        // 115*100/255 = 45.1 %
  ecu.pids[0x49] = {0xFF};        // 100 %
  ecu.pids[0x0D] = {0x7B};        // 123 km/h
  ecu.pids[0x04] = {0x80};        // 50.2 %
  ecu.pids[0x05] = {0x82};        // 90 C
  ecu.pids[0x0F] = {0x1E};        // -10 C
  ecu.pids[0x42] = {0x36, 0x1A};  // 13.85 V
  return ecu;
}

static void test_parse_response() {
  obd::Response r;
  TEST_ASSERT_TRUE(obd::parseResponse(frame(0x7E8, false, {0x04, 0x41, 0x0C, 0x32, 0xC8}), false, r));
  TEST_ASSERT_FALSE(r.negative);
  TEST_ASSERT_EQUAL_HEX8(0x0C, r.pid);
  TEST_ASSERT_EQUAL(2, r.dataLen);
  TEST_ASSERT_EQUAL_HEX8(0x32, r.data[0]);
  TEST_ASSERT_EQUAL_HEX8(0xC8, r.data[1]);

  TEST_ASSERT_TRUE(obd::parseResponse(frame(0x18DAF110, true, {0x03, 0x41, 0x0D, 0x7B}), true, r));
  TEST_ASSERT_EQUAL_HEX32(0x18DAF110, r.id);

  TEST_ASSERT_TRUE(obd::parseResponse(frame(0x7E8, false, {0x03, 0x7F, 0x01, 0x12}), false, r));
  TEST_ASSERT_TRUE(r.negative);
  TEST_ASSERT_EQUAL_HEX8(0x12, r.nrc);

  // Not from an ECU, wrong id format, not service 01, a first frame of a longer message.
  TEST_ASSERT_FALSE(obd::parseResponse(frame(0x123, false, {0x04, 0x41, 0x0C, 0x32, 0xC8}), false, r));
  TEST_ASSERT_FALSE(obd::parseResponse(frame(0x7E8, false, {0x04, 0x41, 0x0C, 0x32, 0xC8}), true, r));
  TEST_ASSERT_FALSE(obd::parseResponse(frame(0x7E8, false, {0x04, 0x49, 0x02, 0x01, 0x00}), false, r));
  TEST_ASSERT_FALSE(obd::parseResponse(frame(0x7E8, false, {0x10, 0x14, 0x49, 0x02, 0x01}), false, r));
  // Length byte larger than the frame.
  CanFrame f = frame(0x7E8, false, {0x06, 0x41, 0x0C, 0x32});
  f.len = 4;
  TEST_ASSERT_FALSE(obd::parseResponse(f, false, r));
}

static void test_request() {
  CanFrame f = obd::buildRequest(0x0C, false, 0);
  TEST_ASSERT_EQUAL_HEX32(0x7DF, f.id);
  TEST_ASSERT_FALSE(f.ext);
  const uint8_t want[8] = {0x02, 0x01, 0x0C, 0, 0, 0, 0, 0};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(want, f.data, 8);
  TEST_ASSERT_EQUAL_HEX32(0x18DB33F1, obd::buildRequest(0x0C, true, 0).id);
  TEST_ASSERT_EQUAL_HEX32(0x7E0, obd::requestIdFor(0x7E8, false));
  TEST_ASSERT_EQUAL_HEX32(0x18DA10F1, obd::requestIdFor(0x18DAF110, true));
}

static void test_polls_and_decodes() {
  FakeEcu ecu = typicalEcu();
  Engine e;
  uint32_t now = 1000;
  e.start();
  const int cycles = run(e, {&ecu}, now, 3000);
  TEST_ASSERT_TRUE(e.running());
  TEST_ASSERT_FALSE(e.ext());
  TEST_ASSERT_EQUAL_HEX32(0x7E8, e.ecuId());
  TEST_ASSERT_GREATER_THAN(20, cycles);

  // Probe, then the ranges the ECU says exist, then only PIDs it has.
  TEST_ASSERT_EQUAL_HEX8(0x00, ecu.asked[0]);
  TEST_ASSERT_EQUAL_HEX8(0x20, ecu.asked[1]);
  TEST_ASSERT_EQUAL_HEX8(0x40, ecu.asked[2]);
  for (size_t i = 3; i < ecu.asked.size(); i++) TEST_ASSERT_TRUE(ecu.pids.count(ecu.asked[i]));
  TEST_ASSERT_TRUE(e.supported(0x0C));
  TEST_ASSERT_TRUE(e.supported(0x49));
  TEST_ASSERT_FALSE(e.supported(0x0B));
  TEST_ASSERT_EQUAL(0, e.timeouts());

  // Fast PIDs are asked for every cycle, the others in turn.
  std::map<uint8_t, int> count;
  for (size_t i = 3; i < ecu.asked.size(); i++) count[ecu.asked[i]]++;
  TEST_ASSERT_INT_WITHIN(1, cycles, count[0x0C]);
  TEST_ASSERT_INT_WITHIN(1, cycles, count[0x11]);
  TEST_ASSERT_INT_WITHIN(1, cycles, count[0x49]);
  TEST_ASSERT_GREATER_THAN(count[0x05], count[0x0D]);
  TEST_ASSERT_GREATER_THAN(0, count[0x05]);
  TEST_ASSERT_GREATER_THAN(0, count[0x42]);

  int64_t v;
  TEST_ASSERT_TRUE(e.valueMilli(0x0C, now, v));
  TEST_ASSERT_EQUAL(3250000, v);
  TEST_ASSERT_TRUE(e.valueMilli(0x05, now, v));
  TEST_ASSERT_EQUAL(90000, v);
  TEST_ASSERT_TRUE(e.valueMilli(0x0F, now, v));
  TEST_ASSERT_EQUAL(-10000, v);
  TEST_ASSERT_FALSE(e.valueMilli(0x0B, now, v));

  char json[512];
  const size_t n = e.toJson(now, 7, 500000, 13840, json, sizeof(json));
  TEST_ASSERT_EQUAL(strlen(json), n);
  TEST_ASSERT_EQUAL_STRING(
      "{\"type\":\"obd\",\"seq\":7,\"proto\":\"can11/500\",\"ecu\":\"7E8\",\"rpm\":3250,"
      "\"throttle_pct\":45.1,\"pedal_pct\":100.0,\"speed_kmh\":123,\"load_pct\":50.2,"
      "\"coolant_c\":90,\"intake_c\":-10,\"ecu_v\":13.85,\"batt_v\":13.8}",
      json);
  // Too small a buffer: nothing rather than a cut-off object.
  TEST_ASSERT_EQUAL(0, e.toJson(now, 7, 500000, 13840, json, 100));
  TEST_ASSERT_EQUAL(0, e.toJson(now, 7, 500000, 13840, json, n));
  TEST_ASSERT_EQUAL(n, e.toJson(now, 7, 500000, 13840, json, n + 1));
}

static void test_29bit_and_lowest_id() {
  FakeEcu engine = typicalEcu();
  engine.ext = true;
  engine.respId = 0x18DAF110;
  FakeEcu gearbox;
  gearbox.ext = true;
  gearbox.respId = 0x18DAF118;
  gearbox.pids[0x0D] = {0x10};
  Engine e;
  uint32_t now = 0;
  e.start();
  run(e, {&gearbox, &engine}, now, 2000);
  TEST_ASSERT_TRUE(e.running());
  TEST_ASSERT_TRUE(e.ext());
  TEST_ASSERT_EQUAL_HEX32(0x18DAF110, e.ecuId());
  // After the probe the other ECU is left alone.
  TEST_ASSERT_EQUAL(1, gearbox.asked.size());
  int64_t v;
  TEST_ASSERT_TRUE(e.valueMilli(0x0C, now, v));
  char json[512];
  TEST_ASSERT_GREATER_THAN(0, e.toJson(now, 0, 500000, -1, json, sizeof(json)));
  TEST_ASSERT_NOT_NULL(strstr(json, "\"proto\":\"can29/500\",\"ecu\":\"18DAF110\""));
  TEST_ASSERT_NULL(strstr(json, "batt_v"));
}

static void test_nobody_answers() {
  Engine e;
  uint32_t now = 0;
  e.start();
  TEST_ASSERT_EQUAL(0, run(e, {}, now, 1000));
  TEST_ASSERT_TRUE(e.stopped());  // tried 11-bit, then 29-bit, then gave up
  TEST_ASSERT_EQUAL(0, e.ecuId());

  // A frame that nothing acknowledges ends the probe at once.
  e.start();
  CanFrame tx;
  TEST_ASSERT_TRUE(e.nextTx(now, tx));
  e.onTxFailed(now);
  TEST_ASSERT_TRUE(e.stopped());
}

static void test_ecu_goes_away() {
  FakeEcu ecu = typicalEcu();
  Engine e;
  uint32_t now = 0;
  e.start();
  run(e, {&ecu}, now, 2000);
  TEST_ASSERT_TRUE(e.running());
  ecu.alive = false;
  run(e, {&ecu}, now, Engine::kTimeoutMs * (Engine::kMaxTimeouts + 1));
  TEST_ASSERT_TRUE(e.stopped());
  int64_t v;
  TEST_ASSERT_FALSE(e.valueMilli(0x0C, now, v));  // nothing stale is kept

  // And comes back.
  ecu.alive = true;
  e.start();
  run(e, {&ecu}, now, 2000);
  TEST_ASSERT_TRUE(e.running());
  TEST_ASSERT_TRUE(e.valueMilli(0x0C, now, v));
}

static void test_one_pid_stops_answering() {
  FakeEcu ecu = typicalEcu();
  Engine e;
  uint32_t now = 0;
  e.start();
  run(e, {&ecu}, now, 2000);
  ecu.pids.erase(0x11);  // listed as supported, but no longer answered
  run(e, {&ecu}, now, Engine::kStaleMs + 1000);
  TEST_ASSERT_TRUE(e.running());  // the other PIDs keep it alive
  TEST_ASSERT_GREATER_THAN(0, e.timeouts());
  int64_t v;
  TEST_ASSERT_FALSE(e.valueMilli(0x11, now, v));
  TEST_ASSERT_TRUE(e.valueMilli(0x0C, now, v));
  char json[512];
  TEST_ASSERT_GREATER_THAN(0, e.toJson(now, 0, 500000, -1, json, sizeof(json)));
  TEST_ASSERT_NULL(strstr(json, "throttle_pct"));
}

static void test_negative_response_and_pending() {
  Engine e;
  uint32_t now = 0;
  e.start();
  CanFrame tx;
  TEST_ASSERT_TRUE(e.nextTx(now, tx));
  // PIDs 0x0C and 0x0D only.
  e.onRx(frame(0x7E8, false, {0x06, 0x41, 0x00, 0x00, 0x18, 0x00, 0x00}), now + 5);
  now += Engine::kProbeWindowMs;
  e.tick(now);
  TEST_ASSERT_TRUE(e.running());
  TEST_ASSERT_TRUE(e.nextTx(now, tx));
  TEST_ASSERT_EQUAL_HEX32(0x7E0, tx.id);
  TEST_ASSERT_EQUAL_HEX8(0x0C, tx.data[2]);
  // "Response pending" does not end the wait; the real answer does.
  e.onRx(frame(0x7E8, false, {0x03, 0x7F, 0x01, 0x78}), now + 10);
  TEST_ASSERT_TRUE(e.waiting());
  // An answer to another PID, and one from another ECU, are ignored.
  e.onRx(frame(0x7E8, false, {0x03, 0x41, 0x0D, 0x50}), now + 11);
  e.onRx(frame(0x7E9, false, {0x04, 0x41, 0x0C, 0x00, 0x00}), now + 12);
  TEST_ASSERT_TRUE(e.waiting());
  e.onRx(frame(0x7E8, false, {0x04, 0x41, 0x0C, 0x0F, 0xA0}), now + 20);
  TEST_ASSERT_FALSE(e.waiting());
  int64_t v;
  TEST_ASSERT_TRUE(e.valueMilli(0x0C, now + 20, v));
  TEST_ASSERT_EQUAL(1000000, v);
  // A refusal moves on without a value.
  TEST_ASSERT_TRUE(e.nextTx(now + 20, tx));
  TEST_ASSERT_EQUAL_HEX8(0x0D, tx.data[2]);
  e.onRx(frame(0x7E8, false, {0x03, 0x7F, 0x01, 0x12}), now + 25);
  TEST_ASSERT_FALSE(e.waiting());
  TEST_ASSERT_FALSE(e.valueMilli(0x0D, now + 25, v));
  TEST_ASSERT_TRUE(e.takeCycle());
  TEST_ASSERT_FALSE(e.takeCycle());
}

static void test_profile_mazda_nc() {
  const obd::Profile* p = obd::findProfile("mazda-nc");
  TEST_ASSERT_NOT_NULL(p);
  TEST_ASSERT_NULL(obd::findProfile("no-such-car"));
  TEST_ASSERT_TRUE(obd::profileWants(*p, 0x201));
  TEST_ASSERT_TRUE(obd::profileWants(*p, 0x240));
  TEST_ASSERT_FALSE(obd::profileWants(*p, 0x200));
  // Left out on purpose: throttle valve, brake, steering, wheel speeds.
  for (const uint32_t id : {0x215u, 0x085u, 0x081u, 0x4B0u}) TEST_ASSERT_FALSE(obd::profileWants(*p, id));

  obd::Decoder d(*p);
  uint32_t now = 1000;
  TEST_ASSERT_FALSE(d.fresh(now));
  // A frame with an extended id, and one too short for all of its values.
  d.onFrame(frame(0x201, true, {0x32, 0xC8, 0, 0, 0x57, 0x44, 0x5B, 0xFF}), now);
  TEST_ASSERT_FALSE(d.fresh(now));
  CanFrame shortFrame = frame(0x201, false, {0x0F, 0xA0, 0x00});
  shortFrame.len = 3;
  d.onFrame(shortFrame, now);
  int64_t v;
  TEST_ASSERT_TRUE(d.valueMilli("rpm", now, v));  // the two bytes that are there are used
  TEST_ASSERT_EQUAL(1000000, v);
  TEST_ASSERT_FALSE(d.valueMilli("speed_kmh", now, v));
  // 3250 rpm, 123.4 km/h, pedal 45.5 %
  d.onFrame(frame(0x201, false, {0x32, 0xC8, 0x00, 0x00, 0x57, 0x44, 0x5B, 0xFF}), now);

  char json[768];
  const size_t n = d.toJson(now, 3, 14100, json, sizeof(json));
  TEST_ASSERT_EQUAL(strlen(json), n);
  TEST_ASSERT_EQUAL_STRING(
      "{\"type\":\"obd\",\"seq\":3,\"proto\":\"can11/500\",\"car\":\"mazda-nc\",\"rpm\":3250,"
      "\"speed_kmh\":123.4,\"pedal_pct\":45.5,\"gear\":\"N\",\"batt_v\":14.1}",
      json);
  TEST_ASSERT_EQUAL(0, d.toJson(now, 3, 14100, json, n));

  // Standing still is 0 km/h (the raw value has a 100 km/h offset).
  d.onFrame(frame(0x201, false, {0x0B, 0xB8, 0x00, 0x00, 0x27, 0x10, 0x00, 0xFF}), now);
  TEST_ASSERT_TRUE(d.valueMilli("speed_kmh", now, v));
  TEST_ASSERT_EQUAL(0, v);

  // Values that stop coming drop out one by one; then nothing is fresh.
  now += obd::Decoder::kStaleMs - 100;
  d.onFrame(frame(0x240, false, {0x80, 0x82, 0x00, 0x00, 0x1E}), now);
  now += 200;
  TEST_ASSERT_TRUE(d.fresh(now));
  TEST_ASSERT_FALSE(d.valueMilli("rpm", now, v));
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 4, -1, json, sizeof(json)));
  TEST_ASSERT_EQUAL_STRING(
      "{\"type\":\"obd\",\"seq\":4,\"proto\":\"can11/500\",\"car\":\"mazda-nc\",\"load_pct\":50.2,"
      "\"coolant_c\":90,\"intake_c\":-10,\"gear\":\"N\"}",
      json);
  now += obd::Decoder::kStaleMs;
  TEST_ASSERT_FALSE(d.fresh(now));
}

// What a profile table can express beyond what the NC uses: signed values, a range to keep a
// value in, several values in one frame.
static void test_signal_kinds() {
  static const obd::Signal kSignals[] = {
      {"pct", 0x100, 0, 2, false, 1, 5, -20400, 1, true, 0, 100000},  // 0.2 per count above 102, kept in 0-100
      {"angle", 0x101, 2, 2, true, 1, 10, 0, 1},
      {"temp", 0x101, 0, 1, true, 1, 1, 0, 0},
      {"a", 0x102, 0, 2, false, 1, 100, -100000, 1},
      {"b", 0x102, 6, 2, false, 1, 100, -100000, 1},
  };
  const obd::Profile p = {"test", "Test", 250000, kSignals, 5};
  obd::Decoder d(p);
  int64_t v;
  for (const auto& [raw, want] : std::vector<std::pair<uint16_t, int>>{{99, 0}, {102, 0}, {352, 50000}, {1000, 100000}}) {
    d.onFrame(frame(0x100, false, {static_cast<uint8_t>(raw >> 8), static_cast<uint8_t>(raw)}), 0);
    TEST_ASSERT_TRUE(d.valueMilli("pct", 0, v));
    TEST_ASSERT_EQUAL(want, v);
  }
  d.onFrame(frame(0x101, false, {0xF6, 0x00, 0xFF, 0x38}), 0);  // -10, -200 / 10
  d.onFrame(frame(0x102, false, {0x27, 0x10, 0, 0, 0, 0, 0x57, 0x44}), 0);
  char json[256];
  TEST_ASSERT_GREATER_THAN(0, d.toJson(0, 1, -1, json, sizeof(json)));
  TEST_ASSERT_EQUAL_STRING(
      "{\"type\":\"obd\",\"seq\":1,\"proto\":\"can11/250\",\"car\":\"test\",\"pct\":100.0,\"angle\":-20.0,"
      "\"temp\":-10,\"a\":0.0,\"b\":123.4}",
      json);
  // Without polls there is never anything to send.
  CanFrame tx;
  TEST_ASSERT_FALSE(d.nextRequest(0, tx));
}

// The NC's polled values: injector pulse width (service 22), air flow and lambda (service 01).
static void test_profile_polls() {
  const obd::Profile* p = obd::findProfile("mazda-nc");
  TEST_ASSERT_EQUAL(3, p->pollCount);
  TEST_ASSERT_TRUE(obd::profileWants(*p, 0x7E8));
  obd::Decoder d(*p);
  uint32_t now = 5000;
  CanFrame tx;

  // Answers each request after 10 ms, as the engine ECU would. Returns what was asked, in order.
  std::vector<std::string> asked;
  bool ecuAnswers = true, refusePulseWidth = false;
  auto run = [&](uint32_t ms) {
    std::vector<std::pair<uint32_t, CanFrame>> pending;
    for (const uint32_t end = now + ms; now < end; now++) {
      if (now % 10 == 0) d.onFrame(frame(0x201, false, {0x32, 0xC8, 0, 0, 0x57, 0x44, 0x5B, 0xFF}), now);
      if (d.nextRequest(now, tx)) {
        TEST_ASSERT_EQUAL_HEX32(0x7E0, tx.id);
        TEST_ASSERT_FALSE(tx.ext);
        TEST_ASSERT_EQUAL(8, tx.len);
        std::vector<uint8_t> a;
        if (tx.data[1] == 0x22 && tx.data[2] == 0x14 && tx.data[3] == 0x10) {
          TEST_ASSERT_EQUAL_HEX8(0x03, tx.data[0]);
          asked.push_back("inj");
          a = refusePulseWidth ? std::vector<uint8_t>{0x03, 0x7F, 0x22, 0x31}
                               : std::vector<uint8_t>{0x05, 0x62, 0x14, 0x10, 0x01, 0xF4};  // 500 * 0.008 = 4.00 ms
        } else if (tx.data[1] == 0x01 && tx.data[2] == 0x10) {
          TEST_ASSERT_EQUAL_HEX8(0x02, tx.data[0]);
          asked.push_back("maf");
          a = {0x04, 0x41, 0x10, 0x07, 0xD0};  // 20.00 g/s
        } else if (tx.data[1] == 0x01 && tx.data[2] == 0x34) {
          asked.push_back("lambda");
          a = {0x06, 0x41, 0x34, 0x80, 0x00, 0x80, 0x00};  // 1.000
        } else {
          TEST_FAIL_MESSAGE("unexpected request");
        }
        if (ecuAnswers) pending.push_back({now + 10, frame(0x7E8, false, a)});
      }
      for (size_t i = 0; i < pending.size();) {
        if (pending[i].first <= now) {
          d.onFrame(pending[i].second, now);
          pending.erase(pending.begin() + i);
        } else {
          i++;
        }
      }
    }
  };

  run(2000);
  // 100 ms, 100 ms and 200 ms periods: about 20 + 20 + 10 requests in 2 s, one at a time.
  int inj = 0, maf = 0, lambda = 0;
  for (const auto& a : asked) (a == "inj" ? inj : a == "maf" ? maf : lambda)++;
  TEST_ASSERT_INT_WITHIN(3, 19, inj);
  TEST_ASSERT_INT_WITHIN(3, 19, maf);
  TEST_ASSERT_INT_WITHIN(2, 10, lambda);
  int64_t v;
  TEST_ASSERT_TRUE(d.valueMilli("inj_ms", now, v));
  TEST_ASSERT_EQUAL(4000, v);
  TEST_ASSERT_TRUE(d.valueMilli("maf_gps", now, v));
  TEST_ASSERT_EQUAL(20000, v);
  TEST_ASSERT_TRUE(d.valueMilli("lambda", now, v));
  TEST_ASSERT_EQUAL(1000, v);
  char json[768];
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 1, -1, json, sizeof(json)));
  // 20 g/s of air at lambda 1: 20 / 14.7 * 3600 / 745 = 6.57 L/h.
  TEST_ASSERT_NOT_NULL(strstr(json, "\"inj_ms\":4.00,\"maf_gps\":20.00,\"lambda\":1.000,\"gear\":\"N\",\"fuel_lph\":6.57,\"fuel_src\":\"maf\"}"));

  // With a meter: the flow as it is right now under another name, then the meter's values.
  obd::FuelMeter meter;
  TEST_ASSERT_TRUE(d.fuelFlowMilli(now, v));
  TEST_ASSERT_EQUAL(6574, v);
  meter.update(now, true, 3000, true, 60000);
  meter.update(now + 40, true, 5000, true, 60000);
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 1, -1, json, sizeof(json), &meter));
  TEST_ASSERT_NOT_NULL(strstr(json, "\"lambda\":1.000,\"gear\":\"N\",\"fuel_lph_raw\":6.57,\"fuel_src\":\"maf\",\"fuel_lph\":4.00,\"fuel_l\":0.000,\"fuel_l_1m\":0.000,\"fuel_l_1h\":0.000,\"trip_km\":0.00}"));

  // A value the ECU refuses is asked for rarely; the others go on, and fuel_lph does not need it.
  refusePulseWidth = true;
  now += obd::Decoder::kPollStaleMs;
  asked.clear();
  run(10000);
  inj = 0;
  for (const auto& a : asked) inj += a == "inj";
  TEST_ASSERT_LESS_THAN(8, inj);
  TEST_ASSERT_FALSE(d.valueMilli("inj_ms", now, v));
  TEST_ASSERT_TRUE(d.valueMilli("maf_gps", now, v));
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 1, -1, json, sizeof(json)));
  TEST_ASSERT_NULL(strstr(json, "inj_ms"));
  TEST_ASSERT_NOT_NULL(strstr(json, "\"fuel_lph\":6.57"));

  // An ECU that stops answering: requests thin out, the values go stale, the broadcast ones stay.
  ecuAnswers = false;
  asked.clear();
  run(10000);
  TEST_ASSERT_LESS_THAN(30, asked.size());
  TEST_ASSERT_FALSE(d.valueMilli("maf_gps", now, v));
  TEST_ASSERT_TRUE(d.valueMilli("rpm", now, v));
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 1, -1, json, sizeof(json)));
  TEST_ASSERT_NULL(strstr(json, "fuel_lph"));

  // A failed transmission frees the slot at once.
  now += obd::Decoder::kPollBackoffMs;
  TEST_ASSERT_TRUE(d.nextRequest(now, tx));
  TEST_ASSERT_FALSE(d.nextRequest(now + 1, tx));
  d.onTxFailed(now + 1);
  TEST_ASSERT_TRUE(d.nextRequest(now + 1, tx));
}

// A profile that is polls only (VW Golf 7 GTI: nothing is broadcast on the diagnostic socket).
static void test_profile_polls_only() {
  const obd::Profile* p = obd::findProfile("vw-golf7-gti");
  TEST_ASSERT_NOT_NULL(p);
  TEST_ASSERT_EQUAL(0, p->count);
  TEST_ASSERT_TRUE(obd::profileWants(*p, 0x7E8));
  TEST_ASSERT_FALSE(obd::profileWants(*p, 0x201));
  obd::Decoder d(*p);
  uint32_t now = 1000;
  TEST_ASSERT_FALSE(d.fresh(now));
  TEST_ASSERT_FALSE(d.answering(now));

  // An ECU that answers after 8 ms: 3000 rpm, pedal reading 50.2 %, 72 km/h, 180 kPa, 20 g/s,
  // lambda 1, 9.6 L/h, 90 / 100 / 30 degrees. 0 = the value is there, 1 = it reads zero,
  // 2 = the ECU refuses it.
  std::vector<int> asked(256, 0);
  int fuelRate = 0, airFlow = 0;
  uint8_t pedal = 0x80;
  auto run = [&](uint32_t ms) {
    CanFrame tx;
    uint32_t answerAt = 0;
    CanFrame answer;
    bool pendingAnswer = false;
    for (const uint32_t end = now + ms; now < end; now++) {
      if (pendingAnswer && now >= answerAt) {
        d.onFrame(answer, now);
        pendingAnswer = false;
      }
      if (!d.nextRequest(now, tx)) continue;
      TEST_ASSERT_EQUAL_HEX32(0x7E0, tx.id);
      TEST_ASSERT_EQUAL_HEX8(0x02, tx.data[0]);
      TEST_ASSERT_EQUAL_HEX8(0x01, tx.data[1]);
      const uint8_t pid = tx.data[2];
      asked[pid]++;
      std::vector<uint8_t> a;
      switch (pid) {
        case 0x0C: a = {0x04, 0x41, pid, 0x2E, 0xE0}; break;
        case 0x49: a = {0x03, 0x41, pid, pedal}; break;
        case 0x11: a = {0x03, 0x41, pid, 0x40}; break;
        case 0x0D: a = {0x03, 0x41, pid, 72}; break;
        case 0x0B: a = {0x03, 0x41, pid, 180}; break;
        case 0x10:
          if (airFlow == 0) a = {0x04, 0x41, pid, 0x07, 0xD0};
          else if (airFlow == 1) a = {0x04, 0x41, pid, 0x00, 0x00};
          else a = {0x03, 0x7F, 0x01, 0x12};
          break;
        case 0x34: a = {0x06, 0x41, pid, 0x80, 0x00, 0x80, 0x00}; break;
        case 0x5E:
          if (fuelRate == 0) a = {0x04, 0x41, pid, 0x00, 0xC0};
          else if (fuelRate == 1) a = {0x04, 0x41, pid, 0x00, 0x00};
          else a = {0x03, 0x7F, 0x01, 0x12};
          break;
        case 0x05: a = {0x03, 0x41, pid, 130}; break;
        case 0x5C: a = {0x03, 0x41, pid, 140}; break;
        case 0x0F: a = {0x03, 0x41, pid, 70}; break;
        case 0x33: a = {0x03, 0x41, pid, 101}; break;
        default: a = {0x03, 0x7F, 0x01, 0x12}; break;  // sub-function not supported
      }
      answer = frame(0x7E8, false, a);
      answerAt = now + 8;
      pendingAnswer = true;
    }
  };
  run(3000);
  TEST_ASSERT_TRUE(d.answering(now));
  TEST_ASSERT_FALSE(d.fresh(now));  // there is nothing broadcast to be fresh
  // The fast ones are asked for the most, the refused one hardly at all.
  TEST_ASSERT_GREATER_THAN(40, asked[0x0C]);
  TEST_ASSERT_GREATER_THAN(40, asked[0x49]);
  TEST_ASSERT_EQUAL(0, asked[0x5A]);  // the relative pedal position is no use on this car
  TEST_ASSERT_GREATER_THAN(asked[0x0D], asked[0x0C]);
  TEST_ASSERT_INT_WITHIN(1, 3, asked[0x05]);
  char json[768];
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 7, 14100, json, sizeof(json)));
  TEST_ASSERT_EQUAL_STRING(
      "{\"type\":\"obd\",\"seq\":7,\"proto\":\"can11/500\",\"car\":\"vw-golf7-gti\",\"rpm\":3000,"
      "\"pedal_raw_pct\":50.2,\"pedal_pct\":54.1,\"throttle_pct\":25.1,\"speed_kmh\":72,\"map_kpa\":180,\"maf_gps\":20.00,\"lambda\":1.000,"
      "\"fuel_lph_ecu\":9.60,\"coolant_c\":90,\"oil_c\":100,\"intake_c\":30,\"baro_kpa\":101,\"boost_kpa\":79,\"gear\":\"N\",\"fuel_lph\":6.57,\"fuel_src\":\"maf\",\"batt_v\":14.1}",
      json);
  int64_t v;
  TEST_ASSERT_TRUE(d.valueMilli("speed_kmh", now, v));
  TEST_ASSERT_EQUAL(72000, v);

  // The pedal: the reading is 14.9 % released and 80 % floored on this car; 15 and below is 0,
  // 80 (and above) is 100.
  auto pedalAt = [&](uint8_t raw) {
    pedal = raw;
    run(300);
    int64_t pct;
    TEST_ASSERT_TRUE(d.valueMilli("pedal_pct", now, pct));
    return static_cast<int>(pct);
  };
  TEST_ASSERT_EQUAL(0, pedalAt(38));        // 14.9 %
  TEST_ASSERT_EQUAL(0, pedalAt(0));
  TEST_ASSERT_EQUAL(100000, pedalAt(204));  // 80 %
  TEST_ASSERT_EQUAL(100000, pedalAt(255));
  TEST_ASSERT_INT_WITHIN(700, 50000, pedalAt(121));  // 47.5 %, half way
  TEST_ASSERT_TRUE(d.valueMilli("pedal_raw_pct", now, v));
  TEST_ASSERT_EQUAL(47450, v);

  // The fuel flow comes from the air and lambda, whatever the ECU's own figure says.
  const char* src = nullptr;
  TEST_ASSERT_TRUE(d.fuelFlowMilli(now, v, &src));
  TEST_ASSERT_EQUAL(6574, v);
  TEST_ASSERT_EQUAL_STRING("maf", src);
  fuelRate = 1;
  run(3000);
  TEST_ASSERT_TRUE(d.fuelFlowMilli(now, v, &src));
  TEST_ASSERT_EQUAL(6574, v);
  // An air flow that reads zero (or is refused): the ECU's own figure.
  fuelRate = 0;
  airFlow = 1;
  run(3000);
  TEST_ASSERT_TRUE(d.fuelFlowMilli(now, v, &src));
  TEST_ASSERT_EQUAL(9600, v);
  TEST_ASSERT_EQUAL_STRING("ecu", src);
  airFlow = 2;
  run(3000);
  TEST_ASSERT_TRUE(d.fuelFlowMilli(now, v, &src));
  TEST_ASSERT_EQUAL(9600, v);
  // Neither: estimated from the manifold pressure, the engine speed and the intake temperature.
  // 180 kPa * 1.984 L * 3000 / 120 * 0.9 / (0.287 * 303 K) = 92.4 g/s, so 30.4 L/h.
  for (int ecu = 1; ecu <= 2; ecu++) {
    for (int air = 1; air <= 2; air++) {
      fuelRate = ecu;
      airFlow = air;
      run(3000);
      TEST_ASSERT_TRUE(d.fuelFlowMilli(now, v, &src));
      TEST_ASSERT_INT_WITHIN(10, 30373, v);
      TEST_ASSERT_EQUAL_STRING("map", src);
    }
  }
  TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 7, 14100, json, sizeof(json)));
  TEST_ASSERT_NOT_NULL(strstr(json, "\"fuel_lph\":30.37,\"fuel_src\":\"map\""));
  TEST_ASSERT_NULL(strstr(json, "\"maf_gps\""));

  // The ECU goes quiet (ignition off): nothing is answering any more, and the asking thins out.
  CanFrame tx;
  int sent = 0;
  for (const uint32_t end = now + 10000; now < end; now++) sent += d.nextRequest(now, tx);
  TEST_ASSERT_FALSE(d.answering(now));
  TEST_ASSERT_LESS_THAN(70, sent);  // 12 values, up to three tries each, then one each every 5 s
}

// Fuel used, distance and fuel economy from the flow and the speed.
static void test_fuel_meter() {
  obd::FuelMeter m;
  int64_t v;
  char json[256];
  TEST_ASSERT_FALSE(m.flowMilli(v));
  TEST_ASSERT_FALSE(m.economyMilli(v));
  size_t n = m.appendJson(json, sizeof(json), 0);
  json[n] = '\0';
  TEST_ASSERT_EQUAL_STRING(",\"fuel_l\":0.000,\"fuel_l_1m\":0.000,\"fuel_l_1h\":0.000,\"trip_km\":0.00", json);

  // 100 s at 7.2 L/h and 72 km/h: 0.2 L, 2 km, 10 km/L. 7.2 L/h is 0.12 L a minute.
  uint32_t now = 1000000;
  auto drive = [&](uint32_t ms, int lph, int kmh) {
    for (const uint32_t end = now + ms; now < end; now += 40) m.update(now, true, lph, true, kmh);
  };
  drive(30000, 7200, 72000);
  TEST_ASSERT_INT_WITHIN(300, 60000, m.fuelMicroL1m());  // half a minute so far
  drive(70000, 7200, 72000);
  TEST_ASSERT_INT_WITHIN(1, 200, m.fuelMilliL());
  TEST_ASSERT_INT_WITHIN(2, 2000, m.distanceM());
  TEST_ASSERT_TRUE(m.economyMilli(v));
  TEST_ASSERT_EQUAL(10000, v);
  TEST_ASSERT_INT_WITHIN(2100, 120000, m.fuelMicroL1m());
  TEST_ASSERT_INT_WITHIN(300, 200000, m.fuelMicroL1h());
  TEST_ASSERT_TRUE(m.flowMilli(v));
  TEST_ASSERT_EQUAL(7200, v);

  // Then 60 s at half the speed and 3.6 L/h: the minute is 0.06 L, the whole 2.6 km / 0.26 L.
  drive(60000, 3600, 36000);
  TEST_ASSERT_INT_WITHIN(1100, 60000, m.fuelMicroL1m());
  TEST_ASSERT_INT_WITHIN(300, 260000, m.fuelMicroL1h());
  TEST_ASSERT_TRUE(m.economyMilli(v));
  TEST_ASSERT_INT_WITHIN(5, 10000, v);
  n = m.appendJson(json, sizeof(json), 0);
  json[n] = '\0';
  TEST_ASSERT_EQUAL_STRING(
      ",\"fuel_lph\":3.60,\"fuel_l\":0.260,\"fuel_l_1m\":0.060,\"fuel_l_1h\":0.260,\"trip_km\":2.60,\"km_per_l\":10.0", json);
  TEST_ASSERT_EQUAL(0, m.appendJson(json, n, 0));

  // The displayed flow is the mean of the last 100 ms (three updates 40 ms apart).
  m.update(now, true, 6600, true, 36000);
  TEST_ASSERT_TRUE(m.flowMilli(v));
  TEST_ASSERT_EQUAL(4600, v);
  now += 40;
  m.update(now, true, 6600, true, 36000);
  now += 40;
  m.update(now, true, 6600, true, 36000);
  TEST_ASSERT_TRUE(m.flowMilli(v));
  TEST_ASSERT_EQUAL(6600, v);
  now += 40;

  // A gap (engine off, dongle not hearing the car) adds nothing; without a flow there is none to show.
  const int64_t fuel = m.fuelMilliL(), dist = m.distanceM();
  now += 30000;
  m.update(now, true, 7200, true, 72000);
  TEST_ASSERT_EQUAL(fuel, m.fuelMilliL());
  now += 40;
  m.update(now, false, 0, true, 72000);
  TEST_ASSERT_FALSE(m.flowMilli(v));
  TEST_ASSERT_EQUAL(dist, m.distanceM());
  // Flow without speed: the fuel counts (the minute too), the fuel economy does not move.
  TEST_ASSERT_TRUE(m.economyMilli(v));
  const int64_t economy = v, minute = m.fuelMicroL1m();
  now += 40;
  m.update(now, true, 360000, false, 0);
  now += 40;
  m.update(now, true, 360000, false, 0);
  TEST_ASSERT_GREATER_THAN(fuel + 1, m.fuelMilliL());
  TEST_ASSERT_GREATER_THAN(minute + 1000, m.fuelMicroL1m());
  TEST_ASSERT_TRUE(m.economyMilli(v));
  TEST_ASSERT_EQUAL(economy, v);

  // The minute and the hour forget; the total does not.
  drive(61000, 6000, 72000);  // 0.1 L a minute
  TEST_ASSERT_INT_WITHIN(1800, 100000, m.fuelMicroL1m());
  drive(3600000, 6000, 72000);
  TEST_ASSERT_INT_WITHIN(105000, 6000000, m.fuelMicroL1h());
  TEST_ASSERT_GREATER_THAN(6100, m.fuelMilliL());
  // Engine off for two minutes (no updates), then on again: the minute starts empty.
  now += 120000;
  m.update(now, true, 6000, true, 0);
  TEST_ASSERT_EQUAL(0, m.fuelMicroL1m());
  // Coasting with next to no fuel: the fuel economy is capped.
  m.reset();
  drive(61000, 100, 150000);
  TEST_ASSERT_TRUE(m.economyMilli(v));
  TEST_ASSERT_EQUAL(obd::FuelMeter::kMaxKmPerLMilli, v);

  m.reset();
  TEST_ASSERT_EQUAL(0, m.fuelMilliL());
  TEST_ASSERT_EQUAL(0, m.distanceM());
  TEST_ASSERT_EQUAL(0, m.fuelMicroL1h());
  TEST_ASSERT_FALSE(m.economyMilli(v));
}

// The gear from rpm and speed: each gear of both cars at its own ratio, what lies between two
// gears, and the cases that are neutral.
static void test_gear() {
  const obd::Profile* nc = obd::findProfile("mazda-nc");
  const obd::Profile* golf = obd::findProfile("vw-golf7-gti");
  TEST_ASSERT_EQUAL(5, nc->gearCount);
  TEST_ASSERT_EQUAL(6, golf->gearCount);
  // rpm (in thousandths) at this speed in this gear: overall ratio x wheel turns a minute.
  auto rpmAt = [](const obd::Profile& p, int gear, int64_t kmhMilli) {
    return kmhMilli * 1000 * p.gearsMilli[gear - 1] / (60 * p.tyreMm);
  };
  for (const obd::Profile* p : {nc, golf}) {
    for (int g = 1; g <= static_cast<int>(p->gearCount); g++) {
      for (const int64_t kmh : {20000, 60000, 140000}) {
        const int64_t rpm = rpmAt(*p, g, kmh);
        TEST_ASSERT_EQUAL(g, obd::gearFor(*p, rpm, kmh));
        // Tyres 5 % off either way (worn, another size, the speed reading a little out).
        TEST_ASSERT_EQUAL(g, obd::gearFor(*p, rpm * 105 / 100, kmh));
        TEST_ASSERT_EQUAL(g, obd::gearFor(*p, rpm * 95 / 100, kmh));
      }
      if (g == static_cast<int>(p->gearCount)) continue;
      // Half way between two gears is neither.
      const int64_t between = (rpmAt(*p, g, 60000) + rpmAt(*p, g + 1, 60000)) / 2;
      TEST_ASSERT_EQUAL(0, obd::gearFor(*p, between, 60000));
    }
    // Clutch slipping away from a stop: revs far above first gear's. A little above is first.
    TEST_ASSERT_EQUAL(0, obd::gearFor(*p, rpmAt(*p, 1, 10000) * 2, 10000));
    TEST_ASSERT_EQUAL(1, obd::gearFor(*p, rpmAt(*p, 1, 10000) * 12 / 10, 10000));
    // Coasting with the clutch open: revs far below top gear's.
    const int top = p->gearCount;
    TEST_ASSERT_EQUAL(0, obd::gearFor(*p, rpmAt(*p, top, 100000) * 7 / 10, 100000));
    // Standing (or all but), and the engine not turning.
    TEST_ASSERT_EQUAL(0, obd::gearFor(*p, 800000, 0));
    TEST_ASSERT_EQUAL(0, obd::gearFor(*p, rpmAt(*p, 1, 2900), 2900));
    TEST_ASSERT_EQUAL(0, obd::gearFor(*p, 0, 60000));
  }
  // What the cars do: the NC in fifth turns about 3000 rpm at 100 km/h, the Golf in sixth 1900.
  TEST_ASSERT_EQUAL(5, obd::gearFor(*nc, 3000000, 100000));
  TEST_ASSERT_EQUAL(4, obd::gearFor(*nc, 3650000, 100000));
  TEST_ASSERT_EQUAL(6, obd::gearFor(*golf, 1900000, 100000));
  TEST_ASSERT_EQUAL(3, obd::gearFor(*golf, 4700000, 100000));
  // The Golf's speed comes in whole km/h, rounded down: 1st at 10.9 km/h reads as 10.
  TEST_ASSERT_EQUAL(1, obd::gearFor(*golf, rpmAt(*golf, 1, 10900), 10000));
  // A profile without gears.
  obd::Profile none = *nc;
  none.gearCount = 0;
  TEST_ASSERT_EQUAL(0, obd::gearFor(none, 3000000, 100000));
  char json[768];
  obd::Decoder plain(none);
  plain.updateGear(0);
  TEST_ASSERT_GREATER_THAN(0, plain.toJson(0, 1, -1, json, sizeof(json)));
  TEST_ASSERT_NULL(strstr(json, "gear"));

  // In the decoder: the NC's frame 0x201 carries rpm * 4 and (km/h + 100) * 100.
  obd::Decoder d(*nc);
  uint32_t now = 1000;
  auto drive = [&](int64_t rpm, int64_t kmh, uint32_t ms) {
    const uint16_t r = rpm * 4, s = (kmh + 100) * 100;
    for (const uint32_t end = now + ms; now < end; now += 10) {
      d.onFrame(frame(0x201, false, {static_cast<uint8_t>(r >> 8), static_cast<uint8_t>(r), 0, 0,
                                     static_cast<uint8_t>(s >> 8), static_cast<uint8_t>(s), 0, 0xFF}), now);
      d.updateGear(now);
    }
  };
  auto shown = [&]() {
    TEST_ASSERT_GREATER_THAN(0, d.toJson(now, 1, -1, json, sizeof(json)));
    const char* at = strstr(json, "\"gear\":\"");
    TEST_ASSERT_NOT_NULL(at);
    return at[8];
  };
  TEST_ASSERT_EQUAL('N', shown());
  // Third at 80 km/h is 3888 rpm. It shows once it has held for kGearSettleMs.
  drive(3888, 80, obd::Decoder::kGearSettleMs - 10);
  TEST_ASSERT_EQUAL('N', shown());
  drive(3888, 80, 30);
  TEST_ASSERT_EQUAL('3', shown());
  TEST_ASSERT_EQUAL(3, d.gear());
  // The revs passing through another gear's ratio for a moment change nothing.
  drive(2924, 80, 50);
  TEST_ASSERT_EQUAL('3', shown());
  drive(3888, 80, 200);
  // Clutch open, revs falling: neutral, then fourth.
  drive(1500, 80, 200);
  TEST_ASSERT_EQUAL('N', shown());
  drive(2924, 78, 200);
  TEST_ASSERT_EQUAL('4', shown());
  // The values stop coming: neutral.
  now += obd::Decoder::kStaleMs + 10;
  d.updateGear(now);
  now += obd::Decoder::kGearSettleMs;
  d.updateGear(now);
  TEST_ASSERT_EQUAL(0, d.gear());
}

// Every profile fits the decoder and the datagram, with every value at its widest.
static void test_profiles_fit() {
  for (size_t i = 0; i < obd::kProfileCount; i++) {
    const obd::Profile& p = obd::kProfiles[i];
    TEST_ASSERT_TRUE(p.count <= obd::Decoder::kMaxSignals);
    TEST_ASSERT_TRUE(p.pollCount <= obd::Decoder::kMaxPolls);
    obd::Decoder d(p);
    for (size_t k = 0; k < p.count; k++) {
      d.onFrame(frame(p.signals[k].id, false, {0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00}), 0);
    }
    for (uint32_t now = 0; now < p.pollCount * 2; now++) {
      CanFrame tx;
      if (!d.nextRequest(now, tx)) continue;
      const bool s22 = tx.data[1] == 0x22;
      d.onFrame(frame(p.respId, false, s22 ? std::vector<uint8_t>{0x05, 0x62, tx.data[2], tx.data[3], 0xFF, 0xFF}
                                           : std::vector<uint8_t>{0x04, 0x41, tx.data[2], 0xFF, 0xFF}), now);
    }
    // Ratios go down gear by gear (gearFor relies on it).
    for (size_t k = 1; k < p.gearCount; k++) TEST_ASSERT_TRUE(p.gearsMilli[k] < p.gearsMilli[k - 1]);
    // A meter after a long, thirsty drive.
    obd::FuelMeter meter;
    for (uint32_t now = 0; now < 36000000; now += 200) meter.update(now, true, 999990, true, 999900);
    char json[768];
    const size_t n = d.toJson(0, 4000000000u, 65000, json, sizeof(json), &meter);
    TEST_ASSERT_GREATER_THAN(0, n);
    TEST_ASSERT_LESS_THAN(700, n);
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_parse_response);
  RUN_TEST(test_request);
  RUN_TEST(test_polls_and_decodes);
  RUN_TEST(test_29bit_and_lowest_id);
  RUN_TEST(test_nobody_answers);
  RUN_TEST(test_ecu_goes_away);
  RUN_TEST(test_one_pid_stops_answering);
  RUN_TEST(test_negative_response_and_pending);
  RUN_TEST(test_profile_mazda_nc);
  RUN_TEST(test_signal_kinds);
  RUN_TEST(test_profile_polls);
  RUN_TEST(test_profile_polls_only);
  RUN_TEST(test_fuel_meter);
  RUN_TEST(test_gear);
  RUN_TEST(test_profiles_fit);
  return UNITY_END();
}
