#include "fuel.h"

#include <stdio.h>
#include <string.h>

#include "obd.h"

namespace obd {

static constexpr uint64_t kUnit = 3600000000ULL;  // one litre, one km

void FuelMeter::reset() { *this = FuelMeter(); }

// Moves to the bucket of `nowMs`, emptying the ones that were skipped.
void FuelMeter::roll(uint32_t nowMs) {
  const uint32_t secNo = nowMs / 1000, minNo = nowMs / 60000;
  if (!started_) {
    secNo_ = secNo;
    minNo_ = minNo;
    return;
  }
  for (uint32_t k = 0; secNo_ != secNo && k < 60; k++) sec_[++secNo_ % 60] = {};
  secNo_ = secNo;
  for (uint32_t k = 0; minNo_ != minNo && k < 60; k++) min_[++minNo_ % 60] = {};
  minNo_ = minNo;
}

void FuelMeter::update(uint32_t nowMs, bool haveFlow, int64_t lphMilli, bool haveSpeed, int64_t kmhMilli) {
  if (lphMilli < 0) lphMilli = 0;
  if (kmhMilli < 0) kmhMilli = 0;
  if (lphMilli > 1000000) lphMilli = 1000000;
  if (kmhMilli > 1000000) kmhMilli = 1000000;
  roll(nowMs);
  uint32_t dt = started_ ? nowMs - lastMs_ : 0;
  if (dt > kMaxStepMs) dt = 0;
  started_ = true;
  lastMs_ = nowMs;

  // Samples for the displayed flow: only those of the last kSmoothMs are kept.
  size_t keep = 0;
  for (size_t i = 0; i < sampleCount_; i++) {
    if (haveFlow && nowMs - samples_[i].atMs < kSmoothMs) samples_[keep++] = samples_[i];
  }
  sampleCount_ = keep;
  if (haveFlow) {
    if (sampleCount_ == kSamples) {
      memmove(samples_, samples_ + 1, sizeof(Sample) * (kSamples - 1));
      sampleCount_--;
    }
    samples_[sampleCount_++] = {nowMs, static_cast<int32_t>(lphMilli)};
  }

  if (!haveFlow || !dt) return;
  const uint64_t f = static_cast<uint64_t>(lphMilli) * dt;
  fuelAll_ += f;
  if (!haveSpeed) return;
  const uint64_t d = static_cast<uint64_t>(kmhMilli) * dt;
  fuel_ += f;
  dist_ += d;
  sec_[secNo_ % 60].fuel += f;
  sec_[secNo_ % 60].dist += d;
  min_[minNo_ % 60].fuel += f >> 6;
  min_[minNo_ % 60].dist += d >> 6;
}

bool FuelMeter::flowMilli(int64_t& lphMilli) const {
  if (!sampleCount_) return false;
  int64_t sum = 0;
  for (size_t i = 0; i < sampleCount_; i++) sum += samples_[i].lphMilli;
  lphMilli = sum / static_cast<int64_t>(sampleCount_);
  return true;
}

int64_t FuelMeter::fuelMilliL() const { return (fuelAll_ + kUnit / 2000) / (kUnit / 1000); }
int64_t FuelMeter::distanceM() const { return (dist_ + kUnit / 2000) / (kUnit / 1000); }

bool FuelMeter::ratio(uint64_t fuel, uint64_t dist, int64_t& out) {
  if (fuel < kUnit / 1000) return false;  // under 1 mL
  const uint64_t r = dist * 1000 / fuel;
  out = r > static_cast<uint64_t>(kMaxKmPerLMilli) ? kMaxKmPerLMilli : static_cast<int64_t>(r);
  return true;
}

bool FuelMeter::economyMilli(int64_t& out) const { return ratio(fuel_, dist_, out); }

bool FuelMeter::economyMilli1m(int64_t& out) const {
  uint64_t f = 0, d = 0;
  for (const Sum& s : sec_) {
    f += s.fuel;
    d += s.dist;
  }
  return ratio(f, d, out);
}

bool FuelMeter::economyMilli1h(int64_t& out) const {
  uint64_t f = 0, d = 0;
  for (const Sum& s : min_) {
    f += static_cast<uint64_t>(s.fuel) << 6;
    d += static_cast<uint64_t>(s.dist) << 6;
  }
  return ratio(f, d, out);
}

size_t FuelMeter::appendJson(char* buf, size_t size, size_t n) const {
  bool ok = n < size;
  auto add = [&](const char* key, int64_t milli, int decimals) {
    if (!ok) return;
    const int w = snprintf(buf + n, size - n, ",\"%s\":", key);
    const size_t end = (w <= 0 || static_cast<size_t>(w) >= size - n) ? 0 : appendFixed(buf, size, n + w, milli, decimals);
    ok = end != 0;
    if (ok) n = end;
  };
  int64_t v;
  if (flowMilli(v)) add("fuel_lph", v, 2);
  add("fuel_l", fuelMilliL(), 3);
  add("trip_km", distanceM(), 2);
  if (economyMilli(v)) add("km_per_l", v, 1);
  if (economyMilli1m(v)) add("km_per_l_1m", v, 1);
  if (economyMilli1h(v)) add("km_per_l_1h", v, 1);
  return ok ? n : 0;
}

}  // namespace obd
