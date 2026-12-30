// Fuel used and distance driven, added up from the fuel flow (L/h) and the speed (km/h): since
// the last reset (with the fuel economy that follows), in the last minute and in the last hour.
// Also smooths the flow for display. No I/O here; unit-tested on the host.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace obd {

class FuelMeter {
 public:
  // The displayed flow is the mean of the samples of the last kSmoothMs.
  static constexpr uint32_t kSmoothMs = 100;
  // Two updates further apart than this are not joined up: nothing is known about the gap.
  static constexpr uint32_t kMaxStepMs = 250;
  // Fuel economy is given once this much fuel was used in the period (1 mL), and never above this.
  static constexpr int64_t kMaxKmPerLMilli = 999900;

  void reset();
  // Call every few tens of ms while the car's data is coming in, with what is known right now.
  void update(uint32_t nowMs, bool haveFlow, int64_t lphMilli, bool haveSpeed, int64_t kmhMilli);

  bool flowMilli(int64_t& lphMilli) const;  // smoothed; false when there is no flow value now
  int64_t fuelMilliL() const;               // since the reset
  int64_t distanceM() const;                // since the reset, while the flow was known too
  // km per litre since the reset, in thousandths. False while too little fuel was used to tell.
  bool economyMilli(int64_t& out) const;
  // Fuel used in the last 60 s (so litres per minute) and in the last 60 min (litres per hour),
  // in millionths of a litre. Less than the going rate until that much time has passed.
  int64_t fuelMicroL1m() const;
  int64_t fuelMicroL1h() const;

  // ,"fuel_lph":..,"fuel_l":..,"fuel_l_1m":..,"fuel_l_1h":..,"trip_km":..,"km_per_l":..
  // appended at buf[n]. Returns the new length, or 0 if it does not fit.
  size_t appendJson(char* buf, size_t size, size_t n) const;

 private:
  // Sums of (L/h in thousandths) * ms and (km/h in thousandths) * ms: 3.6e9 is one litre / one km.
  void roll(uint32_t nowMs);

  static constexpr size_t kSamples = 8;
  struct Sample {
    uint32_t atMs;
    int32_t lphMilli;
  };
  Sample samples_[kSamples] = {};
  size_t sampleCount_ = 0;
  bool started_ = false;
  uint32_t lastMs_ = 0;
  uint64_t fuelAll_ = 0;             // all the fuel
  uint64_t fuel_ = 0, dist_ = 0;     // while both flow and speed were known
  uint32_t sec_[60] = {};            // fuel of the last minute, one bucket per second
  uint32_t min_[60] = {};            // fuel of the last hour, one per minute (sums / 64)
  uint32_t secNo_ = 0, minNo_ = 0;
};

}  // namespace obd
