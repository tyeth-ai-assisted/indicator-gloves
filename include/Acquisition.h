#pragma once
#include "Motion.h"

namespace glove {
namespace fifo {
// Keep each transfer below Wire's 128-byte buffer, even with tagged frames.
constexpr unsigned limit = 8;
struct Batch {
  Reading frames[limit]{};
  unsigned count = 0;
  unsigned pending = 0; // complete frames available when the count was read
  uint32_t observed = 0;
  unsigned hz = 0;
};

inline uint16_t le16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
inline Vec xyz(const uint8_t *p, float unit) {
  return Vec{float(int16_t(le16(p))), float(int16_t(le16(p+2))),
             float(int16_t(le16(p+4)))} * unit;
}
inline Reading bmi270(const uint8_t *frame) {
  return {xyz(frame+6, 1.f/4096), xyz(frame, 2000.f/32768)};
}

// Host microsecond estimates. Use FIFO depth to date the oldest sample, then
// follow the sensor cadence. Correct oscillator drift slowly instead of
// giving a whole burst the timestamp of its I2C transaction.
class Clock {
  uint32_t last = 0, period = 0;
  bool valid = false;
 public:
  void reset() { valid = false; }

  void begin(uint32_t observed, unsigned pending, unsigned hz) {
    period = (1000000u + hz/2) / hz;
    uint32_t oldest = observed - (pending-1)*period;
    int32_t error = int32_t(oldest - (last+period));
    if (!valid || error > int32_t(period*4)) {
      last = oldest - period;
      valid = true;
    } else {
      // Observing any phase in [0, period) is expected. Small, bounded
      // corrections preserve ordering even with long I2C/display stalls.
      int32_t correction = (error - int32_t(period/2)) / 16;
      int32_t bound = int32_t(period/16);
      if (correction > bound) correction = bound;
      if (correction < -bound) correction = -bound;
      last += correction;
    }
  }

  uint32_t next() { return last += period; }
};
} // namespace fifo
} // namespace glove
