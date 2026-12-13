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

inline Reading mpu6050(const uint8_t *frame) {
  // MPU6050 writes big-endian acceleration followed by gyro.
  uint8_t little[12];
  for (int i=0; i<12; ++i) little[i] = frame[i^1];
  return {xyz(little, 1.f/8192), xyz(little+6, 1.f/32.8f)};
}
inline bool dsow(const uint8_t *frame, Reading &reading) {
  const uint8_t *a = frame, *g = frame+7;
  if ((a[0] >> 3) == 1) { g = frame; a = frame+7; }
  // Uncompressed gyro tag 1 and accelerometer tag 2 in the same time slot.
  if ((g[0] >> 3) != 1 || (a[0] >> 3) != 2 || ((a[0]^g[0]) & 6))
    return false;
  reading = {xyz(a+1, .000122f), xyz(g+1, .035f)};
  return true;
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
