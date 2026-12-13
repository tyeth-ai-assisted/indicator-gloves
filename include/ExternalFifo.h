#pragma once
#include <Wire.h>
#include "Acquisition.h"

namespace glove {
namespace fifo {
// The Adafruit driver handles identification, reset, ODR and full scales.
// The same Wire object and detected address are used for the FIFO registers.
class ExternalFifo {
  TwoWire &bus;
  uint8_t address = 0;
  bool write(uint8_t reg, uint8_t value) {
    bus.beginTransmission(address);
    bus.write(reg);
    bus.write(value);
    return bus.endTransmission() == 0;
  }
  bool read(uint8_t reg, uint8_t *out, size_t len) {
    bus.beginTransmission(address);
    bus.write(reg);
    if (bus.endTransmission(false) || bus.requestFrom(address, len) != len)
      return false;
    for (size_t i=0; i<len; ++i) out[i] = uint8_t(bus.read());
    return true;
  }
 public:
  explicit ExternalFifo(TwoWire &wire) : bus(wire) {}

  bool begin(uint8_t addr) {
    address = addr;
#ifdef GLOVE_MPU6050
    // Disable, flush, then enable accel and all three gyro axes only.
    return write(0x23, 0) && write(0x6a, 0) && write(0x6a, 4) &&
           write(0x23, 0x78) && write(0x6a, 0x40);
#else
    // Bypass clears the queue. Equal 208 Hz batch rates, no compression,
    // no temperature or time tags. Stop on full to avoid mixing epochs.
    return write(0x0a, 0) && write(0x08, 0) && write(0x09, 0x55) &&
           write(0x0a, 1);
#endif
  }

  bool drain(Batch &batch) {
    uint8_t status[2];
    batch.observed = micros();
#ifdef GLOVE_MPU6050
    uint8_t bytes[12*limit], flags;
    if (!read(0x3a, &flags, 1) || (flags & 0x10) || !read(0x72, status, 2))
      return false;
    unsigned size = (unsigned(status[0])<<8) | status[1];
    if (size >= 1024-24) return false;
    batch.hz = 200;
    batch.pending = size/12; // leave an in-progress frame for next time
    batch.count = batch.pending < limit ? batch.pending : limit;
    if (!batch.count) return true;
    if (!read(0x74, bytes, batch.count*12)) return false;
    for (unsigned i=0; i<batch.count; ++i)
      batch.frames[i] = mpu6050(bytes + 12*i);
#else
    // STATUS1/2 count tagged 7-byte words. Only pop complete pairs.
    if (!read(0x3a, status, 2) || (status[1] & 0x68)) return false;
    batch.hz = 208;
    batch.pending = (le16(status) & 0x3ff) / 2;
    batch.count = batch.pending < limit ? batch.pending : limit;
    if (!batch.count) return true;
    uint8_t bytes[14*limit];
    if (!read(0x78, bytes, batch.count*14)) return false;
    for (unsigned i=0; i<batch.count; ++i)
      if (!dsow(bytes + 14*i, batch.frames[i])) return false;
#endif
    return true;
  }
};
} // namespace fifo
} // namespace glove
