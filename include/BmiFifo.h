#pragma once
#include <M5Unified.h>
#include "Acquisition.h"

namespace glove {
namespace fifo {
// M5Unified owns BMI270 firmware loading, power and shared bus access.
// The Nesso uses the native XYZ order. Read paired gyro + accel frames.
class BmiFifo {
  static constexpr uint8_t address = 0x68;
  static bool write(uint8_t reg, uint8_t value) {
    return M5.In_I2C.writeRegister8(address, reg, value, 400000);
  }
  static bool read(uint8_t reg, uint8_t *out, unsigned size) {
    return M5.In_I2C.readRegister(address, reg, out, size, 400000);
  }
 public:
  static bool begin() {
    // Equal 200 Hz ODRs, ±8 g and ±2000 dps. FIFO_DOWNS selects both
    // filtered paths, no decimation. Stop on full, no AUX/time/header.
    if (!write(0x49, 0x00) || !write(0x40, 0xa9) || !write(0x41, 2) ||
        !write(0x42, 0xa9) || !write(0x43, 0) || !write(0x45, 0x88) ||
        !write(0x48, 0x01) || !write(0x49, 0xc0))
      return false;
    // The first frames after an ODR change can contain startup transients.
    // Never use these to seed the grip's initial gravity vector.
    delay(50);
    if (!write(0x7e, 0xb0)) return false;
    delay(2);
    uint8_t conf;
    return read(0x49, &conf, 1) && conf == 0xc0;
  }

  static bool drain(Batch &batch) {
    uint8_t length[2], bytes[12*limit];
    batch.observed = micros();
    if (!read(0x24, length, 2)) return false;
    unsigned size = le16(length) & 0x3fff;
    // Leave headroom for one more frame while a read is in flight.
    if (size >= 2048-24 || size % 12) return false;
    batch.hz = 200;
    batch.pending = size/12;
    batch.count = batch.pending < limit ? batch.pending : limit;
    if (!batch.count) return true;
    if (!read(0x26, bytes, batch.count*12)) return false;
    for (unsigned i=0; i<batch.count; ++i)
      batch.frames[i] = bmi270(bytes + i*12);
    return true;
  }
};
} // namespace fifo
} // namespace glove
