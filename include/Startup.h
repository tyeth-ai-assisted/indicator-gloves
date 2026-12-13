#pragma once
#include "Motion.h"

namespace glove {
struct Startup {
  static constexpr uint32_t length = 1800;
  uint32_t start = 0;
  bool active = true;
  bool swallowingPress = false;

  bool consume(bool down) {
    if (active && down) {
      active = false;
      swallowingPress = true;
    }
    if (!swallowingPress) return false;
    if (!down) swallowingPress = false;
    return true;
  }

  // No command re-arms this latch, including after millis() wraps.
  bool update(uint32_t now) {
    if (now-start >= length) active = false;
    return active;
  }
  uint32_t remainingTenths(uint32_t now) const {
    return active ? (length-(now-start)+99)/100 : 0;
  }
  Mode phase(uint32_t now) const {
    uint32_t t = now-start;
    if (t < 200) return Mode::Still;
    if (t < 500) return Mode::Accel;
    if (t < 800) return Mode::Brake;
    return Mode::Turn;
  }
};
} // namespace glove
