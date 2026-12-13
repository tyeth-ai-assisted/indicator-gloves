#pragma once

#include "Motion.h"

namespace glove {

// Capture only the leading impulse of a short straight slide. A stop at
// the far end has the opposite sign. Never learn from that second impulse.
struct ForwardSetup {
  enum class Step { Rest, Slide, Retry, Confirm };
  Step step = Step::Rest;
  Vec rest{}, direction{};
  float steady = 0, duration = 0;
  const char *reason = "";

  void retry(const char *why) {
    step = Step::Retry;
    steady = duration = 0;
    direction = {};
    reason = why;
  }

  void sample(const Reading &r, float dt) {
    if (step == Step::Confirm) return;
    if (!(dt > 0 && dt <= 0.15f)) return retry("Sensor gap");
    float speed = r.gyroDps.norm();
    if (step != Step::Slide) {
      bool moving = speed > 6 || fabsf(r.accelG.norm()-1) > 0.12f ||
                    (steady > 0 && (r.accelG-rest).norm() > 0.045f);
      if (moving) {
        steady = 0;
        return;
      }
      steady += dt;
      rest = rest + (r.accelG-rest)*(dt/steady);
      if (steady >= 0.7f) step = Step::Slide;
      return;
    }
    if (speed > 22) return retry("Keep angle steady");
    Vec up = rest.unit();
    Vec delta = r.accelG-rest;
    if (fabsf(delta.dot(up)) > 0.18f) return retry("Keep hand level");
    Vec push = delta.horizontal(up);
    if (!duration && push.norm() < 0.065f) return;
    if (push.norm() > 0.7f || (duration > 0 && direction.dot(push) < 0))
      return retry("Try a smooth slide");
    direction = direction + push*dt;
    duration += dt;
    if (duration < 0.085f) return;
    if (direction.norm() < 0.005f) return retry("Slide a bit faster");
    direction = direction.unit();
    step = Step::Confirm;
  }
};

} // namespace glove
