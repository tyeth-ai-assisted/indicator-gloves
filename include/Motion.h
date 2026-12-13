#pragma once

#include <Adafruit_AHRS_Mahony.h>
#include <stdint.h>
#include <math.h>

namespace glove {
struct Vec {
  float x, y, z;
  Vec operator+(Vec b) const { return {x+b.x, y+b.y, z+b.z}; }
  Vec operator-(Vec b) const { return {x-b.x, y-b.y, z-b.z}; }
  Vec operator*(float k) const { return {x*k, y*k, z*k}; }
  float dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
  Vec cross(Vec b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
  float norm() const { return sqrtf(dot(*this)); }
  Vec unit() const { return *this * (1.0f / fmaxf(norm(), 1e-6f)); }
  Vec horizontal(Vec up) const { return *this - up * dot(up); }
};

struct Rotation {
  float w;
  Vec v;
  Vec apply(Vec p) const {
    return p + v.cross(p*w + v.cross(p))*2;
  }
  Vec inverse(Vec p) const { return Rotation{w, v*(-1)}.apply(p); }
};

// Drivers supply fresh, calibrated samples in one right-handed sensor frame.
// A separate magnetometer and an integrated one use exactly the same input.
struct Reading {
  Vec accelG{}, gyroDps{}, fieldUt{}; // zero field = no fresh compass sample
};

enum class Mode { Still, Ride, Turn, Brake, Accel, Fault };
struct RGB { uint8_t r, g, b; };

inline RGB light(Mode m, uint32_t elapsed) {
  if (m == Mode::Turn && elapsed % 500 < 250) return {255, 82, 0};
  if (m == Mode::Brake) return {255, 0, 0};
  if (m == Mode::Accel) {
    uint8_t level = elapsed >= 250 ? 42 : 6 + elapsed * 36 / 250;
    return {level, level, level};
  }
  return {0, 0, 0};
}

inline RGB stageLight(Mode m, uint32_t elapsed, bool demo, bool steady, bool travelKnown) {
  if (m == Mode::Still) {
    if (demo) return {0,16,60};       // boot
    return steady ? RGB{0,50,12} : RGB{55,0,55};
  }
  if (m == Mode::Ride && !travelKnown) return {18,18,18};
  return light(m,elapsed);
}

class Motion {
 public:
  Mode mode = Mode::Still;
  float forwardG = 0, lateral = 0, elevation = 0;
  Vec forward = {1,0,0}; // signed starting direction in the mounted sensor frame
  Vec up = {}, barUp = {};
  bool usingMag = false, travelKnown = false;
  float restRemaining() const { return fmaxf(0, 1.5f-still); }
  // Signed dominant components for the two dashboard tracks. One unit
  // from the centre is the edge of the accepted band.
  float accelerationGauge = 0, rotationGauge = 0;
  bool steady() const {
    return fabsf(accelerationGauge) <= 1 && fabsf(rotationGauge) <= 1;
  }
  void reset() { *this = Motion(); }

  void sample(const Reading &r, float dt) {
    sample(r.accelG, r.gyroDps, dt, r.fieldUt);
  }

  // Accelerometer in g, angular rates in degrees/s, elapsed time in seconds.
  void sample(Vec a, Vec gyro, float dt, Vec field = {}) {
    if (!(dt > 0 && dt <= 0.15f && a.norm() < 16 && gyro.norm() < 4000)) {
      reset();
      return;
    }
    bool checking = mode == Mode::Still;
    if (checking && !tracking) {
      // A saturated first FIFO frame or a large bump cannot establish up.
      if (a.norm() < 0.5f || a.norm() > 1.5f) return;
      up = a.unit();
      initializeFrame(field);
      tracking = true;
    }
    if (!checking) gyro = gyro - bias;
    float rate = gyro.norm();
    // Don't pull gravity towards sustained braking or road shocks.
    float residual = (a-up).norm();
    filter.setKp(checking ? (residual > 0.08f ? 0.35f : 2.5f)
                          : (residual < 0.045f ? 0.9f : 0.035f));
    usingMag = fieldOK(field);
    if (usingMag)
      filter.update(gyro.x, gyro.y, gyro.z, a.x, a.y, a.z, field.x, field.y, field.z, dt);
    else
      filter.updateIMU(gyro.x, gyro.y, gyro.z, a.x, a.y, a.z, dt);
    filter.getGravityVector(&up.x, &up.y, &up.z);
    Rotation q;
    filter.getQuaternion(&q.w, &q.v.x, &q.v.y, &q.v.z);

    // Gravity follows the wrist. Small changes in pitch and roll do not
    // look like translation. Average over bumps rather than testing peaks.
    Vec linear = a-up;
    updateGauges(linear,gyro,dt);
    if (checking) {
      align(gyro, dt, field);
      return;
    }

    // Before pull-away there is no signed direction and no meaningful yaw.
    // Never interpret a guessed axis as a signal or use it to block learning.
    bool near = true;
    Vec side = vertical.cross(heading);
    float tilt = up.dot(barUp);
    if (!travelKnown) {
      if (rate < 25 && residual < 0.065f) barUp = up;
    } else {
      Vec hand = q.apply(forward);
      lateral = hand.dot(side);
      elevation = hand.z;
      float along = hand.dot(heading);
      near = along > 0.80f && tilt > 0.76f;
      if (signal(q.apply(linear), along, tilt, rate, dt)) return;

      // Follow ordinary steering, including bends that outpace the filter.
      // A change of course rotates the world heading, not the learned
      // direction in the glove. Reacquire after a missed return or U-turn.
      bool quiet = rate < 28 && residual < 0.08f;
      if (sweepAge == 0 && near && rate < 70) {
        Vec ahead = hand.horizontal(vertical).unit();
        heading = (heading + (ahead-heading)*(dt/0.30f)).unit();
        if (quiet) barUp = (barUp + (up-barUp)*(dt/5)).unit();
      }
      if (!near && sweepAge == 0 && quiet && tilt > 0.55f && fabsf(elevation)<0.65f) {
        recover += dt;
        if (recover >= 0.40f) {
          heading = hand.horizontal(vertical).unit();
          barUp = up;
          recover = 0;
        }
      } else recover = 0;
      side = vertical.cross(heading);
    }
    if (near && rate < 1.3f && residual < 0.025f) bias = bias + gyro*(dt/12);

    // Only the settled grip is useful for inferring bike acceleration.
    if (!near || rate > 45 || residual > 0.72f) settle = 0.14f;
    if (settle > 0) {
      settle -= dt;
      clearDrive();
      mode = Mode::Ride;
      return;
    }
    Vec horizontal = q.apply(a-up).horizontal(vertical);
    smooth = smooth + (horizontal-smooth)*(dt/(0.085f+dt));
    bool launched = !travelKnown;
    if (launched) {
      // The first sustained movement from rest supplies the sign as well
      // as the axis. No deadline, and a failed attempt leaves the grip set.
      if (!pullAway(q, horizontal, rate, dt)) return;
      side = vertical.cross(heading);
    }
    forwardG = smooth.dot(heading);

    // Learn the dominant line of coherent acceleration AND braking. Keep
    // its sign anchored, reject crosswise bumps and limit how fast it moves.
    if (rate < 12 && fabsf(forwardG) > 0.055f && smooth.norm() < 0.38f &&
        fabsf(smooth.dot(side)) < fabsf(forwardG) && tilt > 0.97f) {
      Vec observation = smooth.unit() * (forwardG > 0 ? 1 : -1);
      float shift = observation.dot(side) * dt / 4;
      Vec revised = (heading + side*shift).unit();
      Vec local = q.inverse(revised).horizontal(barUp).unit();
      if (local.dot(seedAxis) > 0.58f) {
        heading = revised;
        forward = local;
      }
    }
    float jitter = fabsf(horizontal.dot(heading)-forwardG);
    noise += (fminf(jitter, 0.07f)-noise)*(dt/2);
    float brake = 0.072f + noise;
    float accel = 0.050f + noise;
    slowing = forwardG < -brake ? slowing+dt : 0;
    speeding = forwardG > accel ? speeding+dt : 0;
    // Show brief events long enough to see. A confirmed change of sign
    // overrides the hold immediately, with no re-learning of the axis.
    red = fmaxf(0, red-dt);
    white = fmaxf(0, white-dt);
    if (slowing >= 0.085f || (mode == Mode::Brake && forwardG < -brake*0.55f)) {
      red = 0.40f;
      white = 0;
    } else if (launched || speeding >= 0.10f ||
               (mode == Mode::Accel && forwardG > accel*0.55f)) {
      white = 0.48f;
      red = 0;
    }
    mode = red > 0 ? Mode::Brake : white > 0 ? Mode::Accel : Mode::Ride;
  }

 private:
  Adafruit_Mahony filter;
  const static constexpr Vec vertical{0,0,1};
  Vec bias{}, heading{}, smooth{}, seedAxis{};
  Vec fieldRef{};
  float still = 0, moving = 0, recover = 0, dwell = 0, release = 0, settle = 0, turnTime = 0;
  float slowing = 0, speeding = 0, red = 0, white = 0, noise = 0;
  float sweepAge = 0, fastTime = 0, crossImpulse = 0;

  bool tracking = false;
  Vec impulse{}, filteredAccel{}, filteredRate{};
  float launchTime = 0, totalImpulse = 0;

  void endSweep() {
    sweepAge = fastTime = crossImpulse = dwell = 0;
  }

  bool signal(Vec linear, float along, float tilt, float rate, float dt) {
    float lift = fmaxf(0,elevation);
    float departure = sqrtf(lateral*lateral + lift*lift);
    if (mode == Mode::Turn) {
      turnTime += dt;
      bool away = departure > 0.54f && elevation > -0.50f &&
                  along > -0.60f && rate < 110;
      release = away ? 0 : release+dt;
      if (release < 0.16f && turnTime < 25) return true;
      mode = Mode::Ride;
      settle = 0.25f;
      return false;
    }

    // One attempt per swing, starting from a recent grip. A static angle
    // or a small shake at the far end cannot re-arm the signal.
    if (sweepAge == 0 && !(along > 0.87f && tilt > 0.80f && rate > 70))
      return false;
    sweepAge += dt;
    if (rate > 70) fastTime += dt;
    float across = fabsf(linear.dot(vertical.cross(heading)));
    crossImpulse += fminf(0.5f, across + fabsf(linear.z))*dt;
    if (sweepAge > 1.45f || along < -0.45f || elevation < -0.5f ||
        (rate < 25 && along > 0.85f && sweepAge > 0.12f)) {
      endSweep();
      return false;
    }
    // A level signal needs some actual arm motion. Pure yaw also occurs
    // when repositioning the device. A pronounced lift can stand alone.
    bool gesture = departure > 0.81f && fastTime >= 0.08f &&
                   (crossImpulse > 0.022f || lift > 0.72f);
    bool settled = rate < 25 && linear.norm() < 0.16f;
    dwell = gesture && settled ? dwell+dt : 0;
    if (dwell < 0.32f) return false;
    mode = Mode::Turn;
    release = turnTime = 0;
    endSweep();
    clearDrive();
    return true;
  }

  void clearLaunch() {
    impulse = {};
    launchTime = totalImpulse = 0;
  }

  void clearDrive() {
    clearLaunch();
    smooth = {};
    forwardG = red = white = slowing = speeding = 0;
  }

  // Reject field strength changes and directional jumps (e.g. a magnetic
  // connector). This gate cannot correct an uncalibrated or distorted field.
  bool fieldOK(Vec field) {
    if (fieldRef.dot(fieldRef) == 0) return false;
    Rotation q;
    filter.getQuaternion(&q.w, &q.v.x, &q.v.y, &q.v.z);
    Vec earth = q.apply(field);
    return (earth-fieldRef).norm() < 0.22f*fieldRef.norm() &&
           earth.x > 0 && fabsf(earth.y) < 0.5f*earth.x;
  }

  static float signedLevel(Vec v, float tolerance) {
    float axis = fabsf(v.x) > fabsf(v.y) ? v.x : v.y;
    if (fabsf(v.z) > fabsf(axis)) axis = v.z;
    return copysignf(v.norm()/tolerance,axis);
  }

  void updateGauges(Vec linear, Vec gyro, float dt) {
    float k = dt/(0.085f+dt);
    filteredAccel = filteredAccel + (linear-filteredAccel)*k;
    filteredRate = filteredRate + (gyro-filteredRate)*(dt/(0.030f+dt));
    accelerationGauge = signedLevel(filteredAccel,0.065f);
    rotationGauge = signedLevel(filteredRate,18.0f);
  }

  void align(Vec gyro, float dt, Vec field) {
    // Pause through a wobble. Only prolonged movement erodes progress.
    if (!steady()) {
      moving += dt;
      if (moving > 0.35f) still = fmaxf(0,still-2*dt);
      return;
    }
    moving = 0;
    still += dt;
    bias = bias + (gyro-bias)*(dt/still);
    if (still < 1.5f) return;
    if (bias.norm() > 3) bias = {};
    initializeFrame(field);
    mode = Mode::Ride;
  }

  bool pullAway(Rotation q, Vec horizontal, float rate, float dt) {
    // Require real sustained input, not the decay of a filtered spike.
    float strength = horizontal.norm();
    if (rate > 38 || strength < 0.025f || strength > 0.55f ||
        horizontal.dot(impulse) < 0) {
      clearLaunch();
      return false;
    }
    impulse = impulse + horizontal*dt;
    totalImpulse += strength*dt;
    launchTime += dt;
    if (launchTime < 0.125f || impulse.norm() < 0.014f) return false;
    if (impulse.norm() < 0.85f*totalImpulse) {
      clearLaunch();
      return false;
    }
    heading = impulse.unit();
    barUp = up;
    seedAxis = forward = q.inverse(heading).horizontal(barUp).unit();
    travelKnown = true;
    clearLaunch();
    return true;
  }

  void initializeFrame(Vec field) {
    barUp = up = up.unit();
    Vec v = up.cross(vertical);
    float w = 1 + up.z;
    float n = sqrtf(w*w + v.dot(v));
    Rotation q = n < 0.001f ? Rotation{0,{1,0,0}} : Rotation{w/n,v*(1/n)};
    // Mahony's nine-axis update expects magnetic north along world +X.
    // Seed that yaw before recording the grip so it can't look like a swing.
    fieldRef = {};
    Vec earth = q.apply(field);
    if (earth.norm() > 15 && earth.norm() < 80 &&
        earth.horizontal(vertical).norm() > 5) {
      float half = -0.5f*atan2f(earth.y, earth.x);
      Vec z = vertical*sinf(half);
      float c = cosf(half);
      q = {c*q.w-z.dot(q.v), q.v*c + z*q.w + z.cross(q.v)};
      fieldRef = q.apply(field);
    }
    filter.setQuaternion(q.w, q.v.x, q.v.y, q.v.z);
    Vec projected = forward.horizontal(up);
    if (projected.norm() < 0.3f) projected = Vec{0,1,0}.horizontal(up);
    if (projected.norm() < 0.3f) projected = Vec{1,0,0}.horizontal(up);
    seedAxis = forward = projected.unit();
    heading = q.apply(forward).horizontal(vertical).unit();
  }
};
} // namespace glove
