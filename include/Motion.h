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
      if (a.norm() < 0.5f) return;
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

    // Track a local horizontal travel frame. Its heading follows gradual
    // steering, but freezes during a swing and while the hand is away.
    Vec axis = forward.horizontal(barUp).unit();
    Vec hand = q.apply(axis);
    Vec side = vertical.cross(heading);
    lateral = hand.dot(side);
    elevation = hand.z;
    float along = hand.dot(heading);
    float tilt = up.dot(barUp);
    bool near = along > 0.80f && tilt > 0.76f;
    bool hanging = elevation < -0.52f;
    if (rate > 40) swing = 1.6f;
    else swing = fmaxf(0, swing-dt);

    // A broad cone with hysteresis. A level sideways sweep has no gravity
    // change at all, so use relative gyro heading as well as lift.
    bool held = mode == Mode::Turn;
    float lift = fmaxf(0, elevation);
    float departure = sqrtf(lateral*lateral + lift*lift);
    bool away = departure > (held ? 0.46f : 0.68f);
    bool candidate = away && !hanging && (held || swing > 0) &&
                     rate < (held ? 180 : 65) && (held || residual < 0.36f);
    if (held) {
      release = candidate ? 0 : release+dt;
      turnTime += dt;
      if (release < 0.19f && turnTime < 25) return;
      // Retire a stale reference without requiring a particular return angle.
      if (turnTime >= 25) swing = dwell = 0;
      mode = Mode::Ride;
      release = 0;
      settle = 0.32f;
    }
    dwell = candidate ? dwell+dt : 0;
    if (dwell >= 0.24f) {
      mode = Mode::Turn;
      turnTime = 0;
      clearDrive();
      return;
    }

    if (near && rate < 40 && swing == 0) {
      heading = (heading + (hand.horizontal(vertical).unit()-heading)*(dt/0.68f)).unit();
      if (residual < 0.08f) barUp = (barUp + (up-barUp)*(dt/6)).unit();
      if (rate < 1.3f && residual < 0.025f) bias = bias + gyro*(dt/12);
    }

    // Only the settled grip is useful for inferring bike acceleration.
    if (!near || rate > 35 || residual > 0.72f) settle = 0.20f;
    if (settle > 0) {
      settle -= dt;
      clearDrive();
      mode = Mode::Ride;
      return;
    }
    Vec horizontal = q.apply(a-up).horizontal(vertical);
    smooth = smooth + (horizontal-smooth)*(dt/(0.085f+dt));
    if (!travelKnown) {
      // The first sustained movement from rest supplies the sign as well
      // as the axis. No deadline, and a failed attempt leaves the grip set.
      if (!pullAway(q, horizontal, rate, tilt, dt)) return;
      side = vertical.cross(heading);
      speeding = 0.15f;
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
    float brake = 0.080f + noise;
    float accel = 0.058f + noise;
    slowing = forwardG < -brake ? slowing+dt : 0;
    speeding = forwardG > accel ? speeding+dt : 0;
    if (slowing >= 0.11f || (mode == Mode::Brake && forwardG < -brake*0.55f))
      red = 0.40f;
    else red = fmaxf(0, red-dt);
    if (red > 0) mode = Mode::Brake;
    else if (speeding >= 0.14f || (mode == Mode::Accel && forwardG > accel*0.55f))
      mode = Mode::Accel;
    else mode = Mode::Ride;
  }

 private:
  Adafruit_Mahony filter;
  const static constexpr Vec vertical{0,0,1};
  Vec bias{}, heading{}, smooth{}, seedAxis{};
  Vec fieldRef{};
  float still = 0, moving = 0, swing = 0, dwell = 0, release = 0, settle = 0, turnTime = 0;
  float slowing = 0, speeding = 0, red = 0, noise = 0;

  bool tracking = false;
  Vec impulse{}, filteredAccel{}, filteredRate{};
  float launchTime = 0, totalImpulse = 0;

  void clearLaunch() {
    impulse = {};
    launchTime = totalImpulse = 0;
  }

  void clearDrive() {
    clearLaunch();
    smooth = {};
    forwardG = red = slowing = speeding = 0;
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

  bool pullAway(Rotation q, Vec horizontal, float rate, float tilt, float dt) {
    float strength = smooth.norm();
    if (rate > 30 || tilt < 0.90f || strength < 0.032f ||
        horizontal.norm() > 0.48f || smooth.dot(impulse) < 0) {
      clearLaunch();
      return false;
    }
    impulse = impulse + smooth*dt;
    totalImpulse += strength*dt;
    launchTime += dt;
    if (launchTime < 0.34f || impulse.norm() < 0.021f) return false;
    if (impulse.norm() < 0.85f*totalImpulse) {
      clearLaunch();
      return false;
    }
    heading = impulse.unit();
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
