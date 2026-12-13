// Compiles the same Mahony filter and gesture logic as the firmware.
#include "Motion.h"
#include "ForwardSetup.h"
#include "Startup.h"
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
using namespace glove;

constexpr Vec flat{0,0,1};
void feed(Motion &m, int ticks, Vec a = flat, Vec g = {}) {
  for (int i=0; i<ticks; ++i) m.sample(a,g,0.01f);
}
Motion grip() {
  Motion m;
  feed(m,170);
  assert(m.mode == Mode::Ride);
  return m;
}
void pitch(Motion &m, float from, float to) {
  for (int i=1;i<=60;++i) {
    float t = (from + (to-from)*i/60)*0.017453293f;
    m.sample({sinf(t),0,cosf(t)}, {0,(from-to)/0.6f,0}, 0.01f);
  }
}

int main() {
  Startup boot;
  boot.start = 600;
  assert(boot.remainingTenths(600) == 18 && boot.phase(600) == Mode::Still);
  assert(boot.phase(800) == Mode::Accel && boot.phase(1100) == Mode::Brake);
  assert(boot.phase(1400) == Mode::Turn && boot.remainingTenths(2399) == 1);
  assert(!boot.update(2400) && !boot.update(601));
  boot = {};
  assert(boot.consume(true) && !boot.active);
  assert(boot.consume(true) && boot.consume(false) && !boot.consume(false));
  assert(!boot.update(500));
  Motion m;
  feed(m,140);
  assert(m.mode == Mode::Still && m.restRemaining() > 0);
  feed(m,150,flat,{0,20,0});
  assert(m.mode == Mode::Still);
  feed(m,170,flat,{0,0,1});
  feed(m,2000,flat,{0,0,1});
  assert(m.mode == Mode::Ride && fabsf(m.lateral) < 0.01f);

  for (int sign : {-1,1}) {
    m = grip();
    feed(m,60,flat,{0,0,sign*120.f});
    feed(m,35);
    assert(m.mode == Mode::Turn);
    for (int i=0; i<2000; ++i) {
      m.sample(flat,{0,0,0.25f},0.01f);
      assert(m.mode == Mode::Turn);
    }
    feed(m,60,flat,{0,0,-sign*120.f});
    feed(m,60);
    assert(m.mode == Mode::Ride);
  }
  m = grip();
  pitch(m,0,65);
  feed(m,50,{0.9063f,0,0.4226f});
  assert(m.mode == Mode::Turn);
  pitch(m,65,-85);
  feed(m,100,{-0.9962f,0,0.0872f});
  assert(m.mode == Mode::Ride);
  pitch(m,-85,0);
  feed(m,100);
  assert(m.mode == Mode::Ride);

  m = grip();
  for (int i=0; i<4000; ++i) {
    m.sample(flat,{0,0,i<2000 ? 30.f : -25.f},0.01f);
    assert(m.mode == Mode::Ride);
  }
  feed(m,180);
  feed(m,50,flat,{0,0,150});
  feed(m,60);
  assert(m.mode == Mode::Turn);
  feed(m,2600);
  assert(m.mode == Mode::Ride);

  m = grip();
  feed(m,4,{-0.5f,0,1});
  feed(m,40);
  assert(m.mode == Mode::Ride);
  for (int i=0;i<600;++i) {
    m.sample({i%2 ? -0.17f : 0.17f,0,1},{},0.01f);
    assert(m.mode == Mode::Ride);
  }
  feed(m,600);
  feed(m,50,{0.115f,0,1});
  assert(m.mode == Mode::Accel);
  feed(m,45,{-0.16f,0,1});
  assert(m.mode == Mode::Brake);
  feed(m,25);
  assert(m.mode == Mode::Brake);
  feed(m,100);
  assert(m.mode == Mode::Ride);

  m = grip();
  feed(m,250,{0.13f,0.055f,1});
  assert(m.forward.y > 0.08f && m.mode == Mode::Accel);
  m.sample(flat,{},0.2f);
  assert(m.mode == Mode::Still);

  ForwardSetup setup;
  auto slide = [&](int n, Vec a, Vec g = {}) {
    while (n--) setup.sample({a,g,{}},0.01f);
  };
  slide(90,flat);
  assert(setup.step == ForwardSetup::Step::Slide);
  slide(10,flat,{50,0,0});
  assert(setup.step == ForwardSetup::Step::Retry);
  slide(90,flat);
  slide(1,{0.14f,0,1});
  slide(10,flat);
  assert(setup.step == ForwardSetup::Step::Retry);
  slide(90,flat);
  slide(14,{0,0.12f,1});
  slide(30,{0,-0.14f,1});
  assert(setup.step == ForwardSetup::Step::Confirm && setup.direction.y > 0.99f);
  m.reset(setup.direction);
  feed(m,170);
  feed(m,50,{0,-0.17f,1});
  assert(m.mode == Mode::Brake);
  assert(light(Mode::Turn,249).g == 82 && light(Mode::Turn,250).r == 0);
  assert(light(Mode::Turn,500).r == 255 && light(Mode::Brake,10).g == 0);
  assert(light(Mode::Accel,100).r < light(Mode::Accel,500).r);
  assert(light(Mode::Fault,0).r == 0);
  m = Motion{};
  Reading r{flat, {}, {0,24,-39}};
  for (int i=0;i<200;++i) m.sample(r,0.01f);
  assert(m.usingMag && fabsf(m.lateral)<0.01f);
  m.sample(flat,{},0.01f,{0,-24,-39});
  assert(!m.usingMag);
  m.sample(flat,{},0.01f,{0,48,-78});
  assert(!m.usingMag);
  feed(m,50,flat,{0,0,180});
  feed(m,40);
  assert(!m.usingMag && m.mode == Mode::Turn);
  m.sample(flat,{},0.01f,{24,0,-39});
  assert(m.usingMag && m.mode == Mode::Turn);
  puts("PASS: alignment, relative yaw, lift/drop, steering, vibration, drive, learning, timeout, lights and magnetometer fallback");
}
