// Compiles the same Mahony filter and gesture logic as the firmware.
#include "Motion.h"
#include "Startup.h"
#include "Acquisition.h"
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
Motion riding() {
  Motion m = grip();
  feed(m,55,{0.11f,0,1});
  assert(m.travelKnown && m.mode == Mode::Accel);
  feed(m,130);
  assert(m.mode == Mode::Ride);
  return m;
}
// A level sideways reach, including a lateral push and stop in world axes.
void reach(Motion &m, int sign) {
  for (int i=0;i<60;++i) {
    float yaw = sign * (i+1)*1.2f*0.017453293f;
    float side = sign * (i<24 ? 0.14f : i>=36 ? -0.14f : 0.f);
    m.sample({side*sinf(yaw),side*cosf(yaw),1},{0,0,sign*120.f},0.01f);
  }
  feed(m,40);
}
void pitch(Motion &m, float from, float to) {
  for (int i=1;i<=60;++i) {
    float t = (from + (to-from)*i/60)*0.017453293f;
    m.sample({sinf(t),0,cosf(t)}, {0,(from-to)/0.6f,0}, 0.01f);
  }
}

int main() {
  Motion startup;
  startup.sample({-8,-8,-8}, {-2000,-2000,-2000}, .005f);
  for (int i=0; i<320; ++i) startup.sample(flat,{},.005f);
  assert(startup.mode == Mode::Ride);

  const uint8_t bosch[] = {0,64, 0,192, 0,0, 0,240, 0,16, 0,0};
  auto frame = fifo::bmi270(bosch);
  assert(frame.accelG.x == -1 && frame.accelG.y == 1);
  assert(frame.gyroDps.x == 1000 && frame.gyroDps.y == -1000);
  const uint8_t invensense[] = {0xe0,0, 0,0, 0x20,0, 0x0c,0xd0, 0,0, 0,0};
  frame = fifo::mpu6050(invensense);
  assert(frame.accelG.x == -1 && frame.accelG.z == 1);
  assert(fabsf(frame.gyroDps.x - 100) < 0.001f);
  uint8_t st[] = {0x0a, 0x9c,0xff, 0,0, 0,0, 0x12, 0,0, 0,0, 0,0x20};
  assert(fifo::dsow(st, frame));
  assert(fabsf(frame.accelG.z - 1) < 0.001f && fabsf(frame.gyroDps.x + 3.5f) < 0.001f);
  st[7] = 0x14;
  assert(!fifo::dsow(st, frame)); // different time slots
  st[7] = st[0];
  assert(!fifo::dsow(st, frame)); // duplicate gyro
  fifo::Clock clock;
  // Ten frames queued across micros() wrap, split into two bus reads.
  uint32_t end = 20000;
  clock.begin(end,10,200);
  auto first = clock.next();
  assert(first == end - 45000);
  uint32_t last = first;
  for (int i=1; i<8; ++i) {
    auto us = clock.next();
    assert(us-last == 5000);
    last = us;
  }
  clock.begin(end+1000,2,200);
  auto ninth = clock.next();
  assert(ninth-last > 4600 && ninth-last < 5400);
  assert(clock.next()-ninth == 5000);
  clock.begin(200000,1,200);
  assert(clock.next() == 200000);
  clock.reset();
  clock.begin(301000,1,208);
  assert(clock.next() == 301000);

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
    m = riding();
    reach(m,sign);
    assert(m.mode == Mode::Turn);
    for (int i=0; i<2000; ++i) {
      m.sample(flat,{0,0,0.25f},0.01f);
      assert(m.mode == Mode::Turn);
    }
    feed(m,60,flat,{0,0,-sign*120.f});
    feed(m,60);
    assert(m.mode == Mode::Ride);
  }
  m = riding();
  pitch(m,0,65);
  feed(m,50,{0.9063f,0,0.4226f});
  assert(m.mode == Mode::Turn);
  pitch(m,65,-85);
  feed(m,100,{-0.9962f,0,0.0872f});
  assert(m.mode == Mode::Ride);
  pitch(m,-85,0);
  feed(m,100);
  assert(m.mode == Mode::Ride);

  m = riding();
  for (int i=0; i<4000; ++i) {
    m.sample(flat,{0,0,i<2000 ? 30.f : -25.f},0.01f);
    assert(m.mode == Mode::Ride);
  }
  feed(m,180);
  reach(m,1);
  assert(m.mode == Mode::Turn);
  feed(m,2600);
  assert(m.mode == Mode::Ride);
  feed(m,50,{0.15f,0,1});
  assert(m.mode == Mode::Accel);

  // Regression: a sideways orientation at rest used to latch TURN with
  // learned=0. Forward acceleration was then ignored indefinitely.
  m = grip();
  feed(m,60,flat,{0,0,96});
  for (int i=0;i<900;++i) {
    feed(m,1);
    assert(!m.travelKnown && m.mode == Mode::Ride);
  }
  feed(m,19,{0.15f,0,1});
  assert(m.travelKnown && m.mode == Mode::Accel);
  feed(m,13);
  assert(m.mode == Mode::Accel);
  feed(m,19,{-0.15f,0,1});
  assert(m.mode == Mode::Brake && m.forwardG < 0);
  feed(m,24,{0.15f,0,1});
  assert(m.mode == Mode::Accel && m.forwardG > 0 && m.forward.x>0.98f);

  // Repeat at a tilted grip with the resting offset and gyro bias seen on
  // the Nesso. The acceleration is in the grip plane, away from sensor X.
  m.reset();
  const Vec rest{0,-0.45f,0.91f}, bias{-0.24f,0.12f,0};
  const Vec along = rest.unit().cross({1,0,0});
  feed(m,180,rest,bias);
  feed(m,60,rest,bias + rest.unit()*96);
  feed(m,900,rest,bias);
  assert(!m.travelKnown && m.mode == Mode::Ride);
  feed(m,19,rest + along*0.15f,bias);
  assert(m.mode == Mode::Accel && m.forward.dot(along) > 0.98f);
  feed(m,25,rest - along*0.15f,bias);
  assert(m.mode == Mode::Brake);

  // No real arm travel during these changes of course. The learned
  // mounting must survive pure yaw, including a 180-degree reversal.
  for (float rate : {45.f,90.f,120.f}) {
    m = riding();
    int count = rate == 120.f ? 150 : int(9000/rate);
    for (int i=0; i<count + 220; ++i) {
      feed(m,1,flat,{0,0,i<count ? rate : 0});
      assert(m.mode != Mode::Turn && m.travelKnown);
    }
    feed(m,25,{0.15f,0,1});
    assert(m.mode == Mode::Accel);
    feed(m,25,{-0.16f,0,1});
    assert(m.mode == Mode::Brake);
  }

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

  // A short shake pauses the countdown, then it resumes from prior progress.
  m = Motion{};
  feed(m,90);
  feed(m,10,flat,{0,0,-60});
  assert(m.mode == Mode::Still && m.rotationGauge < -1);
  assert(m.restRemaining() < 0.7f);
  feed(m,80);
  assert(m.mode == Mode::Ride && !m.travelKnown);
  m.reset();
  feed(m,50);
  feed(m,30,{0.16f,0,1});
  assert(m.accelerationGauge > 1 && !m.steady());
  // Wobbling at a grip through alignment and a long wait. A bump or a
  // brief reach must not teach the travel axis.
  m.reset();
  for (int i=0; i<4000; ++i) {
    float phase = i*0.1f;
    float pitch = 0.02f*sinf(phase);
    m.sample({0.02f*cosf(phase),sinf(pitch),cosf(pitch)+0.025f*sinf(phase)},
             {11.46f*cosf(phase),0,0},0.01f);
    if (i>170) assert(m.mode == Mode::Ride && !m.travelKnown);
  }
  feed(m,7,{0.18f,0,1});
  feed(m,50);
  assert(!m.travelKnown);
  feed(m,100,{0,0.085f,1});
  assert(m.travelKnown && m.forward.y > 0.97f && m.mode == Mode::Accel);
  feed(m,50,{0,-0.17f,1});
  assert(m.mode == Mode::Brake);
  feed(m,2000);
  assert(m.travelKnown && m.mode == Mode::Ride);
  m.reset();
  feed(m,170);
  feed(m,100,{-0.065f,0,1});
  assert(m.travelKnown && m.forward.x < -0.99f);
  assert(light(Mode::Turn,249).g == 82 && light(Mode::Turn,250).r == 0);
  assert(light(Mode::Turn,500).r == 255 && light(Mode::Brake,10).g == 0);
  assert(light(Mode::Accel,100).r < light(Mode::Accel,500).r);
  assert(light(Mode::Fault,0).r == 0);
  assert(stageLight(Mode::Still,0,true,false,false).b == 60);
  assert(stageLight(Mode::Still,0,false,false,false).r == 55);
  assert(stageLight(Mode::Still,0,false,true,false).g == 50);
  RGB wait = stageLight(Mode::Ride,0,false,true,false);
  assert(wait.r && wait.r == wait.b && wait.b == wait.g);
  assert(stageLight(Mode::Ride,0,false,true,true).r == 0);
  assert(stageLight(Mode::Turn,250,false,false,false).r == 0);
  // A normal lift followed by a return to the bars must not set travel.
  m = grip();
  pitch(m,0,75);
  feed(m,60,{0.966f,0,0.259f});
  pitch(m,75,0);
  feed(m,400);
  assert(!m.travelKnown && m.mode == Mode::Ride);
  m = Motion{};
  Reading r{flat, {}, {0,24,-39}};
  for (int i=0;i<200;++i) m.sample(r,0.01f);
  assert(m.usingMag && fabsf(m.lateral)<0.01f);
  m.sample(flat,{},0.01f,{0,-24,-39});
  assert(!m.usingMag);
  m.sample(flat,{},0.01f,{0,48,-78});
  assert(!m.usingMag);
  feed(m,50,{0.11f,0,1});
  feed(m,120);
  feed(m,50,{0,0.09f,1},{0,0,180});
  feed(m,45);
  assert(!m.usingMag && m.mode == Mode::Turn);
  m.sample(flat,{},0.01f,{24,0,-39});
  assert(m.usingMag && m.mode == Mode::Turn);
  puts("PASS: grip, short pull-away, tilted mounting, reversal, U-turns, gesture hold/release, braking, lights and compass fallback");
}
