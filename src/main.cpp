#include <Arduino.h>
#include <Wire.h>
#include "Motion.h"
#include "Startup.h"
#include "RideStream.h"
#include "Acquisition.h"

#ifdef GLOVE_NESSO
#include "BmiFifo.h"
TwoWire &bus = Wire; // Qwiic shares the BMI270 bus
bool external = false;
#else
#include <Adafruit_NeoPixel.h>
Adafruit_NeoPixel flora(1, A0, NEO_GRB + NEO_KHZ800);
TwoWire &bus = Wire1;
constexpr bool external = true;
#endif
#ifdef GLOVE_MPU6050
#include <Adafruit_MPU6050.h>
Adafruit_MPU6050 imu;
const char *externalName = "MPU6050";
#else
#include <Adafruit_LSM6DSOX.h>
Adafruit_LSM6DSOX imu; // Adafruit's shared DSOW/DSOX driver
const char *externalName = "DSOW";
#endif
uint8_t address;

using namespace glove;

Motion motion;
Reading reading;
Startup boot;
bool online;
fifo::Clock sampleClock;
uint32_t lastUs, fifoErrors, peakDepth;
bool haveTime, backlog;

void resetTiming() {
  sampleClock.reset();
  haveTime = backlog = false;
}
uint32_t lastGood, lastPoll, changed, noticeAt, sampleCount;
const char *notice = nullptr;
const char *labels[] = {"HOLD STILL","READY","TURN","BRAKE","ACCEL","IMU ERROR"};

const char *sensor() { return external ? externalName : "BMI270"; }

bool beginExternal() {
#ifdef GLOVE_MPU6050
  address = 0x68;
  if (!imu.begin(address, &bus) && !imu.begin(++address, &bus)) return false;
  imu.setAccelerometerRange(MPU6050_RANGE_4_G);
  imu.setGyroRange(MPU6050_RANGE_1000_DEG);
  imu.setFilterBandwidth(MPU6050_BAND_21_HZ);
#else
  address = 0x6A;
  if (!imu.begin_I2C(address, &bus) && !imu.begin_I2C(++address, &bus)) return false;
  imu.setAccelDataRate(LSM6DS_RATE_104_HZ);
  imu.setGyroDataRate(LSM6DS_RATE_104_HZ);
  imu.setAccelRange(LSM6DS_ACCEL_RANGE_4_G);
  imu.setGyroRange(LSM6DS_GYRO_RANGE_1000_DPS);
#endif
  return true;
}

bool beginBoard() {
  bus.begin();
#ifdef GLOVE_NESSO
  auto cfg = M5.config();
  cfg.internal_mic = cfg.internal_spk = false;
  M5.begin(cfg);
  M5.Display.setRotation(1);
  M5.Display.setBrightness(160);
  M5.Display.fillScreen(0);
  M5.BtnA.setHoldThresh(900);
  M5.BtnB.setHoldThresh(900);
  Serial.printf("board=%d imu=%d LCD=%dx%d\n", int(M5.getBoard()),
                int(M5.Imu.getType()), M5.Display.width(), M5.Display.height());
  return M5.getBoard() == m5::board_t::board_ArduinoNessoN1 &&
         M5.Imu.getType() == m5::imu_bmi270 && fifo::BmiFifo::begin();
#else
  flora.begin();
  flora.clear();
  flora.show();
  return beginExternal();
#endif
}

bool readMotion(Reading &r) {
  r = {};
  Vec &accel = r.accelG, &gyro = r.gyroDps;
  if (external) {
    sensors_event_t a{}, g{}, t{};
    bus.beginTransmission(address);
#ifdef GLOVE_MPU6050
    if (bus.endTransmission()) return false;
#else
    bus.write(0x1e); // STATUS_REG. Only sample when both channels are fresh.
    if (bus.endTransmission(false) || bus.requestFrom(address, size_t(1)) != 1 ||
        (bus.read() & 3) != 3) return false;
#endif
    if (!imu.getEvent(&a, &g, &t)) return false;
    accel = Vec{a.acceleration.x,a.acceleration.y,a.acceleration.z}*(1/9.80665f);
    gyro = Vec{g.gyro.x,g.gyro.y,g.gyro.z}*57.29578f;
  }
  return accel.norm() > 0.01f && accel.norm() < 16 && gyro.norm() < 4000;
}

void message(const char *text) {
  Serial.println(text);
  notice = text;
  noticeAt = millis();
}

void controls(uint32_t now) {
  int cmd = Serial.available() ? Serial.read() : 0;
#ifdef GLOVE_NESSO
  M5.update();
  bool wasActive = boot.active;
  if (boot.consume(M5.BtnA.isPressed() || M5.BtnB.isPressed())) {
    if (wasActive) {
      motion.reset();
      lastGood = now;
      message("DEMO ENDED");
    }
    return;
  }
  if (M5.BtnA.wasClicked() || M5.BtnA.wasHold()) cmd = 'r';
  if (M5.BtnB.wasClicked()) cmd = 's';
#endif
  if (cmd == 'i') {
    Serial.print("I2C");
    for (uint8_t id=8; id<120; ++id) {
      bus.beginTransmission(id);
      if (!bus.endTransmission()) Serial.printf(" 0x%02X",id);
    }
    Serial.println();
  }
  if (boot.active) {
    if (cmd == 'x') {
      boot.active = false;
      motion.reset();
      lastGood = now;
      message("DEMO ENDED");
    }
    return;
  }
#ifdef GLOVE_NESSO
  if (cmd == 's') {
    if (!external && !beginExternal()) {
      message("No DSOW on Qwiic");
      return;
    }
    external = !external;
    online = external || (M5.Imu.getType() == m5::imu_bmi270 && fifo::BmiFifo::begin());
    resetTiming();
    lastGood = millis();
    motion.reset();
    message(sensor());
  }
#endif
  if (cmd == 'r') {
    motion.reset();
    message("Grip reset");
  }
}

#ifdef GLOVE_NESSO
// One fixed buffer, reused for three independently updated 45-pixel bands.
M5Canvas band;
uint16_t pixels[240*45];

char bandKeys[3][96]{};
void drawBand(int row, const char *title, const char *detail = "", uint16_t colour = 0) {
  char key[96];
  snprintf(key, sizeof(key), "%s/%s/%u", title, detail, colour);
  if (!strcmp(bandKeys[row], key)) return;
  strcpy(bandKeys[row], key);
  band.fillScreen(row == 0 && colour ? colour : 0x1083);
  band.setTextColor(row == 0 && colour == 0xFFFF ? 0 : 0xFFFF);
  band.setTextDatum(middle_center);
  if (row == 0) {
    band.setTextSize(strlen(title) > 14 ? 1 : 2);
    band.drawString(title, *detail ? 91 : 120, 22);
    if (*detail) {
      band.setTextSize(2);
      band.setTextColor(colour == 0xFFFF ? 0 : 0xFFFF);
      band.drawString(detail, strlen(detail) > 4 ? 199 : 209, 22);
    }
  } else if (row == 1) {
    band.fillRoundRect(4, 0, 232, 45, 7, colour);
    band.setTextColor(colour == 0xF800 || colour == band.color565(255,82,0) ? 0 : 0xFFFF);
    band.setTextSize(strlen(title) > 13 ? 2 : 3);
    band.drawString(title, 120, 22);
  } else {
    band.setTextSize(1);
    band.drawString(title, 120, 14);
    band.drawString(detail, 120, 31);
  }
  band.pushSprite(&M5.Display, 0, row*45);
}

void drawGauges(uint32_t now, bool force) {
  static uint32_t last = 0;
  if (!force && now-last < 50) return;
  last = now;
  bandKeys[1][0] = 0;
  band.fillScreen(0x1083);
  band.setTextSize(1);
  band.setTextDatum(middle_center);
  for (int i=0; i<2; ++i) {
    int y = 10 + i*21;
    float level = i ? motion.rotationGauge : motion.accelerationGauge;
    band.setTextColor(0xFFFF);
    band.drawString(i ? "ROT" : "ACC", 15, y);
    band.fillRoundRect(33,y-6,146,13,4,0x3186);
    band.fillRect(82,y-6,49,13,0x0327);
    band.drawFastVLine(106,y-7,15,0xFFFF);
    int x = 106 + (int)roundf(24*fmaxf(-2.85f,fminf(2.85f,level)));
    band.fillCircle(x,y,4,fabsf(level) <= 1 ? 0x7FF6 : 0xFC00);
    char amount[16];
    snprintf(amount,sizeof(amount),"%+.0f%%",100*level);
    band.drawString(amount,209,y);
  }
  band.pushSprite(&M5.Display,0,45);
}

void backlight(bool on) {
  static bool lit = true;
  if (lit == on) return;
  M5.Display.setBrightness(on ? 160 : 0);
  lit = on;
  // On the Nesso this is a binary output on the second I/O expander.
  uint8_t bits;
  if (Serial && M5.In_I2C.readRegister(0x44, 0x05, &bits, 1, 400000))
    Serial.printf("%lu backlight=%d\n", (unsigned long)millis(), (bits>>6)&1);
}

void displayState(uint32_t now, Mode m, RGB c, bool transition) {
  static bool turning = false, settling = false;
  static uint32_t written = 0, lastStats = 0;
  static Mode lastDrive = Mode::Ride, currentDrive = Mode::Ride;
  static uint32_t lastDriveAt = 0;
  if (transition) {
    if (boot.active || !motion.travelKnown || m == Mode::Turn || m == Mode::Fault) {
      lastDrive = currentDrive = Mode::Ride;
    } else {
      if (currentDrive == Mode::Accel || currentDrive == Mode::Brake) {
        lastDrive = currentDrive;
        lastDriveAt = now;
      }
      currentDrive = m;
    }
  }
  bool liveTurn = !boot.active && m == Mode::Turn;
  bool hide = turning != liveTurn;
  if (hide) backlight(false);
  turning = liveTurn;
  char info[40];
  if (boot.active) {
    unsigned t = boot.remainingTenths(now);
    snprintf(info, sizeof(info), "%u.%us", t/10,t%10);
    drawBand(0, m == Mode::Still ? "DEMO STARTING" : "DEMO", info, 0x0212);
    // The timer must stay lit. Use a small separate swatch for the preview.
    drawBand(1, m == Mode::Still ? "LIGHT TEST" : labels[int(m)], "", 0x2125);
    static int swatch = -1;
    int colour = band.color565(c.r,c.g,c.b);
    if (transition || colour != swatch) {
      M5.Display.fillRect(14, 51, 33, 33, colour);
      swatch = colour;
    }
    drawBand(2, "Press front or rear to skip", "Live sensing starts automatically");
  } else if (m == Mode::Fault) {
    drawBand(0, sensor());
    drawBand(1, "IMU ERROR");
    drawBand(2, "Check the sensor connection", "Rear button changes IMU");
  } else if (m == Mode::Still) {
    unsigned t = (unsigned)ceilf(motion.restRemaining()*10);
    snprintf(info, sizeof(info), "%u.%us", t/10, t%10);
    drawBand(0, notice && now-noticeAt < 1800 ? notice : "GRIP CHECK", info,
             motion.steady() ? 0x0404 : 0x8010);
    drawGauges(now, transition);
    const char *hint = motion.steady() ? "In range - keep a relaxed grip" :
      fabsf(motion.rotationGauge)>1 ? "Too much rotation - relax wrist" :
                                      "Let the movement settle";
    drawBand(2, "Place hands on handlebars for 1.5s", hint);
  } else if (liveTurn) {
    if (transition) {
      // Leave the LCD RAM untouched through every subsequent flash.
      drawBand(0, sensor());
      drawBand(1, "TURN", "", band.color565(255,82,0));
      drawBand(2, "Return hand to grip to stop", "Front button resets grip");
    }
  } else if (!motion.travelKnown) {
    drawBand(0, "GRIP SET", sensor(), 0xFFFF);
    drawGauges(now,transition);
    drawBand(2, notice && now-noticeAt < 1500 && strcmp(notice,"DEMO ENDED") ?
             notice : "Waiting for forward acceleration", "Signals arm after pull-away");
  } else {
    drawBand(0, sensor(), "LIVE");
    uint16_t colour = m == Mode::Ride ? 0x2125 : band.color565(c.r,c.g,c.b);
    drawBand(1, m == Mode::Ride ? "STEADY" : labels[int(m)], "", colour);
    if (transition || now-lastStats >= 200) {
      lastStats = now;
      bool history = lastDrive != Mode::Ride && now-lastDriveAt < 2500;
      snprintf(info, sizeof(info), "Forward %+.2fg   Side %+.2f",
               motion.forwardG, motion.lateral);
      const char *recent = lastDrive == Mode::Accel ? "Last motion   ACCEL" : "Last motion   BRAKE";
      drawBand(2, history ? recent : "Front resets grip    Rear swaps IMU", info);
    }
  }
  if (hide) {
    written = millis();
    settling = true;
  }
  // Let the panel scan the newly written image before showing it.
  if (settling && millis()-written < 25) return;
  settling = false;
  backlight(!liveTurn || c.r != 0);
}
#endif

void output(uint32_t now, Mode m) {
  static Mode previous = Mode::Fault;
  static bool wasDemo = false, knewTravel = false;
  bool transition = previous != m || wasDemo != boot.active || knewTravel != motion.travelKnown;
  if (transition) {
    wasDemo = boot.active;
    knewTravel = motion.travelKnown;
    previous = m;
    changed = now;
  }
  RGB c = stageLight(m, now-changed, boot.active, motion.steady(), motion.travelKnown);
  static uint32_t lastPixel = UINT32_MAX;
  uint32_t rgb = (uint32_t(c.r)<<16) | (uint32_t(c.g)<<8) | c.b;
  if (lastPixel != rgb) {
#ifdef RGB_BUILTIN
    rgbLedWrite(RGB_BUILTIN, c.r, c.g, c.b);
#endif
#ifdef GLOVE_NESSO
    // The Nesso only has a binary user LED. Colour is shown on the LCD.
    bool on = rgb && (boot.active || m != Mode::Still || motion.steady());
    if (M5.getBoard() == m5::board_t::board_ArduinoNessoN1)
      M5.Power.setLed(on ? 255 : 0);
#else
    flora.setPixelColor(0,c.r,c.g,c.b);
    flora.show();
#endif
    lastPixel = rgb;
  }
#ifdef GLOVE_NESSO
  displayState(now, m, c, transition);
#endif
  static uint32_t lastReport = 0;
  if (Serial && (transition || now-lastReport >= 100)) {
    lastReport = now;
    const Vec &accel = reading.accelG, &gyro = reading.gyroDps;
    Serial.printf("%lu %s %s %s rgb=%u,%u,%u left=%u g=%+.3f side=%+.2f lift=%+.2f "
                  "a=%.3f,%.3f,%.3f gyro=%.2f,%.2f,%.2f axis=%.2f,%.2f,%.2f accGauge=%+.2f rotGauge=%+.2f grip=%.2f learned=%d peak=%lu fifoErrors=%lu samples=%lu\n",
                  (unsigned long)now, sensor(), boot.active ? "demo" : "live",
                  boot.active && m == Mode::Still ? "STARTING" :
                  m == Mode::Ride && motion.travelKnown ? "RIDING" : labels[int(m)],
                  c.r,c.g,c.b,(unsigned)boot.remainingTenths(now),
                  motion.forwardG,motion.lateral,motion.elevation,
                  accel.x,accel.y,accel.z,gyro.x,gyro.y,gyro.z,
                  motion.forward.x,motion.forward.y,motion.forward.z, motion.accelerationGauge,
                  motion.rotationGauge, motion.restRemaining(), int(motion.travelKnown),
                  (unsigned long)peakDepth, (unsigned long)fifoErrors, (unsigned long)sampleCount);
  }
}

void setup() {
  Serial.begin(115200);
  online = beginBoard();
#ifdef GLOVE_NESSO
  band.setBuffer(pixels, 240, 45, 16);
#endif
  motion.reset();
  lastGood = boot.start = millis();
  if (online) output(boot.start, Mode::Still);
  if (xTaskCreate(ride::run, "ride", 6144, nullptr, 1, nullptr) != pdPASS)
    Serial.println("BLE task failed");
}

bool drain(fifo::Batch &batch) {
#ifdef GLOVE_NESSO
  if (!external) return fifo::BmiFifo::drain(batch);
#endif
  if (readMotion(batch.frames[0])) {
    batch.observed = micros();
    batch.pending = batch.count = 1;
  }
  return true;
}

void loop() {
  uint32_t now = millis();
#ifdef GLOVE_MPU6050
  constexpr unsigned source = 2;
#else
  constexpr unsigned source = 1;
#endif
  unsigned pollMs = external && source == 1 ? 2 : 10;
  if (!backlog && now-lastPoll < pollMs) { delay(1); return; }
  lastPoll = now;
  static uint32_t lastControls;
  if (now-lastControls >= 10) { lastControls = now; controls(now); }
  now = millis();

  fifo::Batch batch;
  if (online && !drain(batch)) {
    ++fifoErrors;
    resetTiming();
    motion.reset();
#ifdef GLOVE_NESSO
    online = fifo::BmiFifo::begin();
#endif
    return;
  }
  if (batch.pending > peakDepth) peakDepth = batch.pending;
  backlog = batch.pending > batch.count;
  if (batch.count && batch.hz)
    sampleClock.begin(batch.observed, batch.pending, batch.hz);

  if (boot.active && !boot.update(now)) message("DEMO ENDED");
  Mode shown = motion.mode;
  for (unsigned i=0; i<batch.count; ++i) {
    uint32_t us = batch.hz ? sampleClock.next() : batch.observed;
    float dt = haveTime ? (us-lastUs)*1e-6f : (batch.hz ? 1.f/batch.hz : .01f);
    haveTime = true;
    lastUs = us;
    reading = batch.frames[i];
    motion.sample(reading,dt);
    lastGood = now;
    ++sampleCount;
    shown = boot.active ? boot.phase(now) : motion.mode;
    ride::capture(us, reading, external ? source : 0, shown,
                  motion.travelKnown, boot.active, motion.forwardG);
  }
  // Never animate a backlog of old decisions on the LEDs or LCD.
  if (backlog) return;
  if (!online || now-lastGood > 150) {
    boot.active = false;
    shown = Mode::Fault;
  } else if (boot.active) shown = boot.phase(now);
  if (batch.count || shown == Mode::Fault || boot.active) output(now, shown);
}
