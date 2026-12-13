#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include "ForwardSetup.h"
#include "Startup.h"

#ifdef GLOVE_NESSO
#include <M5Unified.h>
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
Preferences settings;
Vec seed{1,0,0};
Reading reading;
Startup boot;
ForwardSetup setupGuide;
bool settingFront = false, online;
uint32_t lastGood, lastPoll, changed, noticeAt;
const char *notice = nullptr;
const char *labels[] = {"HOLD STILL","READY","TURN","BRAKE","ACCEL","IMU ERROR"};

const char *sensor() { return external ? externalName : "BMI270"; }

void recenter() {
  seed = {1,0,0};
  if (settings.isKey(sensor()) && settings.getBytesLength(sensor()) == sizeof(seed))
    settings.getBytes(sensor(), &seed, sizeof(seed));
  motion.reset(seed);
}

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
         M5.Imu.getType() == m5::imu_bmi270;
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
    if (bus.endTransmission() || !imu.getEvent(&a, &g, &t)) return false;
    accel = Vec{a.acceleration.x,a.acceleration.y,a.acceleration.z}*(1/9.80665f);
    gyro = Vec{g.gyro.x,g.gyro.y,g.gyro.z}*57.29578f;
  }
#ifdef GLOVE_NESSO
  else {
    static unsigned fresh = 0;
    fresh |= M5.Imu.update();
    if ((fresh & 3) != 3) return false;
    fresh = 0;
    const auto &d = M5.Imu.getImuData();
    accel = {d.accel.x,d.accel.y,d.accel.z};
    gyro = {d.gyro.x,d.gyro.y,d.gyro.z};
  }
#endif
  return accel.norm() > 0.01f && accel.norm() < 16 && gyro.norm() < 4000;
}

void message(const char *text) {
  Serial.println(text);
  notice = text;
  noticeAt = millis();
}



void endSetup(const char *result) {
  settingFront = false;
  motion.reset(seed);
  message(result);
}

void controls(uint32_t now) {
  int cmd = Serial.available() ? Serial.read() : 0;
#ifdef GLOVE_NESSO
  M5.update();
  bool wasActive = boot.active;
  if (boot.consume(M5.BtnA.isPressed() || M5.BtnB.isPressed())) {
    if (wasActive) {
      motion.reset(seed);
      lastGood = now;
      message("DEMO ENDED");
    }
    return;
  }
  if (M5.BtnA.wasClicked()) cmd = settingFront ? 'y' : 'r';
  if (M5.BtnA.wasHold()) cmd = 'f';
  if (M5.BtnB.wasClicked()) cmd = settingFront ? 'x' : 's';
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
      motion.reset(seed);
      lastGood = now;
      message("DEMO ENDED");
    }
    return;
  }
  if (settingFront) {
    if (cmd == 'x') endSetup("Setup cancelled");
    if (cmd == 'y' && setupGuide.step == ForwardSetup::Step::Confirm) {
      seed = setupGuide.direction;
      bool saved = settings.putBytes(sensor(), &seed, sizeof(seed)) == sizeof(seed);
      endSetup(saved ? "Forward saved" : "Session only");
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
    online = external || M5.Imu.getType() == m5::imu_bmi270;
    recenter();
    message(sensor());
  }
#endif
  if (cmd == 'r') {
    motion.reset(seed);
    message("Grip reset");
  }
  if (cmd == 'f' && online && now-lastGood < 150) {
    settingFront = true;
    setupGuide = {};
    message("Setup: hold still, then slide forward");
  }
}


#ifdef GLOVE_NESSO
// One fixed buffer, reused for three independently updated 45-pixel bands.
M5Canvas band;
uint16_t pixels[240*45];

void drawBand(int row, const char *title, const char *detail = "", uint16_t colour = 0) {
  static char previous[3][96]{};
  char key[96];
  snprintf(key, sizeof(key), "%s/%s/%u", title, detail, colour);
  if (!strcmp(previous[row], key)) return;
  strcpy(previous[row], key);
  band.fillScreen(0x1083);
  band.setTextColor(0xFFFF);
  band.setTextDatum(middle_center);
  if (row == 0) {
    band.setTextSize(strlen(title) > 14 ? 1 : 2);
    band.drawString(title, *detail ? 91 : 120, 22);
    if (*detail) {
      band.setTextSize(2);
      band.setTextColor(0x77FE);
      band.drawString(detail, 209, 22);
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
  bool liveTurn = !boot.active && m == Mode::Turn;
  bool hide = turning != liveTurn;
  if (hide) backlight(false);
  turning = liveTurn;
  char info[40];
  if (boot.active) {
    unsigned t = boot.remainingTenths(now);
    snprintf(info, sizeof(info), "%u.%us", t/10,t%10);
    drawBand(0, m == Mode::Still ? "DEMO STARTING" : "DEMO", info);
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
  } else if (settingFront) {
    using Step = ForwardSetup::Step;
    auto step = setupGuide.step;
    drawBand(0, "SET FORWARD");
    if (step == Step::Confirm) {
      drawBand(1, "GOT IT");
      drawBand(2, "Return to your usual grip", "Front saves    Rear cancels");
    } else if (step == Step::Slide) {
      drawBand(1, "MOVE FORWARD");
      drawBand(2, "Slide hand straight ahead 15 cm", "Keep wrist still    Rear cancels");
    } else {
      drawBand(1, "HOLD STILL");
      drawBand(2, step == Step::Retry ? setupGuide.reason : "Rest in your normal grip",
               "Wait for MOVE FORWARD    Rear cancels");
    }
  } else if (m == Mode::Still) {
    unsigned t = (unsigned)ceilf(motion.restRemaining()*10);
    snprintf(info, sizeof(info), "%u.%us", t/10, t%10);
    drawBand(0, notice ? notice : "GET READY", info);
    drawBand(1, "HOLD STILL");
    drawBand(2, "Place hands on handlebars", "for 1.5 seconds");
  } else if (liveTurn) {
    if (transition) {
      // Leave the LCD RAM untouched through every subsequent flash.
      drawBand(0, sensor());
      drawBand(1, "TURN", "", band.color565(255,82,0));
      drawBand(2, "Return hand to grip to stop");
    }
  } else {
    drawBand(0, sensor(), "LIVE");
    uint16_t colour = m == Mode::Ride ? 0x2125 : band.color565(c.r,c.g,c.b);
    drawBand(1, labels[int(m)], "", colour);
    if (transition || now-lastStats >= 200) {
      lastStats = now;
      snprintf(info, sizeof(info), "%+.2fg   Side %+.2f   Hold front: set",
               motion.forwardG, motion.lateral);
      drawBand(2, notice && now-noticeAt < 2000 ? notice : "Front resets grip    Rear swaps IMU", info);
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
  static bool wasDemo = false, wasSetting = false;
  bool transition = previous != m || wasDemo != boot.active || wasSetting != settingFront;
  if (transition) {
    wasDemo = boot.active;
    wasSetting = settingFront;
    previous = m;
    changed = now;
  }
  RGB c = light(m, now-changed);
#ifdef GLOVE_NESSO
  displayState(now, m, c, transition);
#else
  static uint32_t lastPixel = 0;
  uint32_t rgb = flora.Color(c.r,c.g,c.b);
  if (lastPixel != rgb) {
    flora.setPixelColor(0,rgb);
    flora.show();
    lastPixel = rgb;
  }
#endif
  static uint32_t lastReport = 0;
  if (Serial && (transition || now-lastReport >= 100)) {
    lastReport = now;
    const Vec &accel = reading.accelG, &gyro = reading.gyroDps;
    Serial.printf("%lu %s %s %s rgb=%u,%u,%u left=%u g=%+.3f side=%+.2f lift=%+.2f "
                  "a=%.3f,%.3f,%.3f gyro=%.2f,%.2f,%.2f axis=%.2f,%.2f,%.2f\n",
                  (unsigned long)now, sensor(), boot.active ? "demo" : settingFront ? "setup" : "live",
                  boot.active && m == Mode::Still ? "STARTING" : labels[int(m)],
                  c.r,c.g,c.b,(unsigned)boot.remainingTenths(now),
                  motion.forwardG,motion.lateral,motion.elevation,
                  accel.x,accel.y,accel.z,gyro.x,gyro.y,gyro.z,
                  motion.forward.x,motion.forward.y,motion.forward.z);
  }
}

void setup() {
  Serial.begin(115200);
  online = beginBoard();
#ifdef GLOVE_NESSO
  band.setBuffer(pixels, 240, 45, 16);
#endif
  settings.begin("glove", false);
  recenter();
  lastGood = boot.start = millis();
  if (online) output(boot.start, Mode::Still);
}

void loop() {
  uint32_t now = millis();
  if (now-lastPoll < 10) { delay(1); return; }
  lastPoll = now;
  controls(now);
  if (online && readMotion(reading)) {
    float dt = (now-lastGood)*0.001f;
    if (settingFront) {
      auto previous = setupGuide.step;
      setupGuide.sample(reading,dt);
      if (setupGuide.step != previous) {
        using Step = ForwardSetup::Step;
        message(setupGuide.step == Step::Confirm ? "Front/y saves, rear/x cancels" :
                setupGuide.step == Step::Slide ? "Slide straight ahead" : setupGuide.reason);
      }
    } else if (dt > 0) {
      motion.sample(reading,dt);
    }
    lastGood = now;
  }
  Mode shown = settingFront ? Mode::Still : motion.mode;
  if (!online || now-lastGood > 150) {
    boot.active = false;
    settingFront = false;
    shown = Mode::Fault;
  } else if (boot.active) {
    if (boot.update(now)) shown = boot.phase(now);
    else message("DEMO ENDED");
  }
  output(now, shown);
}
