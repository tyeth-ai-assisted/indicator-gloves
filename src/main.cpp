#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include "Motion.h"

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
Vec pendingForward{};
Reading reading;
enum class Guide { Off, Lift, Return };
Guide guide = Guide::Off;
uint32_t guideStart, stableSince;
bool online, demo = false;
uint32_t demoStart, lastGood, lastPoll, changed, noticeAt;
const char *notice = nullptr;
const char *labels[] = {"HOLD STILL","RIDE","TURN","BRAKE","ACCEL","IMU ERROR"};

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

void controls(uint32_t now) {
  int cmd = Serial.available() ? Serial.read() : 0;
#ifdef GLOVE_NESSO
  M5.update();
  if (M5.BtnA.wasClicked()) cmd = 'r';
  if (M5.BtnA.wasHold()) cmd = 'f';
  if (M5.BtnB.wasClicked()) cmd = 'd';
  if (M5.BtnB.wasHold()) cmd = 's';
  if (cmd == 's') {
    guide = Guide::Off;
    if (!external && !beginExternal()) {
      message("No DSOW on Qwiic");
      return;
    }
    external = !external;
    online = external || M5.Imu.getType() == m5::imu_bmi270;
    demo = false;
    recenter();
    message(sensor());
  }
#endif
  if (cmd == 'i') {
    Serial.print("I2C");
    for (uint8_t id=8; id<120; ++id) {
      bus.beginTransmission(id);
      if (!bus.endTransmission()) Serial.printf(" 0x%02X",id);
    }
    Serial.println();
  }
  if (cmd == 'd') {
    guide = Guide::Off;
    demo = !demo;
    demoStart = now;
    notice = nullptr;
  }
  if (cmd == 'r') {
    guide = Guide::Off;
    demo = false;
    recenter();
    message("Hold at bars");
  }
  if (cmd == 'f' && online && now-lastGood < 150 && motion.mode != Mode::Still) {
    demo = false;
    guide = Guide::Lift;
    guideStart = stableSince = now;
    message("Tilt front edge up and hold");
  }
}

void guideMount(uint32_t now) {
  if (guide == Guide::Off) return;
  if (now-guideStart > 15000 || now-lastGood > 150) {
    guide = Guide::Off;
    motion.reset(seed);
    message("Setup ended / tap 1 at bars");
    return;
  }
  bool lifting = guide == Guide::Lift;
  bool pose = lifting ? motion.up.horizontal(motion.barUp).norm() > 0.65f
                      : motion.up.dot(motion.barUp) > 0.96f;
  if (!pose || reading.gyroDps.norm() > 10 || fabsf(reading.accelG.norm()-1)>0.08f)
    stableSince = now;
  if (now-stableSince < 550) return;
  if (lifting && motion.learnForward()) {
    pendingForward = motion.forward;
    motion.forward = seed;
    guide = Guide::Return;
    stableSince = now;
    message("Return to grip and hold");
  } else if (!lifting) {
    seed = pendingForward;
    bool saved = settings.putBytes(sensor(), &seed, sizeof(seed)) == sizeof(seed);
    guide = Guide::Off;
    motion.reset(seed);
    message(saved ? "Forward saved" : "Session only");
  }
}

void output(uint32_t now, Mode m) {
  static Mode previous = Mode::Fault;
  static Guide previousGuide = Guide::Off;
  static bool wasDemo = false;
  bool transition = previous != m || wasDemo != demo || previousGuide != guide;
  if (transition) {
    previousGuide = guide;
    previous = m;
    wasDemo = demo;
    changed = now;
  }
  RGB c = light(m, now-changed);
#ifdef GLOVE_NESSO
  static uint32_t lastDraw = 0;
  if (!transition && now-lastDraw < 50) return;
  lastDraw = now;
  auto &lcd = M5.Display;
  // Keep labels readable during the dark half of a flash.
  uint16_t colour = lcd.color565(c.r,c.g,c.b);
  if (m == Mode::Ride || m == Mode::Still || m == Mode::Fault) colour = 0x10E4;
  static int previousColour = -1;
  bool bright = c.r > 100;
  lcd.setTextColor(bright ? 0 : 0xFFFF, colour);
  lcd.setTextDatum(middle_center);
  if (transition || previousColour != colour) {
    previousColour = colour;
    lcd.fillRoundRect(4, 4, 232, 90, 10, colour);
    lcd.setTextSize(3);
    lcd.drawString(guide == Guide::Lift ? "FRONT UP" :
                   guide == Guide::Return ? "BACK TO GRIP" : labels[int(m)], 120, 39);
  }
  lcd.setTextSize(1);
  char line[40];
  snprintf(line, sizeof(line), "%s   %+.2fg   SIDE %+.2f",
           demo ? "DEMO" : sensor(), motion.forwardG, motion.lateral);
  lcd.drawString(line, 120, 71);
  lcd.setTextColor(0xBDF7, 0);
  lcd.setTextPadding(238);
  bool guiding = guide != Guide::Off;
  lcd.drawString(notice && (guiding || now-noticeAt < 2500) ? notice :
                 "Tap 1 Reset grip   Tap 2 Test lights", 120, 107);
  lcd.drawString(guiding ? "Tap 1 at grip to cancel" :
                 "Hold 1 Set front   Hold 2 Swap IMU", 120, 123);
  lcd.setTextPadding(0);
#else
  flora.setPixelColor(0,c.r,c.g,c.b);
  flora.show();
#endif
  static uint32_t lastReport = 0;
  if (Serial && (transition || now-lastReport >= 200)) {
    lastReport = now;
    const Vec &accel = reading.accelG, &gyro = reading.gyroDps;
    Serial.printf("%lu %s %s %s rgb=%u,%u,%u g=%+.3f side=%+.2f lift=%+.2f "
                  "a=%.3f,%.3f,%.3f gyro=%.2f,%.2f,%.2f axis=%.2f,%.2f,%.2f\n",
                  (unsigned long)now, sensor(), demo ? "demo" : "live", labels[int(m)],
                  c.r,c.g,c.b,motion.forwardG,motion.lateral,motion.elevation,
                  accel.x,accel.y,accel.z,gyro.x,gyro.y,gyro.z,
                  motion.forward.x,motion.forward.y,motion.forward.z);
  }
}

void setup() {
  Serial.begin(115200);
  online = beginBoard();
  settings.begin("glove", false);
  recenter();
  lastGood = millis();
}

void loop() {
  uint32_t now = millis();
  if (now-lastPoll < 10) { delay(1); return; }
  lastPoll = now;
  controls(now);
  if (online && readMotion(reading)) {
    motion.sample(reading, (now-lastGood)*0.001f);
    lastGood = now;
  }
  guideMount(now);
  Mode shown = guide == Guide::Off ? motion.mode : Mode::Still;
  if (!online || now-lastGood > 150) {
    demo = false;
    shown = Mode::Fault;
  } else if (demo) {
    uint32_t elapsed = now-demoStart;
    if (elapsed < 1800) shown = Mode::Accel;
    else if (elapsed < 3600) shown = Mode::Brake;
    else if (elapsed < 6600) shown = Mode::Turn;
    else demo = false;
  }
  output(now, shown);
}
