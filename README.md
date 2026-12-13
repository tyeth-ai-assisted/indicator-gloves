# Indicator gloves

A motion-controlled cycling light for the back of a glove. The Arduino Nesso N1 uses its screen as a big test pixel. The QT Py builds drive the onboard RGB LED and one external FLORA NeoPixel. All three builds use the same motion code.

| Motion | Light |
| --- | --- |
| Swing the hand sideways or raise it, then hold | Orange, 250 ms on / 250 ms off |
| Accelerate with the hand on the bars | White, fading up to 42/255 over 250 ms |
| Brake with the hand on the bars | Full red, held briefly through gaps |
| Cruise or stop after learning the riding direction, or lose the sensor | Off |

Treat this as a bench prototype. A wrist IMU measures hand motion. A pothole, a quick corner or reaching for a bottle can fool it. Use normal hand signals and independent bike lights.

## From power-on to riding

1. **Start at rest with your hands on the bars.** The 1.8-second light preview runs once at startup. A timer counts down in the corner. Either user button skips it immediately, shows **DEMO ENDED**, and starts a fresh 1.5-second grip check. If you let the preview finish, the grip check runs in parallel.
2. **Watch the two gauges.** ACC shows motion after gravity compensation. ROT shows wrist rotation. The middle is zero. Keep both markers roughly in the green zone for 1.5 seconds. Small wobbles are fine. A brief excursion pauses the countdown. Sustained movement gradually reduces progress.
3. **GRIP SET means you can wait as long as you need.** The lights turn soft white. Keep your hands on the bars and ride away normally. There is no wrist gesture, manual direction setting or save step.
4. **The first sustained horizontal acceleration establishes forward for this ride.** The screen switches to live motion cues. Stopping at lights preserves the learned direction. If you started while moving, changed the mounting or got the wrong direction, reset the grip at a stop.

Each gauge combines all three sensor axes. Distance from centre shows the amount of motion, with 100% marking the edge of the accepted band. The sign follows the strongest sensor component. Before pull-away, the glove cannot know which way the bike faces. The markers are stability cues, not travel directions.

| Stage | RGB output |
| --- | --- |
| Startup | Blue, then the short white, red and orange preview |
| Excessive movement during grip check | Purple |
| Grip within tolerance | Green |
| Grip set, waiting for pull-away | Soft white |

Boards defining `RGB_BUILTIN` use [Arduino ESP32's rgbLedWrite](https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/GPIO/BlinkRGB/BlinkRGB.ino). The QT Py mirrors the stage and riding colours on the FLORA pixel. The Nesso indicates colour on the LCD. Its one-colour user LED is off during excessive movement and on when the grip is in range. It also follows the turn flashes. Only the small swatch blinks during the preview. During a live turn, the orange image is drawn once and the whole panel backlight pulses.

### Controls

The [Nesso](https://docs.m5stack.com/en/core/Arduino_Nesso_N1) starts on its BMI270. The [Adafruit LSM6DSOW, product 6573](https://www.adafruit.com/product/6573) connects to Qwiic. Each sensor switch starts a fresh grip check. The physical power/reset switch retains its hardware function.

| USB at 115200 baud | Nesso user button | Action |
| --- | --- | --- |
| `x` | Either during preview | Skip preview |
| `r` | Front | Reset grip and learn the next pull-away |
| `s` | Rear | Switch BMI270 / DSOW |
| `i` | USB only | List I²C addresses |

On the bench, let the sensor settle in your hand or on the desk. Rotate sideways in about half a second and hold. Even while waiting for pull-away, the orange cue can be tested. Return to the original orientation to cancel. Use a smooth cart movement from rest to test automatic direction learning. A short flick should be ignored.

Serial telemetry includes the signed gauge levels (±1 at the edge), seconds remaining for the grip check, `learned=0/1`, RGB, longitudinal acceleration in g, lateral and vertical components, raw sensor readings and forward axis. Missing sensor data blanks the lights after 150 ms.

## What adapts

[Adafruit AHRS](https://github.com/adafruit/Adafruit_AHRS) provides the six-axis Mahony filter. [M5Unified](https://docs.m5stack.com/en/arduino/arduino_nesso_n1/imu) supplies the onboard readings, buttons and LCD. Both IMUs have three gyro and three acceleration axes. No compass, FFT, GPS or speed integration is required.

- **Grip.** The filter compensates for wrist tilt and smooths linear acceleration and gyro rate. The initial tolerances are 0.065 g and 18°/s. The green band corresponds to these values.
- **Pull-away.** With a settled grip the firmware waits for a consistent horizontal acceleration for at least 340 ms and a net impulse of 0.021 g·s. A weak or interrupted start leaves the grip confirmed. A sustained hand movement can still be mistaken for pull-away. The key assumption is that the first sustained acceleration from rest is forwards.
- **Local heading.** The filter tracks the orientation of the mounted sensor relative to the grip. The reference follows gentle steering and small posture changes. A swing freezes that reference so a level sideways gesture still registers while stopped. The signed forward axis is a travel reference in the sensor frame, independent of finger direction.
- **Signal.** Upward and lateral movement combine into a single score. A swing above 40°/s arms detection. A sustained departure for 240 ms starts flashing. A lower release threshold and 190 ms grace period tolerate a bent arm or small adjustments. The signal can remain active through a 20-second wait. A 25-second limit bounds stale signals. Return to the grip to start again.
- **Drive.** Near the grip, gravity is removed and acceleration is projected onto the local horizontal travel direction. The filter gradually refines that direction from sustained pushes and stops. The starting sign limits how far it can adapt. Vibration raises the thresholds above their quiet values of +0.058 g and −0.080 g. Rotation, large impacts and time away from the grip suppress drive cues. A held signal takes priority on the one pixel.

A very slow arm movement can look like steering. A rapid heading change can look like an arm swing. The glove cannot independently observe bike braking when the hand is moving away. Recenter after remounting or if the reference is lost. Tune against actual rides before trusting the thresholds. The portable logic lives in [Motion.h](include/Motion.h).

### Adding a magnetometer later

Implement the sensor adapter in [main.cpp](src/main.cpp). Fill `Reading.accelG` and `gyroDps`, plus `fieldUt` in microtesla from an integrated or separate compass. Apply hard-iron and soft-iron calibration in the adapter and rotate all three vectors into the same right-handed frame. Leave the field zero if no fresh sample is available. The existing boards do this automatically.

Supply a valid field during initial alignment to seed yaw. If none is present at alignment, recenter when the sensor is ready. Mahony's nine-axis update runs on plausible samples. Missing data, sudden direction changes or large field-strength deviations fall back to six axes. The gate cannot detect every disturbance, especially a magnet present during alignment. Check the assembled glove with and without the magnetic connector. This path has synthetic tests only.

## Build and flash

Install PlatformIO Core. The project pins pioarduino and uses the Arduino framework. Replace the port with yours. In Windows PowerShell, set `$env:PYTHONUTF8='1'` first if the upload progress bar causes a Unicode encoding error.

```sh
pio device list
pio run -e nesso -t upload --upload-port COM26
pio device monitor -p COM26 -b 115200
```

| Environment | Target | Sensor |
| --- | --- | --- |
| `nesso` | Arduino Nesso N1 | BMI270, optional Qwiic DSOW |
| `qtpy-lsm6dsow` | QT Py ESP32-S3 4 MB flash / 2 MB PSRAM | DSOW at 0x6A or 0x6B |
| `qtpy-mpu6050` | Same QT Py | MPU6050 at 0x68 or 0x69 |

The DSOW uses the DSOX class as shown in [Adafruit's Arduino example](https://learn.adafruit.com/lsm6dsox-and-ism330dhc-6-dof-imu/arduino). The two devices share the accelerometer and gyro interface. There is no dependency on DSOX machine learning features.

### Right-hand glove mock-up

- Plug the IMU into the [QT Py ESP32-S3 STEMMA QT connector](https://learn.adafruit.com/adafruit-qt-py-esp32-s3/pinouts) on `Wire1`. Fix it firmly to the glove before checking the grip.
- Run A0 to the FLORA pixel's **input** with common ground. For a USB-powered 5 V pixel, use a 74AHCT125 level shifter and 330 Ω series resistor near the pixel. See [NeoPixel wiring guidance](https://learn.adafruit.com/adafruit-neopixel-uberguide/best-practices).
- Centre the pixel under the opening on the back of the right hand. Test foam thickness and viewing angle under a removable TPU patch before sealing. Leave strain relief and keep the sensor from shifting as the fabric bends.
- The battery, charging circuit, magnetic connector and weather sealing are still design work. Start on USB. Use a protected cell and matched charger for a wearable build. Keep the battery removable and clear of flex points. See [LiPo protection guidance](https://learn.adafruit.com/li-ion-and-lipoly-batteries/protection-circuitry).

## Replay tests

Build `nesso` first to fetch the AHRS source. From a Visual Studio developer prompt on Windows, run

```bat
cl /std:c++17 /EHsc /Iinclude /I".pio/libdeps/nesso/Adafruit AHRS/src" tests/replay.cpp ".pio/libdeps/nesso/Adafruit AHRS/src/Adafruit_AHRS_Mahony.cpp" /Fe:replay.exe
replay.exe
```

[The tests](tests/replay.cpp) feed synthetic readings into the actual filter and decision code. They cover both sides, a stationary 20-second hold, gradual changes in course, hand drop, impacts, acceleration, braking, wrist wobble, waiting at rest, learning the travel axis, sample loss, compass interference and pixel timing. They do not validate road performance.

For a USB bench check, close the serial monitor, boot on the BMI270 and keep both sensors still. With pyserial installed, run `python tests/bench.py COM26 --dsow`. Omit `--dsow` if the breakout is absent. This checks the live sensor names, I²C scan and that the demo cannot be rearmed over USB. It leaves the onboard sensor selected.
