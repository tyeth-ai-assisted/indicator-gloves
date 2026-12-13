# Indicator gloves

A motion-controlled cycling light for the back of a glove. The Arduino Nesso N1 uses its screen as a big test pixel. The QT Py builds drive the onboard RGB LED and one external FLORA NeoPixel. All three builds use the same motion code.

**Android ride recorder** · [Install the test APK](https://github.com/tyeth-ai-assisted/indicator-gloves/releases/download/ride-log-v0.1/Glove-Ride-Log.apk) · [Recording guide and BLE format](RideLog/README.md)

Start **Connect & record** on a 64-bit ARM Android 12+ phone with the glove powered on. Wait for **Recording** and a rising sample count. Use **Stop & save** and **Share CSV** when you finish. Bluetooth logging works independently of the grip check and direction learning.

## Is 20 Hz enough?

Keep the full ride and compare it offline. Build the replay tool after building the Nesso firmware. From a Visual Studio developer shell, run

```powershell
cl /std:c++17 /EHsc /Iinclude /I".pio/libdeps/nesso/Adafruit AHRS/src" tests/compare.cpp ".pio/libdeps/nesso/Adafruit AHRS/src/Adafruit_AHRS_Mahony.cpp" /Fe:compare.exe
python tests/compare_test.py .\compare.exe
.\compare.exe ride.csv > transitions.csv
```

The tool runs the actual Mahony filter and glove state machine four times. The output shows transitions at the original rate (0 in the rate column), 100, 50 and 20 Hz. Each lower rate uses a time-weighted average of every axis in consecutive windows. The 20 Hz case closes a window every 50 ms, even with a 208 Hz sensor. This simple boxcar smooths the signal but offers limited rejection of higher frequencies. A native low-rate sensor configuration may have a different filter response.

Start recording before the initial grip check. The replay starts with an empty classifier. It resets at sensor switches, sequence gaps, clock discontinuities and intervals above 30 ms. The timeline sums valid device intervals and cannot recover time lost at a reboot. Button resets and firmware startup visuals are outside the replay. Compare the transitions with your own notes about intended signals. Agreement across rates alone cannot establish that a prediction was correct.

In the synthetic 200 Hz trace the 20 Hz replay detected the same sustained acceleration, brake and turn, 30, 15 and 30 ms later respectively. All four rates ignored a separate 100 ms deceleration. Road performance still needs a labelled ride.

## FIFO experiment

This branch uses the [BMI270 hardware FIFO](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.PDF) at 200 Hz on the Nesso. M5Unified still starts the sensor. Each 12-byte frame contains one gyroscope and one accelerometer reading at matching rates. The filters run once per frame, the display shows the latest result, and the existing Android APK reads the same BLE format. The original polling build is available at tag `ride-log-v0.1`.

On USB, `samples` counts processed pairs, `peak` is the deepest observed queue in pairs, and `fifoErrors` counts failed drains including overflow recovery. A failed drain discards the ambiguous batch and resets grip and timing. Check time gaps in the CSV too. The BLE sequence only counts captured records and cannot measure frames lost inside a sensor.

The external sensors use Adafruit's drivers for initialization and range settings. The [LSM6DSOW](https://www.adafruit.com/product/6573) uses paired 208 Hz accelerometer and gyro words with [DSOX-style FIFO tags](https://www.st.com/resource/en/datasheet/lsm6dsox.pdf). The [MPU6050](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf) uses 200 Hz big-endian frames with acceleration first. The reader flushes the queue on a sensor change. Run `python tests/rates.py COM26` with both IMUs resting to check rate, gravity, gyro and FIFO errors through a round trip.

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
4. **The first sustained horizontal acceleration establishes forward for this ride.** The first pull-away also arms turn detection. Stopping at lights preserves the learned direction, so you can signal while stationary after that. If you started while moving, changed the mounting or got the wrong direction, reset the grip at a stop.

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

### Bench check

1. Wait for **GRIP SET**. Rotate the board without sliding it. This should leave it waiting for pull-away.
2. Hold the board at a comfortable angle and slide it straight ahead about 20–30 cm, building speed for roughly a quarter of a second. Stop it. Look for **ACCEL** followed by **BRAKE**. The previous event stays in the footer for 2.5 seconds so a short acceleration is still visible after stopping.
3. Start moving it back in the opposite direction without turning it around. The signed forward reading should go negative. The sign convention stays fixed until you reset the grip. A negative acceleration also occurs when starting to roll backwards. The sensor alone cannot distinguish this from slowing down going forwards, so both can show **BRAKE**.
4. After learning forward, swing the board out to the side and hold, or raise the forward edge in a deliberate sweep. Look for **TURN**. Bring it back to cancel. A flat rotation in place should leave the lights off.
5. Try turning the board 180° on the desk, pausing briefly and pushing along its new heading. The grip should recover and show **ACCEL** again. If the device was physically remounted, reset the grip.

The first qualifying movement is assumed to be forwards. Starting backwards or moving the loose sensor sideways first can teach the wrong direction. A wheel direction reference would be needed to resolve that ambiguity reliably.

Serial telemetry includes the signed gauge levels (±1 at the edge), seconds remaining for the grip check, `learned=0/1`, RGB, longitudinal acceleration in g, lateral and vertical components, raw sensor readings and forward axis. Missing sensor data blanks the lights after 150 ms.

## What adapts

[Adafruit AHRS](https://github.com/adafruit/Adafruit_AHRS) provides the six-axis Mahony filter. [M5Unified](https://docs.m5stack.com/en/arduino/arduino_nesso_n1/imu) supplies the onboard readings, buttons and LCD. Both IMUs have three gyro and three acceleration axes. No compass, FFT, GPS or speed integration is required.

- **Grip.** The filter compensates for wrist tilt and smooths linear acceleration and gyro rate. The initial tolerances are 0.065 g and 18°/s. The green band corresponds to these values.
- **Pull-away.** With a settled grip the firmware waits for a consistent horizontal acceleration for at least 125 ms and a net impulse of 0.014 g·s. A weak or interrupted start leaves the grip confirmed. A sustained hand movement can still be mistaken for pull-away. The key assumption is that the first sustained acceleration from rest is forwards.
- **Local heading.** The filter tracks the orientation of the mounted sensor relative to the grip. The reference follows gentle steering and small posture changes. A swing freezes that reference so a level sideways gesture still registers while stopped. The signed forward axis is a travel reference in the sensor frame, independent of finger direction.
- **Signal.** After pull-away, a fresh sweep from the grip must exceed 70°/s for at least 80 ms, then settle in a sideways or raised position for 320 ms. A level sweep needs evidence of arm motion beyond yaw. The gesture has 1.45 seconds to qualify. A lower release threshold and a 160 ms grace period tolerate small adjustments. The signal can remain active through a 20-second wait, with a 25-second upper limit. A settled heading change outside a gesture can recenter the grip without losing the learned acceleration sign.
- **Drive.** Near the grip, gravity is removed and acceleration is projected onto the local horizontal travel direction. The filter gradually refines that direction from sustained pushes and stops. The starting sign limits how far it can adapt. Vibration raises the thresholds above their quiet values of +0.050 g and −0.072 g. Rotation, large impacts and time away from the grip suppress drive cues. A held signal takes priority on the one pixel.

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

[The tests](tests/replay.cpp) feed synthetic readings into the actual filter and decision code. They cover both sides, a stationary 20-second hold, short pushes, acceleration reversals, 180° course changes, gradual steering, hand drop, impacts, acceleration, braking, wrist wobble, waiting at rest, learning the travel axis, sample loss, compass interference and pixel timing. They do not validate road performance.

For a USB bench check, close the serial monitor, boot on the BMI270 and keep both sensors still. With pyserial installed, run `python tests/bench.py COM26 --dsow`. Omit `--dsow` if the breakout is absent. This checks the live sensor names, I²C scan and that the demo cannot be rearmed over USB. It leaves the onboard sensor selected.
