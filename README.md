# Indicator gloves

A motion-controlled cycling light for the back of a glove. The Arduino Nesso N1 uses its screen as a big test pixel. The QT Py builds drive one external FLORA NeoPixel. All three builds use the same motion code.

| Motion | Light |
| --- | --- |
| Swing the hand sideways or raise it, then hold | Orange, 250 ms on / 250 ms off |
| Accelerate with the hand on the bars | White, fading up to 42/255 over 250 ms |
| Brake with the hand on the bars | Full red, held briefly through gaps |
| Cruise, stop, lower the hand or lose the sensor | Off |

Treat this as a bench prototype. A wrist IMU measures hand motion. A pothole, a quick corner or reaching for a bottle can fool it. Use normal hand signals and independent bike lights.

## Try it on the Nesso

At power-on **DEMO STARTING** appears with a countdown in the top right. The white, red and flashing orange preview runs for 1.8 seconds after the display initialises. It runs once per boot. Keep the sensor still and it can finish its initial alignment during the preview.

**Press either user button to skip.** The screen says **DEMO ENDED** and prompts you to place your hands on the handlebars for 1.5 seconds. The countdown restarts if you move. On the bench just rest the sensor on the desk. The press and release are consumed. The separate hardware power/reset switch remains a power control.

Once **READY** appears, swing the board sideways in about half a second and hold it there. A level rotation works. Return to the grip or point the forward edge down to cancel. Try an upward or diagonal sweep too. There's no target reach or specific elbow angle.

During the preview, only a small swatch blinks, keeping the timer visible. During a real turn the firmware draws a fixed orange image once, then pulses the panel backlight. The whole display goes dark between flashes.

### Optional direction setup

For a bench check you can skip setup. The initial guess for forward is sensor +X. Set the direction once per mounting if you need reliable polarity for white and red.

1. Hold the **front** button for a second, then release it. Start with the active sensor still, in its normal orientation.
2. When **MOVE FORWARD** appears, slide the hand or loose sensor straight ahead about 15 cm. Keep the wrist angle unchanged. The direction comes from the start of the slide. The screen explains if you need to retry.
3. At **GOT IT**, return to the normal grip. Tap the **front** button to save or the **rear** button to cancel. There is no timeout and no direction is saved without confirmation. Hold still for 1.5 seconds after leaving setup.

To test, slide the sensor forward briskly then slow it to a stop. Watch the signed acceleration in the serial monitor. Short movements are deliberately filtered out.

### Sensor selection and USB controls

The [Nesso](https://docs.m5stack.com/en/core/Arduino_Nesso_N1) boots on its internal BMI270. Connect the [Adafruit LSM6DSOW, product 6573](https://www.adafruit.com/product/6573) to Qwiic. Tap the rear user button in live mode to switch. Move the active sensor, which may be on the end of a cable. The LCD and serial output name the active sensor. Each has a separate saved forward direction.

Send a single lowercase character at **115200 baud**. The QT Py uses USB for setup.

| USB | Nesso | Action |
| --- | --- | --- |
| `x` | Either user button during demo | Skip and start grip alignment |
| `r` | Tap front in live mode | Recenter and estimate gyro bias |
| `f` | Hold front in live mode | Start optional direction setup |
| `y` | Tap front at GOT IT | Save the captured direction |
| `x` | Tap rear during setup | Cancel setup |
| `s` | Tap rear in live mode | Switch BMI270 / DSOW on the Nesso |
| `i` | USB only | List addresses on the active I²C bus |

The serial stream reports RGB, filtered longitudinal acceleration in g, sideways and vertical components of the rotated travel axis, accelerometer readings in g, gyro in degrees/s and estimated forward axis. A missing or invalid sample stream blanks the light after 150 ms. Check connections and reset if initial detection fails.

## What adapts

[Adafruit AHRS](https://github.com/adafruit/Adafruit_AHRS) provides the six-axis Mahony filter. [M5Unified](https://docs.m5stack.com/en/arduino/arduino_nesso_n1/imu) supplies the onboard readings, buttons and LCD. Both IMUs have three gyro and three acceleration axes. No compass, FFT, GPS or speed integration is required.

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

- Plug the IMU into the [QT Py ESP32-S3 STEMMA QT connector](https://learn.adafruit.com/adafruit-qt-py-esp32-s3/pinouts) on `Wire1`. Fix it firmly to the glove before setting forward.
- Run A0 to the FLORA pixel's **input** with common ground. For a USB-powered 5 V pixel, use a 74AHCT125 level shifter and 330 Ω series resistor near the pixel. See [NeoPixel wiring guidance](https://learn.adafruit.com/adafruit-neopixel-uberguide/best-practices).
- Centre the pixel under the opening on the back of the right hand. Test foam thickness and viewing angle under a removable TPU patch before sealing. Leave strain relief and keep the sensor from shifting as the fabric bends.
- The battery, charging circuit, magnetic connector and weather sealing are still design work. Start on USB. Use a protected cell and matched charger for a wearable build. Keep the battery removable and clear of flex points. See [LiPo protection guidance](https://learn.adafruit.com/li-ion-and-lipoly-batteries/protection-circuitry).

## Replay tests

Build `nesso` first to fetch the AHRS source. From a Visual Studio developer prompt on Windows, run

```bat
cl /std:c++17 /EHsc /Iinclude /I".pio/libdeps/nesso/Adafruit AHRS/src" tests/replay.cpp ".pio/libdeps/nesso/Adafruit AHRS/src/Adafruit_AHRS_Mahony.cpp" /Fe:replay.exe
replay.exe
```

[The tests](tests/replay.cpp) feed synthetic readings into the actual filter and decision code. They cover both sides, a stationary 20-second hold, gradual changes in course, hand drop, impacts, acceleration, braking, calibration, sample loss, compass interference and pixel timing. They do not validate road performance.

For a USB bench check, close the serial monitor, boot on the BMI270 and keep both sensors still. With pyserial installed, run `python tests/bench.py COM26 --dsow`. Omit `--dsow` if the breakout is absent. This checks the live sensor names, I²C scan and that the demo cannot be rearmed over USB. It leaves the onboard sensor selected.
