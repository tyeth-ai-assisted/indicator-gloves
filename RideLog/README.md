# Glove Ride Log

[Download the test APK](https://github.com/tyeth-ai-assisted/indicator-gloves/releases/download/ride-log-v0.1/Glove-Ride-Log.apk) for Android 12+ on arm64. This is a sideloaded, development-signed MAUI Blazor Hybrid build. The app has no account, server, GPS or Wi-Fi dependency.

## Record a ride

1. Power the glove with this firmware. Leave just one compatible glove powered nearby. The Nesso starts on the onboard BMI270. Tap the rear button after the startup demo for the wired LSM6DSOW.
2. Enable Bluetooth on the phone, open **Glove Ride Log** and tap **Connect & record**. Allow Nearby devices. Allow notifications for a stop control outside the app. The recorder selects the first peripheral advertising the service below.
3. Wait for **Recording**, the expected sensor name and a rising sample count. The grip check and direction learning can happen during recording. A short bench run with the screen locked is a useful first test.
4. Use **Stop & save** or **Stop** in the notification. Under **Saved rides**, choose **Share CSV** for the Android share sheet. Save a copy before uninstalling or clearing app data.

Each ride gets a UTC filename in private app storage. A 20-minute ride near 200 Hz takes roughly 30 MB. Leave extra space for the export copy. A bounded 2,048-packet queue separates Bluetooth callbacks from the writer. The writer flushes about once per second and on stop or disconnect. Forced termination can lose the latest data or leave a partial final line. The app never uploads logs.

The [Android connected-device foreground service](https://developer.android.com/develop/connectivity/bluetooth/ble/background) owns the Bluetooth connection even when the dashboard is hidden. A partial wake lock covers up to 30 minutes. The app retries the same glove after disconnection for about 90 seconds. A 2,048-record RAM buffer on the glove covers about 10 seconds at 200 Hz, including time to reconnect. Longer interruptions can lose data. Stopping saves everything received by the phone up to that point.

This prototype uses unpaired BLE. A nearby client that knows the protocol can connect and receive live readings when the glove is available. The random resume token only distinguishes ride sessions. It provides no authentication or encryption.

## Read the data

Use the sensor clock for analysis. The dashboard shows **received** Hz, which can spike during replay. The UI refreshes about four times a second. It never controls acquisition.

| CSV fields | Meaning |
| --- | --- |
| phone_ms, link | Monotonic milliseconds since the first connection attempt, shared by all rows in a notification, and connection attempt number |
| sensor_us, elapsed_us, segment | Unsigned 32-bit device microseconds, time unwrapped from the segment's first sample, and segment number. Suspected clock resets start a new segment. |
| seq, missing, interval_us | Wrapping 16-bit sample number, skipped numbers before this row, and interval since the preceding acquisition. Use intervals to spot sampling stalls even when no BLE packets were lost. |
| sensor, ax_g, ay_g, az_g | Source and acceleration including gravity in g, before the glove's motion filter |
| gx_dps, gy_dps, gz_dps | Angular rates in degrees per second in the driver coordinate frame |
| state, learned, demo, forward_g | Firmware prediction, direction learned flag, startup demo flag and signed longitudinal estimate. Ignore the estimate until learned. Predictions are not ground truth. |

For replay, split at sensor changes, clock resets and significant gaps. Resample by elapsed time and apply a low-pass filter before downsampling. There is no interpolation or synthetic filling on capture. Rates reflect driver reads, including sensor bandwidth limits and scheduling delays. The Nesso reads paired 200 Hz BMI270 frames from hardware FIFO. Timestamps are estimates based on FIFO depth, nominal period and the ESP32 clock with bounded drift correction. They are independent of USB and BLE arrival times. The DSOW batches both channels at 208 Hz. The MPU6050 uses a 200 Hz sample clock with its 44 Hz low-pass filter. Both use the same FIFO time reconstruction. A 1 kHz test would require revisiting sensor configuration, FIFO handling, timestamps and link throughput.

## BLE v1

Standard LE GATT with a custom binary service. No Classic Bluetooth or chip-specific client code. All multi-byte values are little-endian.

| UUID | Operation |
| --- | --- |
| `9a21f100-fb67-48e1-a035-cc7907acb031` | Advertised service |
| `9a21f101-fb67-48e1-a035-cc7907acb031` | Subscribe to notifications first |
| `9a21f102-fb67-48e1-a035-cc7907acb031` | Write with response to start or resume |

Write eight random bytes (nonzero token) for a new stream. To resume, append the first six bytes of the last received record to the same token. A matching session replays records after that sample or drains the retained window if it was overwritten. A new token or reboot starts live. The glove batches up to 12 complete records per notification within the negotiated MTU, normally sending about every 50 ms. One record fits the minimum MTU. Sequence gaps are counted modulo 65,536. Long outages and reboots can make loss counts ambiguous.

| Offset | Type | Content |
| --- | --- | --- |
| 0 | u32 | Acquisition time in device microseconds (estimated for FIFO frames) |
| 4 | u16 | sequence |
| 6 | 3 × i16 | acceleration xyz, divide by 4096 for BMI270 or 8192 otherwise |
| 12 | 3 × i16 | gyro xyz, divide by 16.384 for BMI270, multiply by 0.035 for DSOW, divide by 32.8 for MPU6050 |
| 18 | u8 | bits 0–2 mode (grip, ready, turn, brake, accel, fault), 3–4 sensor (BMI270, DSOW, MPU6050), 5 learned, 6 demo, 7 reserved |
| 19 | i8 | signed hundredths of g, clamped to −1.28 through +1.27 |

Keep these UUIDs and scales stable for other boards. Use another characteristic for additional axes or a new version for incompatible layouts.

## Build and test

From the repository root with the .NET 11 Android workload, MAUI packages and Android SDK installed, run `dotnet publish RideLog -c Release`. The installable file is under `RideLog/bin/Release/net11.0-android/android-arm64/publish/*-Signed.apk`.

- `dotnet run --project tests/RideTest -c Release` checks the CSV writer at 100, 200 and 208 Hz for 20 simulated minutes each, counter wraps, packet gaps and reconnect data.
- `python tests/rates.py COM26` measures acquisition over USB with both Nesso sensors. Substitute the board's port. Requires pyserial.
- `python tests/ble.py` uses bleak to connect twice and check continuity through a short disconnect. Disconnect the phone first.
