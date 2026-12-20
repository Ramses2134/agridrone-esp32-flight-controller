# AgriDrone: ESP32 Quadcopter Flight Controller

A self-built agricultural quadcopter with its own flight-control firmware on an ESP32: a 3D-printed frame (designed in SolidWorks), MPU6050 sensor fusion, cascaded PID stabilisation, Bluetooth phone control, and an irrigation payload (soil-moisture sensor, DHT11, water pump).

![3D-printed AgriDrone frame](docs/frame.jpg)

**Demo:** [bench test controlled from the Arduino Bluetooth Controller phone app (video)](docs/agridrone_bench_test.mp4) · [project poster (PDF)](docs/AgriDrone_poster.pdf)

[![Bench test](docs/bench_test_thumbnail.jpg)](docs/agridrone_bench_test.mp4)

Project at Université Française d'Égypte, 2024–2025, by Saleh Mohee Hassan and Amr Mohamed Adel, supervised by Prof. Dr. Hassan Metered.

```
firmware/agridrone_fc_v2/agridrone_fc_v2.ino   current firmware (v2)
firmware/v1_original/esp32_drone_v1.ino        first flight-tested version
docs/                                          frame photo, bench-test video, poster
```

## Hardware

| Part | Used | Notes |
| --- | --- | --- |
| Flight controller | ESP32 DevKit | Dual core: flight loop on core 1, communication and sensors on core 0 |
| IMU | MPU6050 (I2C, 400 kHz) | ±500 °/s gyro, ±8 g accelerometer, 44 Hz low-pass filter |
| Motors | 4 × A2212 1000 KV class | Quad-X, M1/M4 CCW, M2/M3 CW |
| Propellers | 10 × 4.5 in (1045) | |
| ESCs | 4 × 30 A | PWM 1000–2000 µs at 250 Hz |
| Battery | 3S LiPo, 11.1 V | |
| Frame | 3D printed, SolidWorks design | |
| Payload | Soil-moisture sensor, DHT11, micro water pump | |

The motor, propeller and ESC types are the standard set for this build class; check them against your parts and update the calculations if they differ.

## Design calculations

**Motor data used:** an A2212 1000 KV motor with a 1047 propeller draws 15.6 A for 885 g of thrust on 3S (about 5.1 g/W at full throttle). The motor's rated maximum is 12–13 A for 60 s. At hover the propulsion efficiency is taken as about 8 g/W (typical for this motor and propeller at 25–35 % of maximum thrust).

**Weight budget (estimated)**

| Item | Mass |
| --- | --- |
| Frame (3D printed) | 250 g |
| 4 motors | 208 g |
| 4 ESCs | 100 g |
| 4 propellers | 30 g |
| ESP32, MPU6050, power board, wiring | 63 g |
| Pump, tank with 100 ml water, sensors | 165 g |
| **Without battery** | **816 g** |

**Performance by battery**

| Battery | Take-off mass | Thrust-to-weight | Hover thrust per motor | Hover power / current | Flight time (80 % of capacity) |
| --- | --- | --- | --- | --- | --- |
| 3S 2200 mAh 25C (185 g) | 1001 g | 3.5 | 250 g (28 % of max) | 125 W / 11.3 A | about 9 min |
| 3S 3300 mAh 30C (270 g) | 1086 g | 3.3 | 272 g (31 % of max) | 136 W / 12.2 A | about 13 min |
| 3S 5000 mAh 30C (380 g) | 1196 g | 3.0 | 299 g (34 % of max) | 150 W / 13.5 A | about 18 min |

All three are well above the usual minimum thrust-to-weight of 2 for stable, controllable flight.

**Hover throttle.** The bench test measured 2.5 A per motor at 1400 µs, which is about 28 W and roughly 220 g of thrust per motor (890 g in total). The drone weighs 1000–1200 g, so it should hover at about **1450–1550 µs**. The firmware starts from 1500 µs (`HOVER_THROTTLE_EST`); measure the real value in the first hover and update it.

**Current limits.**
- Full throttle on all four motors draws about 60 A.
- A 2200 mAh 25C battery is rated for 55 A. Full throttle also exceeds the motors' 60-second rating.
- The firmware therefore caps pilot throttle at 1800 µs (`THROTTLE_MAX`). That keeps peak current well under both limits and leaves headroom for stabilisation.
- A 30 A ESC gives twice the motor's maximum current.

**Control loop.**

| Item | Value |
| --- | --- |
| Loop rate | 250 Hz (4 ms) |
| MPU6050 read at 400 kHz | about 0.45 ms |
| ESC refresh | 250 Hz: one new command every loop, and the 2 ms maximum pulse fits in the 4 ms period |
| Complementary filter | α = 0.996 at 250 Hz, time constant α·dt / (1 − α) ≈ 1 s. This trusts the gyro over short periods and the accelerometer over long periods. |

## What v2 changes, and why

| Change | Reason |
| --- | --- |
| Gyro converted from rad/s to deg/s before fusion | v1 added rad/s gyro data to degree angles, so the gyro barely contributed and the angle lagged behind vibration-filtered accelerometer data |
| Fixed 250 Hz loop timed with `micros()` | v1 used `millis()` and `delay(10)`, giving an irregular rate below 100 Hz |
| FreeRTOS task on core 0 for Bluetooth, telemetry, sensors and pump | Keeps slow work (Bluetooth, the 25 ms DHT11 read) away from the flight loop on core 1 |
| Non-blocking Bluetooth line reader | v1's `readStringUntil` could freeze the control loop for up to 1 s on a partial message |
| Cascaded control: angle P → rate PID, plus yaw-rate PID | Standard multirotor structure; the inner loop reacts directly to the gyro, and yaw no longer drifts |
| Derivative on measurement, integral reset on the ground, output desaturation | No derivative kick on stick moves, no windup before take-off, keeps attitude control when one motor saturates |
| Float stick mapping | Arduino `map()` is integer-only, so v1 targets moved in whole-degree steps |
| Arming checks, crash detection, controlled failsafe descent | Arms only when level with throttle low; disarms above 60° tilt; on link loss or low battery it levels and descends at 60 µs/s instead of dropping |
| Level calibration saved in flash; live gain tuning over Bluetooth | Faster tuning without reflashing |

## Safety and first-flight checklist

**Remove the propellers for steps 1–4.**

1. **Motor order and direction.** Arm and raise throttle a little. M1 front left and M4 rear right must spin CCW; M2 front right and M3 rear left must spin CW.
2. **Sensor signs.** Watch `TELEMETRY` while tilting by hand. Roll must change sign when you tilt left versus right, pitch when you tilt nose up versus down, and both must return to about 0 when level. If they don't, send `CALIBRATE` on a level surface.
3. **Correction directions.** Armed, with the throttle just above 1200 µs:
   - Tilt the right side down: the right motors (M2, M4) must speed up.
   - Tilt the nose down: the front motors (M1, M2) must speed up.
   - Twist the frame clockwise seen from above: M2 and M3 must speed up.
   - If any is reversed, flip the sign of that term in the mixer.
4. **Failsafe.** Armed, switch Bluetooth off: the motors must slow down and stop within about 6 s.
5. **First hover.** Tether the drone, fly low, and note the hover throttle.

## Tuning

Starting gains are typical for a 450-class quad with 1045 propellers. Tune over Bluetooth while disarmed, for example `TUNE:RP_P=0.8`.

1. Set `RP_I` and `RP_D` to 0 and raise `RP_P` until fast oscillation appears, then use about 70 % of that value.
2. Raise `RP_D` slowly to damp overshoot; stop if the motors get hot or sound rough.
3. Raise `RP_I` until the drone holds its angle without slow drift.
4. Adjust `ANGLE_P` for how firmly it self-levels, and `Y_P` / `Y_I` for yaw hold.

## Bluetooth commands (device "ESP32_Drone")

The drone is flown from an Android phone with the **Arduino Bluetooth Controller** app (gamepad mode): pair with "ESP32_Drone", then the joysticks and buttons send the text commands below. v2 keeps the exact command format of v1, so the same app setup works with both versions.

| Command | Action |
| --- | --- |
| `ARM` / `DISARM` | Arm (only level, throttle low) / stop motors |
| `JOYSTICK:Lx,Ly,Rx,Ry` | −100..100; Ly throttle (inverted), Lx yaw rate, Rx roll, Ry pitch |
| `THROTTLE:1300` | Set throttle in µs (capped at 1800) |
| `CALIBRATE` | Gyro offsets and level trim (drone still and level) |
| `TUNE:KEY=value` | Keys `RP_P RP_I RP_D Y_P Y_I Y_D ANGLE_P` |
| `PUMP:ON` / `PUMP:OFF` / `PUMP:AUTO` | Manual pump (10 s limit) or automatic watering below 35 % soil moisture |
| `STATUS` | Print current gains |

The drone sends `TELEMETRY:roll,pitch,m1,m2,m3,m4` every 200 ms (same format as v1), `SENSORS:` and `STATE:` lines every 2 s, plus `STATUS`, `WARNING` and `ERROR` messages. The phone app must send a command at least every 500 ms, or the failsafe starts.

## Pins

| Function | GPIO |
| --- | --- |
| ESC M1 / M2 / M3 / M4 | 18 / 19 / 27 / 14 |
| Status LED | 2 |
| Soil moisture (analog) | 34 |
| DHT11 | 4 |
| Pump driver | 23 |
| Battery divider (optional, `BATTERY_MONITOR 1`) | 35 |

Libraries: Adafruit MPU6050, Adafruit Unified Sensor, ESP32Servo, DHT sensor library (Adafruit), BluetoothSerial and Preferences (ESP32 Arduino core).

## Sources

- [A2212 1000 KV with 1047 propeller: 15.6 A, 885 g thrust, 5.1 g/W on 3S](https://thingbits.in/products/a2212-brushless-fpv-drone-motor)
- [A2212/13T data: 1000 KV, maximum current 13 A for 60 s](https://community.st.com/ysqtg83639/attachments/ysqtg83639/mcu-motor-control-forum/10084/1/motor%20A2212.pdf)
