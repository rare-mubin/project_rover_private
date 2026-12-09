# Calibration and measured values

## Drive (ESP32, measured 4 Dec 2026, wheels off the ground)

| Value | Result | Where it lives |
| --- | --- | --- |
| Encoder counts per wheel turn (`cpr`) | **1496** = 11 pulses × 1:34 gearbox × 4 edges | firmware default |
| Top speed at full power (`cal`) | FL 3509, FR 3579, RL 3516, RR 3520 counts/s (141–144 RPM, within 2 %) | |
| `maxcps` (slowest wheel × 0.9) | **3158** counts/s ≈ 127 RPM ≈ **0.45 m/s** with 68 mm wheels | firmware default |
| Encoder direction | FR and RR count backwards → `einv` on wheels 2 and 4 | firmware default |
| Motor direction | no `inv` needed | |
| PID | kff 1.0, kp 0.8, ki 2.0, kd 0; forward 60 % for 3 s gave 5678–5697 counts on all four wheels (<0.4 % apart) | firmware default |
| Speed ramp `accel` | 2.0 (0.5 s to full speed) | firmware default |
| BNO055 | address 0x29; turning left increases yaw, so no `yinv`; gyro calibration reaches 3 within seconds | |
| Heading hold | `kh` 0.02 default; **hold is off by default**: type `hold on`, then `save` | |
| `O` odometry line (9 Dec) | one hand turn forward: FL +1488, FR +1489 counts (≈ 1496, both + = forward) | |
| ROS bridge on a stand (9 Dec) | `/cmd_vel` 0.10 m/s → 0.104 measured forward and strafe; 0.6 rad/s → 0.62 (wheel odometry); all six directions correct; ultrasonics 9.7 Hz with motors running | |

The settings are saved in the ESP32's flash with `save`. When the `Settings` struct
changes, `CFG_VERSION` is increased and the board falls back to the defaults in
`setDefaults()`, so measured values belong in the defaults too.

### Redo the drive calibration
Wheels off the ground: `t` (all eight lines OK; fix with `inv n` / `einv n`), then
`zero`, turn one wheel exactly once by hand, `enc` → `cpr <count>`, then `cal`, then `save`.

## Sensors (UNO)

| Value | Setting |
| --- | --- |
| Pan limits / tilt limits | 30–150° / 60–130° (centre 90° / 95°) |
| Servo speed | 120°/s |
| Ultrasonic speed of sound | from the BME280 temperature (`temp auto`) |
| MQ-135 baseline | measured automatically 2 min after power-on (20 s average); type `save` after it is set. Re-measure with `base` in clean air before a demo |
| MQ-135 alarm | air index 2.0 |

Settings are saved in EEPROM with `save`; changing `MAGIC` in the code makes the board
use the code's defaults again (and clears the saved MQ-135 baseline).

## Teleop safety (jetson/jetson_keyboard_drive.py)

| Setting | Default | Option |
| --- | --- | --- |
| Stop distance in the direction of travel | 40 cm | `--stop-cm` |
| Start slowing down | 80 cm | `--slow-cm` |
| Side clearance for forward/backward | 25 cm | `--side-cm` |
| Gentle stop time (space key) | 1.0 s | `BRAKE_S` in the script |
| Ultrasonic filters | stop: median of 3; slowing/display: median of 5, max 25 cm change per reading; dropped echoes hold the filtered value for 0.6 s | constants at the top |

## Robot geometry (measured 9 Dec 2026, tape)

| Value | Result |
| --- | --- |
| Track (left–right wheel centres) | about 21 cm → half track `ly` = 0.105 m |
| BNO055 position | about 4.5 cm left of the centre line (y = +0.045 m); does not affect yaw |
| Wheelbase (front–rear axle centres) | 11.5 cm → half wheelbase `lx` = 0.0575 m |
| Robot outline (footprint) | 26.5 cm long × 22 cm wide |
| LiDAR position | at the robot centre (x = y = 0), scan plane ~18 cm |
| LiDAR angle | its 0° marking points to the front, 90° to the right; `sllidar_ros2` gives ROS angle = 180° − LiDAR angle, so `lidar_yaw_deg` = **180** (launch default) |

## Still to measure (needed for odometry and Nav2)

- Wheel radius under load (nominal 34 mm).
- Camera position and the ultrasonic sensors' positions, for the robot model (URDF).
- Total weight.
