# Serial protocol

Both boards: USB serial, 115200 baud, one text command per line ending in `\n`,
case-insensitive. Replies start with `OK:` or `ERR:`; other lines are data or events.

## ESP32-S3 motor board (`mecanum_pid.ino`)

### Motion
| Command | Meaning |
| --- | --- |
| `f [pct]` / `b [pct]` | forward / backward, pct 0–100 of top speed (default 40) |
| `l [pct]` / `r [pct]` | strafe left / right |
| `ccw [pct]` / `cw [pct]` | rotate left / right in place |
| `v vx vy wz` | combined move, each −100..100; vy + = left, wz + = counter-clockwise |
| `x` (or `stop`) | stop at once (targets zeroed, no ramp) |
| `m n pct` | one motor open loop (n = 1..4 = FL, FR, RL, RR; pct −100..100), for testing |

Speeds are percent of the slowest wheel's top speed (`maxcps`, about 0.45 m/s at the
wheel). Mecanum mix, with vx, vy, wz as fractions:
`FL = vx − vy − wz`, `FR = vx + vy + wz`, `RL = vx + vy − wz`, `RR = vx − vy + wz`,
then all four are scaled down together if any exceeds 1.

A command sent with zero speed (e.g. `v 0 0 0` or `f 0`) ramps down at the `accel` rate
instead of stopping at once. **Safety timeout:** with no command for `timeout` ms (default
3000), the board stops the motors; resend the current command about once a second.

### Setup and tuning
| Command | Meaning |
| --- | --- |
| `t` | test each motor forward/back and check its encoder (wheels off the ground) |
| `cal` | full power 2 s, measure top speeds, set `maxcps` (wheels off the ground) |
| `enc`, `zero` | print / clear encoder counts |
| `cpr v` | encoder counts per wheel turn |
| `pid on/off`, `kp/ki/kd/kff v` | wheel PID |
| `inv n`, `einv n` | flip a motor's / an encoder's direction |
| `min pct`, `max pct`, `accel v` | output limits; speed ramp (fraction of top speed per s) |
| `timeout ms` | command timeout (0 = off) |
| `imu` | heading, turn rate, calibration status |
| `hold on/off`, `kh v`, `yinv` | heading hold while translating; its gain; flip yaw sign |
| `stream hz` | data lines (0 = off) |
| `odom hz` | odometry lines for ROS (0 = off, max 50); not saved, off after every reset |
| `save`, `reset`, `s`, `h` | store settings in flash, defaults, status, help |

### Output lines
- `D,<ms>,<tgt1>,<spd1>,<out1>, … ,<tgt4>,<spd4>,<out4>,<yaw>` while `stream` is on:
  per wheel the ramped target and measured speed (fractions of top speed) and motor
  power (%), then the yaw in degrees (+ = counter-clockwise, unwrapped).
- `STALL <wheel>: all motors stopped`: a wheel at ≥50 % power not turning for 0.6 s.
- `Timeout: stopped …`: no command for `timeout` ms.

- `O,<ms>,<count1>,<count2>,<count3>,<count4>,<yaw_deg>,<yaw_rate_dps>` while `odom` is on:
  signed encoder counts of FL, FR, RL, RR (forward = +, `einv` already applied; `cpr` 1496
  per wheel turn), unwrapped yaw in degrees and yaw rate in deg/s (+ = counter-clockwise;
  both 0 if no IMU was found). The counts jump back to 0 after `zero`, a reset, or a
  reflash, so the reader should treat a large jump as a restart, not as motion.

## UNO R4 WiFi sensor board (`uno_sensors.ino`)

### Commands
| Command | Meaning |
| --- | --- |
| `u` | ultrasonic distances in words |
| `env` | temperature, humidity, pressure, MQ-135 in words |
| `stream hz` | U-line rate (0 = stop all streaming; default 10) |
| `temp c` / `temp auto` | air temperature for the speed of sound (auto = from the BME280) |
| `max cm` | longest ultrasonic distance reported (default 300) |
| `base` | re-measure the MQ-135 clean-air baseline (20 s; must be in clean air) |
| `alarm x` | air index that triggers `ALERT` (default 2.0) |
| `pan deg`, `tilt deg`, `look pan tilt`, `center` | aim the camera |
| `plim a b`, `tlim a b`, `sspeed d` | pan/tilt limits; servo speed in deg/s |
| `save`, `s`, `h` | store settings in EEPROM, status, help |

### Output lines
- `U,<ms>,<front>,<right>,<back>,<left>`: cm, `-1` = nothing in range; about 7 per second
  (sensors are pinged one at a time; each value is a median of 3).
- `A,<ms>,<temp C>,<humidity %>,<pressure hPa>,<mq volts>,<air index>,<state>`: once per
  second; `-1` = not available. Air index 1.0 = clean-air baseline, higher = more smoke/gas
  (relative, not ppm). State: `W` warming up (2 min), `B` measuring baseline, `R` ready.
- `ALERT air index <x>` / `CLEAR air index <x>`: crossing the alarm level (clears at 80 %).
- `OK: look <pan> <tilt>`: the actual angles after clamping to the limits.
