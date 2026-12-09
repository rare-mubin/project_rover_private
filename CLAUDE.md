# Notes for Claude Code

Course project: an indoor mecanum rover (mapping, go-to-room navigation, people detection
in the dark, air-quality map). Demo and report on **19 Dec 2026**. Read `README.md` first,
then `docs/hardware.md`, `docs/serial_protocol.md`, `docs/calibration.md`, and
`docs/next_steps.md` (the current plan). The submitted proposal is `docs/proposal.md`:
its objectives define what must be shown at the demo.

This repo lives on the Jetson Orin Nano Super (L4T R39, Ubuntu 24.04, ROS 2 Jazzy:
Humble has no 24.04 packages). The ESP32-S3 and UNO R4 WiFi are on its USB (`/dev/ttyACM*`); the RPLIDAR A1M8
is `/dev/ttyUSB0`.

## What works (do not break)

- `firmware/esp32_motor/mecanum_pid/mecanum_pid.ino`: 4-wheel PID, mecanum mix, BNO055
  heading hold, stall protection, 3 s command timeout. Calibrated: cpr 1496, maxcps 3158,
  `einv` on wheels 2 and 4.
- `firmware/uno_sensors/uno_sensors.ino`: 4 ultrasonics, BME280, MQ-135 air index, pan-tilt.
- `jetson/jetson_keyboard_drive.py`: keyboard teleop with ultrasonic slow-down/stop,
  side clearance, spike/dropout filtering, gentle braking, camera keys. The person
  uses it today; keep its keys and behaviour unless asked.

## Rules

- **Hardware safety first.** ESP32-S3 GPIOs are 3.3 V only: encoders and the BNO055 run on
  3V3. A board was already destroyed once by 5 V on a pin. The BME280 is 3.3 V only.
  Never suggest powering the ESP32/UNO from anything but the Jetson USB.
- **Motor tests with the wheels off the ground** after any firmware change; say so.
- **Keep serial commands backward compatible.** Add commands and line types; do not change
  existing ones (the teleop script and future ROS bridge depend on them).
- **Settings in flash/EEPROM:** when the ESP32 `Settings` struct changes, increase
  `CFG_VERSION`; on the UNO, `MAGIC`. Put measured values into the code defaults so a
  reset or new board still works. Mention that a version bump resets saved settings
  (on the UNO this includes the MQ-135 baseline).
- **Only one program may own a serial port.** Stop the teleop script before flashing or
  starting a ROS bridge; never open `/dev/ttyUSB0` except for the LiDAR (opening/closing
  that port starts/stops the LiDAR motor).
- Compile firmware with `arduino-cli` (FQBNs in `docs/hardware.md`; ESP32 with USB CDC **off**, it talks over its UART/COM port) before asking the
  person to flash; upload only when they agree, with the port checked first.
- Test Python changes offline with `tests/keyboard_sim.py` (fake boards) where possible,
  and add a simulation mode for new behaviour.
- The person is a student; explain steps plainly and briefly. They write the report
  themselves: help with data and analysis, not by writing report text for them.

## Gotchas learned so far

- Arrow keys arrive as escape codes; read raw bytes, or `←`/`→` turn into the strafe keys `d`/`a`.
- HC-SR04: dropped echoes near soft/angled objects caused speed jumps; the teleop script
  holds the filtered value for 0.6 s and limits speed increases to 30 %/s.
- The robot speeds are percent of top wheel speed (~0.45 m/s), not m/s.
- Mecanum strafing slips: trust the IMU for heading, not wheel rotation.
- The LiDAR scan plane is ~18 cm high: anything lower is only seen by the ultrasonics.
- `x` on the ESP32 stops at once; `v 0 0 0` ramps down at the `accel` rate.
- The ESP32 cable is in its UART/COM port (CH343, `1a86 USB Single Serial`), so build with
  USB CDC on boot **off** (`--fqbn esp32:esp32:esp32s3`); CDC on makes it silent there.
  Opening that port resets the ESP32 (even with DTR/RTS held low): encoder counts and yaw
  restart at 0, and `odom` is off again. The bridge re-sends `odom`/`imu` on the `Ready:` line.
- In scripts, `pkill -f <text>` / `pgrep -f <text>` also match the calling shell's own
  command line; kill by PID instead.
- The shell's `python3` is a conda env (`ROVER`, Python 3.14) where `rclpy` fails. For ROS
  run `conda deactivate` first, or use `/usr/bin/python3` (3.12, has rclpy + pyserial).
- ROS 2 Jazzy + `sllidar_ros2` installed (9 Dec); the LiDAR publishes `/scan` at ~7 Hz.
- Stop ROS programs with **Ctrl+C**, never Ctrl+Z (paused programs keep the serial ports).
- Fast DDS shared memory made new nodes hang in `Node.__init__` after ROS programs were
  killed/paused. Both launch files set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`; to clean up:
  `fastdds shm clean`. Test runs use `ROS_DOMAIN_ID=77..79` so they never reach the robot's topics.
- ROS keyboard driving: `ros2 run rover_bridge teleop` (w/s a/d q/e keys) or
  `ros2 run rover_bridge twist_keyboard` (teleop_twist_keyboard keys); both in `teleop.py`:
  speed in %, one status line, read the bridge's `max_pct` cap and stop there, `hold:=true`
  (or key `t`) = drive only while a key is held. Silent while stopped (a stream of zeros
  fought Nav2 on /cmd_vel: stop-go loop); sends only while driving + one zero on stop. Not the stock `teleop_twist_keyboard`: its
  speed keys re-send the last move and its default 0.5 m/s is above the bridge cap.
  Cap: launch arg `max_pct:=70.0`, or live `ros2 param set /rover_bridge max_pct 70.0` (5..100).
  The web page's navigation speed slider sets Nav2's
  `FollowPath.desired_linear_vel` and `velocity_smoother.max_velocity` at run time (0.08–0.22 m/s).
- AMCL only updates after the robot moves (update_min_d/a): the web page calls
  `request_nomotion_update` after a pose estimate; Find position = global localization + Spin.
  Spin aborts with "Collision Ahead" when old ultrasonic marks sit under the robot (the range
  layer never clears its own footprint): Find position clears the local costmap 0.6 s before spinning.
- LiDAR motor: the service `lidar-motor-hold` (`tools/lidar_motor_hold.py`) keeps `/dev/ttyUSB0`
  open with DTR on so the motor is off when idle. It is the one allowed second opener of that
  port: it never reads. sllidar still works beside it (does not lock the port).
- Wi-Fi: one radio (RTL8822CE, no AP+client at once). Service `wifi-setup` (`tools/wifi_setup.py`,
  root copy in /usr/local/lib/rover, config /etc/rover-wifi.conf, install `tools/install_wifi_setup.sh`):
  setup page on port 80, fallback hotspot `Rover-orion` at 10.42.0.1 after 45 s without Wi-Fi.
  Never start the hotspot while the person works over SSH on Wi-Fi: it cuts them off. `--sim` to test.
- LiDAR mounting: its 0° marking = robot front, but `sllidar_ros2` publishes ROS angle =
  180° − LiDAR angle, so the `laser` frame is turned 180° (`lidar_yaw_deg` default 180).

## Next task

Command cheat sheet for the person: `docs/ros_manual.md`; full setup with diagrams: `docs/setup_guide.md` (keep both current).
Sections 1–4 of `docs/next_steps.md` are done (ROS 2 Jazzy, LiDAR, ESP32 `odom` line flashed,
`ros2/rover_bridge` written; offline tests `tests/bridge_sim.py` and `sim:=true` pass).
Bridge tested on a stand and on the floor (9 Dec). First real map saved:
`~/maps/floor_20261209_0436` (one room, 3.8 × 3.65 m). `navigation.launch.py` (AMCL + Nav2 RPP
+ web page with rooms/STOP/click goals, runs logged to `~/rover_logs/nav_*.csv`) passes in
simulation (`tests/make_sim_map.py` + `sim:=true`); next: first real go-to-room runs, then
map the demo corridor with 2–3 rooms. Simulation runs write fake air/nav logs to
`~/rover_logs`: delete those (air values 1.050,24.5,55.0,1009.8), keep the person's. Ask the person for the
measurements listed at the end of `docs/calibration.md` (wheelbase, track, LiDAR position)
when they are needed.
