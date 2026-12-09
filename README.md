# Indoor Mapping and Air-Quality Monitoring Rover

A mecanum-wheel rover for a robotics course project. A Jetson Orin Nano Super runs
the high-level software; an ESP32-S3 drives the four wheels with encoder PID and
IMU heading hold; an Arduino UNO R4 WiFi reads the ultrasonic, air-quality and
climate sensors and aims the camera's pan-tilt head. The goal is a robot that
maps a building floor with a 2D LiDAR, drives to a named room on command, detects
people with an IR night-vision camera, and overlays air quality on the map.

Demo and report due: **19 Dec 2026** (see `docs/proposal.md`). The design has changed since
the proposal: a 4-wheel mecanum base instead of 2WD, an ESP32-S3 for the motors and IMU,
the UNO R4 for the sensors, and the MQ-7 left out for now.

## Status (8 Dec 2026)

| Part | State |
| --- | --- |
| Mecanum base, 4 encoder motors, PID per wheel | Working, calibrated |
| BNO055 IMU heading hold | Working (yaw sign checked) |
| 4 ultrasonic sensors, obstacle stop / slow-down / side clearance | Working |
| BME280, MQ-135 air index | Firmware done; BME280 found on SDA/SCL |
| Camera pan-tilt | Working from the keyboard script |
| Keyboard driving from the Jetson over SSH | Working |
| RPLIDAR A1M8 | Tested on a laptop with `tools/lidar_test.py` |
| ROS 2 Jazzy + LiDAR `/scan` | Working (9 Dec) |
| `rover_bridge` ROS node (`/cmd_vel`, `/odom`, `/imu`, ultrasonics, air) | Working on a stand (9 Dec); floor test next |
| Mapping launch (`slam_toolbox`) + web monitor (map, robot, scan, air dots) at `http://<jetson-ip>:8080` | Tested in simulation (9 Dec); first real map next |
| Nav2 go-to-room (`navigation.launch.py`, rooms and STOP in the web page) | Written 9 Dec; simulation test, then real robot |
| YOLO, camera video in the web page | **Not started: next steps** |

## Layout

```
firmware/esp32_motor/mecanum_pid/mecanum_pid.ino   ESP32-S3: motors, encoders, PID, BNO055
firmware/uno_sensors/uno_sensors.ino               UNO R4 WiFi: ultrasonics, BME280, MQ-135, servos
jetson/jetson_keyboard_drive.py                    keyboard teleop with obstacle safety + camera keys
tools/lidar_test.py                                quick RPLIDAR A1M8 test (no ROS)
tools/install_ros2_jazzy.sh                        installs ROS 2 Jazzy + the LiDAR driver
tools/lidar_motor_hold.py (+ .service)             keeps the LiDAR motor off while it is idle
tests/keyboard_sim.py                              offline simulation of the teleop script
tests/bridge_sim.py                                offline tests of the ROS bridge (kinematics, odometry, safety)
ros2/rover_bridge/                                 ROS 2 package: bridge to both boards, mapping launch, web monitor
docs/hardware.md                                   parts, wiring, pins, power
docs/serial_protocol.md                            every serial command and output line
docs/calibration.md                                measured values and how to redo them
docs/next_steps.md                                 ROS 2 plan: LiDAR, bridge node, SLAM, Nav2
docs/setup_guide.md                                step by step setup from parts to navigation, with diagrams
docs/ros_manual.md                                 ROS commands cheat sheet: launch, drive, map, navigate
docs/report_data.md                                measurements to log for the final report
docs/proposal.md                                   the submitted project proposal
CLAUDE.md                                          working notes for Claude Code
```

## Quick start

1. **Flash the boards** (Arduino IDE, or `arduino-cli` as in `docs/hardware.md`):
   - `mecanum_pid.ino` → ESP32-S3, board "ESP32S3 Dev Module", USB CDC On Boot: **Disabled**
     (the cable is in the board's UART/COM port)
   - `uno_sensors.ino` → "Arduino UNO R4 WiFi"
   - No extra libraries are needed for either.
2. **Plug both boards into the Jetson's USB.** They appear as `/dev/ttyACM0` and
   `/dev/ttyACM1` (order may change); the LiDAR adapter is `/dev/ttyUSB0`.
3. **Drive:**
   ```bash
   pip3 install pyserial
   python3 jetson/jetson_keyboard_drive.py
   ```
   w/s forward/back, a/d strafe, q/e rotate, space gentle stop (twice = instant),
   +/- speed, arrows or i/j/k/l camera, c centre camera, x quit.
   Lift the wheels off the ground for the first run after any firmware change.

## Safety behaviour of the teleop script

- Slows down from 80 cm and stops at 40 cm from an obstacle in the direction of travel
  (front sensor for w, back for s, left for a, right for d); that direction is then refused.
- Forward/backward need 25 cm clearance on both sides, otherwise a gentle stop.
- Rotation is always allowed, so the robot can turn away.
- Ultrasonic readings are filtered against spikes and dropped echoes.
- If sensor data stops arriving, the robot stops.
- The ESP32 stops the motors itself after 3 s without a command, and on a wheel stall.
