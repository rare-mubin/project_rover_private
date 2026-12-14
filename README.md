# Indoor Mapping and Air-Quality Monitoring Rover

A mecanum-wheel rover for a robotics course project. A Jetson Orin Nano Super runs
the high-level software; an ESP32-S3 drives the four wheels with encoder PID and
IMU heading hold; an Arduino UNO R4 WiFi reads the ultrasonic, air-quality and
climate sensors and aims the camera's pan-tilt head. The goal is a robot that
maps a building floor with a 2D LiDAR, drives to a named room on command, detects
people with an IR night-vision camera, and overlays air quality on the map.
A small LCD shows a robot face that reacts to what the rover does.

Demo and report due: **19 Dec 2026** (see `docs/proposal.md`). The design has changed since
the proposal: a 4-wheel mecanum base instead of 2WD, an ESP32-S3 for the motors and IMU,
the UNO R4 for the sensors, and the MQ-7 left out for now.

## Start

```bash
ros2 launch rover_bridge rover.launch.py        # then open http://<jetson>:8080
```

One command starts the board bridge, the LCD face and the **web control panel**. From the
panel: choose the mode (idle / mapping / navigation) and the map, drive (buttons or W A S D),
save maps, add rooms and send the robot to them, switch the camera and object detection on
(video in a floating, resizable window over the map, or full view / split), choose the LCD
face by hand or let it follow the robot, and watch the map, LiDAR scan and air readings. At start it opens navigation on the
last used map, or offers mapping when there is no map yet. Optional autostart at boot:
`sudo bash tools/autostart.sh on`. Commands: `docs/ros_manual.md`.

## Status (14 Dec 2026)

| Part | State |
| --- | --- |
| Mecanum base, 4 encoder motors, PID per wheel, BNO055 heading | Working, calibrated |
| 4 ultrasonic sensors, obstacle stop / slow-down / side clearance | Working |
| BME280, MQ-135 air index, air samples on the map | Working |
| ROS 2 Jazzy, LiDAR, `rover_bridge` (`/cmd_vel`, `/odom`, sensors) | Working on a stand and the floor (9 Dec) |
| Mapping (slam_toolbox), saved maps | Working: first real map 9 Dec |
| Navigation (AMCL + Nav2), rooms, Find position | Working in simulation; real go-to-room runs next |
| Web control panel: modes, maps, driving, camera, face | Written 14 Dec; tested in simulation, camera and LCD on the real hardware |
| Camera with YOLO26 (TensorRT) | Working (from the ObjectDetection project); night test with the lights off pending |
| LCD robot face following the robot's state | Working on the real LCD (14 Dec) |
| Wi-Fi setup page + fallback hotspot | Working |

## Layout

```
firmware/esp32_motor/mecanum_pid/   ESP32-S3: motors, encoders, PID, BNO055
firmware/uno_sensors/               UNO R4 WiFi: ultrasonics, BME280, MQ-135, servos
firmware/lcdarduino/                LCD test sketch for an Arduino (troubleshooting)
ros2/rover_bridge/                  the ROS 2 package (symlinked into ~/ros2_ws/src):
  launch/rover.launch.py              the one command: bridge + panel + face
  launch/mapping|navigation.launch.py the modes (started by the panel); bridge.launch.py, lidar.launch.py
  rover_bridge/bridge_node.py         serial <-> ROS for both boards, odometry, ultrasonic safety
  rover_bridge/web_monitor.py         web control panel (page: web/index.html); modes.py starts the modes
  rover_bridge/camera_node.py         camera + YOLO, video stream (runs with .venv)
  rover_bridge/face_node.py           LCD face (eyes.py animation, lcd.py driver)
  rover_bridge/teleop.py              keyboard driving in a terminal
  rover_bridge/kinematics.py, safety.py, fake_boards.py   mecanum maths, safety gate, simulation
  config/slam.yaml, nav2.yaml         slam_toolbox and Nav2 settings
models/                             YOLO model (yolo26s.engine, .pt): not in git
.venv/                              Python environment for YOLO (PyTorch, Ultralytics): not in git
jetson/jetson_keyboard_drive.py     keyboard driving without ROS (troubleshooting the boards)
tools/                              install scripts, services (LiDAR motor, LCD pins, Wi-Fi, autostart),
                                    tests: lidar_test.py, lcd_test.py, ircut_test.py
tests/                              offline tests: bridge_sim.py, keyboard_sim.py, make_sim_map.py
docs/setup_guide.md                 step by step setup from parts to navigation, with diagrams
docs/ros_manual.md                  commands cheat sheet: start, panel, map, navigate, fixes
docs/hardware.md                    parts, wiring, pins, power
docs/camera.md, docs/lcd.md         camera + YOLO setup, LCD + face setup and troubleshooting
docs/serial_protocol.md             every serial command and output line
docs/calibration.md                 measured values and how to redo them
docs/next_steps.md                  the plan to the demo
docs/report_data.md                 measurements to log for the final report
docs/proposal.md                    the submitted project proposal
CLAUDE.md                           working notes for Claude Code
```

## Without ROS (troubleshooting the boards)

1. **Flash the boards** (Arduino IDE, or `arduino-cli` as in `docs/hardware.md`):
   - `mecanum_pid.ino` → ESP32-S3, board "ESP32S3 Dev Module", USB CDC On Boot: **Disabled**
     (the cable is in the board's UART/COM port)
   - `uno_sensors.ino` → "Arduino UNO R4 WiFi"
   - No extra libraries are needed for either.
2. **Plug both boards into the Jetson's USB.** They appear as `/dev/ttyACM0` and
   `/dev/ttyACM1` (order may change); the LiDAR adapter is `/dev/ttyUSB0`.
3. **Drive** (stop the rover first: only one program may use the boards):
   ```bash
   python3 jetson/jetson_keyboard_drive.py
   ```
   w/s forward/back, a/d strafe, q/e rotate, space gentle stop (twice = instant),
   +/- speed, arrows or i/j/k/l camera, c centre camera, x quit.
   Lift the wheels off the ground for the first run after any firmware change.

Safety of this script: slows down from 80 cm and stops at 40 cm from an obstacle in the
direction of travel; forward/backward need 25 cm side clearance; rotation is always allowed;
ultrasonic readings are filtered; no sensor data = stop. The ESP32 stops the motors itself after
3 s without a command, and on a wheel stall.
