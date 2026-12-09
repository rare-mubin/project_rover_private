# Setup guide: from parts to a rover that maps and navigates

Follow the steps in order, from a fresh Jetson to go-to-room navigation. Each step ends with a
**Check**: do not go on until it passes. Daily commands are in `ros_manual.md`; how the parts
work inside is in the study notes.

The diagrams use Mermaid: GitHub and VS Code (with a Mermaid extension) draw them.

---

## 1. How everything is connected

### Hardware: power and data

```mermaid
flowchart LR
  subgraph PWR["Power"]
    PB["USB-C PD power bank 30 W<br/>PD trigger set to 15 V"]
    LI["3S Li-ion pack 12.6 V<br/>fuse + main switch"]
    B6["6 V buck converter"]
    B5["LM2596 buck 5.0 V"]
  end

  J["Jetson Orin Nano Super<br/>Ubuntu 24.04 · ROS 2 Jazzy"]
  ESP["ESP32-S3<br/>motor controller"]
  UNO["Arduino UNO R4 WiFi<br/>sensor board"]
  LID["RPLIDAR A1M8<br/>(CP2102 USB adapter)"]
  CAM["IMX219 IR camera"]
  MDD["2 × Cytron MDD10A<br/>motor drivers"]
  MOT["4 × JGA25-370 motors<br/>with Hall encoders"]
  IMU["BNO055 IMU"]
  US["4 × HC-SR04 ultrasonic"]
  BME["BME280<br/>temp · humidity · pressure"]
  MQ["MQ-135 air sensor"]
  SRV["2 × servos<br/>camera pan-tilt"]
  PH["Phone / laptop"]

  PB -->|"15 V DC jack"| J
  LI --> B6 -->|"motor power"| MDD
  LI --> B5
  B5 -->|"5 V"| US & MQ & SRV

  J ---|"USB /dev/ttyACM0"| ESP
  J ---|"USB /dev/ttyACM1"| UNO
  J ---|"USB /dev/ttyUSB0"| LID
  J ---|"CSI"| CAM
  J -. "Wi-Fi: web pages" .- PH

  ESP -->|"PWM + DIR"| MDD --> MOT
  MOT -->|"encoders, 3.3 V"| ESP
  IMU ---|"I2C, 3.3 V"| ESP
  US --- UNO
  BME ---|"I2C, 3.3 V only"| UNO
  MQ -->|"A0"| UNO
  UNO -->|"D9, D10"| SRV
```

- The ESP32 and the UNO get their power **only** from the Jetson's USB.
- The two batteries are never wired together. Grounds meet through the USB cables and the
  signal-ground wires (ESP32 GND ↔ MDD10A GND, LM2596 GND ↔ UNO GND).
- Encoders, BNO055 and BME280 are **3.3 V only**. 5 V on an ESP32 pin has already destroyed one board.

Every pin is listed in `hardware.md`.

### Software: programs and ROS topics

```mermaid
flowchart TB
  subgraph BOARDS["Microcontrollers (our firmware)"]
    ESP["ESP32: mecanum_pid.ino<br/>PID · mixing · IMU heading"]
    UNO["UNO: uno_sensors.ino<br/>ultrasonic · air · servos"]
  end

  subgraph JET["Jetson: ROS 2 Jazzy"]
    BR["rover_bridge (ours)<br/>serial ↔ ROS · odometry · safety gate"]
    LD["sllidar_ros2<br/>LiDAR driver"]
    TF["static TF<br/>sensor positions"]
    SLAM["slam_toolbox<br/>(mapping mode)"]
    AMCL["AMCL + map_server<br/>(navigation mode)"]
    NAV["Nav2<br/>planner · RPP controller ·<br/>costmaps · smoother"]
    TEL["teleop (ours)<br/>keyboard"]
    WEB["web_monitor (ours)<br/>port 8080"]
  end

  subgraph SVC["System services (ours)"]
    HOLD["lidar-motor-hold"]
    WIFI["wifi-setup<br/>port 80 · fallback hotspot"]
  end

  ESP <-->|"serial: v / O lines"| BR
  UNO <-->|"serial: U / A lines, look"| BR
  HOLD -. "keeps motor off when idle" .- LD

  BR -->|"/odom · TF odom→base_link · /imu"| SLAM & AMCL & NAV
  BR -->|"/ultrasonic/*"| NAV
  LD -->|"/scan"| SLAM & AMCL & NAV
  TF --> SLAM & AMCL & NAV
  SLAM -->|"/map · TF map→odom"| WEB
  AMCL -->|"TF map→odom · /amcl_pose"| NAV
  TEL -->|"/cmd_vel"| BR
  NAV -->|"/cmd_vel"| BR
  WEB -->|"goals · Find position · speed"| NAV
  BR -->|"/air/* · /safety/status"| WEB
  PHONE["Phone / laptop browser"] --> WEB & WIFI
```

Only one of mapping (slam_toolbox) and navigation (AMCL + Nav2) runs at a time; the bridge,
LiDAR and web page run in both.

### Order of the setup

```mermaid
flowchart LR
  A["2 Build &<br/>wire"] --> B["3 Flash<br/>boards"] --> C["4 Jetson<br/>OS + ROS"] --> D["5 Build<br/>rover_bridge"] --> E["6 Services"]
  E --> F["7 Calibrate<br/>& test"] --> G["8 Make<br/>a map"] --> H["9 Rooms &<br/>navigate"]
```

---

## 2. Build and wire the robot

1. Mount the 4 mecanum wheels in the **X pattern**: seen from above, the rollers form an X.
2. Wire the ESP32, motor drivers, encoders and BNO055 as in `hardware.md` (ESP32 table).
3. Wire the UNO, ultrasonics, BME280, MQ-135 and servos as in `hardware.md` (UNO table).
4. Wire power as in `hardware.md` (Power). Set the PD trigger to 15 V **before** plugging it into the Jetson.
5. Mount the LiDAR on top, centred, with its 0° marking to the robot's front.
6. Measure, and write in `calibration.md`:
   - track (left–right wheel centres)
   - wheelbase (front–rear axle centres)
   - LiDAR height
   - robot size

**Check:** a multimeter shows 3.3 V (not 5 V) on the encoder, BNO055 and BME280 supply pins.

---

## 3. Flash the boards

The commands run on the Jetson (or any PC with `arduino-cli`); the full install is in `hardware.md`.

```bash
# ESP32-S3: its cable is in the UART/COM port, so USB CDC on boot stays DISABLED (the default)
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/esp32_motor/mecanum_pid
arduino-cli upload  --fqbn esp32:esp32:esp32s3 -p /dev/ttyACM0 firmware/esp32_motor/mecanum_pid

# UNO R4 WiFi
arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi firmware/uno_sensors
arduino-cli upload  --fqbn arduino:renesas_uno:unor4wifi -p /dev/ttyACM1 firmware/uno_sensors
```

- `ls -l /dev/serial/by-id/` shows which `ttyACM` is which board: `1a86` = ESP32, `UNO_WiFi_R4` = UNO.
- No extra Arduino libraries are needed.

**Check:** open each port at 115200 baud (e.g. `arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200`).
- The ESP32 prints `Ready: mecanum PID ...`
- The UNO prints `U,...` lines with distances.

---

## 4. Prepare the Jetson

1. Install JetPack / L4T R39 (Ubuntu 24.04) with NVIDIA's SDK Manager or SD image. Then:
   `sudo apt update && sudo apt upgrade`
2. Allow serial access, then log out and in again:
   `sudo usermod -aG dialout $USER`
3. Get the project:
   ```bash
   git clone <your repo URL> ~/Documents/project_rover
   cd ~/Documents/project_rover
   ```
4. Install ROS 2 Jazzy, slam_toolbox, Nav2 and the LiDAR driver. This takes 10–20 minutes:
   `bash tools/install_ros2_jazzy.sh`
5. If a conda environment opens in every terminal, type `conda deactivate` before ROS
   commands. ROS needs the system Python, `/usr/bin/python3`.

**Check:**
- In a new terminal: `ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/ttyUSB0`
- In a second terminal: `ros2 topic hz /scan` shows about 7 Hz.
- Stop both with Ctrl+C.

---

## 5. Build the rover's ROS package

```bash
ln -s ~/Documents/project_rover/ros2/rover_bridge ~/ros2_ws/src/rover_bridge
cd ~/ros2_ws && colcon build --symlink-install --packages-select rover_bridge
source ~/ros2_ws/install/setup.bash
```

With `--symlink-install`, edits to the Python files, web page and configs need only a restart.
Run `colcon build` again only after adding a program or changing `setup.py`.

**Check (no robot needed):**
```bash
/usr/bin/python3 tests/bridge_sim.py                             # all tests pass
ros2 launch rover_bridge bridge.launch.py sim:=true              # fake robot; Ctrl+C to stop
```

---

## 6. Install the two services

**LiDAR motor off when idle.**
1. Edit `tools/lidar-motor-hold.service` if your user or project path differs (`User=`, `ExecStart=`).
2. Then run:
   ```bash
   sudo cp tools/lidar-motor-hold.service /etc/systemd/system/
   sudo systemctl daemon-reload && sudo systemctl enable --now lidar-motor-hold
   ```

**Wi-Fi setup page and fallback hotspot.** Use a password of 8–63 characters, and write it down:
```bash
sudo bash tools/install_wifi_setup.sh 'choose-a-password'
```

**Check:**
- `systemctl is-active lidar-motor-hold wifi-setup` prints `active` twice.
- The LiDAR is still.
- `http://<jetson-name>.local` opens the Wi-Fi page from a phone on the same network.

---

## 7. Calibrate and test the drive

**Wheels off the ground** (robot on a box) for all of this step.

1. **Motors and encoders.** On the ESP32's serial console:
   1. `t` checks all eight lines (fix with `inv n` / `einv n`).
   2. `zero`, turn one wheel exactly once by hand, then `enc` → `cpr <count>`.
   3. `cal` measures the top speed. Then `save`.
   Our values: cpr 1496, maxcps 3158, `einv` on wheels 2 and 4 (`calibration.md`).
2. **Your robot's size.** If it differs from ours, put your numbers into the bridge
   (`lx` = half wheelbase, `ly` = half track, `wheel_radius`, in `bridge_node.py` parameters)
   and the footprint in `config/nav2.yaml`.
3. **Bridge on the stand:**
   ```bash
   ros2 launch rover_bridge bridge.launch.py          # terminal 1
   ros2 run rover_bridge teleop                       # terminal 2
   ```
   Check each key: w forward, s back, a/d strafe, q/e rotate.
   A hand held in front of a sensor makes the status line show the slow-down and the stop.
4. **On the floor**, slowly (`+`/`-` to set 20–30 %). Watch `ros2 topic echo /odom --once`:
   1 m driven should read close to 1 m.

**Check:**
- All six directions are correct.
- The robot stops at 40 cm from a wall.
- The odometry is within a few cm per metre.

---

## 8. Make a map

1. `ros2 launch rover_bridge mapping.launch.py`
2. Open `http://<jetson-ip>:8080` on a laptop or phone.
3. Drive slowly along every wall, turning slowly. Come back to the start at the end.
4. Press **Save map**. The files go to `~/maps/`.

**Check:** the saved `~/maps/<name>.png` shows straight, single walls, not doubled or bent ones.
If not, map again, slower.

---

## 9. Add rooms and navigate

1. Put the robot on the mapped floor, then run
   `ros2 launch rover_bridge navigation.launch.py` (it uses the newest map).
2. Web page: press **Find position**. The robot turns once. Wait until Localization says *good*
   and the red LiDAR dots lie on the black walls.
3. **Add rooms.** Drive to each room spot, facing the way it should arrive. Type a name, then **Add here**.
4. **Go** next to a room sends the robot there. **STOP** cancels. **Speed** sets 0.08–0.22 m/s.
5. Each run is logged in `~/rover_logs/nav_*.csv`, and air samples in `air_*.csv`.

**Check:** five runs to one room arrive within 15 cm (see the `position_error_m` column of the log).

---

## 10. Where to change things

| To change | File or command |
|---|---|
| Speed cap | launch `max_pct:=60.0`, or `ros2 param set /rover_bridge max_pct 60.0` |
| Ultrasonic distances | launch `stop_cm:=` `slow_cm:=` `side_cm:=` (navigation: in `navigation.launch.py`) |
| Robot size, wheel radius | `bridge_node.py` parameters, `config/nav2.yaml` footprint |
| LiDAR mounting angle / position | `lidar_yaw_deg`, static TF in `launch/bridge.launch.py` |
| Map building | `config/slam.yaml` |
| Navigation speed, tolerances, costmaps | `config/nav2.yaml` (live speed: web slider) |
| Hotspot name / password | `/etc/rover-wifi.conf`, then `sudo systemctl restart wifi-setup` |
| Firmware PID, ramps, timeouts | ESP32 serial commands, then `save` (list: `serial_protocol.md`) |

Problems and fixes: `ros_manual.md`, section 10.
