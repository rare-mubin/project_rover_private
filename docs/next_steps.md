# Next steps: ROS 2, mapping and navigation

Demo on **19 Dec 2026**. Everything below runs on the Jetson (L4T R39 = Ubuntu 24.04 →
ROS 2 **Jazzy**; Humble has no packages for 24.04). Everything now starts with one command,
`ros2 launch rover_bridge rover.launch.py`, and is used from the web control panel (port 8080).

**Still open for the demo:** real go-to-room runs and the demo-floor map with 2–3 rooms;
people detection tested with the lights off; pan-tilt tracking of a person (optional);
report data (`docs/report_data.md`).

## Suggested schedule

| Dates | Work | Done when | State |
| --- | --- | --- | --- |
| 8–10 Dec | ROS 2 + LiDAR driver; ESP32 odometry line; bridge node; teleop in ROS | robot drives from ROS; `/scan` and `/odom` work | done |
| 11–12 Dec | Sensor TF, `slam_toolbox` map of the demo floor | map saved, walls straight, corridor lengths within ~5 cm of a tape measure | first room mapped; demo floor open |
| 13–15 Dec | Nav2 on the saved map; named rooms; go-to-room command | 8 of 10 go-to-room runs succeed | works in simulation; real runs open |
| 13–15 Dec (in parallel) | YOLO on the IR camera (TensorRT), laptop UI, air overlay, LCD face | people detected with the lights off; UI shows video, map, air index | panel, camera and face done 14 Dec; dark test open |
| 16–18 Dec | Full tests, report data, three demo rehearsals | everything in `docs/report_data.md` logged | |

If go-to-room is not reliable by 15 Dec, fall back to waypoint driving from the laptop
(the proposal's stated contingency).

## 1. ROS 2 Jazzy and the LiDAR

```bash
bash tools/install_ros2_jazzy.sh   # apt packages, rosdep, builds sllidar_ros2 in ~/ros2_ws
# then in a new terminal:
ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/ttyUSB0
ros2 topic hz /scan        # expect about 7-10 Hz
```

Done 9 Dec. (Foxglove, if ever wanted: `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`,
then `ws://<jetson-ip>:8765`; the web control panel replaced it.)

## 2. Stable port names (udev) — not needed

The bridge finds the boards by their USB ids (`/dev/serial/by-id/*1a86*`, `*UNO_WiFi_R4*`), so
swapped `/dev/ttyACM0/1` do not matter. If ever needed, symlinks from each board's serial number:

```bash
udevadm info -a -n /dev/ttyACM0 | grep -m1 'ATTRS{serial}'   # repeat for ACM1 and ttyUSB0
sudo tee /etc/udev/rules.d/99-rover.rules <<'EOF'
SUBSYSTEM=="tty", ATTRS{serial}=="<esp32 serial>", SYMLINK+="rover_esp32"
SUBSYSTEM=="tty", ATTRS{serial}=="<uno serial>",   SYMLINK+="rover_uno"
SUBSYSTEM=="tty", ATTRS{serial}=="<cp210x serial>", SYMLINK+="rplidar"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 3. ESP32 firmware: odometry output (done 9 Dec)

Added, without changing existing commands:
- `odom hz` command (0 = off), and a line
  `O,<ms>,<count1>,<count2>,<count3>,<count4>,<yaw_deg>,<yaw_rate_dps>`
  with the signed encoder counts as `readCount()` returns them and the unwrapped yaw.
  50 Hz is plenty; keep it on the same serial port.
- Increase `CFG_VERSION` only if the `Settings` struct changes.

## 4. ROS 2 bridge node (`ros2/rover_bridge`, done 9 Dec, tested on a stand and the floor)

```bash
conda deactivate                                    # ROS needs the system Python
cd ~/ros2_ws && colcon build --symlink-install --packages-select rover_bridge
ros2 launch rover_bridge bridge.launch.py           # bridge + LiDAR + sensor TF (tests; normally rover.launch.py)
ros2 launch rover_bridge bridge.launch.py sim:=true # fake boards, no hardware
python3 tests/bridge_sim.py                         # offline tests, no ROS needed
```
Parameters: `max_pct` (default 60), `stop_cm`/`slow_cm`/`side_cm` (40/80/25), `lx` 0.0575,
`ly` 0.105, `use_imu_yaw`, `publish_tf` (set false when an EKF publishes odom→base_link).
Extra topics: `/safety/status`, `/air/*` (temperature, humidity, pressure, index, alert),
`/camera/pan_tilt_state`. The sensor positions are in `launch/bridge.launch.py` (LiDAR measured).

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| in | `/cmd_vel` | geometry_msgs/Twist | → `v vx vy wz` to the ESP32, resent at least every 0.5 s; stop if no `/cmd_vel` for 1.0 s (`cmd_timeout`) |
| out | `/odom` + TF `odom → base_link` | nav_msgs/Odometry | from the O lines (formulas below) |
| out | `/imu` | sensor_msgs/Imu | yaw and yaw rate from the BNO055 |
| out | `/ultrasonic/front`, `/right`, `/back`, `/left` | sensor_msgs/Range | from U lines; `-1` → max range |
| out | `/air/temperature`, `/humidity`, `/pressure`, `/index`, `/alert` | sensor_msgs / std_msgs | from A lines |
| in | `/camera/pan_tilt` | e.g. geometry_msgs/Vector3 | → `look pan tilt` |

**Twist → firmware percent.** Top wheel speed `V_MAX = maxcps / cpr × 2π × r` ≈
3158 / 1496 × 2π × 0.034 ≈ **0.45 m/s**. With half wheelbase `lx` and half track `ly`
(measure them):
```
vx_pct = 100 × vx / V_MAX
vy_pct = 100 × vy / V_MAX
wz_pct = 100 × wz × (lx + ly) / V_MAX
```
**Odometry from wheel speeds** (`v_i` = Δcount_i / Δt / cpr × 2π r, wheels FL, FR, RL, RR):
```
vx = ( vFL + vFR + vRL + vRR) / 4
vy = (−vFL + vFR + vRL − vRR) / 4
wz = (−vFL + vFR − vRL + vRR) / (4 (lx + ly))
```
These match the firmware's mix. Use the BNO055 yaw for heading (more reliable than wheel
rotation on mecanum rollers); integrate vx, vy rotated by yaw. Optionally fuse with
`robot_localization` EKF.

**Keep the safety logic** from the teleop script inside the bridge: per-direction
slow-down/stop from the ultrasonics (front limits +vx, back −vx, left +vy, right −vy),
the spike/dropout filters, side clearance, and stop on stale sensor data.

## 5. Mapping (done 9 Dec)

Panel → **Mapping**, drive slowly, **Save map** (`ros_manual.md`, section 6).
- Sensor positions are static TFs in `launch/bridge.launch.py` (no URDF): LiDAR at the
  centre, 18 cm up, turned 180° (`lidar_yaw_deg`); ultrasonics at the 26.5 × 22 cm outline.
- `config/slam.yaml` is the Jazzy `mapper_params_online_async.yaml` with base_frame
  `base_link`, 8 m range and smaller travel steps.
- **Save map** writes `~/maps/<name>.pgm/.yaml` (Nav2 format), `.png`, and slam_toolbox's
  `.posegraph/.data`; it never overwrites (adds `_2`). Air samples with positions go to
  `~/rover_logs/air_<date>_<time>.csv`.

## 6. Navigation: go to room (works in simulation; real runs next)

Panel → **Navigation** (last map, or pick one and **Load**). **Find position** (AMCL global
localization + one slow turn in place; in simulation 110 cm / 169° wrong → 3 cm / 1°) is the
way to localize; **Add here** names the robot's pose as a room; **Go** drives there; **Go to
point** = waypoint driving (proposal fallback); **STOP**. Rooms: `<map>.rooms.yaml` next to the
map. Every run is logged to `~/rover_logs/nav_<date>_<time>.csv` (target, result, time,
recoveries, final position error).

Settings (`config/nav2.yaml`, from the Jazzy default): AMCL `OmniMotionModel` starting at the
map origin; Regulated Pure Pursuit controller (rotate in place, then forward; 0.15 m/s, slider
0.08–0.22); footprint 26.5 × 22 cm; local costmap = LiDAR + ultrasonic range layer; inflation
0.30/0.35 m; A* planner; velocity smoother. The panel sets the bridge to stop/slow/side
25/50/12 cm in navigation (40/80/25 otherwise).
Possible later: MPPI with `motion_model: Omni` to use strafing.

## 7. Control panel, camera and face (done 14 Dec)

- `rover.launch.py` runs the bridge, the panel (`web_monitor.py` + `modes.py`) and the face; the
  panel starts the modes and the camera as separate processes (logs in `~/rover_logs/`).
- Camera: YOLO26s on TensorRT from the ObjectDetection project (`camera.md`), video on port 8081,
  detections on `/detections`. Open: test with the lights off (Night mode); optional pan-tilt
  tracking: PID on the person's offset (`x` in `/detections`) → `/camera/pan_tilt`.
- Face: `face_node.py` follows `/rover/activity`, `/cmd_vel`, `/safety/status`, `/detections`
  and `/air/alert`, with a face for each event (focused, scanning, dizzy, scared, confused, love,
  sick); the panel's Face card (`/face/command`) can hold a mood or play a scene (`lcd.md`, section 6).
- Panel views: Map / Camera / Split / Float (floating camera window); Clear removes the path,
  plan and air dots from the map.
