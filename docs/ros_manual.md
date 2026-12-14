# ROS manual: rover commands

A cheat sheet for running the rover on the Jetson (ROS 2 Jazzy). Commands are typed in a
terminal on the Jetson (or over SSH). Setting up a Jetson from scratch: `setup_guide.md`.
How things work inside: the study notes.

---

## 1. Before you start

```bash
conda deactivate          # the conda Python breaks ROS; ROS needs /usr/bin/python3
```

ROS itself is loaded by `~/.bashrc` (`/opt/ros/jazzy` and `~/ros2_ws/install`).

| Check | Command | Expect |
|---|---|---|
| Boards plugged in | `ls /dev/ttyACM* /dev/ttyUSB0` | `ttyACM0` (ESP32), `ttyACM1` (UNO), `ttyUSB0` (LiDAR) |
| Nothing else using the ports | `fuser /dev/ttyACM0 /dev/ttyACM1` | no output |
| Services | `systemctl is-active lidar-motor-hold lcd-pinmux wifi-setup` | `active` three times |
| Motor power | switch on | |

**Rules:**
- **Ctrl+C** to stop any ROS program. Never Ctrl+Z (a paused program keeps the ports busy).
- Only **one** program may use the boards: not `jetson_keyboard_drive.py` and the rover together.
- After a firmware change: first test with the **wheels off the ground**.

---

## 2. Start the rover (one command)

```bash
ros2 launch rover_bridge rover.launch.py
```

Then open **`http://<jetson>:8080`** on a laptop or phone (`http://orion.local:8080`, or the IP
from `hostname -I`). This starts the bridge (ESP32 + UNO), the sensor frames, the LCD face and the
web control panel. The panel starts everything else:

| Mode (panel buttons) | Runs | Speed cap | Ultrasonic stop / slow / side |
|---|---|---|---|
| **Idle** | bridge only: drive by hand, LiDAR stands still | 60 % | 40 / 80 / 25 cm |
| **Mapping** | + LiDAR + slam_toolbox | 40 % | 40 / 80 / 25 cm |
| **Navigation** | + LiDAR + AMCL on the selected map + Nav2 | 50 % | 25 / 50 / 12 cm |

At start it opens **navigation on the last used map**; with no map yet it stays idle and the page
offers **Start mapping**. Switching mode takes 5–20 s (status: starting → running).

| Option (`name:=value` after the command) | Default | Meaning |
|---|---|---|
| `sim:=true` | false | fake robot, room, LiDAR and camera: no hardware used |
| `start:=idle` / `mapping` / `navigation` | auto | first mode (auto = last map, else idle) |
| `face:=false` | true | no LCD face |
| `port:=8080` | 8080 | control panel port |
| `map_dir:=...` `log_dir:=...` | `~/maps`, `~/rover_logs` | other folders (used by tests) |

**Autostart at boot** (optional): `sudo bash tools/autostart.sh on` (off: `... off`, state:
`bash tools/autostart.sh status`, messages: `journalctl -u rover -f`).

**For tests and troubleshooting only** (not together with the rover):
`ros2 launch rover_bridge bridge.launch.py` = bridge + LiDAR + sensor frames, without the panel.
Its options: `lidar:=false`, `use_sensors:=false` (**no ultrasonic safety**, careful), `max_pct:=`,
`stop_cm:=` `slow_cm:=` `side_cm:=`, `use_imu_yaw:=false` (heading from the wheels).

---

## 3. The control panel

| Part | What it does |
|---|---|
| **Mode** | Idle / Mapping / Navigation; **Map** + **Load**: navigate on another saved map |
| **Drive** | hold an arrow (↖ ↑ ↗ ← → ↙ ↓ ↘, ⟲ ⟳ turn, ■ stop) or keys **W/S** forward/back, **A/D** sideways, **Q/E** turn; speed slider 10–60 %. The ultrasonic stop still applies. Sends nothing when you let go, so Nav2 can drive. |
| **Camera** | **Camera** on/off (the video opens in a floating window, in a few s), **Detection** (YOLO; ~10 s to load the first time), **Day/Night** (IR-cut filter), **Snapshot**; ◀ ▲ ● ▼ ▶ aim the camera |
| **Navigation** | Localization quality, status, **STOP**, speed slider, rooms (Go / × / Add here) |
| **Face** | the LCD face, live; **Face** list: follow the robot, own scenes, or a fixed mood; scene buttons play an animation once (`lcd.md`, section 6) |
| **Robot / Air / Data** | position, safety reason, air readings and alarm, data ages |
| Toolbar | **Map / Camera / Split / Float** = what the main view shows (Float: a camera window over the map: drag its bar, resize at the corner, ⤢ full view, × close); Fit, Follow, Air dots, **Clear** (removes the blue path, the green plan and the air dots from the map; the air CSV keeps them); **Go to point** + **Find position** (navigation); **Save map** (mapping) |

---

## 4. Drive from a terminal (optional)

The panel's Drive buttons do the same. In a **second terminal** while the rover runs
(and `conda deactivate` there too):

```bash
ros2 run rover_bridge teleop              # w s a d keys (like jetson_keyboard_drive.py)
ros2 run rover_bridge twist_keyboard      # teleop_twist_keyboard keys (u i o / j k l / m , .)
```

**`teleop` keys:**

| Key | Action |
|---|---|
| `w` / `s` | forward / backward |
| `a` / `d` | strafe left / right |
| `q` / `e` | rotate left / right |
| space | stop |
| `+` / `-` | faster / slower (10 % per press, drive and turn) |
| `t` | hold mode on / off |
| `?` | show help again |
| `x` or Ctrl+C | quit (sends stop) |

**`twist_keyboard` keys:**

| Key | Action |
|---|---|
| `i` / `,` | forward / backward |
| `j` / `l` | rotate left / right |
| `u` `o` `m` `.` | drive in a curve |
| Shift + `J` / `L` | strafe left / right |
| Shift + `U` `O` `M` `>` | diagonal |
| `k` or space | stop |
| `q` / `z` | drive and turn faster / slower |
| `w` / `x` | drive only faster / slower |
| `e` / `c` | turn only faster / slower |
| `t` / `?` / Ctrl+C | hold mode / help / quit |

**Options:**

```bash
ros2 run rover_bridge teleop --ros-args -p hold:=true              # start in hold mode
ros2 run rover_bridge teleop --ros-args -p speed:=20.0 -p turn:=25.0   # start speeds in %
```

- **latch** mode (default): a move keeps going until you press stop.
- **HOLD** mode: the robot drives only while you hold the key; it stops ~0.6 s after release.
- While stopped, the teleop sends nothing, so it can stay open during navigation without
  fighting Nav2. A move key takes over; space sends one stop (Nav2 then continues: use the
  web page's STOP to cancel a navigation goal).
- The status line shows the bridge cap; the speed keys stop there.
- If the ultrasonics slow or stop the robot, the reason appears at the end of the status line.
- A second status line shows the four ultrasonic distances: **yellow** = inside the bridge's
  slow-down zone, **red** = inside its stop zone, `clear` = nothing within 3 m.
- Do **not** use the stock `ros2 run teleop_twist_keyboard teleop_twist_keyboard`: its speed
  keys make the wheels turn, and its default 0.5 m/s is above every cap.

**Speed table** (100 % = 0.45 m/s):

| % | m/s | | % | m/s |
|---|---|---|---|---|
| 20 | 0.09 | | 50 | 0.23 |
| 30 | 0.14 | | 60 | 0.27 |
| 40 | 0.18 | | 80 | 0.36 |

---

## 5. Change the speed cap

The panel sets it for each mode (table in section 2). To change it while running:

```bash
ros2 param get /rover_bridge max_pct
ros2 param set /rover_bridge max_pct 70.0     # 5..100, type the .0
```

It goes back to the mode's value when the mode changes. Test anything above 60 % in an open
space: the ultrasonic stop distance does not grow with speed. The ultrasonic distances can be set
the same way (`stop_cm`, `slow_cm`, `side_cm`).

---

## 6. Make a map

1. Panel: **Mapping** (confirm). Wait until the status says *running* and "LiDAR scan" is *live*.
2. Drive slowly (Drive buttons or keys, 20–30 %). Turn slowly; go along every wall; come back to
   the start at the end (closes the loop).
3. **Save map** (map toolbar). Give a name or keep the date name.
4. The page offers to **navigate on it** right away.

Saved in `~/maps/`: `NAME.pgm` + `NAME.yaml` (for Nav2), `NAME.png` (for the report),
`NAME.posegraph` + `NAME.data` (slam_toolbox). An existing name is never overwritten (`_2` is added).

---

## 7. Navigate (go to room)

1. Put the robot somewhere on the mapped floor. Panel: **Navigation** (last map), or pick a map
   and **Load**. Wait until the status says *running* (~20 s).
2. **Localization**:
   - Started where the map started (its origin, facing the same way)? It is already right.
   - Otherwise: **Find position** (the robot turns once on the spot; clear the space around it).
   - Check: the red LiDAR dots lie on the black walls, and Localization says *good*.
3. Go somewhere:
   - **Rooms:** press **Go** next to a room.
   - **Go to point:** press the button, then press on the map where to go, drag the way the
     robot should face, release.
4. **STOP** cancels the goal at once. Driving by hand takes over while you hold a key.
5. **Speed** slider: 0.08–0.22 m/s, sent when you let go (back to 0.15 at the next mode start).

**Rooms:** drive the robot to the room's spot, facing the way it should arrive, type a name,
**Add here**. Delete with ×. Rooms are stored next to the map, in `~/maps/<map>.rooms.yaml`.

**Logs** (for the report), in `~/rover_logs/`:

| File | Content |
|---|---|
| `nav_DATE_TIME.csv` | one line per run: target, result, time, recoveries, position and heading error |
| `air_DATE_TIME.csv` | air samples with position (map or odom frame); also "download CSV" on the page |
| `mode.log`, `camera.log` | output of the current mode and the camera: look here when they fail |

---

## 8. Camera and LCD face

- Camera: panel buttons (section 3). Details, the `.venv` and the model: `camera.md`.
- Face: starts with the rover and follows what it does (table in `lcd.md`, section 6).
- Display test (rover stopped): `python3 tools/lcd_test.py`. IR-cut test: `python3 tools/ircut_test.py`.

---

## 9. Look at what ROS is doing

| What | Command |
|---|---|
| Running nodes | `ros2 node list` |
| All topics | `ros2 topic list` |
| Message rate | `ros2 topic hz /scan` (LiDAR ~7 Hz), `/odom` (~50 Hz) |
| One message | `ros2 topic echo /odom --once` |
| Ultrasonic | `ros2 topic echo /ultrasonic/front --field range` |
| Safety reason | `ros2 topic echo /safety/status` |
| Air | `ros2 topic echo /air/index` |
| Robot position on the map | `ros2 run tf2_ros tf2_echo map base_link` |
| TF tree as a PDF | `ros2 run tf2_tools view_frames` |
| A node's settings | `ros2 param list /rover_bridge`, `ros2 param get /rover_bridge stop_cm` |
| Nav2 driving speed | `ros2 param get /controller_server FollowPath.desired_linear_vel` |
| Drive without a keyboard (1 s) | `ros2 topic pub -t 10 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"` |
| Camera pan/tilt | `ros2 topic pub --once /camera/pan_tilt geometry_msgs/msg/Vector3 "{x: 90, y: 95}"` |
| What the panel tells the face | `ros2 topic echo /rover/activity` |
| Camera detections | `ros2 topic echo /detections` |

**Bridge topics:**

| Topic | Direction | Content |
|---|---|---|
| `/cmd_vel` | in | speed command (m/s, rad/s) |
| `/camera/pan_tilt` | in | camera angles (x = pan, y = tilt, degrees) |
| `/odom` + TF `odom → base_link` | out | position from wheels + IMU |
| `/imu` | out | heading and turn rate |
| `/ultrasonic/front` `right` `back` `left` | out | distances |
| `/air/temperature` `humidity` `pressure` `index`, `/air/alert` | out | air readings |
| `/safety/status` | out | why the robot is slowed or stopped |
| `/scan` | out (LiDAR driver) | LiDAR scan |

**Other rover topics:** `/rover/activity` (panel → face: mode, navigation status), `/camera/detect`,
`/camera/night` (panel → camera), `/camera/status`, `/detections` (camera), `/face/image` (face → panel).

---

## 10. Services (LiDAR motor, LCD pins, Wi-Fi setup)

### LiDAR motor service (`lidar-motor-hold`)

The service keeps the LiDAR motor **off** while no program uses it; it spins when a launch starts.

| What | Command |
|---|---|
| State | `systemctl status lidar-motor-hold` |
| Stop it (motor spins all the time) | `sudo systemctl stop lidar-motor-hold` |
| Start it again | `sudo systemctl start lidar-motor-hold` |
| Off at boot / on at boot | `sudo systemctl disable lidar-motor-hold` / `enable` |
| Its messages | `journalctl -u lidar-motor-hold -n 20` |

### LCD / IR-cut pin service (`lcd-pinmux`)

Sets header pins 29, 31 (LCD) and 7 (camera IR-cut) to outputs at every boot. Without it the LCD
stays white. Install: `sudo cp tools/lcd-pinmux.service /etc/systemd/system/ && sudo systemctl enable --now lcd-pinmux`.

### Wi-Fi setup service (`wifi-setup`)

The rover joins known Wi-Fi by itself. When none is in reach for 45 s, it starts its own
hotspot **Rover-orion** so a phone can pick a new network. Its Wi-Fi card cannot be hotspot and
client at once, so the hotspot only runs while the rover is not on another Wi-Fi.

| What | How |
|---|---|
| Install once (prints the hotspot password) | `sudo bash tools/install_wifi_setup.sh` (or `... 'your-password'`) |
| Setup page on the normal Wi-Fi | `http://orion.local` (PIN = hotspot password) |
| Setup page on the hotspot | join **Rover-orion**, open `http://10.42.0.1` (most phones open it by themselves) |
| Rover monitor over the hotspot | `http://10.42.0.1:8080` |
| Hotspot for the demo (no router needed) | page: **Start hotspot**; stays on until **Leave hotspot** or a network is chosen |
| State and messages | `systemctl status wifi-setup`, `journalctl -u wifi-setup -n 30` |
| Password / name | `sudo nano /etc/rover-wifi.conf`, then `sudo systemctl restart wifi-setup` |
| After editing `tools/wifi_setup.py` | run the install script again (the service runs a copy) |
| Test without touching the Wi-Fi | `python3 tools/wifi_setup.py --sim --port 8095` |

When you pick a network from the hotspot, your phone disconnects (the hotspot turns off). Join
that network with the phone too, then open `http://orion.local:8080`. If the rover could not join,
the hotspot is back within a minute and the page says why. With the hotspot on and no phone
connected for 5 min, the rover tries its known networks again.

---

## 11. After changing code

- Python files in `ros2/rover_bridge/rover_bridge/`, the web page, configs: just restart the rover
  (the workspace uses `--symlink-install`).
- New program, changed `setup.py` or `package.xml`:

  ```bash
  cd ~/ros2_ws && colcon build --symlink-install --packages-select rover_bridge
  ```

- Offline tests (no robot needed): `/usr/bin/python3 tests/bridge_sim.py`
- Whole rover without hardware, with test folders so the real maps stay untouched:
  ```bash
  python3 tests/make_sim_map.py /tmp/simmaps/simroom          # optional: a map of the fake room
  ros2 launch rover_bridge rover.launch.py sim:=true map_dir:=/tmp/simmaps log_dir:=/tmp/simlogs
  ```

---

## 12. Problems and fixes

| Problem | Fix |
|---|---|
| `ModuleNotFoundError: rclpy` or strange Python errors | `conda deactivate`, then try again |
| A node hangs at start, or `ros2 topic list` freezes | Ctrl+C everything, then `fastdds shm clean`, start again |
| `could not open port` / port busy | another program has it: `fuser /dev/ttyACM0`; close `jetson_keyboard_drive.py` or an old launch |
| Mode status "stopped by itself" | read `~/rover_logs/mode.log` (e.g. map file missing, LiDAR not plugged in) |
| Address already in use (port 8080) | the rover already runs (autostart?): `bash tools/autostart.sh status` |
| Camera: no picture / detection failed | `~/rover_logs/camera.log`; `camera.md`, troubleshooting |
| LCD white or the face only on the page | `lcd.md`, troubleshooting B and N |
| IR-cut filter does not click (Day/Night) | the old `lcd-pinmux` service without pin 7: `sudo cp tools/lcd-pinmux.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl restart lcd-pinmux` |
| Ports still busy after Ctrl+Z | `fg`, then Ctrl+C (or close the terminal) |
| Bridge says `safety: no sensor data` | UNO not sending: unplug / plug its USB, restart the launch |
| Robot does not move | motor power on? cap too low? `ros2 topic echo /safety/status` (an obstacle?) |
| Robot stops ~1 s after the last key | normal: the bridge stops when no command comes for 1 s |
| LiDAR spins all the time when idle | `systemctl status lidar-motor-hold` (should be active) |
| No `/scan` | `ls /dev/ttyUSB0`; check the LiDAR USB; restart the launch |
| Map looks doubled or bent | drive slower, turn slower, restart mapping |
| Robot on the web map is not where it really is | **Find position**; wait for Localization *good* |
| Nav2 goal fails right after start | Nav2 was still starting: wait a few seconds and send again |
| Navigation keeps turning or stops at a doorway | doorway too narrow for the costmap; check the map, go slower |
| Web page says LOST | Jetson not reachable: same Wi-Fi? rover still running? |
