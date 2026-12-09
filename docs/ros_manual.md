# ROS manual: rover commands

A cheat sheet for running the rover with ROS 2 Jazzy on the Jetson. Commands are typed in a
terminal on the Jetson (or over SSH). How things work inside is in the study notes.

---

## 1. Before you start (every new terminal)

```bash
conda deactivate          # the conda Python breaks ROS; ROS needs /usr/bin/python3
```

ROS itself is loaded by `~/.bashrc` (`/opt/ros/jazzy` and `~/ros2_ws/install`).

**Checks before driving:**

| What | Command | Expect |
|---|---|---|
| Boards plugged in | `ls /dev/ttyACM* /dev/ttyUSB0` | `ttyACM0` (ESP32), `ttyACM1` (UNO), `ttyUSB0` (LiDAR) |
| Nothing else using the ports | `fuser /dev/ttyACM0 /dev/ttyACM1` | no output |
| LiDAR motor service | `systemctl is-active lidar-motor-hold` | `active` |
| Motor power | switch on | |

**Rules:**

- **Ctrl+C** to stop any ROS program. Never Ctrl+Z (a paused program keeps the ports busy).
- Only **one** program may use the boards: do not run `jetson_keyboard_drive.py` and a ROS
  launch at the same time.
- After a firmware change: first test with the **wheels off the ground**.

---

## 2. Start one of the three launches

Use only one launch at a time. Each one starts the bridge (ESP32 + UNO), the LiDAR and the
static TF frames.

| Launch | Use it for | Speed cap | Ultrasonic stop / slow / side |
|---|---|---|---|
| `ros2 launch rover_bridge bridge.launch.py` | driving and tests only | 60 % | 40 / 80 / 25 cm |
| `ros2 launch rover_bridge mapping.launch.py` | making a map (+ web page) | 40 % | 40 / 80 / 25 cm |
| `ros2 launch rover_bridge navigation.launch.py` | go-to-room (+ web page) | 50 % | 25 / 50 / 12 cm |

**Launch options** (add after the command, `name:=value`):

| Option | Launches | Default | Meaning |
|---|---|---|---|
| `max_pct:=50.0` | all | 60 / 40 / 50 | speed cap in % (type the `.0`) |
| `sim:=true` | all | false | fake robot, room and LiDAR: no hardware used |
| `map:=/home/rare/maps/NAME.yaml` | navigation | newest map in `~/maps` | which map to use |
| `web_port:=8080` | mapping, navigation | 8080 | web page port |
| `web:=false` | mapping | true | no web page |
| `foxglove:=true` | mapping | false | Foxglove bridge on port 8765 |
| `lidar:=false` | bridge | true | do not start the LiDAR |
| `use_sensors:=false` | bridge | true | **no ultrasonic safety** (careful) |
| `stop_cm:=40.0` `slow_cm:=80.0` `side_cm:=25.0` | bridge | see table above | ultrasonic distances |
| `use_imu_yaw:=true` | bridge | true | heading from the BNO055 (false: from the wheels) |
| `lidar_yaw_deg:=180.0` | all | 180 | LiDAR mounting angle (do not change) |

Example: `ros2 launch rover_bridge mapping.launch.py max_pct:=30.0`

**Web page:** open `http://<jetson-ip>:8080` on a laptop on the same network.
Find the Jetson's address with `hostname -I`.

---

## 3. Drive with the keyboard

Open a **second terminal** while a launch runs (and `conda deactivate` there too).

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

## 4. Change the speed cap

At start: `ros2 launch rover_bridge bridge.launch.py max_pct:=70.0`

While running (second terminal, takes effect at once):

```bash
ros2 param get /rover_bridge max_pct
ros2 param set /rover_bridge max_pct 70.0     # 5..100, type the .0
```

It returns to the launch value at the next start. Test anything above 60 % in an open space:
the ultrasonic stop distance does not grow with speed.

---

## 5. Make a map

1. `ros2 launch rover_bridge mapping.launch.py`
2. Open the web page. Wait until "LiDAR scan" says *live*.
3. Drive slowly (`teleop`, 20–30 %). Turn slowly; go along every wall; come back to the start
   at the end (closes the loop).
4. Web page: **Save map**. Give a name or keep the date name.
5. Ctrl+C the launch.

Saved in `~/maps/`: `NAME.pgm` + `NAME.yaml` (for Nav2), `NAME.png` (for the report),
`NAME.posegraph` + `NAME.data` (slam_toolbox). An existing name is never overwritten (`_2` is added).

Saving from a terminal instead: `ros2 run nav2_map_server map_saver_cli -f ~/maps/NAME`

---

## 6. Navigate (go to room)

1. Put the robot somewhere on the mapped floor.
2. `ros2 launch rover_bridge navigation.launch.py` (uses the newest map; or `map:=...`).
3. Open the web page and wait ~20 s until Nav2 is up.
4. **Localization** in the Navigation panel:
   - Started where the map started (its origin, facing the same way)? It is already right.
   - Otherwise: **Find position** (the robot turns once on the spot; clear the space around it).
   - Check: the red LiDAR dots lie on the black walls, and Localization says *good*.
5. Go somewhere:
   - **Rooms:** press **Go** next to a room.
   - **Go to point:** press the button, then press on the map where to go, drag the way the
     robot should face, release.
6. **STOP** cancels the goal at once.
7. **Speed** slider: 0.08–0.22 m/s, sent when you let go (back to 0.15 at the next start).

**Rooms:** drive the robot to the room's spot, facing the way it should arrive, type a name,
**Add here**. Delete with ×. Rooms are stored in `~/maps/<map>.rooms.yaml`.

**Logs** (for the report), in `~/rover_logs/`:

| File | Content |
|---|---|
| `nav_DATE_TIME.csv` | one line per run: target, result, time, recoveries, position and heading error |
| `air_DATE_TIME.csv` | air samples with position on the map |

The air CSV can also be downloaded from the web page.

---

## 7. Look at what ROS is doing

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

---

## 8. Services (LiDAR motor, Wi-Fi setup)

### LiDAR motor service (`lidar-motor-hold`)

The service keeps the LiDAR motor **off** while no program uses it; it spins when a launch starts.

| What | Command |
|---|---|
| State | `systemctl status lidar-motor-hold` |
| Stop it (motor spins all the time) | `sudo systemctl stop lidar-motor-hold` |
| Start it again | `sudo systemctl start lidar-motor-hold` |
| Off at boot / on at boot | `sudo systemctl disable lidar-motor-hold` / `enable` |
| Its messages | `journalctl -u lidar-motor-hold -n 20` |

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

## 9. After changing code

- Python files in `ros2/rover_bridge/rover_bridge/`, the web page, configs: just restart the launch
  (the workspace uses `--symlink-install`).
- New program, changed `setup.py` or `package.xml`:

  ```bash
  cd ~/ros2_ws && colcon build --symlink-install --packages-select rover_bridge
  ```

- Offline tests (no robot needed): `/usr/bin/python3 tests/bridge_sim.py`
- Whole system without hardware: add `sim:=true` to any launch. For navigation in sim:
  `/usr/bin/python3 tests/make_sim_map.py /tmp/simroom` then
  `ros2 launch rover_bridge navigation.launch.py sim:=true map:=/tmp/simroom.yaml`.
  Sim runs write fake logs to `~/rover_logs` (air index 1.050): delete them afterwards.

---

## 10. Problems and fixes

| Problem | Fix |
|---|---|
| `ModuleNotFoundError: rclpy` or strange Python errors | `conda deactivate`, then try again |
| A node hangs at start, or `ros2 topic list` freezes | Ctrl+C everything, then `fastdds shm clean`, start again |
| `could not open port` / port busy | another program has it: `fuser /dev/ttyACM0`; close the teleop script or old launch |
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
| Web page says LOST | Jetson not reachable: same Wi-Fi? launch still running? |
