# Measurement guide for the report (15–18 Dec 2026)

Every red `[X]` in `main.tex` comes from one of the tests below. Each test says what to set
up, what to run, what to write down, and where the result goes in the report.

## Before you start

- **Copy the tools to the Jetson.** Put `tools/serial_test.py` and `tools/report_data.py`
  from this zip into `~/project_rover/tools/` on the Jetson. Make a folder for the raw files:
  `mkdir -p ~/report_data && cd ~/report_data`. All commands below run from there:
  ```bash
  T=~/Documents/project_rover/tools      # then: python3 $T/serial_test.py ...
  ```
- **Two kinds of test.**
  - **Serial tests** (A1–A4, B1, B3) talk to a board directly. **The rover must be
    stopped** (Ctrl+C on `ros2 launch`, or `sudo systemctl stop rover` if autostart is on),
    because only one program may use a port.
  - **ROS tests** (B2, C, D, E) use the running rover and the control panel.
- **Use the updated `serial_test.py`** (15 Dec or later). The ESP32 stops the motors when no
  command arrives for 3 s, its safety timeout. The script now repeats the drive command
  every 0.5 s until `x`, so timed drives of any length work. The timeout stays active: if
  the script dies, the robot stops within 3 s.
- **Wheels off the ground** for the first try of any serial driving test. After that, put the
  robot on the floor.
- **Battery** above 11.4 V (rested) for all driving tests; recharge at 11.1 V.
- **Tools you need:** a 5 m measuring tape, masking tape for floor marks, a box or book as an
  obstacle, a phone stopwatch, a kitchen scale, an incense stick and a lighter.
- **Keep everything:** keep every raw file, and write the date, test and settings in a notes
  file (`notes.txt`). Take a photo or short video of each setup; they're useful for the
  report and the demo.

Fill the **results sheet** at the end as you go.

---

## Day 1 (15 Dec): bench and floor tests, rover stopped

### A1. PID step response → Fig. 5, Table II (rise time, overshoot)
Floor, 1.5 m clear space ahead.
```bash
python3 $T/serial_test.py esp pid_step.txt 0="stream 20" 1="f 40" 4="x" --secs 5
# forward 52cm

python3 $T/report_data.py pid pid_step.txt
# wrote /home/rare/Documents/project_rover/tools/../data/pid_step.csv (84 samples). Speeds are in % of top speed (3158 counts/s).
# step target 40 %   (note: the firmware ramps the target with `accel`)
# wheel  rise 10-90% (ms)  overshoot (%)  steady-state error (%)
# FL                  200            6.7                    89.4
# FR                  250            8.3                    89.2
# RL                  200            7.3                    90.2
# RR                  200            5.2                    89.6
```
- The second command prints the rise time and overshoot per wheel and writes
  `~/project_rover/data/pid_step.csv` (the `data` folder next to `tools`). Upload that file
  into the report's `data/` folder in Overleaf; Fig. 5 then draws itself. The air test's
  `air_test.csv` goes to the same place.
- Rise time in the report = the mean of the 4 wheels. The firmware ramps the target
  (0.5 s to full speed), so part of the rise time is the ramp. The text already says so;
  check that it's true for your numbers.

### A2. Kinematics on the floor → Table II (forward, sideways, turn)
Mark the start with tape at the front-left corner of the robot. Each command below drives
**exactly 1 m** or **90°** by time, at 20 % speed (0.090 m/s, 0.555 rad/s). Repeat each **5 times**.
```bash
python3 $T/serial_test.py esp fwd1.txt  0="f 20"   11.09="x" --secs 12
# forward 100cm
# forward 100cm
# forward 100cm
# forward 99cm
# forward 100cm

python3 $T/serial_test.py esp side1.txt 0="l 20"   11.09="x" --secs 12
# move left 93cm
# move left 93cm
# move left 93cm
# move left 93cm
# move left 93cm

python3 $T/serial_test.py esp turn1.txt 0="ccw 20" 2.83="x"  --secs 4
# rotate 92
# rotate 91
# rotate 92
# rotate 93
# rotate 92
```
- **Forward / sideways:** measure how far the start corner moved (tape), in metres.
- **Turn:** start with one side of the robot along a straight floor line (tile edge). After
  the turn, that side should be at 90° to the line. Measure how far off it is over the
  robot's 26.5 cm length. The angle error is `atan(offset_cm / 26.5)` in degrees, and the
  measured angle is `90 ± error`.
- Get mean and std of each set of 5: `python3 $T/report_data.py stats 0.98 1.01 0.99 1.00 0.97`
- Write the sideways error with its sign. Sideways motion often comes out short because the
  rollers slip, and the text says so: check that it does.

### A3. Heading drift while strafing → Table II (hold off / on)
1 m sideways at 30 %, once without and once with heading hold. Don't type `save`, so hold
stays off by default.
```bash
python3 $T/serial_test.py esp drift_off.txt 0="hold off" 0.5="stream 10" 1="l 30" 8.4="x" --secs 9
# move left 91.5cm

python3 $T/serial_test.py esp drift_on.txt  0="hold on"  0.5="stream 10" 1="l 30" 8.4="x" --secs 9
# move left 92cm

python3 $T/report_data.py yaw drift_off.txt
python3 $T/report_data.py yaw drift_on.txt
# ~/report_data ❯ python3 $T/report_data.py yaw drift_off.txt
# samples 86   yaw start 102.2 deg   end 98.7 deg   change -3.5 deg   largest deviation 3.5 deg

# ~/report_data ❯ python3 $T/report_data.py yaw drift_on.txt
# samples 86   yaw start 102.6 deg   end 102.3 deg   change -0.3 deg   largest deviation 0.4 deg
```
Use the "change" value (degrees) of each. Repeat each 3× if time allows and take the mean.

### A4. Ultrasonic accuracy → Table III(a)
Robot standing still. Put the box squarely in front of the front sensor at **20, 50, 100 and
200 cm**, measured with the tape from the sensor face. Log 15 s at each distance:
```bash
python3 $T/serial_test.py uno sonar_20.txt  --secs 15
python3 $T/serial_test.py uno sonar_50.txt  --secs 15
python3 $T/serial_test.py uno sonar_100.txt --secs 15
python3 $T/serial_test.py uno sonar_200.txt --secs 15
python3 $T/report_data.py sonar sonar_20.txt     # etc.
```
Use the **front** row: mean, std. Error = mean − true distance.

### B1. Raw readings for the false-stop count → Table III(c)
In an empty corridor with **nothing closer than 1 m ahead** for at least 5 m. Run the two
commands in **two terminals at the same time**: the first logs the raw ultrasonic readings,
the second drives the robot slowly forward for 50 s (about 4.5 m).
```bash
# terminal 1
python3 $T/serial_test.py uno corridor.txt --secs 70
# terminal 2, start right after
python3 $T/serial_test.py esp drive_corr.txt 0="f 20" 50="x" --secs 52
# move forward 540cm
# move forward 540cm


```
- Stay next to the robot and stop it with Ctrl+C in terminal 2 if it heads for a wall.
- Repeat 2–3 times (one log each) to get about 2 min of driving in total.
- Count the false stops in each log and add them up:
  `python3 $T/report_data.py falsestops corridor.txt`
  It prints the number of stop triggers with raw readings and with the median-of-3 filter
  the bridge uses.

### A5. Odometry square → Table II (3 m square)
This one needs ROS. Start the bridge without the panel:
`ros2 launch rover_bridge bridge.launch.py lidar:=false`.
- Mark the start (tape). Drive a 0.75 m × 0.75 m square back exactly onto the start mark,
  facing the same way: 3 m in total, using the keyboard teleop or `ros2 topic pub`.
- Then run `ros2 topic echo /odom --once`. The end error is √(x² + y²) of the position, in cm.
- Do it once as is (IMU heading), then restart with `use_imu_yaw:=false` and do it again
  (wheel heading).

### Weight and cost
Weigh the whole rover (kitchen scale): Section II-A, "[X] kg". Collect the prices from
your receipts for the Cost table (Appendix E) and the total in the Discussion.

---

## Day 2 (16 Dec): mapping, navigation, stopping

Start the rover: `ros2 launch rover_bridge rover.launch.py`, and open the panel on the
laptop (on your laptop hotspot).

### C1. Map the demo area → Fig. 6, Table IV(a)
1. **Mapping.** Drive slowly (20–30 %) along every wall, then back to the start to close the
   loop. Time how long it takes ("built in X min").
2. **Save map** with a short name, e.g. `aiub_corridor`. The picture is in
   `~/maps/aiub_corridor.png`. For Fig. 6, a screenshot of the panel with the path and air
   dots looks better. Save it as `photos/map_air.png` in Overleaf.
3. **Tape the real lengths:** corridor length and width, one room's length and width, and a
   door width.
4. **Measure the same lengths on the map.** Open `~/maps/aiub_corridor.pgm` in an image
   viewer that shows pixel coordinates (GIMP, or `eog` with the status bar). Read the x, y
   of both ends of each length, then:
   `python3 $T/report_data.py mapdist ~/maps/aiub_corridor.yaml x1 y1 x2 y2`
5. Error % = (map − tape) / tape × 100.

### C2. Ten go-to-room runs → Table IV(b)
1. **Navigation** on the new map, **Find position** if needed. Check that the red LiDAR dots
   lie on the black walls.
2. **Name 2–3 rooms or spots**: drive there and press **Add here**.
3. **Do 10 runs** between them with **Go**, varying the start. Write down anything unusual in
   each run (e.g. "run 4: stopped at the door, person in the way").
4. The runs are logged automatically. Afterwards:
   `python3 $T/report_data.py nav ~/rover_logs/nav_*.csv`
   It prints the success count, the mean ± std of time, position error, heading error and
   recoveries, and the results per room.
5. Only count today's runs: give just today's file(s) to the command.
6. **Path length** for the table: from the map, or approximate it as the straight distance
   between the rooms.

### B2. Stopping distance → Table III(b)
- Idle mode. Place the robot 2 m from a wall, facing it.
- Set the panel's speed slider to 20 %, hold ↑ until the robot stops by itself, then
  measure from the front sensor face to the wall.
- Repeat 5 times, then do the same at 40 % and 60 %.
- "Hits" = how many times it touched the wall (hopefully 0/5).

### B3. Obstacles the LiDAR misses (Section IV-B sentence)
Put a chair, a low box (< 15 cm) and, if available, a glass door in the robot's path in
navigation mode. Note which ones the ultrasonics stopped for, and whether they appeared on the
LiDAR (red dots). Take a photo. This replaces "[chair legs and a glass door]".

---

## Day 3 (17 Dec): camera, air, power, photos

### D1. Detection in light, dim and dark → Section IV-D, Appendix Table
Panel: **Camera** on, **Detection** on. A person stands 2 m in front of the camera.
1. **Room light on:** read the FPS and inference time from the panel. Then watch 20 seconds
   and count in how many of those seconds the person had a box ("X/20").
2. **Dim light:** same.
3. **Dark:** lights off, **Day/Night** → Night. Same.

Take one screenshot in the dark with a detection: it's a strong figure for the demo and
possibly the appendix.

### D2. Air test → Fig. 7
1. The rover must have been **on for at least 5 min**, in clean air (window open before,
   then closed). Idle mode, robot standing still.
2. Note the clock time. After 60 s, hold the lit incense stick 30 cm from the MQ-135 for
   30 s, then take it away (outside the room). Keep logging for 5 more minutes. Note the
   times.
3. Make the plot data:
   ```bash
   python3 $T/report_data.py air ~/rover_logs/air_<today>.csv
   ```
   - It prints the baseline, peak, rise time and recovery time, and writes
     `~/project_rover/data/air_test.csv` for Fig. 7 (upload it to `data/` in Overleaf).
   - If the file covers more than the test, cut it by seconds: `... air file.csv 600 1100`.
4. **Distance travelled:** speed 0.15 m/s × rise time = how far the robot moves before the
   index peaks, for the sentence in IV-D.
5. **Optional, for Fig. 6:** in navigation mode, leave the incense in one room and send the
   robot there and back. The air dots show the hot spot on the map.

### E1. Power and runtime → Section IV-E
In a second terminal on the Jetson:
```bash
sudo tegrastats --interval 1000 --logfile power_idle.txt      # 2 min, rover idle, camera off; Ctrl+C
sudo tegrastats --interval 1000 --logfile power_nav.txt       # 2 min during a navigation run with detection on
python3 $T/report_data.py power power_idle.txt
python3 $T/report_data.py power power_nav.txt
```
- **Runtime:** charge both batteries, then run normal tests with the camera on until the
  power bank dies or the motor battery reaches 10.6 V under load. Note both times.
- **If there's no time for this:** use the earlier 1 h 50 min power-bank result and say so in
  the text.

### Photos → Fig. 3
- Front-side view: `photos/rover_front.jpg`.
- Top view: `photos/rover_top.jpg`. Add labels in any editor (LiDAR, Jetson, ESP32, UNO,
  drivers, batteries).
- Plain background, good light, landscape.

---

## Day 4 (18 Dec): fill in the report

1. **Fill in the numbers.** Put every number from the results sheet into `main.tex` (search
   for `\todo`).
2. **Re-read every sentence marked `[check]`.**
   - If your data agree, delete the `\todo{check...}` marker.
   - If they don't, change the sentence. Don't keep a claim your data don't support.
3. **Finish the remaining details.**
   - Objective targets in Section I, e.g. O2 "within 5 %": set them to what you planned.
     If a result misses its target, mark that objective "Partially" in Table VI and say why.
   - Fill in the 4 `CHECK` references in `refs.bib`.
   - Add your names, IDs, semester, section and the commit hash.
4. **Final compile check.** Set `\finaltrue` in `main.tex` and compile.
   - It stops if any `\todo` is left.
   - The paper (title to references) must fit in **6 pages**. If it doesn't, the easiest
     cuts are: shorten Section III-C, or move Table II's first four rows to the appendix.

---

## Results sheet

| Test | Value(s) | Report place |
| --- | --- | --- |
| Robot mass | ___ kg | II-A |
| Fuse rating | ___ A | II-C, Fig. 2 |
| PID rise time (mean of 4) / overshoot | ___ ms / ___ % | Table II, IV-A |
| Forward 1 m (5×) mean ± std | ___ ± ___ m | Table II |
| Sideways 1 m (5×) | ___ ± ___ m | Table II |
| Turn 90° (5×) | ___ ± ___ ° | Table II |
| Heading drift, hold off / on | ___ / ___ ° | Table II |
| Square end error, wheels / IMU | ___ / ___ cm | Table II |
| Ultrasonic 20/50/100/200 cm: mean, std | ___ | Table III(a) |
| Stop distance at 20/40/60 % (5× each), hits | ___ | Table III(b) |
| False stops raw / filtered | ___ / ___ | Table III(c) |
| Obstacles the LiDAR missed | ___ | IV-B |
| Mapping time | ___ min | IV-C |
| 5 lengths tape / map | ___ | Table IV(a) |
| Nav runs: success, time, pos. error, heading error, recoveries | ___ | Table IV(b) |
| Failed runs: cause | ___ | IV-C |
| FPS / inference ms | ___ | IV-D |
| Person found light / dim / dark (of 20) | ___ | IV-D, Appendix F |
| Air: baseline, peak, time to alarm, recovery | ___ | IV-D, Fig. 7 |
| Power idle / nav (W) | ___ / ___ | IV-E |
| Runtime power bank / motor battery | ___ / ___ min | IV-E |
| Total cost | ___ BDT | IV-F, Appendix E |
