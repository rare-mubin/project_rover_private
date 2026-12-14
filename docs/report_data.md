# Data to collect for the final report

Save raw logs as CSV with the date and settings, plus photos and short videos.

| Measurement | How | Report topic |
| --- | --- | --- |
| Wheel speed vs PWM | `pid off`, `m n pct` at 20–100 % in 10 % steps, read `enc` / `stream` | DC motors, actuation |
| PID step response | `stream 20`, `f 40`; log the D lines; rise time, overshoot, steady-state error per wheel | Control |
| Heading hold | strafe 1 m with `hold off`, then `hold on`; compare the yaw column of the D lines | Sensors, control |
| Kinematics accuracy | command 1 m forward, 1 m sideways, a 90° turn; measure with a tape | Kinematics |
| Odometry drift | drive a 3 m square; end-point error, wheels only vs wheels + IMU | Sensor fusion |
| Ultrasonic accuracy | readings vs tape at 20/50/100/200 cm; effect of the temperature correction | Sensors |
| Obstacle stop | stopping distance at 20/40/60 % speed; false stops per minute with and without filtering | Safety |
| Map accuracy | 5 corridor/room lengths on the map vs tape | Mobile robotics |
| Detection in the dark | YOLO precision/recall, lights on vs off; FPS on the Jetson | Vision |
| Navigation | 10 go-to-room runs: success, time, closest approach to obstacles | Motion planning |
| Air quality | baseline vs incense stick: air index and response time | Sensors |
| Power and runtime | `sudo tegrastats` (VDD_IN) during tests; runtime per battery | Feasibility |
| Weight | total and per part | Design |

Already measured: drive calibration (`docs/calibration.md`); power-bank runtime 1 h 50 min
(Jetson 15 W mode + camera + ESP32 + TT motors, about 50 min of driving).

Logged by the rover itself (`~/rover_logs/`): `nav_*.csv` (every go-to-room run: result, time,
recoveries, final position and heading error) and `air_*.csv` (air samples with positions).
The control panel shows the camera's FPS and inference time (for "Detection in the dark") and
saves map pictures (`~/maps/<name>.png`, for "Map accuracy").
