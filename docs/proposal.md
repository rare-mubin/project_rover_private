# Project Proposal

## Indoor Mapping and Air-Quality Monitoring Rover

## 1. Scope

**Problem.** Checking the rooms and air quality of an office, lab or warehouse usually means a person walking through it, often at night or in poor light. Fixed cameras and air sensors only cover the spots where they are installed, and they cannot be sent to a room on request.

**Solution.** We propose a small rover that drives around a building floor, maps it and watches its surroundings. It uses a 2D LiDAR and wheel odometry to build the map and locate itself within it. For observation, an infrared night-vision camera feeds a YOLO detector on a Jetson Orin Nano, which recognizes people and objects even with the lights off. Air-quality sensors record CO, smoke and temperature along the way. Once the map is built and the rooms are named, the operator can send a command such as "go to Lab 2" from a laptop, and the rover plans a path and drives there.

**Who benefits.** The intended users are facility and security staff who need to check rooms remotely, and those responsible for indoor air quality in a building. In later work, the same platform could be developed into an inspection or rescue robot.

**Value.** A single low-cost robot can survey a whole floor and measure the air in each room it visits, so fixed sensors are not needed in every room.

**Objectives.** The project aims to build:
1. a 2WD rover with PID motor speed control based on encoder feedback;
2. a 2D map of a building floor built with LiDAR-based SLAM;
3. go-to-room navigation, where the operator names rooms on the map and the rover plans a path and drives to the chosen one while avoiding obstacles;
4. person and object detection in light and darkness with YOLO, with a pan-tilt camera;
5. air-quality monitoring (MQ-7, MQ-135, BME280) shown as an overlay on the map;
6. a laptop interface for live video, the map, commands and alerts.

**Deliverables.** A working prototype, its source code, the laptop interface, a live demonstration and a final report.

**Demonstration.** The demonstration takes place live on a real building floor, such as a department corridor with two or three rooms. The rover first explores and maps the area, and the operator labels the rooms on the map. The operator then commands it to drive to a named room, and it reaches that room while avoiding people and furniture. During the run it streams video to the laptop and records air quality, and it should still detect people after the lights in one room are switched off. A burning incense stick placed in another room is used to show a local change in air quality on the map.

---

## 2. Feasibility

**Technical.** The work is divided between two processors. The Jetson runs mapping, path planning, vision and the laptop link, and an Arduino UNO R4 WiFi controls the motors, servos and sensors in real time. Prior work suggests that each main component is achievable:
- Zhao et al. [1] built a mobile robot under ROS that mapped indoor spaces with 2D LiDAR SLAM and used A* path planning to navigate to set goals while avoiding obstacles.
- Zhao et al. [2] detected pedestrians at night with a near-infrared camera and active IR illumination, running a lightweight YOLOv5 model with TensorRT on a Jetson Nano, an earlier and less powerful board than the one used here.
- Palacín et al. [3] showed that low-cost metal-oxide gas sensors, the same type as the MQ series, could detect gas from a robot moving through a real building.

**Economic.** The Jetson, camera, Arduino and air sensors are already owned. The main new cost is the LiDAR, and the remaining parts are estimated at 20,000–40,000 BDT in total.

**Operational.** The rover is small, and the operator needs only a laptop on the same Wi-Fi network. Because it runs in an ordinary building, the demonstration is safe and can be repeated.

**Risks and contingency plans**

| Risk | Contingency |
| --- | --- |
| The SLAM map drifts or is inaccurate | Fuse LiDAR with wheel encoders and the IMU; map a smaller area first and extend it |
| The LiDAR is too costly or unavailable | Build a coarser map from ultrasonic sensors and odometry, with rooms set as fixed waypoints |
| Go-to-room navigation is not reliable in time | Fall back to waypoint driving from the laptop, with mapping, detection and air monitoring still automatic |
| YOLO performs poorly on infrared images | Fine-tune the model on our own IR images taken in the test building |
| Jetson power supply is unstable | Power it from the 3S battery through a 12 V regulator, separate from the motors |
| MQ sensors respond slowly and drift | Pre-heat and calibrate them in clean air, correct readings with the BME280, and report relative levels |

---

## 3. Project plan

The project runs for about two months (8 weeks), and all dates are tentative. Member 1 leads vision, camera tracking and the laptop software. Member 2 leads the chassis, power, motor control, all sensors, mapping and navigation.

| Week | Dates | Member 1 | Member 2 | Milestone |
| --- | --- | --- | --- | --- |
| 1–2 | 25 Oct – 7 Nov | Set up Jetson, ROS and IR camera, run YOLO | Order parts, build chassis and power, motor PID | Rover drives under PID; camera detects people |
| 3–4 | 8 – 21 Nov | Fine-tune YOLO on IR images; pan-tilt servos and tracking | LiDAR, IMU and encoder odometry; air sensor and BME280 calibration | Odometry and LiDAR data on the Jetson; air readings logged |
| 5–6 | 22 Nov – 5 Dec | Laptop software: live video, map view, room labels, go-to-room commands, air-quality overlay | SLAM mapping, path planning, ultrasonic obstacle avoidance | Floor mapped; rover drives to a commanded room |
| 7 | 6 – 12 Dec | Integration (both) | Integration (both) | Full system works end to end |
| 8 | 13 – 19 Dec | Testing and demo (both) | Report (both) | Demo and report submitted |

---

## 4. Budget

| Item | Qty | Status | Approx. BDT |
| --- | --- | --- | --- |
| Jetson Orin Nano Super Dev Kit | 1 | Owned | ≈ 30,600 ($249) |
| IMX219-160 IR night-vision camera | 1 | Owned | ≈ 3,200–3,700 ($26–30) |
| Arduino UNO R4 WiFi | 1 | Owned | 0 |
| MQ-7 CO sensor | 1 | Owned | 0 |
| MQ-135 smoke / air quality sensor | 1 | Owned | 0 |
| GY-BME280 temperature and humidity sensor | 1 | Owned | 0 |
| LM2596 5 V buck converter | 1 | Owned | 0 |
| 10,000 mAh power bank (backup) | 1 | Owned | 0 |
| 2D LiDAR (RPLIDAR A1 or YDLIDAR X4) | 1 | Buy | 9,000–14,000 |
| CSI camera cable, 15-pin to 22-pin | 1 | Buy | 300–600 |
| 2WD chassis + ball caster | 1 | Buy | 1,600–3,200 |
| JGB37-520 12 V motors with encoders | 2 | Buy | 2,400–3,600 |
| Wheels, 65 mm | 2 | Buy | 300–600 |
| Motor driver (Cytron MDD3A or L298N) | 1 | Buy | 400–1,500 |
| IMU (MPU6050 or BNO055) | 1 | Buy | 300–3,500 |
| HC-SR04 ultrasonic sensors | 3 | Buy | 300–450 |
| MG90S servos | 2 | Buy | 700–1,200 (with bracket) |
| Pan-tilt bracket | 1 | Buy | (included above) |
| 3S battery + charger | 1 | Buy | 3,000–8,500 |
| 12 V buck-boost regulator, 5 A | 1 | Buy | 400–800 |
| Switch, fuse, connectors, wires, mounts | 1 set | Buy | 1,500–2,500 |
| **Total to buy** | | | **About 20,000–40,000** |

Values for owned parts are converted at roughly 123 BDT per US dollar. They indicate the full system value and are not included in the amount to buy. The LiDAR price is an estimate and should be checked against local listings.

With more sensors and a sturdier chassis, the same design could be extended to larger buildings or developed into an inspection robot for hazardous areas.

---

## 5. References

[1] J. Zhao *et al.*, "[Research and implementation of autonomous navigation for mobile robots based on SLAM algorithm under ROS](https://consensus.app/papers/details/28e2564b688f564ea65c2b81e8e8713d/)," *Sensors*, 2022.

[2] P. Zhao *et al.*, "[An embedded infrared night vision blind guide system based on machine vision](https://consensus.app/papers/details/01d8f45531ad555ba28e253dee6eb697/)," in *Proc. AOPC 2023: Infrared Devices and Infrared Technology; and Terahertz Technology and Applications*, 2024.

[3] J. Palacín *et al.*, "[Application of an array of metal-oxide semiconductor gas sensors in an assistant personal robot for early gas leak detection](https://consensus.app/papers/details/8368ec597f195f779642d2abd7168c48/)," *Sensors*, 2019.
