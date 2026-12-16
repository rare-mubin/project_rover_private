# Hardware, wiring and power

## Parts on the robot

| Part | Notes |
| --- | --- |
| NVIDIA Jetson Orin Nano Super Dev Kit | L4T R39 (Ubuntu 24.04, ROS 2 Jazzy); runs in 15 W mode so far |
| Waveshare IMX219-160 IR-CUT camera | Night vision with IR LEDs, 160° lens, CSI (CAM0); on the pan-tilt head; IR-cut filter on header pin 7 (`camera.md`) |
| Slamtec RPLIDAR A1M8 | USB adapter → `/dev/ttyUSB0`, 115200 baud; mounted on top, scan plane about 18 cm above the floor |
| ESP32-S3 DevKitC-1 N16R8 | Motor controller; UART/COM port (CH343, `1a86 USB Single Serial`) → `/dev/ttyACM*` |
| 2 × Cytron MDD10A Rev2.0 | Dual motor drivers, PWM/DIR inputs, 3.3 V logic OK |
| 4 × JGA25-370 encoder motors | 6 V, 170 RPM rated, 1:34 gearbox, 11-pulse Hall encoder, 2.8 kg·cm stall, 2.7 A stall |
| 4 × 68 mm mecanum wheels | Mounted in the X pattern (rollers form an X seen from above) |
| GY-BNO055 IMU | On the ESP32, I2C address 0x29, gyro + accel fusion (compass off) |
| Arduino UNO R4 WiFi | Sensor board; native USB → `/dev/ttyACM*` |
| 4 × HC-SR04 ultrasonic | 5–10 cm above the floor, covering what the LiDAR (18 cm up) cannot see |
| GY-BME280 (3.3 V version) | Temperature, humidity, pressure |
| MQ-135 module | Smoke / air quality (relative index). The MQ-7 is not used for now |
| 2 × SG90/MG90S servos + pan-tilt bracket | Aim the camera |
| LM2596 buck converter | 5.0 V rail for the UNO's sensors and servos |
| 3.2" ILI9341 SPI LCD (320 × 240) | Robot face; on the Jetson's 40-pin header (`lcd.md`) |

## ESP32-S3 pins (`mecanum_pid.ino`)

| Wheel (motor no.) | MDD10A input | PWM / DIR | Encoder A / B |
| --- | --- | --- | --- |
| Front-left (1) | board 1, PWM1 / DIR1 | GPIO 4 / 5 | GPIO 1 / 2 |
| Front-right (2) | board 1, PWM2 / DIR2 | GPIO 6 / 7 | GPIO 10 / 11 |
| Rear-left (3) | board 2, PWM1 / DIR1 | GPIO 15 / 16 | GPIO 12 / 13 |
| Rear-right (4) | board 2, PWM2 / DIR2 | GPIO 17 / 18 | GPIO 14 / 21 |

| Other | ESP32-S3 |
| --- | --- |
| BNO055 VIN / GND / SDA / SCL | 3V3 / GND / GPIO 8 / GPIO 9 (ADD, INT, BOOT, RST unconnected) |
| Encoder VCC / GND (all 4) | 3V3 / GND (never 5 V) |
| MDD10A control-header GND (both boards) | GND |

Motor outputs: motor + → M1A/M2A, motor − → M1B/M2B (direction is fixed in software).
Spare pins: 38–42, 47, 48. Avoid 19/20 (USB), 26–37 (flash/PSRAM), 0/3/45/46 (boot).

## UNO R4 WiFi pins (`uno_sensors.ino`)

| Part | Pins | Power |
| --- | --- | --- |
| HC-SR04 front (Trig / Echo) | D2 / D3 | LM2596 5 V |
| HC-SR04 right | D4 / D5 | LM2596 5 V |
| HC-SR04 back | D6 / D7 | LM2596 5 V |
| HC-SR04 left | D8 / D12 | LM2596 5 V |
| MQ-135 AO (DO unused) | A0 | LM2596 5 V |
| Pan servo signal | D9 | LM2596 5 V |
| Tilt servo signal | D10 | LM2596 5 V |
| BME280 SDA / SCL | header SDA/SCL (= A4/A5) **or** Qwiic; both are tried | **3.3 V only** |

Spare: A1–A3, D11, D13. LM2596 GND → UNO GND.

## Jetson 40-pin header (LCD and camera)

| Part | Header pins (BOARD numbering) |
| --- | --- |
| LCD GND / VCC | 6 / 2 (5 V: the LCD board has its own 3.3 V regulator) |
| LCD SCL / SDA / CS | 23 (SPI1 clock) / 19 (SPI1 MOSI) / 24 (SPI1 CS0 → `/dev/spidev0.0`) |
| LCD RES / DC | 29 / 31 (need `lcd-pinmux.service` at boot) |
| LCD BLK | 17 (3.3 V) or unconnected |
| Camera IR-cut IO | 7 (HIGH = night, filter out; also set by `lcd-pinmux.service`) |

Free for later: avoid pins 3/5 (I2C), 13/16/18/22 (SPI3). Details: `lcd.md`, `camera.md`.

## Power

```
10,000 mAh USB-C PD power bank (30 W) ── PD trigger set to 15 V ──► Jetson DC jack (9–20 V input)
                                                                    └─ USB: ESP32, UNO, LiDAR, camera
3S Li-ion pack (EVE INR18650-35V cells, 3S BMS, 12.6 V full)
   ├─ main switch ── 6 V buck converter ──► 2 × MDD10A motor power   (no fuse: the 3S BMS limits current)
   └─ LM2596 5.0 V ──► UNO's sensors, MQ-135 heater, servos
```

- The two batteries are never connected to each other; grounds meet through the USB cables
  and the signal-ground wires (ESP32 GND ↔ MDD10A GND, LM2596 GND ↔ UNO GND).
- The ESP32 and UNO are powered only from the Jetson's USB. Do not also feed them 5 V.
- 3S pack voltages: 12.6 V full, ~11.1 V nominal, recharge at ~11.0 V resting, stop at ~10.5 V under load.
  Charger: 12.6 V CC/CV, 1–2 A.
- Measured: the power bank alone ran the Jetson (15 W mode) + camera + ESP32 + 4 TT test motors
  for 1 h 50 min (about 50 min driving). Motors now run from the 3S pack, not the power bank.

## Flashing from the Jetson with arduino-cli (optional)

```bash
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32 arduino:renesas_uno

# ESP32-S3 on its UART/COM port: USB CDC on boot must stay DISABLED (the default),
# otherwise Serial moves to the native USB port and this cable goes silent.
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/esp32_motor/mecanum_pid
arduino-cli upload  --fqbn esp32:esp32:esp32s3 -p /dev/ttyACM0 firmware/esp32_motor/mecanum_pid

# UNO R4 WiFi
arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi firmware/uno_sensors
arduino-cli upload  --fqbn arduino:renesas_uno:unor4wifi -p /dev/ttyACM1 firmware/uno_sensors
```

Check which `/dev/ttyACM*` is which board first (`ls -l /dev/serial/by-id/`). Close any
program using the port (the teleop script, a serial monitor) before uploading.

## LiDAR motor: off while idle (`lidar-motor-hold` service)

The A1M8's USB adapter (CP2102) spins the motor whenever its DTR line is off, and the
Linux `cp210x` driver switches the chip off when the last program closes the port, so
the motor spins whenever nothing has the port open (`stty -hupcl` does not help).
`tools/lidar_motor_hold.py` keeps the port open with DTR on and never reads from it.
`sllidar_ros2` does not lock the port, so it still opens it, starts the motor and reads
the scans; on Ctrl+C it stops the motor and the holder keeps it stopped.

```bash
sudo cp tools/lidar-motor-hold.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now lidar-motor-hold
systemctl status lidar-motor-hold          # running?   journalctl -u lidar-motor-hold
sudo systemctl stop lidar-motor-hold       # let the motor spin freely again (until reboot)
sudo systemctl disable --now lidar-motor-hold   # remove it
```
Tested 10 Dec 2026: motor stops when the holder starts; with it running, `/scan` at 7.2 Hz,
and the motor stops again when the ROS launch ends.

