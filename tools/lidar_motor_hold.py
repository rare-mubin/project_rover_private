#!/usr/bin/env python3
"""Keep the RPLIDAR A1M8 motor OFF while no program is using the LiDAR.

The A1M8's USB adapter (CP2102) spins the motor whenever its DTR line is off. Opening
the port turns DTR on (motor off), but when the LAST program closes the port, the Linux
cp210x driver switches the chip's UART off and DTR falls back to off: the motor spins.
So the motor can only be held still by keeping the port open.

This script keeps the port open with DTR on and NEVER reads from it, so it can run all
the time next to sllidar_ros2 (which does not lock the port):
  - ROS starts:  sllidar turns DTR off itself -> motor spins, scans flow to sllidar
  - ROS stops:   sllidar turns DTR on (motor off) and closes; this script still holds the
                 port open, so the chip stays on and the motor stays off
If the LiDAR is unplugged, it waits and opens it again when it comes back.

    /usr/bin/python3 tools/lidar_motor_hold.py          # try it in a terminal
    (installed as a service: see docs/hardware.md)
"""
import glob
import sys
import time

import serial

PATTERN = "/dev/serial/by-id/*CP2102*"     # the A1M8 adapter; never the ESP32 or UNO


def main():
    shown = None
    while True:
        ports = sorted(glob.glob(PATTERN))
        if not ports:
            if shown != "none":
                print("lidar_motor_hold: LiDAR not plugged in, waiting", flush=True)
                shown = "none"
            time.sleep(2)
            continue
        port = ports[0]
        try:
            with serial.Serial(port, 115200, timeout=0) as s:
                s.dtr = True                   # DTR on = motor off (until a driver changes it)
                print(f"lidar_motor_hold: holding {port} open, motor off when idle", flush=True)
                shown = "held"
                while glob.glob(port):         # never read: the scan data belongs to sllidar
                    time.sleep(1)
        except (serial.SerialException, OSError) as e:
            print(f"lidar_motor_hold: {e}; retrying", file=sys.stderr, flush=True)
        time.sleep(2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
