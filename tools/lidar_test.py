#!/usr/bin/env python3
"""Quick test for an RPLiDAR A1M8.

  pip install rplidar-roboticia matplotlib
  python3 lidar_test.py                 # print info + scan stats
  python3 lidar_test.py --plot          # live polar plot
  python3 lidar_test.py --port /dev/ttyUSB1
"""
import argparse
import sys

from rplidar import RPLidar, RPLidarException


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--plot", action="store_true", help="live polar plot")
    ap.add_argument("--scans", type=int, default=20, help="scans to print in text mode")
    ap.add_argument("--stop", action="store_true",
                    help="hold the motor stopped until Ctrl+C")
    args = ap.parse_args()

    if args.stop:
        hold_stopped(args.port)
        return

    lidar = RPLidar(args.port, baudrate=115200)  # A1M8 uses 115200
    try:
        print("Info:  ", lidar.get_info())
        print("Health:", lidar.get_health())  # want ('Good', 0)
        lidar.clean_input()

        if args.plot:
            run_plot(lidar)
        else:
            for i, scan in enumerate(lidar.iter_scans(max_buf_meas=5000)):
                # scan = list of (quality, angle_deg, distance_mm)
                d = [m[2] for m in scan if m[2] > 0]
                front = [m[2] for m in scan if (m[1] < 10 or m[1] > 350) and m[2] > 0]
                print(f"scan {i:3d}: {len(scan):3d} pts  "
                      f"min {min(d) if d else 0:6.0f} mm  max {max(d) if d else 0:6.0f} mm  "
                      f"front ~{(sum(front)/len(front)) if front else 0:6.0f} mm")
                if i + 1 >= args.scans:
                    break
    except RPLidarException as e:
        print("Lidar error:", e, file=sys.stderr)
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
        lidar.stop_motor()
        lidar.disconnect()


def hold_stopped(port):
    # The A1M8 adapter runs the motor unless DTR is asserted, and DTR drops
    # when the port closes -- so keep the port open to keep the motor off.
    import time
    import serial

    with serial.Serial(port, 115200) as s:
        s.write(b"\xa5\x25")  # STOP scanning command
        s.dtr = True          # motor off
        print("Motor stopped. Ctrl+C to release (it will spin up again).")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


def run_plot(lidar):
    import math
    import matplotlib.pyplot as plt

    plt.ion()
    fig = plt.figure()
    ax = fig.add_subplot(projection="polar")
    ax.set_rmax(4000)
    pts = ax.scatter([], [], s=4)
    for scan in lidar.iter_scans(max_buf_meas=5000):
        if not plt.fignum_exists(fig.number):
            break
        angles = [math.radians(m[1]) for m in scan]
        dists = [m[2] for m in scan]
        pts.set_offsets(list(zip(angles, dists)))
        pts.set_array([m[0] for m in scan])
        fig.canvas.draw_idle()
        plt.pause(0.001)


if __name__ == "__main__":
    main()
