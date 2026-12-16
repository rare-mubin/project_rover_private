#!/usr/bin/env python3
"""Log one board's serial output to a file while sending timed commands.
For the report tests that run without ROS. STOP THE ROVER FIRST: only one program may
use a board's port (Ctrl+C the `ros2 launch`, or `sudo systemctl stop rover` if autostart).

    python3 serial_test.py esp pid_step.txt 0="stream 20" 1="f 40" 5="x" 6="stream 0" --secs 7
    python3 serial_test.py uno sonar_50cm.txt --secs 15
    python3 serial_test.py esp drift_hold_off.txt 0="hold off" 0.5="stream 10" 1="l 40" 4="x" --secs 6

  board      esp (ESP32-S3, CH343 port) or uno (UNO R4), found in /dev/serial/by-id
  file       output: every line the board sends, with the Jetson time in front
  t="cmd"    send cmd at t seconds after the board is ready (any number of them)
  --secs N   stop logging after N seconds (default 10)
  --port P   use this port instead of the automatic one

On exit (also Ctrl+C) the ESP32 always gets "x" (stop) and "stream 0".
Opening the ESP32 port resets it: the script waits for its "Ready" line first.

The ESP32 stops the motors if no command arrives for 3 s (its safety timeout). So the
script repeats the last drive command (f, b, l, r, ccw, cw, v, m) every 0.5 s until an
"x" is sent. The safety timeout stays on: if the script dies, the robot stops within 3 s.
"""
import glob
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: sudo apt install python3-serial")

IDS = {"esp": "*1a86*", "uno": "*UNO_WiFi_R4*"}
DRIVE = ("f", "b", "l", "r", "ccw", "cw", "v", "m")
REPEAT_S = 0.5


def main(argv):
    if len(argv) < 2 or argv[0] not in IDS:
        sys.exit(__doc__)
    board, out = argv[0], argv[1]
    secs, port, steps = 10.0, None, []
    i = 2
    while i < len(argv):
        a = argv[i]
        if a == "--secs":
            secs = float(argv[i + 1]); i += 2; continue
        if a == "--port":
            port = argv[i + 1]; i += 2; continue
        t, _, cmd = a.partition("=")
        steps.append((float(t), cmd.strip().strip('"')))
        i += 1
    steps.sort()
    if port is None:
        hits = sorted(glob.glob("/dev/serial/by-id/" + IDS[board]))
        if not hits:
            sys.exit(f"{board} not found in /dev/serial/by-id (plugged in? give --port)")
        port = hits[0]
    if "ttyUSB" in port:
        sys.exit("refusing a ttyUSB port: that is the LiDAR")

    try:
        ser = serial.Serial(port, 115200, timeout=0.05)
    except serial.SerialException as e:
        sys.exit(f"cannot open {port}: {e}\nIs the rover (or another monitor) still running?")
    f = open(out, "w")
    print(f"logging {board} on {port} -> {out}")

    def log(line):
        f.write(f"{time.time():.3f} {line}\n")

    # wait for the board to be ready (the ESP32 resets when its port opens)
    t_wait = time.time()
    buf = b""
    if board == "esp":
        while time.time() - t_wait < 6.0:
            buf += ser.read(256)
            if b"Ready" in buf:
                break
        if b"Ready" not in buf:
            print("no 'Ready' line seen, continuing anyway")
    else:
        time.sleep(2.5)
    ser.reset_input_buffer()

    t0 = time.time()
    pending = list(steps)
    rest = b""
    drive_cmd, last_sent = None, 0.0
    try:
        while time.time() - t0 < secs:
            now = time.time() - t0
            while pending and pending[0][0] <= now:
                _, cmd = pending.pop(0)
                ser.write((cmd + "\n").encode())
                log(f"> {cmd}")
                print(f"{now:5.1f} s  sent: {cmd}")
                word = cmd.split()[0] if cmd.split() else ""
                if board == "esp" and word in DRIVE:
                    drive_cmd, last_sent = cmd, now
                elif word in ("x", "s"):
                    drive_cmd = None
            if drive_cmd and now - last_sent >= REPEAT_S:   # keep the firmware timeout happy
                ser.write((drive_cmd + "\n").encode())
                log(f"> {drive_cmd} (repeat)")
                last_sent = now
            data = rest + ser.read(4096)
            *lines, rest = data.split(b"\n")
            for ln in lines:
                s = ln.decode(errors="ignore").strip()
                if s:
                    log(s)
                    if not s.startswith(("D,", "O,", "U,", "A,")) and not (drive_cmd and s.startswith("OK:")):
                        print("       " + s)
    except KeyboardInterrupt:
        print("stopped by Ctrl+C")
    finally:
        if board == "esp":
            for cmd in ("x", "stream 0"):
                ser.write((cmd + "\n").encode())
                log(f"> {cmd}")
            time.sleep(0.2)
        ser.close()
        f.close()
        print(f"saved {out}")


if __name__ == "__main__":
    main(sys.argv[1:])
