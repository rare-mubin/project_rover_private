#!/usr/bin/env python3
"""
jetson_keyboard_drive.py - drive the mecanum robot from the Jetson keyboard,
with automatic obstacle stop from the ultrasonic sensors.

Talks to two boards over USB serial:
  - ESP32-S3 running mecanum_pid.ino   (motors)
  - UNO R4 WiFi running uno_sensors.ino (ultrasonic, air, pan-tilt)
The script finds which port is which by itself. Works locally or over SSH.

Keys (press once, the robot keeps moving until you press another key):
    w  forward          s  backward
    a  strafe left      d  strafe right
    q  rotate left      e  rotate right   (counter-clockwise / clockwise)
    space  gentle STOP  (slows down over BRAKE_S seconds;
                         press space again to stop at once)
    +  faster           -  slower         (steps of 10 %)
    x  stop and quit    (Ctrl+C also stops and quits)

Camera pan-tilt (needs the UNO sensor board):
    arrow keys  or  i/j/k/l   tilt up / pan left / tilt down / pan right
                              (hold the key to keep turning)
    c           centre the camera

Obstacle safety (needs the UNO sensor board):
    - Inside the slow-down zone (default 80 cm) the robot slows smoothly as it
      gets closer, and stops when it reaches the safety distance (default 40 cm).
      That direction is then refused until the way is clear.
      Front sensor for w, back for s, left for a, right for d.
    - Something that suddenly appears closer than the safety distance (a person
      stepping in) still stops it at once.
    - Side clearance: while driving forward or backward, the left and right
      sensors must both read more than the side distance (default 25 cm).
      If something comes closer at the side, the robot does a gentle stop,
      and forward/backward are refused until there is room again.
    - Rotating in place (q/e) is always allowed, so you can turn away.
    - If the sensor data stops arriving, the robot stops and will not move
      (except rotate) until it comes back.

Usage:
    pip3 install pyserial
    python3 jetson_keyboard_drive.py                    # find both boards
    python3 jetson_keyboard_drive.py --stop-cm 30       # other safety distance
    python3 jetson_keyboard_drive.py --slow-cm 100      # start slowing earlier
    python3 jetson_keyboard_drive.py --side-cm 20       # other side clearance
    python3 jetson_keyboard_drive.py --drive /dev/ttyACM0 --sensors /dev/ttyACM1
    python3 jetson_keyboard_drive.py --no-sensors       # drive without safety
"""
import argparse
import collections
import glob
import os
import select
import sys
import termios
import threading
import time
import tty

import serial

BAUD = 115200
HEARTBEAT_S = 1.0     # resend the command so the ESP32's 3 s safety timeout never fires
BRAKE_S = 1.0         # gentle stop: time from the current speed down to zero
SENSOR_STALE_S = 0.6  # no ultrasonic data for this long = unsafe, stop
UPDATE_S = 0.1        # how often a new (lower) speed may be sent
MIN_SLOW_PCT = 8      # crawl speed near the obstacle, so it still reaches the stop line
FAST_N = 3            # readings in the stop filter (2 of 3 must agree)
SMOOTH_N = 5          # readings in the slow-down / display filter
MAX_STEP_CM = 25.0    # largest believable change per reading (~0.15 s) for the smooth value
HOLD_S = 0.6          # a missed echo within this time of a real reading keeps that reading
SPEEDUP_PCT_S = 30.0  # speed may rise at most this many % per second (falls at once)

KEYS = {
    "w": ("f", "FORWARD"),
    "s": ("b", "BACKWARD"),
    "a": ("l", "STRAFE LEFT"),
    "d": ("r", "STRAFE RIGHT"),
    "q": ("ccw", "ROTATE LEFT"),
    "e": ("cw", "ROTATE RIGHT"),
}

CMD_LABEL = {cmd: name for cmd, name in KEYS.values()}

# which ultrasonic sensor guards each move (rotation: none)
GUARD = {"f": "front", "b": "back", "l": "left", "r": "right"}
# side sensors that must have clearance for each move
SIDE_GUARD = {"f": ("left", "right"), "b": ("left", "right")}
SONAR_ORDER = ["front", "right", "back", "left"]   # order in the U,... line

# camera pan-tilt: limits as set on the UNO (it clamps to its own limits too)
PAN_LIMITS = (30, 150)
TILT_LIMITS = (60, 130)
CAM_STEP = 5          # degrees per key press (holding a key repeats it)
CAM_KEYS = {          # key -> (pan change, tilt change), before any --pan/--tilt-invert
    "UP": (0, +1), "DOWN": (0, -1), "LEFT": (+1, 0), "RIGHT": (-1, 0),
    "i": (0, +1), "k": (0, -1), "j": (+1, 0), "l": (-1, 0),
}


# ---------------------------------------------------------------- finding the boards
def identify(port):
    """Open a port and work out which board is on it. Returns (serial, role) or (None, None)."""
    try:
        ser = serial.Serial(port, BAUD, timeout=0.2)
    except serial.SerialException as e:
        print(f"  {port}: cannot open ({e})")
        return None, None
    time.sleep(2.0)                  # opening the port can reset the board; let it boot
    ser.reset_input_buffer()
    ser.write(b"h\n")
    end = time.time() + 2.0
    role = None
    while time.time() < end and role is None:
        line = ser.readline().decode(errors="replace").strip()
        if not line:
            continue
        if line.startswith(("U,", "A,", "SONAR")) or "Output:   U," in line or "UNO R4" in line:
            role = "sensors"
        elif "f b l r" in line or "mecanum" in line:
            role = "drive"
    if role is None:
        ser.close()
        return None, None
    return ser, role


def find_boards(want_sensors):
    # only ttyACM*: the ESP32-S3 and UNO R4 show up there, while the RPLIDAR's
    # adapter is /dev/ttyUSB0 and must not be opened (that starts/stops its motor)
    ports = sorted(glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("No boards found on /dev/ttyACM*. Are the USB cables data cables?")
    print(f"Checking {', '.join(ports)} ...")
    found = {}
    for p in ports:
        ser, role = identify(p)
        if role and role not in found:
            print(f"  {p}: {'ESP32 motor board' if role == 'drive' else 'UNO sensor board'}")
            found[role] = ser
        elif ser:
            ser.close()
        if "drive" in found and ("sensors" in found or not want_sensors):
            break
    return found.get("drive"), found.get("sensors")


def open_port(port):
    try:
        ser = serial.Serial(port, BAUD, timeout=0.2)
    except serial.SerialException as e:
        sys.exit(f"Cannot open {port}: {e}\n"
                 "If it says 'Permission denied': sudo usermod -aG dialout $USER, then log out and back in.")
    time.sleep(2.0)
    ser.reset_input_buffer()
    return ser


# ---------------------------------------------------------------- reader threads
def drive_reader(ser, stop_event):
    """Print what the ESP32 sends back (errors, timeout and stall messages)."""
    while not stop_event.is_set():
        try:
            line = ser.readline().decode(errors="replace").strip()
        except serial.SerialException:
            break
        if line and not line.startswith(("OK:", "D,")):
            sys.stdout.write(f"\r\n  [ESP32] {line}\r\n")
            sys.stdout.flush()


class Sonar:
    """Ultrasonic distances from the UNO, filtered against sudden spikes.

    Each sensor keeps its last few readings (the UNO already takes a median of 3).
      fast   = median of the last FAST_N readings: used for the stop decision,
               so one wrong reading can never stop the robot, but a real
               obstacle is confirmed within 2 readings (~0.3 s)
      smooth = median of the last SMOOTH_N readings, then limited to a
               realistic change per reading: used for slowing and the display
    A missed echo right after a real reading keeps the last filtered value for
    HOLD_S (angled or soft objects often miss an echo now and then), so a
    dropout near an obstacle never makes the robot speed up. "Nothing in
    range" that lasts longer counts as far away.
    """
    FAR = 999.0

    def __init__(self):
        self.lock = threading.Lock()
        self.hist = {n: collections.deque(maxlen=SMOOTH_N) for n in SONAR_ORDER}
        self.smooth = {n: None for n in SONAR_ORDER}
        self.last_t = {n: 0.0 for n in SONAR_ORDER}    # time of the last real echo
        self.stamp = 0.0

    @staticmethod
    def _median(vals):
        s = sorted(vals)
        return s[len(s) // 2]

    def update(self, values):
        now = time.time()
        with self.lock:
            for name, v in zip(SONAR_ORDER, values):
                if v < 0:                                     # no echo
                    held = self.smooth[name]
                    if held is not None and now - self.last_t[name] < HOLD_S:
                        v = held                              # dropout: keep the filtered value
                    else:
                        v = self.FAR
                else:
                    self.last_t[name] = now
                h = self.hist[name]
                h.append(v)
                m = self._median(h)
                prev = self.smooth[name]
                if prev is not None and m < self.FAR and prev < self.FAR:
                    m = max(prev - MAX_STEP_CM, min(prev + MAX_STEP_CM, m))   # no jumps
                self.smooth[name] = m
            self.stamp = time.time()

    def get(self):
        """Smoothed distances (None = nothing in range) and the time of the last data."""
        with self.lock:
            out = {n: (None if (v is None or v >= self.FAR) else v) for n, v in self.smooth.items()}
            return out, self.stamp

    def fast(self, name):
        """Spike-proof distance for the stop decision (None = nothing in range)."""
        with self.lock:
            h = list(self.hist[name])[-FAST_N:]
            if len(h) < FAST_N:
                return None
            m = self._median(h)
            return None if m >= self.FAR else m


class Camera:
    """Pan-tilt angles, kept in step with what the UNO reports back."""
    def __init__(self):
        self.pan = (PAN_LIMITS[0] + PAN_LIMITS[1]) / 2
        self.tilt = (TILT_LIMITS[0] + TILT_LIMITS[1]) / 2


def sensor_reader(ser, sonar, cam, stop_event):
    """Parse U,... lines and camera replies; print air alerts and errors."""
    while not stop_event.is_set():
        try:
            line = ser.readline().decode(errors="replace").strip()
        except serial.SerialException:
            break
        if not line:
            continue
        if line.startswith("U,"):
            parts = line.split(",")
            if len(parts) == 6:
                try:
                    sonar.update([float(v) for v in parts[2:]])
                except ValueError:
                    pass
        elif line.startswith("OK: look"):                 # the UNO's actual (clamped) angles
            try:
                p, t = line.split()[2:4]
                cam.pan, cam.tilt = float(p), float(t)
            except ValueError:
                pass
        elif line.startswith(("ALERT", "CLEAR", "ERR", "MQ-135")):
            sys.stdout.write(f"\r\n  [UNO] {line}\r\n")
            sys.stdout.flush()


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="Keyboard driving with obstacle stop")
    ap.add_argument("--drive", help="ESP32 motor board port, e.g. /dev/ttyACM0")
    ap.add_argument("--sensors", help="UNO sensor board port, e.g. /dev/ttyACM1")
    ap.add_argument("--stop-cm", type=float, default=40.0, help="safety distance in cm (default 40)")
    ap.add_argument("--slow-cm", type=float, default=None,
                    help="start slowing down at this distance (default: safety distance + 40)")
    ap.add_argument("--side-cm", type=float, default=25.0,
                    help="side clearance needed when driving forward/backward (default 25)")
    ap.add_argument("--no-sensors", action="store_true", help="drive without the obstacle stop")
    ap.add_argument("--pan-invert", action="store_true", help="swap pan left/right")
    ap.add_argument("--tilt-invert", action="store_true", help="swap tilt up/down")
    args = ap.parse_args()
    stop_cm = args.stop_cm
    side_cm = args.side_cm
    slow_cm = args.slow_cm if args.slow_cm else stop_cm + 40.0
    if slow_cm <= stop_cm:
        sys.exit("--slow-cm must be larger than --stop-cm")
    use_sensors = not args.no_sensors

    if args.drive and (args.sensors or not use_sensors):
        drv = open_port(args.drive)
        sen = open_port(args.sensors) if use_sensors else None
    else:
        drv, sen = find_boards(use_sensors)
        if args.drive:
            drv = open_port(args.drive)
        if args.sensors and use_sensors:
            sen = open_port(args.sensors)
    if drv is None:
        sys.exit("ESP32 motor board not found. Is mecanum_pid.ino uploaded and the cable plugged in?")
    if use_sensors and sen is None:
        sys.exit("UNO sensor board not found. Plug it in, or run with --no-sensors to drive without the obstacle stop.")

    def send(cmd):
        drv.write((cmd + "\n").encode())

    stop_event = threading.Event()
    threading.Thread(target=drive_reader, args=(drv, stop_event), daemon=True).start()
    sonar = Sonar()
    cam = Camera()
    pan_sign = -1 if args.pan_invert else 1
    tilt_sign = -1 if args.tilt_invert else 1
    if sen:
        sen.write(b"stream 10\n")
        sen.write(f"look {cam.pan:.0f} {cam.tilt:.0f}\n".encode())     # start centred
        threading.Thread(target=sensor_reader, args=(sen, sonar, cam, stop_event), daemon=True).start()

    def move_camera(dp, dt):
        if not sen:
            return
        cam.pan = max(PAN_LIMITS[0], min(PAN_LIMITS[1], cam.pan + dp * pan_sign * CAM_STEP))
        cam.tilt = max(TILT_LIMITS[0], min(TILT_LIMITS[1], cam.tilt + dt * tilt_sign * CAM_STEP))
        sen.write(f"look {cam.pan:.0f} {cam.tilt:.0f}\n".encode())

    pending = []               # keys read but not handled yet

    def read_keys():
        """Read the raw key bytes waiting on stdin; arrow keys become UP/DOWN/LEFT/RIGHT.
        Read as bytes (not text) so an arrow's escape code is never split into letters."""
        data = os.read(fd, 64)
        while data.endswith((b"\x1b", b"\x1b[")) and select.select([fd], [], [], 0.03)[0]:
            data += os.read(fd, 64)                    # rest of a split escape code
        arrows = {ord("A"): "UP", ord("B"): "DOWN", ord("C"): "RIGHT", ord("D"): "LEFT"}
        i = 0
        while i < len(data):
            if data[i] == 0x1b:                        # escape code: skip it whole
                if data[i + 1:i + 2] == b"[" and i + 2 < len(data):
                    if data[i + 2] in arrows:
                        pending.append(arrows[data[i + 2]])
                    i += 3
                    while i < len(data) and data[i - 1] in b"0123456789;":   # e.g. ESC[1;2A
                        i += 1
                else:
                    i += 1
                continue
            pending.append(chr(data[i]).lower())
            i += 1

    speed = 40
    current = None             # active ESP32 command, or None when stopped
    label = "STOPPED"
    note = ""                  # why the last move was stopped or refused
    last_sent = 0.0
    sent_pct = -1              # speed last sent to the ESP32
    braking = False
    brake_start = 0.0
    brake_reason = ""          # set when a gentle stop was started by the side check
    last_show = 0.0

    def blocked(cmd):
        """Reason this move is unsafe now, or '' if it is fine."""
        if not use_sensors or cmd not in GUARD:
            return ""
        _, stamp = sonar.get()
        if time.time() - stamp > SENSOR_STALE_S:
            return "no sensor data"
        d = sonar.fast(GUARD[cmd])
        if d is not None and d < stop_cm:
            return f"{GUARD[cmd]} {d:.0f} cm"
        return ""

    def side_blocked(cmd):
        """Reason the sides are too tight for this move, or ''."""
        if not use_sensors or cmd not in SIDE_GUARD:
            return ""
        close = []
        for name in SIDE_GUARD[cmd]:
            d = sonar.fast(name)
            if d is not None and d < side_cm:
                close.append(f"{name} {d:.0f} cm")
        return ("side: " + ", ".join(close)) if close else ""

    def slow_factor(cmd):
        """1.0 = full chosen speed; falls to 0 as the obstacle reaches stop_cm."""
        if not use_sensors or cmd not in GUARD:
            return 1.0, None
        d = sonar.get()[0][GUARD[cmd]]
        if d is None or d >= slow_cm:
            return 1.0, d
        return max(0.0, (d - stop_cm) / (slow_cm - stop_cm)), d

    def target_pct():
        """Speed to send now: the chosen speed, lowered by braking and the slow zone."""
        pct = float(speed)
        if braking:
            pct *= max(0.0, 1.0 - (time.time() - brake_start) / BRAKE_S)
        f, _ = slow_factor(current)
        if f < 1.0:
            pct = min(pct, max(MIN_SLOW_PCT, speed * f))
        return int(round(pct))

    def show():
        dist_txt = ""
        if use_sensors:
            dist, stamp = sonar.get()
            if time.time() - stamp > SENSOR_STALE_S:
                dist_txt = " | sensors: no data"
            else:
                parts = []
                for name in ("front", "back", "left", "right"):
                    d = dist[name]
                    parts.append(f"{name[0].upper()} {'--' if d is None else f'{d:3.0f}'}")
                dist_txt = " | " + "  ".join(parts)
        extra = f"  [{note}]" if note else ""
        cam_txt = f" | cam {cam.pan:3.0f}/{cam.tilt:3.0f}" if sen else ""
        sys.stdout.write(f"\r  {label:<14} {speed:3d} %{dist_txt}{cam_txt}{extra}      ")
        sys.stdout.flush()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(f"Ready. Slow down from {slow_cm:.0f} cm, stop at {stop_cm:.0f} cm, "
          f"side clearance {side_cm:.0f} cm"
          f"{' (sensors OFF)' if not use_sensors else ''}. "
          "Keys: w/s a/d q/e, space stop, +/- speed, x quit | camera: arrows or i/j/k/l, c centre")
    send("x")
    try:
        tty.setcbreak(fd)
        while True:
            if not pending and select.select([fd], [], [], 0.05)[0]:
                read_keys()
            if pending:
                k = pending.pop(0)
                if k in KEYS:
                    cmd, name = KEYS[k]
                    why = blocked(cmd) or side_blocked(cmd)
                    if why:                                   # refuse to drive into it
                        braking = False
                        if current:
                            send("x")
                        current, label, note = None, "BLOCKED", why
                    else:
                        braking, brake_reason = False, ""
                        current, label, note = cmd, name, ""
                        sent_pct = target_pct()
                        send(f"{current} {sent_pct}")
                        last_sent = time.time()
                elif k == " ":
                    note, brake_reason = "", ""
                    if braking or not current:                # second press, or stopped: stop now
                        braking = False
                        current, label = None, "STOPPED"
                        send("x")
                    else:                                     # first press: slow down
                        braking = True
                        brake_start = time.time()
                        label = "BRAKING"
                elif k in "+=":
                    speed = min(100, speed + 10)
                elif k in "-_":
                    speed = max(10, speed - 10)
                elif k in CAM_KEYS:
                    move_camera(*CAM_KEYS[k])
                elif k == "c":
                    if sen:
                        cam.pan = (PAN_LIMITS[0] + PAN_LIMITS[1]) / 2
                        cam.tilt = (TILT_LIMITS[0] + TILT_LIMITS[1]) / 2
                        sen.write(f"look {cam.pan:.0f} {cam.tilt:.0f}\n".encode())
                elif k == "x":
                    break
                show()

            now = time.time()
            if current:
                why = blocked(current)
                if why:                                       # at the stop line, or someone stepped in
                    send("x")
                    braking = False
                    current, label, note = None, "AUTO STOP", why
                    show()
                elif braking and now - brake_start >= BRAKE_S:   # gentle stop finished
                    braking = False
                    current = None
                    label, note = ("SIDE STOP", brake_reason) if brake_reason else ("STOPPED", "")
                    send("x")
                    show()
                elif not braking and side_blocked(current):     # too tight at the side: gentle stop
                    brake_reason = side_blocked(current)
                    braking = True
                    brake_start = now
                    label, note = "SIDE STOP", brake_reason
                    show()
                elif now - last_sent >= UPDATE_S:
                    pct = target_pct()
                    if pct > sent_pct >= 0:                    # speed up gently, slow down at once
                        pct = min(pct, sent_pct + max(1, int(SPEEDUP_PCT_S * UPDATE_S)))
                    if not braking:
                        f, d = slow_factor(current)
                        if f < 1.0:
                            label, note = "SLOWING", f"{GUARD[current]} {d:.0f} cm"
                        else:
                            label, note = CMD_LABEL[current], ""
                    if pct != sent_pct or now - last_sent > HEARTBEAT_S:
                        send(f"{current} {pct}")
                        sent_pct = pct
                        last_sent = now

            if time.time() - last_show > 0.2:                 # refresh the distances
                show()
                last_show = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            send("x")
            time.sleep(0.1)
        except serial.SerialException:
            pass
        stop_event.set()
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        drv.close()
        if sen:
            sen.close()
        print("\nStopped. Bye.")


if __name__ == "__main__":
    main()
