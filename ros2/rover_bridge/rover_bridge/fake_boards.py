"""Fake ESP32 and UNO boards for testing the bridge without hardware (sim:=true).

They behave like serial ports (write / readline / close) and answer with the same
lines as the real firmware. The fake robot drives in a rectangular room; the fake
ultrasonics measure the distance to its walls.
"""
import math
import random
import threading
import time

from .kinematics import Kinematics, mix

ROOM = (-1.0, 2.0, -0.6, 0.6)          # x min, x max, y min, y max (m); robot starts at 0, 0
BOXES = [(0.8, 1.1, 0.35, 0.6)]        # obstacles inside the room (same format)
HALF_LEN, HALF_WID = 0.10, 0.10        # robot centre to the ultrasonic faces (m)


class FakeEsp32:
    def __init__(self, kin=None, maxcps=3158.0, accel=2.0, timeout_s=3.0):
        self.kin = kin or Kinematics()
        self.maxcps, self.accel, self.timeout_s = maxcps, accel, timeout_s
        self.lock = threading.Lock()
        self.out = []                                 # lines waiting to be read
        self.cmd = (0.0, 0.0, 0.0)                    # body command, fractions
        self.tgt = [0.0] * 4                          # ramped wheel targets, fractions
        self.counts = [0.0] * 4
        self.x = self.y = self.th = 0.0               # true pose (m, rad)
        self.wz = 0.0
        self.odom_hz = 0
        self.t0 = time.time()
        self.t_last = self.t0
        self.t_odom = 0.0
        self.t_cmd = self.t0
        self.out.append("Ready: mecanum PID (2x MDD10A) + BNO055. Type h for help.")

    def ms(self):
        return int((time.time() - self.t0) * 1000)

    def reset_input_buffer(self):
        with self.lock:
            self.out.clear()

    def close(self):
        pass

    def write(self, data):
        for line in data.decode().splitlines():
            self._command(line.strip().lower())

    def _command(self, line):
        p = line.split()
        if not p:
            return
        reply = None
        self.t_cmd = time.time()
        with self.lock:
            c = p[0]
            pct = float(p[1]) / 100 if len(p) > 1 else 0.4
            moves = {"f": (pct, 0, 0), "b": (-pct, 0, 0), "l": (0, pct, 0), "r": (0, -pct, 0),
                     "ccw": (0, 0, pct), "cw": (0, 0, -pct)}
            if c in moves:
                self.cmd = moves[c]; reply = "OK: " + c
            elif c == "v" and len(p) == 4:
                self.cmd = tuple(max(-1.0, min(1.0, float(v) / 100)) for v in p[1:4]); reply = "OK: V"
            elif c in ("x", "stop"):
                self.cmd = (0.0, 0.0, 0.0); self.tgt = [0.0] * 4; reply = "OK: STOP"
            elif c == "odom" and len(p) > 1:
                self.odom_hz = max(0, min(50, int(p[1])))
                reply = f"OK: odom {self.odom_hz} Hz  O,ms,c1,c2,c3,c4,yaw,rate" if self.odom_hz else "OK: odom off"
            elif c == "imu":
                reply = f"IMU 0x29  yaw {math.degrees(self.th):+.1f} deg  rate +0.0 deg/s  calib sys 0 gyro 3 accel 0 (3 = best)"
            elif c in ("h", "help"):
                reply = "Commands: f b l r cw ccw [pct] | v vx vy wz | x | m n pct | t | enc | zero"
            else:
                reply = "OK: (sim)"
            self.out.append(reply)

    def _step(self, now):
        dt = now - self.t_last
        self.t_last = now
        if dt <= 0:
            return
        if any(self.cmd) and now - self.t_cmd > self.timeout_s:
            self.cmd = (0.0, 0.0, 0.0); self.tgt = [0.0] * 4
            self.out.append("Timeout: stopped (send a command again, or 'timeout 0')")
        goal = mix(*self.cmd)
        step = self.accel * dt
        for i in range(4):
            self.tgt[i] += max(-step, min(step, goal[i] - self.tgt[i]))
            self.counts[i] += self.tgt[i] * self.maxcps * dt * (1 + random.gauss(0, 0.01))
        fl, fr, rl, rr = (t * self.kin.v_max for t in self.tgt)
        vx = (fl + fr + rl + rr) / 4
        vy = (-fl + fr + rl - rr) / 4
        wz = (-fl + fr - rl + rr) / (4 * self.kin.k)
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.th += wz * dt
        self.wz = wz

    def readline(self):
        time.sleep(0.005)
        with self.lock:
            now = time.time()
            self._step(now)
            if self.odom_hz and now - self.t_odom >= 1.0 / self.odom_hz:
                self.t_odom = now
                self.out.append("O,%d,%d,%d,%d,%d,%.2f,%.2f" % (
                    self.ms(), *(int(c) for c in self.counts),
                    math.degrees(self.th), math.degrees(self.wz)))
            if self.out:
                return (self.out.pop(0) + "\n").encode()
        return b""

    def pose(self):
        with self.lock:
            return self.x, self.y, self.th


def ray_to_box(x, y, dx, dy, box):
    """Distance along (dx, dy) from outside to an axis-aligned box, or inf (slab method)."""
    tmin, tmax = 0.0, float("inf")
    for p, d, lo, hi in ((x, dx, box[0], box[1]), (y, dy, box[2], box[3])):
        if abs(d) < 1e-9:
            if p < lo or p > hi:
                return float("inf")
            continue
        t1, t2 = (lo - p) / d, (hi - p) / d
        tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    return tmin if tmin <= tmax and tmin > 0 else float("inf")


def ray_to_room(x, y, ang):
    """Distance from (x, y) along direction ang to the room's walls or a box (m)."""
    x0, x1, y0, y1 = ROOM
    dx, dy = math.cos(ang), math.sin(ang)
    best = float("inf")
    for wall, d, p0 in ((x0, dx, x), (x1, dx, x)):
        if abs(d) > 1e-9:
            t = (wall - p0) / d
            if t > 0:
                best = min(best, t)
    for wall, d, p0 in ((y0, dy, y), (y1, dy, y)):
        if abs(d) > 1e-9:
            t = (wall - p0) / d
            if t > 0:
                best = min(best, t)
    for box in BOXES:
        best = min(best, ray_to_box(x, y, dx, dy, box))
    return best


class FakeUno:
    def __init__(self, esp, max_cm=300.0):
        self.esp = esp
        self.max_cm = max_cm
        self.out = ["UNO R4 sensors ready"]
        self.stream_hz = 10
        self.t_u = self.t_a = 0.0
        self.t0 = time.time()

    def reset_input_buffer(self):
        self.out.clear()

    def close(self):
        pass

    def write(self, data):
        for line in data.decode().splitlines():
            p = line.strip().lower().split()
            if not p:
                continue
            if p[0] == "stream" and len(p) > 1:
                self.stream_hz = int(p[1]); self.out.append(f"OK: stream {self.stream_hz}")
            elif p[0] == "look" and len(p) == 3:
                pan = max(30, min(150, float(p[1]))); tilt = max(60, min(130, float(p[2])))
                self.out.append(f"OK: look {pan:.0f} {tilt:.0f}")
            elif p[0] in ("h", "help"):
                self.out.append("Output:   U,ms,front,right,back,left   A,ms,temp,hum,hPa,mqV,airIndex,state")

    def _sonar(self):
        x, y, th = self.esp.pose()
        vals = []
        for ang, face in ((0, HALF_LEN), (-math.pi / 2, HALF_WID), (math.pi, HALF_LEN), (math.pi / 2, HALF_WID)):
            d = (ray_to_room(x, y, th + ang) - face) * 100 + random.gauss(0, 0.5)
            vals.append(-1 if d > self.max_cm or d < 2 else round(d, 1))
        return vals

    def readline(self):
        time.sleep(0.01)
        now = time.time()
        ms = int((now - self.t0) * 1000)
        if self.stream_hz and now - self.t_u >= max(1.0 / self.stream_hz, 0.14):
            self.t_u = now
            self.out.append("U,%d,%s" % (ms, ",".join(str(v) for v in self._sonar())))
        if self.stream_hz and now - self.t_a >= 1.0:
            self.t_a = now
            self.out.append(f"A,{ms},24.5,55.0,1009.8,0.82,1.05,R")
        if self.out:
            return (self.out.pop(0) + "\n").encode()
        return b""
