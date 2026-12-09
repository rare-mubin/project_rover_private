"""Ultrasonic obstacle safety for the ROS bridge. Plain Python (no ROS).

Same filters and distances as jetson/jetson_keyboard_drive.py, applied to a
combined command (vx, vy, wz in percent) instead of single keys:
  - front sensor guards +vx, back -vx, left +vy, right -vy; rotation is never limited
  - inside slow_cm the guarded part slows smoothly; below stop_cm it is cut to 0
    (a sudden obstacle confirmed by 2 of 3 readings also cuts it at once)
  - forward/backward need side_cm clearance left and right: if a side gets too
    close while driving, vx brakes gently over BRAKE_S; from standstill it is refused
  - a speed limit that the sensors lowered may rise again by at most SPEEDUP_PCT_S
  - no sensor data for SENSOR_STALE_S: no translation (rotation still allowed)
"""
import collections
import math
import threading
import time

SENSOR_STALE_S = 0.6
MIN_SLOW_PCT = 8.0        # crawl speed near the obstacle, so it still reaches the stop line
FAST_N = 3                # readings in the stop filter (2 of 3 must agree)
SMOOTH_N = 5              # readings in the slow-down filter
MAX_STEP_CM = 25.0        # largest believable change per reading for the smooth value
HOLD_S = 0.6              # a missed echo within this time of a real reading keeps that reading
SPEEDUP_PCT_S = 30.0      # a sensor-lowered speed may rise at most this many % per second
BRAKE_S = 1.0             # gentle side stop: from the current speed to zero

SONAR_ORDER = ("front", "right", "back", "left")   # order in the UNO's U,... line


class Sonar:
    """Ultrasonic distances, filtered against spikes and dropped echoes (as in the teleop script).

    fast(name)   median of the last 3 readings: for the stop decision
    get()        median of the last 5, limited to MAX_STEP_CM change per reading: for slowing
    """
    FAR = 999.0

    def __init__(self):
        self.lock = threading.Lock()
        self.hist = {n: collections.deque(maxlen=SMOOTH_N) for n in SONAR_ORDER}
        self.smooth = {n: None for n in SONAR_ORDER}
        self.last_t = {n: 0.0 for n in SONAR_ORDER}
        self.stamp = 0.0

    @staticmethod
    def _median(vals):
        s = sorted(vals)
        return s[len(s) // 2]

    def update(self, values, now=None):
        now = time.time() if now is None else now
        with self.lock:
            for name, v in zip(SONAR_ORDER, values):
                if v < 0:                                     # no echo
                    held = self.smooth[name]
                    if held is not None and now - self.last_t[name] < HOLD_S:
                        v = held
                    else:
                        v = self.FAR
                else:
                    self.last_t[name] = now
                h = self.hist[name]
                h.append(v)
                m = self._median(h)
                prev = self.smooth[name]
                if prev is not None and m < self.FAR and prev < self.FAR:
                    m = max(prev - MAX_STEP_CM, min(prev + MAX_STEP_CM, m))
                self.smooth[name] = m
            self.stamp = now

    def get(self):
        with self.lock:
            out = {n: (None if (v is None or v >= self.FAR) else v) for n, v in self.smooth.items()}
            return out, self.stamp

    def fast(self, name):
        with self.lock:
            h = list(self.hist[name])[-FAST_N:]
            if len(h) < FAST_N:
                return None
            m = self._median(h)
            return None if m >= self.FAR else m


class SafetyGate:
    def __init__(self, sonar, stop_cm=40.0, slow_cm=80.0, side_cm=25.0, enabled=True):
        if slow_cm <= stop_cm:
            raise ValueError("slow_cm must be larger than stop_cm")
        self.sonar = sonar
        self.stop_cm, self.slow_cm, self.side_cm = stop_cm, slow_cm, side_cm
        self.enabled = enabled
        self.scale = {n: 1.0 for n in SONAR_ORDER}    # speed factor each direction may use now
        self.side_scale = 1.0
        self.prev_out = (0.0, 0.0, 0.0)
        self.last_t = None

    def _limit(self, c, name, dt, notes):
        """Limit one command part c (percent) by the sensor that guards its direction.
        Returns (new value, True if it was cut to 0 by a stop)."""
        dist, _ = self.sonar.get()
        d = dist[name]
        f = 1.0 if (d is None or d >= self.slow_cm) else \
            max(0.0, (d - self.stop_cm) / (self.slow_cm - self.stop_cm))
        d_fast = self.sonar.fast(name)
        if d_fast is not None and d_fast < self.stop_cm:
            self.scale[name] = 0.0
            if c:
                notes.append(f"stop: {name} {d_fast:.0f} cm")
            return 0.0, bool(c)
        mag = abs(c)
        if mag == 0:
            self.scale[name] = f                      # not moving this way: no rate limit needed
            return 0.0, False
        rise = SPEEDUP_PCT_S * dt / max(mag, 1.0)     # same %/s rise as the teleop script
        self.scale[name] = min(f, self.scale[name] + rise)
        if self.scale[name] >= 1.0:
            return c, False
        out = min(mag, max(MIN_SLOW_PCT, mag * self.scale[name]))
        notes.append(f"slow: {name} {'--' if d is None else f'{d:.0f}'} cm")
        return math.copysign(out, c), False

    def apply(self, vx, vy, wz, now=None):
        """Returns (vx, vy, wz, note, hard_stop). hard_stop = a moving part was just cut to 0
        by an obstacle: the caller should send 'x' so the ESP32 stops without its ramp."""
        now = time.time() if now is None else now
        dt = 0.0 if self.last_t is None else min(0.5, max(0.0, now - self.last_t))
        self.last_t = now
        if not self.enabled:
            self.prev_out = (vx, vy, wz)
            return vx, vy, wz, "", False

        _, stamp = self.sonar.get()
        if now - stamp > SENSOR_STALE_S:
            moving = any(abs(p) > 0 for p in self.prev_out[:2])
            note = "no sensor data" if (vx or vy) else ""
            self.prev_out = (0.0, 0.0, wz)
            return 0.0, 0.0, wz, note, moving

        notes = []
        hard = False
        if vx:
            vx, h = self._limit(vx, "front" if vx > 0 else "back", dt, notes)
            hard |= h and self.prev_out[0] != 0
        if vy:
            vy, h = self._limit(vy, "left" if vy > 0 else "right", dt, notes)
            hard |= h and self.prev_out[1] != 0
        for name in SONAR_ORDER:                          # keep the unused directions current
            guarded = (vx > 0 and name == "front") or (vx < 0 and name == "back") or \
                      (vy > 0 and name == "left") or (vy < 0 and name == "right")
            if not guarded:
                self._limit(0.0, name, dt, [])

        # side clearance for forward/backward
        close = [f"{n} {d:.0f} cm" for n in ("left", "right")
                 if (d := self.sonar.fast(n)) is not None and d < self.side_cm]
        if close:
            if vx and self.prev_out[0]:
                self.side_scale = max(0.0, self.side_scale - dt / BRAKE_S)   # gentle stop
            else:
                self.side_scale = 0.0                                         # refuse from standstill
            if vx:
                notes.append("side: " + ", ".join(close))
        else:
            self.side_scale = 1.0
        vx *= self.side_scale

        self.prev_out = (vx, vy, wz)
        return vx, vy, wz, "; ".join(notes), hard
