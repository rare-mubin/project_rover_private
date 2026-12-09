"""Mecanum kinematics and wheel odometry. Plain Python (no ROS), so it can be tested offline.

Wheel order everywhere: FL, FR, RL, RR (motor numbers 1-4 on the ESP32).
Body frame (ROS convention): x forward, y left, z up; wz + = counter-clockwise.
The firmware's mix is  FL = vx - vy - wz,  FR = vx + vy + wz,  RL = vx + vy - wz,  RR = vx - vy + wz.
"""
import math


class Kinematics:
    def __init__(self, cpr=1496.0, maxcps=3158.0, wheel_radius=0.034, lx=0.0575, ly=0.105):
        self.cpr = cpr                  # encoder counts per wheel turn
        self.r = wheel_radius           # m
        self.k = lx + ly                # half wheelbase + half track, m
        self.v_max = maxcps / cpr * 2.0 * math.pi * wheel_radius   # m/s at 100 %

    # ---- commands: m/s, rad/s  <->  firmware percent
    def twist_to_pct(self, vx, vy, wz):
        s = 100.0 / self.v_max
        return vx * s, vy * s, wz * self.k * s

    def pct_to_twist(self, vx_pct, vy_pct, wz_pct):
        s = self.v_max / 100.0
        return vx_pct * s, vy_pct * s, wz_pct * s / self.k

    # ---- odometry: encoder count changes -> body velocity
    def counts_to_twist(self, d_counts, dt):
        m = 2.0 * math.pi * self.r / self.cpr / dt         # counts -> m/s at the wheel rim
        fl, fr, rl, rr = (c * m for c in d_counts)
        vx = (fl + fr + rl + rr) / 4.0
        vy = (-fl + fr + rl - rr) / 4.0
        wz = (-fl + fr - rl + rr) / (4.0 * self.k)
        return vx, vy, wz


def mix(vx, vy, wz):
    """Firmware mecanum mix (fractions -1..1), scaled down together if any wheel exceeds 1."""
    w = [vx - vy - wz, vx + vy + wz, vx + vy - wz, vx - vy + wz]
    m = max(1.0, *(abs(x) for x in w))
    return [x / m for x in w]


def limit_pct(vx, vy, wz, max_pct):
    """Scale a percent command down (keeping its direction) so no part exceeds max_pct."""
    m = max(abs(vx), abs(vy), abs(wz))
    if m <= max_pct or m == 0:
        return vx, vy, wz
    s = max_pct / m
    return vx * s, vy * s, wz * s


class Odometry:
    """Integrates the ESP32's O lines into a pose (x, y in m, th in rad) in the odom frame.

    Heading comes from the BNO055 yaw when use_imu is True (mecanum rollers slip when
    turning and strafing, so the IMU is more reliable), otherwise from the wheels.
    A board reset (time going backwards) or a count jump (the 'zero' command) restarts
    the count baseline without moving the pose.
    """

    def __init__(self, kin, maxcps=3158.0, use_imu=True):
        self.kin = kin
        self.maxcps = maxcps
        self.use_imu = use_imu
        self.x = self.y = self.th = 0.0
        self.vx = self.vy = self.wz = 0.0
        self.prev = None                # (ms, counts)
        self.yaw0 = None                # IMU yaw (deg) that corresponds to th = 0
        self.restarts = 0

    def _rebase(self, ms, counts, yaw_deg, yaw_restarted):
        self.prev = (ms, counts)
        if self.yaw0 is None or yaw_restarted:
            self.yaw0 = yaw_deg - math.degrees(self.th)    # keep the heading continuous
        self.vx = self.vy = self.wz = 0.0

    def update(self, ms, counts, yaw_deg, rate_dps):
        """Feed one O line. Returns True if the pose moved on (False on the first line or a restart)."""
        if self.prev is None:
            self._rebase(ms, counts, yaw_deg, True)
            return False
        pms, pcounts = self.prev
        dt = (ms - pms) / 1000.0
        if dt <= 0:                                  # ESP32 restarted: its clock and yaw start again
            self.restarts += 1
            self._rebase(ms, counts, yaw_deg, True)
            return False
        d = [c - p for c, p in zip(counts, pcounts)]
        max_step = 1.5 * self.maxcps * dt + 20
        if dt > 0.5 or any(abs(x) > max_step for x in d):   # gap in the data, or counts were cleared
            self.restarts += 1
            self._rebase(ms, counts, yaw_deg, False)
            return False
        self.prev = (ms, counts)

        vx, vy, wz = self.kin.counts_to_twist(d, dt)
        if self.use_imu:
            th_new = math.radians(yaw_deg - self.yaw0)
            wz = math.radians(rate_dps)
        else:
            th_new = self.th + wz * dt
        th_mid = 0.5 * (self.th + th_new)            # midpoint heading for this step
        c, s = math.cos(th_mid), math.sin(th_mid)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.th = th_new
        self.vx, self.vy, self.wz = vx, vy, wz
        return True
