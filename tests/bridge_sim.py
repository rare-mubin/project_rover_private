#!/usr/bin/env python3
"""Offline tests of the ROS bridge's logic: kinematics, odometry and ultrasonic safety.
No ROS and no hardware needed.

    python3 tests/bridge_sim.py          # all tests
    python3 tests/bridge_sim.py safety   # only the tests whose name contains 'safety'
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2", "rover_bridge"))
from rover_bridge.kinematics import Kinematics, Odometry, mix, limit_pct   # noqa: E402
from rover_bridge.safety import Sonar, SafetyGate, SENSOR_STALE_S          # noqa: E402
from rover_bridge.fake_boards import FakeEsp32                              # noqa: E402

KIN = Kinematics()                     # cpr 1496, maxcps 3158, r 0.034, lx 0.0575, ly 0.105
FAILS = []


def check(name, ok, detail=""):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}")
    if not ok:
        FAILS.append(name)


# ------------------------------------------------------------------ kinematics
def test_kinematics():
    print("kinematics")
    check("top speed ~0.45 m/s", abs(KIN.v_max - 0.451) < 0.002, f"{KIN.v_max:.4f} m/s")
    vx, vy, wz = KIN.twist_to_pct(0.2, -0.1, 0.5)
    back = KIN.pct_to_twist(vx, vy, wz)
    check("twist -> % -> twist", all(abs(a - b) < 1e-9 for a, b in zip(back, (0.2, -0.1, 0.5))),
          f"0.2 m/s = {vx:.1f} %, 0.5 rad/s = {wz:.1f} %")
    # wheel speeds from the firmware mix must give back the same body velocity
    for cmd in ((0.4, 0, 0), (0, 0.4, 0), (0, 0, 0.4), (0.3, -0.2, 0.1)):
        w = mix(*cmd)
        dt = 0.02
        d_counts = [f * 3158.0 * dt for f in w]
        got = KIN.counts_to_twist(d_counts, dt)
        want = KIN.pct_to_twist(*(c * 100 for c in cmd))
        check(f"mix -> odometry {cmd}", all(abs(a - b) < 1e-6 for a, b in zip(got, want)))
    check("limit keeps direction", limit_pct(120, 60, 0, 60) == (60, 30, 0))


# ------------------------------------------------------------------ odometry with the fake robot
def drive(esp, odom, cmd, secs):
    t_end = time.time() + secs
    t_send = 0.0
    while time.time() < t_end:
        if cmd and time.time() - t_send >= 0.1:        # resend at 10 Hz, like the bridge
            esp.write(f"v {cmd[0]} {cmd[1]} {cmd[2]}\n".encode())
            t_send = time.time()
        line = esp.readline().decode().strip()
        if line.startswith("O,"):
            p = line.split(",")
            odom.update(int(p[1]), [int(v) for v in p[2:6]], float(p[6]), float(p[7]))


def test_odometry():
    print("odometry (fake robot, real time, ~8 s)")
    for use_imu in (True, False):
        esp = FakeEsp32(KIN)
        esp.write(b"odom 50\n")
        odom = Odometry(KIN, use_imu=use_imu)
        drive(esp, odom, (40, 0, 0), 1.5)     # forward
        drive(esp, odom, (0, 40, 0), 1.0)     # strafe left
        drive(esp, odom, (0, 0, 30), 1.0)     # turn left
        esp.write(b"x\n")
        drive(esp, odom, None, 0.6)
        x, y, th = esp.pose()
        err = math.hypot(odom.x - x, odom.y - y)
        dth = math.degrees(abs(odom.th - th))
        check(f"pose matches ({'IMU' if use_imu else 'wheel'} heading)", err < 0.03 and dth < 2,
              f"true ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg), odom ({odom.x:.2f}, {odom.y:.2f}, "
              f"{math.degrees(odom.th):.0f} deg), error {err * 100:.1f} cm")

    odom = Odometry(KIN)
    odom.update(1000, [0, 0, 0, 0], 10.0, 0)
    odom.update(1020, [60, 60, 60, 60], 10.0, 0)
    x1 = odom.x
    odom.update(1040, [5060, 5060, 5060, 5060], 10.0, 0)   # counts read 5000 more: a jump, not motion
    odom.update(1060, [0, 0, 0, 0], 10.0, 0)          # 'zero' command: jump back to 0, not motion
    odom.update(500, [0, 0, 0, 0], 0.0, 0)            # ESP32 restart: clock and yaw restart
    odom.update(520, [60, 60, 60, 60], 0.0, 0)
    check("count jump and restart are not motion", odom.restarts == 3 and abs(odom.th) < 1e-9
          and abs(odom.x - 2 * x1) < 1e-9, f"x {odom.x * 100:.1f} cm after 2 real steps of {x1 * 100:.1f} cm")


# ------------------------------------------------------------------ safety
def run_gate(gate, cmd, readings, dt=0.14):
    """Feed U readings (front, right, back, left) and apply cmd after each; returns outputs."""
    t = 1000.0
    out = []
    for vals in readings:
        t += dt
        gate.sonar.update(vals, now=t)
        out.append(gate.apply(*cmd, now=t))
    return out


def test_safety():
    print("safety")
    far = [-1, -1, -1, -1]

    g = SafetyGate(Sonar())
    step = 3.0                      # cm per reading = ~21 cm/s, about 40-50 % speed
    o = run_gate(g, (40, 0, 0), [[200 - step * i, -1, -1, -1] for i in range(60)])
    speeds = [r[0] for r in o]
    first_slow = 200 - step * next(i for i, s in enumerate(speeds) if s < 40)
    stop_i = next(i for i, s in enumerate(speeds) if s == 0)
    at_stop = 200 - step * stop_i
    # the slow filter (median of 5) lags ~2 readings, the stop filter (median of 3) ~1 reading
    check("approach: slows from ~80 cm, stops at ~40 cm",
          80 - 3 * step <= first_slow <= 80 and 40 - 2 * step <= at_stop < 40 and o[stop_i][4],
          f"slowing starts at {first_slow:.0f} cm, stop at {at_stop:.0f} cm, hard stop {o[stop_i][4]}")

    g = SafetyGate(Sonar())
    readings = [[15 if i % 9 == 0 else (-1 if i % 7 == 0 else 150), -1, -1, -1] for i in range(1, 60)]
    o = run_gate(g, (40, 0, 0), readings)
    check("spikes: single false readings never stop or slow", min(r[0] for r in o) == 40)

    g = SafetyGate(Sonar())
    o = run_gate(g, (40, 0, 0), [[55 if i % 3 else -1, -1, -1, -1] for i in range(1, 40)])
    sp = [r[0] for r in o[10:]]
    check("dropout at 55 cm: steady slow speed", max(sp) - min(sp) < 0.5 and max(sp) < 20,
          f"{min(sp):.1f}-{max(sp):.1f} %")

    g = SafetyGate(Sonar())
    o = run_gate(g, (40, 0, 0), [[55, -1, -1, -1]] * 10 + [far] * 30)
    sp = [r[0] for r in o]
    rises = [b - a for a, b in zip(sp[14:], sp[15:]) if b > a]
    check("obstacle leaves: speed rises gently (<= 30 %/s)", sp[-1] == 40 and max(rises) <= 30 * 0.14 + 1e-6,
          f"from {sp[9]:.1f} % back to {sp[-1]:.0f} % in steps of <= {max(rises):.1f}")

    g = SafetyGate(Sonar())
    o = run_gate(g, (40, 0, 0), [[150, -1, -1, 60]] * 10 + [[150, -1, -1, 20]] * 20)
    sp = [r[0] for r in o]
    zero_at = next(i for i, s in enumerate(sp) if s == 0)
    check("side wall: gentle stop over ~1 s, then refused", 12 <= zero_at <= 19 and sp[11] > 0
          and all(s == 0 for s in sp[zero_at:]) and "side" in o[-1][3],
          f"{(zero_at - 10) * 0.14:.2f} s to stop; note '{o[-1][3]}'")
    o = run_gate(g, (0, 0, 40), [[150, -1, -1, 20]] * 3)
    check("rotation always allowed", o[-1][2] == 40)
    o = run_gate(g, (0, -30, 0), [[150, -1, -1, 20]] * 3)
    check("strafe away from the side wall allowed", o[-1][1] == -30)

    g = SafetyGate(Sonar())
    run_gate(g, (40, 0, 0), [far] * 5)
    out = g.apply(40, 20, 10, now=1000 + 5 * 0.14 + SENSOR_STALE_S + 0.1)
    check("stale sensor data: no translation, rotation ok", out[:3] == (0, 0, 10) and out[4],
          f"note '{out[3]}'")

    g = SafetyGate(Sonar())
    o = run_gate(g, (-40, 30, 0), [[150, 150, 30, 150]] * 5)
    check("back obstacle blocks only backward", o[-1][0] == 0 and o[-1][1] == 30)

    g = SafetyGate(Sonar(), enabled=False)
    o = run_gate(g, (40, 0, 0), [[10, 10, 10, 10]] * 3)
    check("use_sensors off: passes through", o[-1][0] == 40)


if __name__ == "__main__":
    want = sys.argv[1] if len(sys.argv) > 1 else ""
    for name, fn in list(globals().items()):
        if name.startswith("test_") and want in name:
            fn()
    print(f"\n{'ALL PASSED' if not FAILS else 'FAILED: ' + ', '.join(FAILS)}")
    sys.exit(1 if FAILS else 0)
