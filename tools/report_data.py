#!/usr/bin/env python3
"""Turn the rover's logs into the numbers and CSV files the report needs.
Standard library only. Run on the Jetson or a laptop.

  PID step response (Fig. 5) from a serial log of the ESP32 with `stream` on:
      python3 report_data.py pid esp32_log.txt            -> data/pid_step.csv + rise time / overshoot
      (log it with e.g.  `stream 20`, then `f 40`, then `x`, while saving the
       serial output to a file; only the D,... lines are used)

  Navigation runs (Table IV b) from ~/rover_logs/nav_*.csv:
      python3 report_data.py nav ~/rover_logs/nav_*.csv

  Air test (Fig. 7) from ~/rover_logs/air_*.csv:
      python3 report_data.py air ~/rover_logs/air_20261216_1530.csv [start_s end_s]
                                                       -> data/air_test.csv + baseline / peak / rise time

  Repeated measurements (Tables II, III): mean and standard deviation
      python3 report_data.py stats 1.02 0.98 1.01 0.99 1.00

  Ultrasonic accuracy (Table III a) from a UNO log of serial_test.py:
      python3 report_data.py sonar sonar_50cm.txt

  Heading drift (Table II) from an ESP32 log with `stream` on:
      python3 report_data.py yaw drift_hold_off.txt

  False stops (Table III c) from a UNO log taken while the robot drives (see the guide)
      python3 report_data.py falsestops corridor.txt [stop_cm]

  Map lengths (Table IV a): pixel coordinates of two points on ~/maps/NAME.pgm
      python3 report_data.py mapdist ~/maps/NAME.yaml x1 y1 x2 y2

  Jetson power (Section IV-E) from  sudo tegrastats --interval 1000 --logfile power.txt
      python3 report_data.py power power.txt
"""
import csv
import math
import os
import statistics as st
import sys

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def strip_ts(line):
    """serial_test.py writes '<jetson time> <line>': return the board's line only."""
    line = line.strip()
    head, sep, tail = line.partition(" ")
    if sep and head.replace(".", "", 1).isdigit():
        return tail
    return line


def mean_std(v):
    return (st.mean(v), st.stdev(v) if len(v) > 1 else 0.0)


def pid(path):
    rows = []
    with open(path, errors="ignore") as f:
        for line in f:
            p = strip_ts(line).split(",")
            if len(p) >= 14 and p[0] == "D":
                try:
                    v = [float(x) for x in p[1:14]]
                except ValueError:
                    continue
                ms, w = v[0], v[1:13]
                rows.append((ms, [w[i * 3] for i in range(4)], [w[i * 3 + 1] for i in range(4)]))
    if not rows:
        sys.exit("no D lines found: turn on `stream` before the step command")
    # start at the first sample with a non-zero target (minus 0.2 s)
    i0 = next((i for i, r in enumerate(rows) if any(abs(t) > 1e-3 for t in r[1])), 0)
    t0 = rows[i0][0] - 200
    rows = [r for r in rows if r[0] >= t0]
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, "pid_step.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "target", "fl", "fr", "rl", "rr"])
        for ms, tgt, spd in rows:
            w.writerow([f"{(ms - t0) / 1000:.3f}", f"{100 * tgt[0]:.2f}"] + [f"{100 * s:.2f}" for s in spd])
    print(f"wrote {out} ({len(rows)} samples). Speeds are in % of top speed (3158 counts/s).")
    # final target = the largest |target| reached by wheel 1 (the ramp ends there)
    final = max((r[1][0] for r in rows), key=abs)
    if abs(final) < 1e-3:
        return
    print(f"step target {100 * final:.0f} %   (note: the firmware ramps the target with `accel`)")
    print("wheel  rise 10-90% (ms)  overshoot (%)  steady-state error (%)")
    for k, name in enumerate(["FL", "FR", "RL", "RR"]):
        s = [(r[0] - t0, r[2][k] / final) for r in rows]
        t10 = next((t for t, y in s if y >= 0.1), None)
        t90 = next((t for t, y in s if y >= 0.9), None)
        peak = max(y for _, y in s)
        # the last second while the target is still on (not after the stop command)
        t_end = max(r[0] - t0 for r in rows if abs(r[1][0] - final) < 1e-3)
        tail = [y for t, y in s if t_end - 1000 <= t <= t_end]
        sse = 100 * (1 - st.mean(tail)) if tail else float("nan")
        rise = f"{t90 - t10:.0f}" if t10 is not None and t90 is not None else "--"
        print(f"{name:5}  {rise:>16}  {100 * max(0.0, peak - 1):13.1f}  {sse:22.1f}")


def nav(paths):
    runs = []
    for p in paths:
        with open(p, newline="") as f:
            runs += list(csv.DictReader(f))
    if not runs:
        sys.exit("no runs in the files")
    ok = [r for r in runs if r["result"] == "arrived"]
    print(f"runs: {len(runs)}   arrived: {len(ok)}   " +
          "   ".join(f"{k}: {sum(r['result'] == k for r in runs)}" for k in sorted({r['result'] for r in runs}) if k != "arrived"))

    def col(key, rs):
        return [float(r[key]) for r in rs if r.get(key) not in ("", None)]
    for key, label, scale, unit in (("duration_s", "time to goal", 1, "s"), ("position_error_m", "position error", 100, "cm"),
                                    ("heading_error_deg", "heading error", 1, "deg"), ("recoveries", "recoveries", 1, "")):
        v = [x * scale for x in col(key, ok)]
        if v:
            m, s = mean_std(v)
            print(f"{label:15} (arrived runs, n={len(v)}): {m:.1f} +/- {s:.1f} {unit}   min {min(v):.1f}  max {max(v):.1f}")
    print("per target:")
    for tg in sorted({r["target"] for r in runs}):
        rs = [r for r in runs if r["target"] == tg]
        print(f"  {tg:12} {sum(r['result'] == 'arrived' for r in rs)}/{len(rs)} arrived")


def air(path, start=None, end=None):
    with open(path, newline="") as f:
        rows = [r for r in csv.DictReader(f) if r.get("air_index") not in ("", None)]
    pts = [(float(r["time_s"]), float(r["air_index"])) for r in rows]
    pts = [(t, v) for t, v in pts if v >= 0]
    if not pts:
        sys.exit("no air samples")
    t0 = pts[0][0]
    pts = [(t - t0, v) for t, v in pts]
    if start is not None:
        pts = [(t, v) for t, v in pts if start <= t <= end]
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, "air_test.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "index"])
        for t, v in pts:
            w.writerow([f"{t - pts[0][0]:.1f}", f"{v:.3f}"])
    first = [v for t, v in pts if t - pts[0][0] < 20]
    base = st.mean(first) if first else pts[0][1]
    tp, vp = max(pts, key=lambda p: p[1])
    print(f"wrote {out} ({len(pts)} samples)")
    print(f"baseline (first 20 s): {base:.2f}   peak: {vp:.2f} at {tp - pts[0][0]:.0f} s")
    lo, hi = base + 0.1 * (vp - base), base + 0.9 * (vp - base)
    t10 = next((t for t, v in pts if v >= lo), None)
    t90 = next((t for t, v in pts if v >= hi), None)
    if t10 is not None and t90 is not None:
        print(f"rise time 10-90 %: {t90 - t10:.0f} s")
    after = [(t, v) for t, v in pts if t > tp]
    back = next((t for t, v in after if v <= base + 0.1 * (vp - base)), None)
    print("recovery to within 10 % of baseline: " + (f"{back - tp:.0f} s after the peak" if back else "not within the log"))


def stats(vals):
    v = [float(x) for x in vals]
    m, s = mean_std(v)
    print(f"n={len(v)}  mean={m:.4g}  std={s:.3g}  min={min(v):.4g}  max={max(v):.4g}")


def sonar(path):
    """U,<ms>,<front>,<right>,<back>,<left> lines -> mean/std per sensor (-1 = no echo)."""
    names = ["front", "right", "back", "left"]
    vals = {n: [] for n in names}
    missed = {n: 0 for n in names}
    with open(path, errors="ignore") as f:
        for line in f:
            p = strip_ts(line).split(",")
            if len(p) == 6 and p[0] == "U":
                for n, x in zip(names, p[2:]):
                    try:
                        v = float(x)
                    except ValueError:
                        continue
                    if v < 0:
                        missed[n] += 1
                    else:
                        vals[n].append(v)
    print("sensor  readings  mean (cm)  std (cm)  min   max   no-echo")
    for n in names:
        v = vals[n]
        if v:
            m, s = mean_std(v)
            print(f"{n:6}  {len(v):8}  {m:9.1f}  {s:8.2f}  {min(v):4.0f}  {max(v):4.0f}  {missed[n]:7}")
        else:
            print(f"{n:6}  no readings ({missed[n]} without echo)")


def yaw(path):
    """D lines (last column = yaw in degrees): yaw change from the first to the last sample."""
    ys = []
    with open(path, errors="ignore") as f:
        for line in f:
            p = strip_ts(line).split(",")
            if len(p) >= 15 and p[0] == "D":
                try:
                    ys.append(float(p[-1]))
                except ValueError:
                    pass
    if len(ys) < 2:
        sys.exit("no D lines with yaw: turn on `stream` in the test")
    print(f"samples {len(ys)}   yaw start {ys[0]:.1f} deg   end {ys[-1]:.1f} deg   "
          f"change {ys[-1] - ys[0]:+.1f} deg   largest deviation {max(abs(y - ys[0]) for y in ys):.1f} deg")


def power(path):
    """sudo tegrastats --interval 1000 --logfile power.txt  ->  VDD_IN mean/max (whole board)."""
    import re
    mw = []
    with open(path, errors="ignore") as f:
        for line in f:
            m = re.search(r"VDD_IN (\d+)mW", line)
            if m:
                mw.append(int(m.group(1)))
    if not mw:
        sys.exit("no VDD_IN values in the file")
    m, s = mean_std(mw)
    print(f"samples {len(mw)}   VDD_IN mean {m / 1000:.2f} W  (std {s / 1000:.2f})   max {max(mw) / 1000:.2f} W")


def falsestops(path, stop_cm=40.0):
    """Raw U lines from the UNO (serial_test.py uno ...), recorded while the robot drives.
    For each sensor: readings, missed echoes, mean/std, and how often the stop line would be
    crossed with the raw readings and with the bridge's stop filter (median of 3).
    -1 = no echo (nothing within ~4 m), which never counts as a stop."""
    names = ["front", "right", "back", "left"]
    raw = {n: [] for n in names}
    with open(path, errors="ignore") as f:
        for line in f:
            p = strip_ts(line).split(",")
            if len(p) == 6 and p[0] == "U":
                for n, x in zip(names, p[2:]):
                    try:
                        v = float(x)
                    except ValueError:
                        continue
                    raw[n].append(None if v < 0 else v)
    if not raw["front"]:
        sys.exit("no U lines found (log the UNO with serial_test.py)")

    def events(vals):
        n, below = 0, False
        for v in vals:
            now = v is not None and v < stop_cm
            if now and not below:
                n += 1
            below = now
        return n

    def median3(vals):
        out, win = [], []
        for v in vals:
            if v is not None:
                win = (win + [v])[-3:]
            out.append(sorted(win)[1] if len(win) == 3 else None)
        return out
    print(f"{len(raw['front'])} readings per sensor (~{len(raw['front']) / 9.6:.0f} s); stop line {stop_cm:.0f} cm")
    print("sensor  echoes  no-echo  mean (cm)  std (cm)  min-max (cm)   stops raw  stops median-3")
    for n in names:
        v = [x for x in raw[n] if x is not None]
        if v:
            m, s = mean_std(v)
            stats_txt = f"{m:9.1f}  {s:8.2f}  {min(v):5.1f}-{max(v):5.1f}"
        else:
            stats_txt = f"{'--':>9}  {'--':>8}  {'--':>11}"
        print(f"{n:6}  {len(v):6}  {len(raw[n]) - len(v):7}  {stats_txt}   {events(raw[n]):9}  {events(median3(raw[n])):14}")


def mapdist(yaml_path, x1, y1, x2, y2):
    """Distance between two pixels of a saved map (pixel coordinates from an image viewer)."""
    res = None
    with open(yaml_path) as f:
        for line in f:
            if line.strip().startswith("resolution"):
                res = float(line.split(":")[1])
    if res is None:
        sys.exit("no resolution in the yaml file")
    d = math.hypot(x2 - x1, y2 - y1) * res
    print(f"{math.hypot(x2 - x1, y2 - y1):.1f} px x {res} m/px = {d:.3f} m")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    cmd, args = sys.argv[1], sys.argv[2:]
    if cmd == "pid":
        pid(args[0])
    elif cmd == "nav":
        nav(args)
    elif cmd == "air":
        air(args[0], *(float(a) for a in args[1:3])) if len(args) >= 3 else air(args[0])
    elif cmd == "stats":
        stats(args)
    elif cmd == "sonar":
        sonar(args[0])
    elif cmd == "yaw":
        yaw(args[0])
    elif cmd == "power":
        power(args[0])
    elif cmd == "falsestops":
        falsestops(args[0], *(float(a) for a in args[1:2]))
    elif cmd == "mapdist":
        mapdist(args[0], *(float(a) for a in args[1:5]))
    else:
        sys.exit(__doc__)
