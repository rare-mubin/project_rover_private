#!/usr/bin/env python3
"""Write a Nav2 map (.pgm + .yaml) of the simulation's fake room, for testing navigation
without hardware (the fake robot starts at the map origin). Use a test map folder, so the
real ~/maps (and its last_map) stays untouched:

    python3 tests/make_sim_map.py /tmp/simmaps/simroom
    ros2 launch rover_bridge rover.launch.py sim:=true map_dir:=/tmp/simmaps log_dir:=/tmp/simlogs
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2", "rover_bridge"))
from rover_bridge.fake_boards import ROOM, BOXES   # noqa: E402

RES = 0.05
base = sys.argv[1] if len(sys.argv) > 1 else "simroom"
x0, x1, y0, y1 = ROOM
mx0, my0 = x0 - 0.2, y0 - 0.2                       # margin around the walls
w, h = int(round((x1 - x0 + 0.4) / RES)), int(round((y1 - y0 + 0.4) / RES))


def cell(i, j):
    x, y = mx0 + (i + 0.5) * RES, my0 + (j + 0.5) * RES
    inside = x0 <= x <= x1 and y0 <= y <= y1
    near_wall = inside and min(x - x0, x1 - x, y - y0, y1 - y) < RES
    in_box = any(b[0] <= x <= b[1] and b[2] <= y <= b[3] for b in BOXES)
    if near_wall or in_box:
        return 0            # occupied
    return 254 if inside else 205


with open(base + ".pgm", "wb") as f:
    f.write(f"P5\n{w} {h}\n255\n".encode())
    for j in range(h - 1, -1, -1):                  # top row = largest y
        f.write(bytes(cell(i, j) for i in range(w)))
with open(base + ".yaml", "w") as f:
    f.write(f"image: {os.path.basename(base)}.pgm\nmode: trinary\nresolution: {RES}\n"
            f"origin: [{mx0}, {my0}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
print(f"wrote {base}.pgm/.yaml ({w} x {h} cells)")
