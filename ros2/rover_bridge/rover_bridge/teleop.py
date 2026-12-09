#!/usr/bin/env python3
"""Keyboard driving over ROS (/cmd_vel). Start the bridge, mapping or navigation launch first.

    ros2 run rover_bridge teleop              keys of jetson_keyboard_drive.py (w/s a/d q/e)
    ros2 run rover_bridge twist_keyboard      keys of teleop_twist_keyboard (u i o / j k l / m , .)

Options (add after the command):
    --ros-args -p hold:=true                  drive only while a key is held down
    --ros-args -p speed:=30.0 -p turn:=30.0   start speeds in %

Speeds are percent of top wheel speed (100 % = 0.45 m/s). The bridge limits every command
to its own cap (parameter max_pct: 60 % bridge.launch, 40 % mapping, 50 % navigation): this
program reads that cap from the bridge, shows it, and never lets the speed go above it.
The bridge's ultrasonic safety may still slow or stop the robot: the reason is shown.

This replaces the stock teleop_twist_keyboard, which (1) re-sends the last move when a speed
key is pressed, so the wheels turn when you only change the speed, (2) prints a new line for
every change, and (3) has no upper limit (speeds above the bridge cap do nothing).
"""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Range
from std_msgs.msg import String

from rover_bridge.kinematics import Kinematics

STEP = 10.0          # % per speed key press
MIN_PCT = 10.0
HOLD_S = 0.6         # hold mode: stop this long after the last key repeat (the first repeat
                     # comes ~0.5 s after the press, then ~30 per second)
BRIDGE = "rover_bridge"

# ---- layout "wasd": the same keys as jetson_keyboard_drive.py (letters in either case)
WASD_MOVES = {   # key -> (vx, vy, wz) direction, label
    "w": ((1, 0, 0), "FORWARD"),
    "s": ((-1, 0, 0), "BACKWARD"),
    "a": ((0, 1, 0), "STRAFE LEFT"),
    "d": ((0, -1, 0), "STRAFE RIGHT"),
    "q": ((0, 0, 1), "ROTATE LEFT"),
    "e": ((0, 0, -1), "ROTATE RIGHT"),
}
WASD_SPEED = {"+": (1, 1), "=": (1, 1), "-": (-1, -1), "_": (-1, -1)}   # key -> (drive, turn) steps
WASD_STOP = " "
WASD_HELP = """
  ==========================================
     ROVER KEYBOARD DRIVE   (w s a d layout)
  ==========================================

  MOVE

        q     w     e
        a     s     d

     w  /  s        forward  /  backward
     a  /  d        strafe left  /  right   (sideways)
     q  /  e        rotate left  /  right   (on the spot)

     space          stop

  SPEED

     +  /  -        faster  /  slower   (10 % per press)

  OTHER

     t              hold mode on / off
     ?              show this help again
     x  or  Ctrl+C  quit
"""

# ---- layout "twist": the keys of teleop_twist_keyboard (case matters: Shift = strafe)
TWIST_MOVES = {
    "i": ((1, 0, 0), "FORWARD"),       ",": ((-1, 0, 0), "BACKWARD"),
    "j": ((0, 0, 1), "ROTATE LEFT"),   "l": ((0, 0, -1), "ROTATE RIGHT"),
    "u": ((1, 0, 1), "FWD + LEFT"),    "o": ((1, 0, -1), "FWD + RIGHT"),
    "m": ((-1, 0, -1), "BACK + RIGHT"), ".": ((-1, 0, 1), "BACK + LEFT"),
    "I": ((1, 0, 0), "FORWARD"),       "<": ((-1, 0, 0), "BACKWARD"),
    "J": ((0, 1, 0), "STRAFE LEFT"),   "L": ((0, -1, 0), "STRAFE RIGHT"),
    "U": ((1, 1, 0), "DIAG FWD-LEFT"), "O": ((1, -1, 0), "DIAG FWD-RIGHT"),
    "M": ((-1, 1, 0), "DIAG BACK-LEFT"), ">": ((-1, -1, 0), "DIAG BACK-RIGHT"),
}
TWIST_SPEED = {"q": (1, 1), "z": (-1, -1), "w": (1, 0), "x": (-1, 0), "e": (0, 1), "c": (0, -1)}
TWIST_STOP = "k K"
TWIST_HELP = """
  ==========================================
     ROVER KEYBOARD DRIVE   (twist layout)
  ==========================================

  MOVE                          STRAFE  (hold Shift)

        u     i     o                 U     I     O
        j     k     l                 J     K     L
        m     ,     .                 M     <     >

     i  /  ,        forward  /  backward
     j  /  l        rotate left  /  right
     u  o  m  .     drive in a curve
     J  /  L        slide sideways left  /  right
     U  O  M  >     diagonal

     k  or  space   stop

  SPEED   (10 % per press)

     q  /  z        drive and turn   faster  /  slower
     w  /  x        drive only       faster  /  slower
     e  /  c        turn only        faster  /  slower

  OTHER

     t              hold mode on / off
     ?              show this help again
     Ctrl+C         quit
"""


def main(layout="wasd"):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C -> we send a stop first
    node = rclpy.create_node("teleop")
    moves, speed_keys, stop_keys, help_text = (
        (WASD_MOVES, WASD_SPEED, WASD_STOP, WASD_HELP) if layout == "wasd"
        else (TWIST_MOVES, TWIST_SPEED, TWIST_STOP, TWIST_HELP))
    quit_keys = "x\x03" if layout == "wasd" else "\x03"
    drive = float(node.declare_parameter("speed", 30.0).value)
    turn = float(node.declare_parameter("turn", 30.0).value)
    hold = bool(node.declare_parameter("hold", False).value)
    kin = Kinematics()
    pub = node.create_publisher(Twist, "cmd_vel", 10)

    safety = {"text": "", "t": 0.0}

    def on_safety(m):
        safety["text"], safety["t"] = m.data, time.time()
    node.create_subscription(String, "safety/status", on_safety, 10)

    # ultrasonic distances from the bridge (cm; None = nothing within range)
    sonar = {n: {"cm": None, "t": 0.0} for n in ("front", "right", "back", "left")}

    def on_range(m, name):
        far = m.range >= m.max_range - 0.01
        sonar[name] = {"cm": None if far else m.range * 100.0, "t": time.time()}
    for n in sonar:
        node.create_subscription(Range, f"ultrasonic/{n}", lambda m, n=n: on_range(m, n), 10)

    # the bridge's speed cap (its max_pct parameter), asked again every 2 s
    cap = {"pct": None, "asked": 0.0, "busy": False, "stop": None, "slow": None}
    cap_client = node.create_client(GetParameters, f"/{BRIDGE}/get_parameters")

    def ask_cap():
        if cap["busy"] or not cap_client.service_is_ready():
            if not cap_client.service_is_ready():
                cap["pct"] = None
            return
        cap["busy"] = True

        def done(f):
            cap["busy"] = False
            try:
                v = [x.double_value for x in f.result().values]
                cap["pct"], cap["stop"], cap["slow"] = v[0] or None, v[1] or None, v[2] or None
            except Exception:              # noqa: BLE001
                cap["pct"] = None
        cap_client.call_async(GetParameters.Request(names=["max_pct", "stop_cm", "slow_cm"])
                              ).add_done_callback(done)

    def limit():
        return cap["pct"] if cap["pct"] else 100.0

    def clamp(v):
        return min(limit(), max(MIN_PCT, v))

    drive, turn = clamp(drive), clamp(turn)
    st = {"dir": None, "label": "STOPPED", "last_key": 0.0, "active": False}

    def publish(force_stop=False):
        """Send the current move. While stopped, stay silent: Nav2 (or another program) may be
        driving on the same /cmd_vel, and a stream of zeros would fight it (stop-go-stop).
        Only the first stop after a move, or the stop key itself, sends one zero."""
        t = Twist()
        if st["dir"]:
            dx, dy, dz = st["dir"]
            vx, vy, wz = kin.pct_to_twist(dx * drive, dy * drive, dz * turn)
            t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
            st["active"] = True
        elif st["active"] or force_stop:
            st["active"] = False
        else:
            return False
        pub.publish(t)
        return True

    def show():
        ms = drive / 100.0 * kin.v_max
        rads = turn / 100.0 * kin.v_max / kin.k
        cap_txt = f"cap {cap['pct']:.0f} %" if cap["pct"] else "cap ?  (no bridge)"
        note = safety["text"] if time.time() - safety["t"] < 1.0 else ""
        note = f"  |  {note.upper()}" if note and note not in ("ok", "clear") else ""
        mode = "HOLD" if hold else "latch"
        line = (f"  {st['label']:<15}  |  drive {drive:3.0f} %  {ms:.2f} m/s  |  "
                f"turn {turn:3.0f} %  {rads:.1f} rad/s  |  {cap_txt}  |  {mode}{note}")
        try:
            width = os.get_terminal_size(fd).columns - 1
        except OSError:
            width = 200
        if width < 20:                        # size unknown (some remote terminals report 0)
            width = 200
        # second line: ultrasonic distances, yellow in the bridge's slow zone, red in its stop zone
        parts, plain = [], 0
        for n in ("front", "right", "back", "left"):
            s_ = sonar[n]
            if time.time() - s_["t"] > 1.0:
                txt, col = f"{n} {'no data':>7}", ""
            elif s_["cm"] is None:
                txt, col = f"{n}  {'clear':>6}", ""
            else:
                txt = f"{n} {s_['cm']:4.0f} cm"
                col = ("\x1b[31;1m" if cap["stop"] and s_["cm"] < cap["stop"] else
                       "\x1b[33;1m" if cap["slow"] and s_["cm"] < cap["slow"] else "")
            if plain + len(txt) + 5 > width:
                break
            parts.append(col + txt + ("\x1b[0m" if col else ""))
            plain += len(txt) + 5
        line2 = "  " + "   |  ".join(parts) if parts else ""
        if not show.drawn:                    # make room for the second line once
            sys.stdout.write("\n")
            show.drawn = True
        # draw line 1, go down and draw line 2, then back up so keys and help start at line 1
        sys.stdout.write("\r" + line[:width] + "\x1b[K\n\r" + line2 + "\x1b[K\x1b[1A\r")
        sys.stdout.flush()
    show.drawn = False

    def print_help():
        sys.stdout.write("\r\x1b[J" + help_text)          # \x1b[J: also wipe the sonar line
        show.drawn = False
        sys.stdout.write("\n  MODE\n\n     " + ("HOLD:   the robot drives only while you hold a key down.\n"
                                                 if hold else
                                                 "latch:  a move keeps going until you press stop.\n"))
        sys.stdout.write("\n  NOTES\n\n"
                         "     - Speeds are % of top wheel speed  (100 % = 0.45 m/s).\n"
                         "     - The bridge cap is the highest speed allowed:\n"
                         "         60 % bridge,   40 % mapping,   50 % navigation.\n"
                         "     - Changing the speed never starts the robot.\n"
                         "     - 2nd status line: ultrasonic distances; yellow = slow-down\n"
                         "       zone, red = stop zone (the bridge's slow_cm / stop_cm).\n"
                         "     - Lift the wheels off the ground for a first test.\n\n"
                         "  ------------------------------------------\n\n")
        sys.stdout.flush()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print_help()
    last_pub = last_show = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.time()
            if now - cap["asked"] >= 2.0:
                cap["asked"] = now
                ask_cap()
                drive, turn = clamp(drive), clamp(turn)     # the cap may have changed
            if select.select([fd], [], [], 0.05)[0]:
                for ch in os.read(fd, 64).decode(errors="ignore"):
                    k = ch.lower() if layout == "wasd" else ch
                    if k in moves:
                        st["dir"], st["label"] = moves[k]
                        st["last_key"] = time.time()
                    elif k in stop_keys:
                        st["dir"], st["label"] = None, "STOPPED"
                        publish(force_stop=True)    # the stop key always sends one stop
                    elif k in speed_keys:
                        sd, sr = speed_keys[k]
                        drive, turn = clamp(drive + sd * STEP), clamp(turn + sr * STEP)
                    elif k == "t":
                        hold = not hold
                        st["dir"], st["label"] = None, "STOPPED"
                    elif k == "?":
                        print_help()
                    elif k in quit_keys:
                        raise KeyboardInterrupt
                    else:
                        continue
                    publish()               # react at once; a speed key never starts a move
                    last_pub = time.time()
                    show()
            now = time.time()
            if hold and st["dir"] and now - st["last_key"] > HOLD_S:   # key released
                st["dir"], st["label"] = None, "STOPPED"
                publish()
                last_pub = now
                show()
            if st["dir"] and now - last_pub >= 0.1:   # keep sending while driving: the bridge
                publish()                              # stops after 1 s of silence
                last_pub = now
            if now - last_show >= 0.2:
                show()
                last_show = now
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        st["dir"] = None
        try:
            if st["active"]:                # only if this program was driving
                for _ in range(3):
                    pub.publish(Twist())
                    time.sleep(0.05)
        except Exception:                   # noqa: BLE001 - ROS already shutting down
            pass
        print("\n\nstopped")                  # below the two status lines
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main_twist():
    main("twist")


if __name__ == "__main__":
    main()
