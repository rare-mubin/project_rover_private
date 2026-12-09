#!/usr/bin/env python3
"""web_monitor: a small web page to watch the rover from a laptop browser.

    ros2 run rover_bridge web_monitor          then open  http://<jetson-ip>:8080
    (also started by mapping.launch.py)

Shows the SLAM map, the robot pose and path, the live LiDAR scan, the safety status,
the air/climate readings, and air-quality samples as coloured dots on the map.
Air samples are also written to ~/rover_logs/air_<date>_<time>.csv for the report.

The "Save map" button writes the current map to ~/maps/<name>.pgm + .yaml (the format of
nav2 map_saver_cli, for Nav2), <name>.png (for the report), and asks slam_toolbox to save its
pose graph (<name>.posegraph + .data, to continue mapping or localize later).

With allow_commands:=true (navigation.launch.py) the page can also send Nav2 goals:
named rooms (stored in rooms_file), "Go to point" by clicking the map, "Find position",
the driving speed (sets Nav2 parameters while it runs), and Stop. Each navigation run is logged to ~/rover_logs/nav_<date>_<time>.csv.

Only Python's standard library is used for the web server (no extra installs).
"""
import csv
import json
import math
import os
import queue
import re
import threading
import time
import zlib
import struct
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from std_srvs.srv import Empty
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import yaml
from sensor_msgs.msg import LaserScan, Temperature, RelativeHumidity, FluidPressure
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory

try:
    from slam_toolbox.srv import SerializePoseGraph
except ImportError:                           # slam_toolbox not installed: save PGM/YAML/PNG only
    SerializePoseGraph = None


def png_gray(width, height, rows):
    """Encode 8-bit grayscale rows (top row first) as a PNG, with only the standard library."""
    raw = b"".join(b"\x00" + r for r in rows)
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


# occupancy value (-1 = unknown -> byte 255, 0..100) -> gray level: free white, wall black
GRAY = bytes([max(0, 254 - int(v * 2.54)) if v <= 100 else 205 for v in range(256)])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WebMonitor(Node):
    def __init__(self):
        super().__init__("web_monitor")
        self.port = self.declare_parameter("port", 8080).value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.air_step_m = self.declare_parameter("air_sample_m", 0.25).value   # new air dot every 25 cm
        log_dir = os.path.expanduser(self.declare_parameter("log_dir", "~/rover_logs").value)
        self.map_dir = os.path.expanduser(self.declare_parameter("map_dir", "~/maps").value)
        self.map_raw = None                   # (occupancy bytes, info) of the latest map
        self.save_lock = threading.Lock()
        self.slam_client = (self.create_client(SerializePoseGraph, "slam_toolbox/serialize_map")
                            if SerializePoseGraph else None)

        self.lock = threading.Lock()
        self.map_png, self.map_info, self.map_version, self.map_t = None, None, 0, 0.0
        self.scan, self.scan_t = None, 0.0
        self.air = {}
        self.air_t = 0.0
        self.safety = ""
        self.alerts = []
        self.trail, self.air_samples = [], []
        self.pose = None                      # (frame, x, y, th)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        self.create_subscription(LaserScan, "scan", self.on_scan, 5)
        self.create_subscription(Float32, "air/index", lambda m: self.on_air("index", m.data), 5)
        self.create_subscription(Temperature, "air/temperature", lambda m: self.on_air("temp", m.temperature), 5)
        self.create_subscription(RelativeHumidity, "air/humidity",
                                 lambda m: self.on_air("hum", m.relative_humidity * 100), 5)
        self.create_subscription(FluidPressure, "air/pressure", lambda m: self.on_air("hpa", m.fluid_pressure / 100), 5)
        self.create_subscription(String, "safety/status", self.on_safety, 5)
        self.create_subscription(String, "air/alert", self.on_alert, 5)
        self.create_timer(0.1, self.update_pose)
        self.init_navigation(log_dir)

        os.makedirs(log_dir, exist_ok=True)
        self.csv_path = os.path.join(log_dir, time.strftime("air_%Y%m%d_%H%M.csv"))
        self.csv_file = open(self.csv_path, "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["time_s", "frame", "x_m", "y_m", "air_index", "temp_c", "humidity_pct", "pressure_hpa"])

        page = os.path.join(get_package_share_directory("rover_bridge"), "web", "index.html")
        with open(page, "rb") as f:
            self.page = f.read()
        self.server = ThreadingHTTPServer(("0.0.0.0", self.port), self.handler_class())
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f"web monitor on http://<jetson-ip>:{self.port}  (air log {self.csv_path})")

    # ------------------------------------------------------------ ROS inputs
    def on_map(self, m):
        w, h = m.info.width, m.info.height
        if w == 0 or h == 0:
            return
        try:
            data = m.data.tobytes()           # rclpy gives array('b'): -1 becomes byte 255
        except AttributeError:
            data = bytes(b & 0xFF for b in m.data)
        gray = data.translate(GRAY)
        rows = [gray[r * w:(r + 1) * w] for r in range(h - 1, -1, -1)]   # map row 0 is at the bottom
        png = png_gray(w, h, rows)
        o = m.info.origin
        info = {"w": w, "h": h, "res": m.info.resolution, "x0": o.position.x, "y0": o.position.y,
                "frame": m.header.frame_id or "map"}
        with self.lock:
            self.map_raw = (data, info)
            self.map_png, self.map_info = png, info
            self.map_version += 1
            self.map_t = time.time()

    def on_scan(self, m):
        with self.lock:
            self.scan, self.scan_t = m, time.time()

    def on_air(self, key, value):
        with self.lock:
            self.air[key] = round(float(value), 2)
            self.air_t = time.time()
        if key == "index" and self.pose:
            self.add_air_sample(float(value))

    def on_safety(self, m):
        with self.lock:
            self.safety = "" if m.data == "ok" else m.data

    def on_alert(self, m):
        with self.lock:
            self.alerts = (self.alerts + [time.strftime("%H:%M:%S ") + m.data])[-5:]

    def add_air_sample(self, index):
        frame, x, y, _ = self.pose
        with self.lock:
            last = self.air_samples[-1] if self.air_samples else None
            if last and last[0] == frame and math.hypot(x - last[1], y - last[2]) < self.air_step_m:
                return
            self.air_samples = (self.air_samples + [(frame, round(x, 2), round(y, 2), round(index, 2))])[-5000:]
            a = dict(self.air)
        self.csv.writerow([f"{time.time():.1f}", frame, f"{x:.3f}", f"{y:.3f}", f"{index:.3f}",
                           a.get("temp", ""), a.get("hum", ""), a.get("hpa", "")])
        self.csv_file.flush()

    def save_map(self, name):
        """Save the latest map. Returns (ok, message). Runs in a web server thread."""
        name = re.sub(r"[^A-Za-z0-9_-]", "", name or "")[:40] or time.strftime("map_%Y%m%d_%H%M")
        with self.lock:
            raw, png = self.map_raw, self.map_png
        if raw is None:
            return False, "no map received yet"
        with self.save_lock:
            os.makedirs(self.map_dir, exist_ok=True)
            base, n = os.path.join(self.map_dir, name), 2
            while os.path.exists(base + ".yaml"):                  # never overwrite a saved map
                base, n = os.path.join(self.map_dir, f"{name}_{n}"), n + 1
            data, info = raw
            w, h = info["w"], info["h"]
            # like map_saver_cli (trinary): occupied >= 65 -> 0, free <= 25 -> 254, else unknown 205
            table = bytes([0 if 65 <= v <= 100 else 254 if v <= 25 else 205 for v in range(256)])
            pix = data.translate(table)
            with open(base + ".pgm", "wb") as f:
                f.write(f"P5\n# rover web_monitor\n{w} {h}\n255\n".encode())
                for r in range(h - 1, -1, -1):                     # top row of the image = max y
                    f.write(pix[r * w:(r + 1) * w])
            with open(base + ".yaml", "w") as f:
                f.write(f"image: {os.path.basename(base)}.pgm\nmode: trinary\n"
                        f"resolution: {info['res']:.3f}\norigin: [{info['x0']:.6f}, {info['y0']:.6f}, 0]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
            with open(base + ".png", "wb") as f:
                f.write(png)
            msg = f"saved {base}.pgm/.yaml/.png ({w * info['res']:.1f} x {h * info['res']:.1f} m)"
            if self.slam_client and self.slam_client.service_is_ready():
                req = SerializePoseGraph.Request()
                req.filename = base
                done = threading.Event()
                fut = self.slam_client.call_async(req)
                fut.add_done_callback(lambda _: done.set())
                if done.wait(15.0) and fut.result() is not None and fut.result().result == 0:
                    msg += " + slam_toolbox pose graph"
                else:
                    msg += " (slam_toolbox pose graph NOT saved)"
            else:
                msg += " (slam_toolbox not running: no pose graph)"
        self.get_logger().info(msg)
        return True, msg

    # ------------------------------------------------------------ navigation (allow_commands only)
    def init_navigation(self, log_dir):
        self.allow = self.declare_parameter("allow_commands", False).value
        self.rooms_file = os.path.expanduser(self.declare_parameter("rooms_file", "~/maps/rooms.yaml").value)
        self.rooms = {}
        if os.path.exists(self.rooms_file):
            with open(self.rooms_file) as f:
                self.rooms = (yaml.safe_load(f) or {}).get("rooms", {}) or {}
        self.plan, self.plan_frame = [], "map"
        self.nav = {"status": "idle", "target": "", "dist": None, "time": 0, "recoveries": 0}
        self.goal_handle, self.goal_info = None, None
        self.cmd_q = queue.Queue()
        self.create_timer(0.05, self.run_commands)       # ROS calls from web threads run here
        self.create_subscription(Path, "plan", self.on_plan, 2)
        self.loc = {"std_xy": None, "std_yaw_deg": None, "quality": "unknown"}
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_amcl_pose, 2)
        self.nomotion_left = 0
        self.nav_speed = float(self.declare_parameter("nav_speed", 0.15).value)   # = nav2.yaml desired_linear_vel
        self.speed_note = ""
        if self.allow:
            self.param_clients = {n: self.create_client(SetParameters, f"{n}/set_parameters")
                                  for n in ("controller_server", "velocity_smoother")}
            self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.spin_client = ActionClient(self, Spin, "spin")
            self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
            self.nomotion = self.create_client(Empty, "request_nomotion_update")
            self.global_loc = self.create_client(Empty, "reinitialize_global_localization")
            self.clear_local = self.create_client(ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap")
            self.create_timer(0.3, self.nomotion_tick)
            self.nav_csv_path = os.path.join(log_dir, time.strftime("nav_%Y%m%d_%H%M.csv"))
            self.nav_csv_file = open(self.nav_csv_path, "w", newline="")
            self.nav_csv = csv.writer(self.nav_csv_file)
            self.nav_csv.writerow(["start_time_s", "target", "goal_x", "goal_y", "goal_yaw", "result",
                                   "duration_s", "recoveries", "final_x", "final_y", "position_error_m",
                                   "heading_error_deg"])
            self.get_logger().info(f"commands enabled; rooms in {self.rooms_file}; runs logged to {self.nav_csv_path}")

    def request(self, fn, *args):
        """Run fn(*args) in the ROS thread and wait for its (ok, message) result."""
        box = {"done": threading.Event(), "res": (False, "timeout")}
        self.cmd_q.put((fn, args, box))
        box["done"].wait(5.0)
        return box["res"]

    def run_commands(self):
        while not self.cmd_q.empty():
            fn, args, box = self.cmd_q.get()
            try:
                box["res"] = fn(*args)
            except Exception as e:           # noqa: BLE001
                box["res"] = (False, f"error: {e}")
            box["done"].set()

    def on_amcl_pose(self, m):
        c = m.pose.covariance
        sxy = math.sqrt(max(c[0], c[7], 0.0))
        syaw = math.degrees(math.sqrt(max(c[35], 0.0)))
        q = "good" if sxy < 0.25 and syaw < 15 else "fair" if sxy < 0.5 and syaw < 30 else "poor"
        self.loc = {"std_xy": round(sxy, 2), "std_yaw_deg": round(syaw, 1), "quality": q}

    def nomotion_tick(self):
        """After 'Set position': let AMCL match scans to the map without the robot moving."""
        if self.nomotion_left > 0 and self.nomotion.service_is_ready():
            self.nomotion_left -= 1
            self.nomotion.call_async(Empty.Request())

    def cmd_localize(self):
        """'Find position': spread AMCL's guesses over the whole map, then turn once in place."""
        if not self.global_loc.service_is_ready():
            return False, "AMCL is not ready (still starting?)"
        if not self.spin_client.server_is_ready():
            return False, "Nav2 is not ready (still starting?)"
        self.cmd_cancel()
        self.global_loc.call_async(Empty.Request())
        # Old ultrasonic marks can sit under the robot (the range layer never clears its own
        # footprint), and Spin then stops at once with "Collision Ahead". Clear the local costmap
        # first; real obstacles come back with the next LiDAR scan, before the turn starts.
        if self.clear_local.service_is_ready():
            self.clear_local.call_async(ClearEntireCostmap.Request())
        g = Spin.Goal()
        g.target_yaw = 2 * math.pi
        g.time_allowance.sec = 40
        self.nav.update(status="localizing", target="find position", dist=None, time=0, recoveries=0)
        self.goal_info = info = {"target": "find position"}

        def done(f):
            if info is self.goal_info:
                self.nav["status"] = "position found?" if f.result().status == 4 else "spin failed"
                self.nomotion_left = 6
        def accepted(f):
            gh = f.result()
            if not gh.accepted:
                if info is self.goal_info:
                    self.nav["status"] = "spin rejected"
                return
            if info is self.goal_info:
                self.goal_handle = gh
            gh.get_result_async().add_done_callback(done)
        def start_spin():
            self.destroy_timer(timer)
            if info is self.goal_info:
                self.spin_client.send_goal_async(g).add_done_callback(accepted)
        timer = self.create_timer(0.6, start_spin)         # let the costmap refill from the LiDAR
        return True, "finding position: the robot turns once in place"

    def on_plan(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        step = max(1, len(pts) // 200)
        with self.lock:
            self.plan = [[round(x, 3), round(y, 3)] for x, y in pts[::step]] + ([list(pts[-1])] if pts else [])
            self.plan_frame = m.header.frame_id or "map"

    def save_rooms(self):
        os.makedirs(os.path.dirname(self.rooms_file) or ".", exist_ok=True)
        with open(self.rooms_file, "w") as f:
            f.write("# Named goal poses in the map frame (x, y in m; yaw in rad), edited from the web page.\n")
            yaml.safe_dump({"rooms": self.rooms}, f, sort_keys=True)

    def cmd_room_add(self, name):
        name = re.sub(r"[^A-Za-z0-9 _-]", "", name or "").strip()[:30]
        if not name:
            return False, "give the room a name"
        if not self.pose or self.pose[0] != "map":
            return False, "the robot has no position on the map yet"
        _, x, y, th = self.pose
        self.rooms[name] = {"x": round(x, 3), "y": round(y, 3), "yaw": round(th, 3)}
        self.save_rooms()
        return True, f"room '{name}' saved at ({x:.2f}, {y:.2f})"

    def cmd_room_delete(self, name):
        if self.rooms.pop(name, None) is None:
            return False, f"no room '{name}'"
        self.save_rooms()
        return True, f"room '{name}' deleted"

    def cmd_goal(self, x, y, th, label):
        if not self.nav_client.server_is_ready():
            return False, "Nav2 is not ready (still starting, or not running)"
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        info = {"target": label, "x": float(x), "y": float(y), "th": float(th), "t0": time.time(), "rec": 0}
        self.goal_info = info
        self.nav.update(status="sending", target=label, dist=None, time=0, recoveries=0)
        fut = self.nav_client.send_goal_async(g, feedback_callback=lambda fb: self.on_feedback(fb, info))
        fut.add_done_callback(lambda f: self.on_goal_response(f, info))
        return True, f"going to {label}"

    def on_goal_response(self, fut, info):
        gh = fut.result()
        if info is not self.goal_info:
            return                                           # a newer goal replaced this one
        if not gh.accepted:
            self.nav["status"] = "rejected"
            self.log_run(info, "rejected")
            return
        self.goal_handle = gh
        self.nav["status"] = "driving"
        gh.get_result_async().add_done_callback(lambda f: self.on_result(f, info))

    def on_feedback(self, fb, info):
        f = fb.feedback
        info["rec"] = f.number_of_recoveries
        if info is self.goal_info:
            self.nav.update(dist=round(f.distance_remaining, 2), time=f.navigation_time.sec,
                            recoveries=f.number_of_recoveries)

    def on_result(self, fut, info):
        status = fut.result().status                         # 4 succeeded, 5 canceled, 6 aborted
        result = {4: "arrived", 5: "stopped", 6: "failed"}.get(status, f"status {status}")
        self.log_run(info, result)
        if info is self.goal_info:
            self.nav["status"] = result
            self.goal_handle = None
            with self.lock:
                self.plan = []

    def log_run(self, info, result):
        fx = fy = err = herr = ""
        if self.pose and self.pose[0] == "map":
            _, px, py, pth = self.pose
            fx, fy = f"{px:.3f}", f"{py:.3f}"
            err = f"{math.hypot(px - info['x'], py - info['y']):.3f}"
            herr = f"{math.degrees(abs(math.atan2(math.sin(pth - info['th']), math.cos(pth - info['th'])))):.1f}"
        self.nav_csv.writerow([f"{info['t0']:.1f}", info["target"], f"{info['x']:.3f}", f"{info['y']:.3f}",
                               f"{info['th']:.3f}", result, f"{time.time() - info['t0']:.1f}", info["rec"],
                               fx, fy, err, herr])
        self.nav_csv_file.flush()
        self.get_logger().info(f"navigation to {info['target']}: {result} after {time.time() - info['t0']:.1f} s")

    def cmd_cancel(self):
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
            self.nav["status"] = "stopping"
            return True, "stopping"
        return True, "nothing to stop"

    def cmd_speed(self, v):
        """Nav driving speed (m/s): RPP desired_linear_vel and the velocity smoother's limit."""
        v = round(min(0.22, max(0.08, v)), 2)      # 0.22 m/s ~ the bridge's 50 % cap in navigation
        for name, c in self.param_clients.items():
            if not c.service_is_ready():
                return False, f"Nav2 {name} is not ready (still starting?)"

        def param(name, value):
            pv = ParameterValue()
            if isinstance(value, list):
                pv.type, pv.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, value
            else:
                pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, value
            return Parameter(name=name, value=pv)

        reqs = {"controller_server": [param("FollowPath.desired_linear_vel", v)],
                "velocity_smoother": [param("max_velocity", [v + 0.02, 0.0, 1.0])]}
        old = self.nav_speed
        self.nav_speed, self.speed_note = v, "setting…"
        pending = set(reqs)

        def done(name, f):
            res = f.result().results if f.result() else []
            bad = [r.reason or "rejected" for r in res if not r.successful]
            if bad or not res:
                self.nav_speed = old
                self.speed_note = f"{name} refused: {'; '.join(bad) or 'no answer'}"
                self.get_logger().warn(self.speed_note)
            pending.discard(name)
            if not pending and self.speed_note == "setting…":
                self.speed_note = ""
                self.get_logger().info(f"navigation speed set to {v:.2f} m/s")

        for name, ps in reqs.items():
            self.param_clients[name].call_async(SetParameters.Request(parameters=ps)).add_done_callback(
                lambda f, n=name: done(n, f))
        return True, f"navigation speed {v:.2f} m/s"

    def cmd_initial_pose(self, x, y, th):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"                # stamp 0 = "latest": avoids a TF extrapolation warning
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.09        # ~0.3 m: a rough click is enough
        m.pose.covariance[35] = 0.25                              # ~30 deg
        self.pub_init.publish(m)
        self.nomotion_left = 20                                   # then match scans without moving (~6 s)
        return True, f"position set to ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg); matching the scan to the map"

    def command(self, path, body):
        """Web POST /nav/... and /rooms/... -> (ok, message)."""
        if not self.allow:
            return False, "commands are off (start navigation.launch.py)"
        num = lambda k: float(body.get(k, 0.0))                  # noqa: E731
        if path == "/nav/goal":
            return self.request(self.cmd_goal, num("x"), num("y"), num("th"), "point")
        if path == "/nav/room":
            r = self.rooms.get(str(body.get("name", "")))
            if not r:
                return False, "unknown room"
            return self.request(self.cmd_goal, r["x"], r["y"], r["yaw"], str(body["name"]))
        if path == "/nav/localize":
            return self.request(self.cmd_localize)
        if path == "/nav/cancel":
            return self.request(self.cmd_cancel)
        if path == "/nav/speed":
            return self.request(self.cmd_speed, num("v"))
        if path == "/nav/initial_pose":
            return self.request(self.cmd_initial_pose, num("x"), num("y"), num("th"))
        if path == "/rooms/add":
            return self.request(self.cmd_room_add, str(body.get("name", "")))
        if path == "/rooms/delete":
            return self.request(self.cmd_room_delete, str(body.get("name", "")))
        return False, "unknown command"

    def lookup(self, target, source):
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except Exception:                     # noqa: BLE001 - not available yet
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def update_pose(self):
        for frame in ("map", "odom"):         # map once SLAM runs, odom before that
            p = self.lookup(frame, self.base_frame)
            if p:
                with self.lock:
                    self.pose = (frame,) + p
                    last = self.trail[-1] if self.trail else None
                    if not last or last[0] != frame or math.hypot(p[0] - last[1], p[1] - last[2]) > 0.05:
                        self.trail = (self.trail + [(frame, round(p[0], 3), round(p[1], 3))])[-3000:]
                return

    # ------------------------------------------------------------ web output
    def state(self):
        now = time.time()
        with self.lock:
            pose, scan, info = self.pose, self.scan, self.map_info
            st = {"pose": None, "scan": [], "map": dict(info, version=self.map_version) if info else None,
                  "air": dict(self.air), "safety": self.safety, "alerts": list(self.alerts),
                  "age": {"map": round(now - self.map_t, 1) if self.map_t else None,
                          "scan": round(now - self.scan_t, 1) if self.scan_t else None,
                          "air": round(now - self.air_t, 1) if self.air_t else None}}
            frame = pose[0] if pose else None
            st["trail"] = [[x, y] for f, x, y in self.trail if f == frame]
            st["plan"] = list(self.plan) if self.plan_frame == frame else []
            st["nav"] = dict(self.nav)
            st["loc"] = dict(self.loc)
            st["rooms"] = [dict(name=k, **v) for k, v in sorted(self.rooms.items())]
            st["allow_commands"] = self.allow
            st["nav_speed"] = {"v": self.nav_speed, "note": self.speed_note}
            st["air_samples"] = [[x, y, v] for f, x, y, v in self.air_samples if f == frame]
        if pose:
            st["pose"] = {"frame": frame, "x": round(pose[1], 3), "y": round(pose[2], 3), "th": round(pose[3], 3)}
            if scan and now - self.scan_t < 2.0:
                lp = self.lookup(frame, scan.header.frame_id)
                if lp:
                    lx, ly, lth = lp
                    step = max(1, len(scan.ranges) // 360)
                    pts = []
                    for i in range(0, len(scan.ranges), step):
                        r = scan.ranges[i]
                        if math.isfinite(r) and scan.range_min < r < scan.range_max:
                            a = lth + scan.angle_min + i * scan.angle_increment
                            pts.append([round(lx + r * math.cos(a), 2), round(ly + r * math.sin(a), 2)])
                    st["scan"] = pts
        return st

    def handler_class(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):        # keep the terminal quiet
                pass

            def send(self, code, ctype, body):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    self.send(200, "text/html; charset=utf-8", node.page)
                elif path == "/state.json":
                    self.send(200, "application/json", json.dumps(node.state()).encode())
                elif path == "/map.png":
                    with node.lock:
                        png = node.map_png
                    if png:
                        self.send(200, "image/png", png)
                    else:
                        self.send(404, "text/plain", b"no map yet")
                elif path == "/air.csv":
                    with open(node.csv_path, "rb") as f:
                        self.send(200, "text/csv", f.read())
                else:
                    self.send(404, "text/plain", b"not found")

            def do_POST(self):
                path = self.path.split("?")[0]
                if path != "/save_map" and not path.startswith(("/nav/", "/rooms/")):
                    self.send(404, "text/plain", b"not found")
                    return
                try:
                    length = min(int(self.headers.get("Content-Length", 0)), 1000)
                    body = json.loads(self.rfile.read(length) or b"{}")
                    if path == "/save_map":
                        ok, msg = node.save_map(str(body.get("name", "")))
                    else:
                        ok, msg = node.command(path, body)
                except Exception as e:           # noqa: BLE001 - report any failure to the page
                    ok, msg = False, f"error: {e}"
                self.send(200 if ok else 409, "application/json", json.dumps({"ok": ok, "msg": msg}).encode())

        return Handler

    def close(self):
        self.server.shutdown()
        self.csv_file.close()
        if self.allow:
            self.nav_csv_file.close()


def main():
    rclpy.init()
    node = None
    try:
        node = WebMonitor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
