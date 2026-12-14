#!/usr/bin/env python3
"""web_monitor: the rover's web control panel, http://<jetson>:8080 (started by rover.launch.py).

  Modes     idle / mapping / navigation, and which saved map to use (modes.py starts them).
            At start: navigation on the last used map, or idle (the page offers mapping) when
            there is no map yet.
  Drive     on-screen buttons or W A S D / Q E in the browser; camera pan/tilt.
  Map       SLAM or saved map, robot, path, live LiDAR scan, Nav2 plan, rooms, air dots.
  Mapping   "Save map": ~/maps/<name>.pgm + .yaml (for Nav2), .png (for the report), and
            slam_toolbox's pose graph (.posegraph + .data).
  Navigate  rooms (kept in <map>.rooms.yaml), click a goal, Find position, speed, STOP.
            Each run is logged to ~/rover_logs/nav_<date>_<time>.csv.
  Camera    on/off, object detection on/off, day/night (camera_node.py, video on port 8081).
  Face      the LCD face's picture (face_node.py).
  Air       readings, and samples with the robot position in ~/rover_logs/air_<date>_<time>.csv.

Also publishes /rover/activity (JSON: mode, nav status) for the face. Python standard library only
for the web server.
"""
import csv
import json
import math
import os
import queue
import re
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Vector3
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters, SetParametersAtomically
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, FluidPressure, LaserScan, RelativeHumidity, Temperature
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

from rover_bridge.eyes import MOODS, SCENES
from rover_bridge.kinematics import Kinematics
from rover_bridge.modes import Modes

try:
    from slam_toolbox.srv import SerializePoseGraph
except ImportError:                           # slam_toolbox not installed: save PGM/YAML/PNG only
    SerializePoseGraph = None

# Bridge speed cap (%) and ultrasonic stop / slow-down / side distances (cm) for each mode.
# Navigation goes closer than driving by hand, so Nav2 can pass doors and reach goals near
# furniture; Nav2's own costmaps and collision monitor keep the robot off obstacles.
PROFILES = {"idle": (60.0, 40.0, 80.0, 25.0), "mapping": (40.0, 40.0, 80.0, 25.0),
            "navigation": (50.0, 25.0, 50.0, 12.0)}
PAN_LIMITS, TILT_LIMITS = (30, 150), (60, 130)   # camera servo limits, as on the UNO
DRIVE_TIMEOUT_S = 0.35                           # the page repeats /drive every 0.1 s while held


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


def double_param(name, value):
    pv = ParameterValue()
    if isinstance(value, list):
        pv.type, pv.double_array_value = ParameterType.PARAMETER_DOUBLE_ARRAY, value
    else:
        pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(value)
    return Parameter(name=name, value=pv)


class WebMonitor(Node):
    def __init__(self):
        super().__init__("web_monitor")
        p = self.declare_parameter
        self.port = p("port", 8080).value
        sim = p("sim", False).value
        start = p("start", "auto").value
        self.base_frame = p("base_frame", "base_link").value
        self.air_step_m = p("air_sample_m", 0.25).value          # new air dot every 25 cm
        self.log_dir = os.path.expanduser(p("log_dir", "~/rover_logs").value)
        self.map_dir = os.path.expanduser(p("map_dir", "~/maps").value)
        self.lock = threading.Lock()
        self.cmd_q = queue.Queue()                 # ROS calls from web threads run in the ROS thread
        self.create_timer(0.05, self.run_commands)
        self.kin = Kinematics()

        # map, robot and sensors
        self.map_raw = self.map_png = self.map_info = None
        self.map_version, self.map_t = 0, 0.0
        self.scan, self.scan_t = None, 0.0
        self.air, self.air_t, self.safety, self.alerts = {}, 0.0, "", []
        self.trail, self.air_samples = [], []
        self.pose = None                           # (frame, x, y, th)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sub = self.create_subscription
        sub(OccupancyGrid, "map", self.on_map, latched)
        sub(LaserScan, "scan", self.on_scan, 5)
        sub(Float32, "air/index", lambda m: self.on_air("index", m.data), 5)
        sub(Temperature, "air/temperature", lambda m: self.on_air("temp", m.temperature), 5)
        sub(RelativeHumidity, "air/humidity", lambda m: self.on_air("hum", m.relative_humidity * 100), 5)
        sub(FluidPressure, "air/pressure", lambda m: self.on_air("hpa", m.fluid_pressure / 100), 5)
        sub(String, "safety/status", self.on_safety, 5)
        sub(String, "air/alert", self.on_alert, 5)
        self.create_timer(0.1, self.update_pose)

        # navigation
        self.rooms_file, self.rooms = "", {}
        self.plan, self.plan_frame = [], "map"
        self.nav = {"status": "idle", "target": "", "dist": None, "time": 0, "recoveries": 0}
        self.goal_handle = self.goal_info = None
        self.loc = {"std_xy": None, "std_yaw_deg": None, "quality": "unknown"}
        self.nomotion_left = 0
        self.nav_speed, self.speed_note = 0.15, ""            # 0.15 = nav2.yaml desired_linear_vel
        self.nav_csv = None
        sub(Path, "plan", self.on_plan, 2)
        sub(PoseWithCovarianceStamped, "amcl_pose", self.on_amcl_pose, 2)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.spin_client = ActionClient(self, Spin, "spin")
        self.nomotion = self.create_client(Empty, "request_nomotion_update")
        self.global_loc = self.create_client(Empty, "reinitialize_global_localization")
        self.clear_local = self.create_client(ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap")
        self.param_clients = {n: self.create_client(SetParameters, f"{n}/set_parameters")
                              for n in ("controller_server", "velocity_smoother")}
        # the bridge checks its limits together (stop < slow), so set them in one atomic call
        self.param_clients["rover_bridge"] = self.create_client(SetParametersAtomically,
                                                                "rover_bridge/set_parameters_atomically")
        self.slam_client = (self.create_client(SerializePoseGraph, "slam_toolbox/serialize_map")
                            if SerializePoseGraph else None)
        self.save_lock = threading.Lock()
        self.create_timer(0.3, self.nomotion_tick)

        # driving, camera, face
        self.pub_cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.pub_look = self.create_publisher(Vector3, "camera/pan_tilt", 2)
        self.pub_detect = self.create_publisher(Bool, "camera/detect", 2)
        self.pub_night = self.create_publisher(Bool, "camera/night", 2)
        self.pub_activity = self.create_publisher(String, "rover/activity", 2)
        self.pub_face = self.create_publisher(String, "face/command", 5)
        self.face_mode = "follow"
        self.drive_t, self.driving = 0.0, False
        self.profile, self.profile_ok = PROFILES["idle"], False
        self.cam = {"detect": False, "night": False, "status": {}, "t": 0.0}
        self.pan_tilt = [90.0, 95.0]
        self.face_jpg = None
        sub(String, "camera/status", self.on_camera_status, 2)
        sub(Vector3, "camera/pan_tilt_state", lambda m: setattr(self, "pan_tilt", [m.x, m.y]), 2)
        sub(CompressedImage, "face/image", lambda m: setattr(self, "face_jpg", bytes(m.data)), 1)
        self.create_timer(0.1, self.drive_watchdog)
        self.create_timer(1.0, self.every_second)

        # air log
        os.makedirs(self.log_dir, exist_ok=True)
        self.csv_path = os.path.join(self.log_dir, time.strftime("air_%Y%m%d_%H%M.csv"))
        self.csv_file = open(self.csv_path, "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["time_s", "frame", "x_m", "y_m", "air_index", "temp_c", "humidity_pct", "pressure_hpa"])

        # modes: start in navigation on the last map, or idle when there is none
        self.modes = Modes(self.map_dir, self.log_dir, sim,
                           on_change=lambda mode, m: self.cmd_q.put((self.on_mode_change, (mode, m), None)))
        if start == "auto":
            start = "navigation" if self.modes.last_map() else "idle"
        if start != "idle":
            ok, msg = self.modes.start(start)
            self.get_logger().info(msg)
        else:
            self.cmd_q.put((self.on_mode_change, ("idle", ""), None))

        self.page_path = os.path.join(get_package_share_directory("rover_bridge"), "web", "index.html")
        self.server = ThreadingHTTPServer(("0.0.0.0", self.port), self.handler_class())
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f"control panel on http://<jetson-ip>:{self.port}  (air log {self.csv_path})")

    # ------------------------------------------------------------ helpers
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
                res = fn(*args)
            except Exception as e:                # noqa: BLE001
                res = (False, f"error: {e}")
            if box:
                box["res"] = res
                box["done"].set()

    def set_params(self, node, values, done=None):
        """Set double parameters on another node, e.g. ("rover_bridge", {"max_pct": 40})."""
        c = self.param_clients[node]
        if not c.service_is_ready():
            return False
        req = (SetParametersAtomically if node == "rover_bridge" else SetParameters).Request(
            parameters=[double_param(k, v) for k, v in values.items()])
        fut = c.call_async(req)
        if done:
            fut.add_done_callback(done)
        return True

    # ------------------------------------------------------------ modes
    def on_mode_change(self, mode, map_name):
        """A mode was started (ROS thread): bridge limits, rooms of the map, clear old data."""
        self.profile, self.profile_ok = PROFILES[mode], False      # sent by every_second
        self.cmd_cancel()
        with self.lock:
            self.map_raw = self.map_png = self.map_info = None
            self.map_version += 1
            self.trail, self.plan = [], []
        self.nav.update(status="idle", target="", dist=None)
        self.loc = {"std_xy": None, "std_yaw_deg": None, "quality": "unknown"}
        self.rooms_file = self.modes.map_yaml(map_name)[:-5] + ".rooms.yaml" if map_name else ""
        self.rooms = {}
        if self.rooms_file and os.path.exists(self.rooms_file):
            with open(self.rooms_file) as f:
                self.rooms = (yaml.safe_load(f) or {}).get("rooms", {}) or {}
        self.nav_speed, self.speed_note = 0.15, ""
        self.get_logger().info(f"mode {mode}" + (f", map {map_name}" if map_name else ""))
        return True, mode

    def every_second(self):
        if not self.profile_ok:                   # bridge limits for the mode (retried until the bridge is up)
            cap, stop, slow, side = self.profile
            self.profile_ok = self.set_params("rover_bridge", {"max_pct": cap, "stop_cm": stop,
                                                               "slow_cm": slow, "side_cm": side})
        ready = (self.nav_client.server_is_ready() if self.modes.mode == "navigation"
                 else self.map_t > self.modes.proc.started)
        self.modes.check(ready)
        if self.modes.camera.running():           # (re)send the wanted camera settings
            self.pub_detect.publish(Bool(data=self.cam["detect"]))
            self.pub_night.publish(Bool(data=self.cam["night"]))
        self.publish_activity()

    def publish_activity(self):
        mode = self.modes.mode if self.modes.status in ("running", "ready") else "starting"
        self.pub_activity.publish(String(data=json.dumps({"mode": mode, "nav": self.nav["status"]})))

    # ------------------------------------------------------------ ROS inputs
    def on_map(self, m):
        w, h = m.info.width, m.info.height
        if w == 0 or h == 0:
            return
        data = m.data.tobytes()                   # rclpy gives array('b'): -1 becomes byte 255
        png = png_gray(w, h, [data.translate(GRAY)[r * w:(r + 1) * w] for r in range(h - 1, -1, -1)])
        o = m.info.origin
        info = {"w": w, "h": h, "res": m.info.resolution, "x0": o.position.x, "y0": o.position.y,
                "frame": m.header.frame_id or "map"}
        with self.lock:
            self.map_raw, self.map_png, self.map_info = (data, info), png, info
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
        self.safety = "" if m.data == "ok" else m.data

    def on_alert(self, m):
        self.alerts = (self.alerts + [time.strftime("%H:%M:%S ") + m.data])[-5:]

    def on_camera_status(self, m):
        self.cam["status"], self.cam["t"] = json.loads(m.data), time.time()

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

    def lookup(self, target, source):
        try:
            t = self.tf.lookup_transform(target, source, Time())
        except Exception:                          # noqa: BLE001 - not available yet
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def update_pose(self):
        for frame in ("map", "odom"):              # map once SLAM/AMCL runs, odom before that
            p = self.lookup(frame, self.base_frame)
            if p:
                with self.lock:
                    self.pose = (frame,) + p
                    last = self.trail[-1] if self.trail else None
                    if not last or last[0] != frame or math.hypot(p[0] - last[1], p[1] - last[2]) > 0.05:
                        self.trail = (self.trail + [(frame, round(p[0], 3), round(p[1], 3))])[-3000:]
                return

    # ------------------------------------------------------------ driving and camera
    def drive(self, x, y, turn, speed):
        """x, y, turn in -1..1 (forward, left, turn left); speed in % of top speed."""
        speed = max(5.0, min(100.0, speed))
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = self.kin.pct_to_twist(x * speed, y * speed, turn * speed)
        self.pub_cmd.publish(t)
        self.drive_t, self.driving = time.time(), True
        return True, "driving"

    def drive_watchdog(self):
        """Key or button released (or the page lost): one stop, then silence, so Nav2 can drive."""
        if self.driving and time.time() - self.drive_t > DRIVE_TIMEOUT_S:
            self.pub_cmd.publish(Twist())
            self.driving = False

    def look(self, pan, tilt):
        self.pan_tilt = [max(PAN_LIMITS[0], min(PAN_LIMITS[1], pan)), max(TILT_LIMITS[0], min(TILT_LIMITS[1], tilt))]
        self.pub_look.publish(Vector3(x=float(self.pan_tilt[0]), y=float(self.pan_tilt[1])))
        return True, f"camera at pan {self.pan_tilt[0]:.0f}, tilt {self.pan_tilt[1]:.0f}"

    def camera(self, body):
        if "on" in body:
            if not body["on"]:                    # next start: plain video first (light on the GPU)
                self.cam.update(detect=False, night=False, status={})
            return self.modes.camera_on(bool(body["on"]))
        for k in ("detect", "night"):
            if k in body:
                self.cam[k] = bool(body[k])
                (self.pub_detect if k == "detect" else self.pub_night).publish(Bool(data=self.cam[k]))
                return True, f"{'object detection' if k == 'detect' else 'night mode'} {'on' if self.cam[k] else 'off'}"
        return False, "nothing to change"

    # ------------------------------------------------------------ maps
    def save_map(self, name):
        """Save the latest map. Returns (ok, message). Runs in a web server thread."""
        name = re.sub(r"[^A-Za-z0-9_-]", "", name or "")[:40] or time.strftime("map_%Y%m%d_%H%M")
        with self.lock:
            raw, png = self.map_raw, self.map_png
        if raw is None:
            return False, "no map received yet"
        with self.save_lock:
            base, n = os.path.join(self.map_dir, name), 2
            while os.path.exists(base + ".yaml"):                  # never overwrite a saved map
                base, n = os.path.join(self.map_dir, f"{name}_{n}"), n + 1
            data, info = raw
            w, h = info["w"], info["h"]
            # like map_saver_cli (trinary): occupied >= 65 -> 0, free <= 25 -> 254, else unknown 205
            pix = data.translate(bytes([0 if 65 <= v <= 100 else 254 if v <= 25 else 205 for v in range(256)]))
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
            msg = f"saved {os.path.basename(base)} ({w * info['res']:.1f} x {h * info['res']:.1f} m)"
            if self.slam_client and self.slam_client.service_is_ready():
                done = threading.Event()
                fut = self.slam_client.call_async(SerializePoseGraph.Request(filename=base))
                fut.add_done_callback(lambda _: done.set())
                ok = done.wait(15.0) and fut.result() is not None and fut.result().result == 0
                msg += " + pose graph" if ok else " (slam_toolbox pose graph NOT saved)"
        self.get_logger().info(msg)
        return True, msg

    # ------------------------------------------------------------ navigation
    def on_amcl_pose(self, m):
        c = m.pose.covariance
        sxy = math.sqrt(max(c[0], c[7], 0.0))
        syaw = math.degrees(math.sqrt(max(c[35], 0.0)))
        q = "good" if sxy < 0.25 and syaw < 15 else "fair" if sxy < 0.5 and syaw < 30 else "poor"
        self.loc = {"std_xy": round(sxy, 2), "std_yaw_deg": round(syaw, 1), "quality": q}

    def nomotion_tick(self):
        """After Find position: let AMCL match scans to the map without the robot moving."""
        if self.nomotion_left > 0 and self.nomotion.service_is_ready():
            self.nomotion_left -= 1
            self.nomotion.call_async(Empty.Request())

    def on_plan(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        step = max(1, len(pts) // 200)
        with self.lock:
            self.plan = [[round(x, 3), round(y, 3)] for x, y in pts[::step]] + ([list(pts[-1])] if pts else [])
            self.plan_frame = m.header.frame_id or "map"

    def cmd_localize(self):
        """Find position: spread AMCL's guesses over the whole map, then turn once in place."""
        if not self.global_loc.service_is_ready() or not self.spin_client.server_is_ready():
            return False, "navigation is not ready (still starting?)"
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
            if info is not self.goal_info:
                return
            if not gh.accepted:
                self.nav["status"] = "spin rejected"
                return
            self.goal_handle = gh
            gh.get_result_async().add_done_callback(done)

        def start_spin():
            self.destroy_timer(timer)
            if info is self.goal_info:
                self.spin_client.send_goal_async(g).add_done_callback(accepted)
        timer = self.create_timer(0.6, start_spin)         # let the costmap refill from the LiDAR
        return True, "finding position: the robot turns once in place"

    def save_rooms(self):
        with open(self.rooms_file, "w") as f:
            f.write("# Named goal poses in the map frame (x, y in m; yaw in rad), edited from the web page.\n")
            yaml.safe_dump({"rooms": self.rooms}, f, sort_keys=True)

    def cmd_room_add(self, name):
        name = re.sub(r"[^A-Za-z0-9 _-]", "", name or "").strip()[:30]
        if not name:
            return False, "give the room a name"
        if not self.rooms_file or not self.pose or self.pose[0] != "map":
            return False, "the robot has no position on a saved map (navigation mode)"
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
            return False, "navigation is not ready (still starting, or not in navigation mode)"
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
        if self.nav_csv is None:                             # one log file per control-panel run
            path = os.path.join(self.log_dir, time.strftime("nav_%Y%m%d_%H%M.csv"))
            self.nav_csv_file = open(path, "w", newline="")
            self.nav_csv = csv.writer(self.nav_csv_file)
            self.nav_csv.writerow(["start_time_s", "target", "goal_x", "goal_y", "goal_yaw", "result",
                                   "duration_s", "recoveries", "final_x", "final_y", "position_error_m",
                                   "heading_error_deg"])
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
            self.goal_handle = None
            self.nav["status"] = "stopping"
            return True, "stopping"
        return True, "nothing to stop"

    def cmd_speed(self, v):
        """Nav driving speed (m/s): RPP desired_linear_vel and the velocity smoother's limit."""
        v = round(min(0.22, max(0.08, v)), 2)      # 0.22 m/s ~ the bridge's 50 % cap in navigation
        old, pending = self.nav_speed, {"controller_server", "velocity_smoother"}

        def done(name, f):
            res = f.result().results if f.result() else []
            bad = [r.reason or "rejected" for r in res if not r.successful]
            if bad or not res:
                self.nav_speed, self.speed_note = old, f"{name} refused: {'; '.join(bad) or 'no answer'}"
            pending.discard(name)
            if not pending and self.speed_note == "setting…":
                self.speed_note = ""

        self.nav_speed, self.speed_note = v, "setting…"
        ok = (self.set_params("controller_server", {"FollowPath.desired_linear_vel": v},
                              lambda f: done("controller_server", f))
              and self.set_params("velocity_smoother", {"max_velocity": [v + 0.02, 0.0, 1.0]},
                                  lambda f: done("velocity_smoother", f)))
        if not ok:
            self.nav_speed, self.speed_note = old, ""
            return False, "navigation is not ready (still starting?)"
        return True, f"navigation speed {v:.2f} m/s"

    # ------------------------------------------------------------ web
    def command(self, path, body):
        """Web POST -> (ok, message)."""
        num = lambda k, d=0.0: float(body.get(k, d))         # noqa: E731
        if path == "/drive":
            return self.drive(num("x"), num("y"), num("turn"), num("speed", 30))
        if path == "/clear_path":       # the blue path, the green Nav2 plan and the air dots (CSV kept)
            with self.lock:
                self.trail, self.plan, self.air_samples = [], [], []
            return True, "map lines and air dots cleared (the air CSV keeps every sample)"
        if path == "/face":
            c = {k: body[k] for k in ("mood", "scene", "auto", "follow") if k in body}
            if not c:
                return False, "nothing to do"
            if "scene" not in c:
                self.face_mode = c.get("mood") or ("auto" if c.get("auto") else "follow")
            self.pub_face.publish(String(data=json.dumps(c)))
            return True, "face: " + (c.get("scene") or self.face_mode)
        if path == "/look":
            return self.look(num("pan", 90), num("tilt", 95))
        if path == "/camera":
            return self.camera(body)
        if path == "/mode":
            return self.modes.start(str(body.get("mode", "")), str(body.get("map", "")))
        if path == "/save_map":
            return self.save_map(str(body.get("name", "")))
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
        if path == "/rooms/add":
            return self.request(self.cmd_room_add, str(body.get("name", "")))
        if path == "/rooms/delete":
            return self.request(self.cmd_room_delete, str(body.get("name", "")))
        return False, "unknown command"

    def state(self):
        now = time.time()
        m = self.modes
        with self.lock:
            pose, scan, info = self.pose, self.scan, self.map_info
            frame = pose[0] if pose else None
            st = {"pose": None, "scan": [], "map": dict(info, version=self.map_version) if info else None,
                  "trail": [[x, y] for f, x, y in self.trail if f == frame],
                  "plan": list(self.plan) if self.plan_frame == frame else [],
                  "air_samples": [[x, y, v] for f, x, y, v in self.air_samples if f == frame]}
        st.update({
            "mode": {"mode": m.mode, "map": m.map, "status": m.status, "maps": m.maps(), "last_map": m.last_map()},
            "air": dict(self.air), "safety": self.safety, "alerts": list(self.alerts),
            "age": {"map": round(now - self.map_t, 1) if self.map_t else None,
                    "scan": round(now - self.scan_t, 1) if self.scan_t else None,
                    "air": round(now - self.air_t, 1) if self.air_t else None},
            "nav": dict(self.nav), "loc": dict(self.loc), "nav_speed": {"v": self.nav_speed, "note": self.speed_note},
            "rooms": [dict(name=k, **v) for k, v in sorted(self.rooms.items())],
            "camera": {"on": m.camera.running(), "detect": self.cam["detect"], "night": self.cam["night"],
                       "live": now - self.cam["t"] < 2.0, **self.cam["status"]},
            "pan_tilt": self.pan_tilt, "face": self.face_jpg is not None,
            "face_ctl": {"mode": self.face_mode, "moods": list(MOODS), "scenes": list(SCENES)},
        })
        if pose:
            st["pose"] = {"frame": frame, "x": round(pose[1], 3), "y": round(pose[2], 3), "th": round(pose[3], 3)}
            if scan and now - self.scan_t < 2.0:
                lp = self.lookup(frame, scan.header.frame_id)
                if lp:
                    lx, ly, lth = lp
                    step = max(1, len(scan.ranges) // 360)
                    st["scan"] = [[round(lx + r * math.cos(lth + scan.angle_min + i * scan.angle_increment), 2),
                                   round(ly + r * math.sin(lth + scan.angle_min + i * scan.angle_increment), 2)]
                                  for i in range(0, len(scan.ranges), step)
                                  for r in [scan.ranges[i]] if math.isfinite(r) and scan.range_min < r < scan.range_max]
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
                if path in ("/", "/index.html"):          # read each time: page edits need no restart
                    with open(node.page_path, "rb") as f:
                        self.send(200, "text/html; charset=utf-8", f.read())
                elif path == "/state.json":
                    self.send(200, "application/json", json.dumps(node.state()).encode())
                elif path == "/map.png" and node.map_png:
                    self.send(200, "image/png", node.map_png)
                elif path == "/face.jpg" and node.face_jpg:
                    self.send(200, "image/jpeg", node.face_jpg)
                elif path == "/air.csv":
                    with open(node.csv_path, "rb") as f:
                        self.send(200, "text/csv", f.read())
                else:
                    self.send(404, "text/plain", b"not found")

            def do_POST(self):
                path = self.path.split("?")[0]
                try:
                    length = min(int(self.headers.get("Content-Length", 0)), 1000)
                    ok, msg = node.command(path, json.loads(self.rfile.read(length) or b"{}"))
                except Exception as e:           # noqa: BLE001 - report any failure to the page
                    ok, msg = False, f"error: {e}"
                self.send(200 if ok else 409, "application/json", json.dumps({"ok": ok, "msg": msg}).encode())

        return Handler

    def close(self):
        self.server.shutdown()
        self.modes.stop_all()
        self.csv_file.close()
        if self.nav_csv:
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
