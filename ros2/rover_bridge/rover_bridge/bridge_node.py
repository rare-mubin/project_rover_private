#!/usr/bin/env python3
"""rover_bridge: connects the ESP32 motor board and the UNO sensor board to ROS 2.

  in   /cmd_vel              geometry_msgs/Twist   -> 'v vx vy wz' to the ESP32 (with ultrasonic safety)
  in   /camera/pan_tilt      geometry_msgs/Vector3 -> 'look pan tilt' to the UNO (x = pan, y = tilt, degrees)
  out  /odom + TF odom->base_link                 from the ESP32's O lines (wheels + BNO055 yaw)
  out  /imu                  sensor_msgs/Imu        yaw and yaw rate from the BNO055
  out  /ultrasonic/front|right|back|left  sensor_msgs/Range
  out  /air/temperature, /air/humidity, /air/pressure, /air/index (std_msgs/Float32), /air/alert (String)
  out  /camera/pan_tilt_state geometry_msgs/Vector3 the angles the UNO actually set
  out  /safety/status        std_msgs/String        why the command is being slowed or stopped

Run:   ros2 run rover_bridge bridge                 (real boards, found automatically)
       ros2 run rover_bridge bridge --ros-args -p sim:=true    (fake boards, no hardware)
Never run it together with jetson_keyboard_drive.py: both use the same serial ports.
"""
import glob
import math
import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3, TransformStamped
from nav_msgs.msg import Odometry as OdometryMsg
from sensor_msgs.msg import Imu, LaserScan, Range, Temperature, RelativeHumidity, FluidPressure
from std_msgs.msg import Float32, String
from tf2_ros import TransformBroadcaster

from .kinematics import Kinematics, Odometry, limit_pct
from .safety import Sonar, SafetyGate, SONAR_ORDER

BAUD = 115200
ESP_ID = "*1a86*"            # ESP32-S3 UART/COM port (CH343 chip)
UNO_ID = "*UNO_WiFi_R4*"


def yaw_to_quat(th):
    return 0.0, 0.0, math.sin(th / 2.0), math.cos(th / 2.0)


class Board:
    """One serial port with a reader thread that hands every line to on_line()."""

    def __init__(self, ser, name, on_line, log):
        self.ser, self.name, self.on_line, self.log = ser, name, on_line, log
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def send(self, text):
        with self.lock:
            try:
                self.ser.write((text + "\n").encode())
            except Exception as e:           # noqa: BLE001 (serial errors vary by driver)
                self.log.error(f"{self.name}: write failed: {e}")

    def _read(self):
        while not self.stop.is_set():
            try:
                raw = self.ser.readline()
            except Exception as e:           # noqa: BLE001
                self.log.error(f"{self.name}: read failed: {e}")
                time.sleep(1.0)
                continue
            line = raw.decode(errors="replace").strip()
            if line:
                try:
                    self.on_line(line)
                except Exception as e:       # noqa: BLE001 - one bad line must not kill the thread
                    self.log.warn(f"{self.name}: could not handle '{line[:60]}': {e}")

    def close(self):
        self.stop.set()
        self.ser.close()


def open_serial(port):
    import serial
    # Normal open (DTR/RTS on), like the teleop script: the UNO R4 sends nothing while DTR
    # is off, and the ESP32 resets on open either way.
    ser = serial.Serial(port, BAUD, timeout=0.2)
    time.sleep(2.5)                          # opening may reset the board: let it boot
    ser.reset_input_buffer()
    return ser


def find_port(pattern):
    hits = sorted(glob.glob("/dev/serial/by-id/" + pattern))
    return hits[0] if hits else None


class RoverBridge(Node):
    def __init__(self):
        super().__init__("rover_bridge")
        p = self.declare_parameter
        self.sim = p("sim", False).value
        esp_port = p("esp_port", "auto").value
        uno_port = p("uno_port", "auto").value
        self.use_sensors = p("use_sensors", True).value
        cpr = p("cpr", 1496.0).value
        maxcps = p("maxcps", 3158.0).value
        self.kin = Kinematics(cpr, maxcps, p("wheel_radius", 0.034).value,
                              p("lx", 0.0575).value, p("ly", 0.105).value)
        self.max_pct = p("max_pct", 60.0).value
        self.cmd_timeout = p("cmd_timeout", 1.0).value   # teleop_twist_keyboard only sends on key events
        odom_hz = p("odom_hz", 50).value
        self.publish_tf = p("publish_tf", True).value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.imu_frame = p("imu_frame", "imu_link").value
        self.us_max = p("ultrasonic_max_m", 3.0).value
        use_imu = p("use_imu_yaw", True).value
        self.gate = SafetyGate(Sonar(), p("stop_cm", 40.0).value, p("slow_cm", 80.0).value,
                               p("side_cm", 25.0).value, enabled=self.use_sensors)
        self.add_on_set_parameters_callback(self.on_set_params)   # max_pct can change while running
        self.odom = Odometry(self.kin, maxcps, use_imu)
        self.imu_ok = None
        self.u_last = None                    # (Jetson time, UNO ms) of the last U line

        # ---- publishers / subscribers
        self.pub_odom = self.create_publisher(OdometryMsg, "odom", 10)
        self.pub_imu = self.create_publisher(Imu, "imu", 10)
        self.pub_us = {n: self.create_publisher(Range, f"ultrasonic/{n}", 10) for n in SONAR_ORDER}
        self.pub_temp = self.create_publisher(Temperature, "air/temperature", 10)
        self.pub_hum = self.create_publisher(RelativeHumidity, "air/humidity", 10)
        self.pub_pres = self.create_publisher(FluidPressure, "air/pressure", 10)
        self.pub_index = self.create_publisher(Float32, "air/index", 10)
        self.pub_alert = self.create_publisher(String, "air/alert", 10)
        self.pub_cam = self.create_publisher(Vector3, "camera/pan_tilt_state", 10)
        self.pub_safety = self.create_publisher(String, "safety/status", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Vector3, "camera/pan_tilt", self.on_pan_tilt, 10)

        # ---- boards
        if self.sim:
            from .fake_boards import FakeEsp32, FakeUno
            esp_ser = FakeEsp32(self.kin, maxcps)
            uno_ser = FakeUno(esp_ser)
            self.get_logger().warn("SIMULATION: fake ESP32, UNO and LiDAR, no hardware is used")
            self.sim_lidar_yaw = math.radians(p("sim_lidar_yaw_deg", 180.0).value)
            self.pub_scan = self.create_publisher(LaserScan, "scan", 10)
            self.create_timer(1.0 / 7.0, self.fake_scan)          # like the A1M8 (~7 Hz)
        else:
            esp_port = find_port(ESP_ID) if esp_port == "auto" else esp_port
            if not esp_port:
                raise RuntimeError("ESP32 not found in /dev/serial/by-id (set esp_port:=/dev/ttyACM0)")
            esp_ser = open_serial(esp_port)
            uno_ser = None
            if self.use_sensors:
                uno_port = find_port(UNO_ID) if uno_port == "auto" else uno_port
                if not uno_port:
                    raise RuntimeError("UNO not found (set uno_port:=..., or use_sensors:=false "
                                       "to drive WITHOUT the obstacle stop)")
                uno_ser = open_serial(uno_port)
            self.get_logger().info(f"ESP32 on {esp_port}, UNO on {uno_port if uno_ser else '(none)'}")
        self.esp = Board(esp_ser, "ESP32", self.on_esp_line, self.get_logger())
        self.uno = Board(uno_ser, "UNO", self.on_uno_line, self.get_logger()) if uno_ser else None
        if not self.use_sensors:
            self.get_logger().warn("use_sensors:=false: NO ultrasonic obstacle stop")

        self.esp.send("x")
        self.esp.send("imu")
        self.esp.send(f"odom {odom_hz}")
        if self.uno:
            self.uno.send("stream 10")

        # ---- command state
        self.cmd = (0.0, 0.0, 0.0)            # last /cmd_vel in percent
        self.cmd_t = 0.0
        self.sent = None                      # last command sent to the ESP32
        self.sent_t = 0.0
        self.note = None
        self.create_timer(0.1, self.control)  # 10 Hz, like the teleop script's UPDATE_S
        if self.uno:
            self.data_check = self.create_timer(3.0, self.check_uno_data)

    def fake_scan(self):
        """Simulation only: a 360-point scan of the fake room, in the laser frame."""
        import random
        from .fake_boards import ray_to_room
        x, y, th = self.esp.ser.pose()
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "laser"
        n = 360
        m.angle_min, m.angle_increment = -math.pi, 2 * math.pi / n
        m.angle_max = m.angle_min + (n - 1) * m.angle_increment
        m.scan_time, m.range_min, m.range_max = 1 / 7.0, 0.15, 12.0
        m.ranges = [min(12.0, ray_to_room(x, y, th + self.sim_lidar_yaw + m.angle_min + i * m.angle_increment)
                        + random.gauss(0, 0.01)) for i in range(n)]
        self.pub_scan.publish(m)

    def check_uno_data(self):
        self.data_check.cancel()
        if self.u_last is None:
            self.get_logger().error("the UNO sends no ultrasonic data: driving is blocked "
                                    "(rotation only). Check its cable and that uno_sensors.ino runs.")
        else:
            self.get_logger().info("ultrasonic data OK")

    # ------------------------------------------------------------ commands
    def on_set_params(self, params):
        """Change the speed cap and the ultrasonic distances while running, e.g.
        'ros2 param set /rover_bridge max_pct 70.0'. The control panel sets them for each mode.
        (Other parameters are only read at start.)"""
        from rcl_interfaces.msg import SetParametersResult
        new = {"max_pct": self.max_pct, "stop_cm": self.gate.stop_cm,
               "slow_cm": self.gate.slow_cm, "side_cm": self.gate.side_cm}
        new.update({p.name: float(p.value) for p in params if p.name in new})
        if not 5.0 <= new["max_pct"] <= 100.0:
            return SetParametersResult(successful=False, reason="max_pct must be 5..100")
        if not 0 < new["stop_cm"] < new["slow_cm"] or new["side_cm"] < 0:
            return SetParametersResult(successful=False, reason="need 0 < stop_cm < slow_cm, side_cm >= 0")
        if any(p.name in new for p in params):
            self.max_pct = new["max_pct"]
            self.gate.stop_cm, self.gate.slow_cm, self.gate.side_cm = new["stop_cm"], new["slow_cm"], new["side_cm"]
            self.get_logger().info(f"speed cap {self.max_pct:.0f} %, ultrasonic stop/slow/side "
                                   f"{new['stop_cm']:.0f}/{new['slow_cm']:.0f}/{new['side_cm']:.0f} cm")
        return SetParametersResult(successful=True)

    def on_cmd_vel(self, msg):
        pct = self.kin.twist_to_pct(msg.linear.x, msg.linear.y, msg.angular.z)
        self.cmd = limit_pct(*pct, self.max_pct)
        self.cmd_t = time.time()

    def on_pan_tilt(self, msg):
        if self.uno:
            self.uno.send(f"look {msg.x:.0f} {msg.y:.0f}")

    def control(self):
        now = time.time()
        cmd = self.cmd if now - self.cmd_t <= self.cmd_timeout else (0.0, 0.0, 0.0)
        vx, vy, wz, note, hard = self.gate.apply(*cmd, now=now)
        if note != self.note:
            kind = lambda n: "".join(c for c in (n or "") if not c.isdigit())   # noqa: E731
            if kind(note) != kind(self.note):        # log 'slow: front' once, not every cm
                self.get_logger().info(f"safety: {note or 'clear'}")
            self.note = note
            self.pub_safety.publish(String(data=note or "ok"))
        out = tuple(round(v, 1) for v in (vx, vy, wz))
        if hard:
            self.esp.send("x")                # obstacle: stop at once, no ramp
            self.sent, self.sent_t = (0.0, 0.0, 0.0), now
        if not any(out):
            if self.sent and any(self.sent):
                self.esp.send("v 0 0 0")       # ramps down at the ESP32's accel rate
                self.sent, self.sent_t = out, now
            return
        if out != self.sent or now - self.sent_t >= 0.5:   # heartbeat well inside the 3 s timeout
            self.esp.send(f"v {out[0]:.1f} {out[1]:.1f} {out[2]:.1f}")
            self.sent, self.sent_t = out, now

    # ------------------------------------------------------------ ESP32 lines
    def on_esp_line(self, line):
        if line.startswith("O,"):
            self.handle_odom(line)
        elif line.startswith("D,") or line.startswith("OK:"):
            pass
        elif line.startswith("IMU"):
            self.imu_ok = "not found" not in line
            (self.get_logger().info if self.imu_ok else self.get_logger().error)(
                f"BNO055: {'found' if self.imu_ok else 'NOT found, heading from the wheels'}")
            if not self.imu_ok:
                self.odom.use_imu = False
        elif line.startswith("Ready:"):
            self.get_logger().warn("ESP32 restarted: sending odom/imu again")
            self.esp.send("imu")
            self.esp.send(f"odom {self.get_parameter('odom_hz').value}")
        elif line.startswith(("STALL", "Timeout", "ERR")):
            self.get_logger().warn(f"ESP32: {line}")

    def handle_odom(self, line):
        p = line.split(",")
        if len(p) != 8:
            return
        ms = int(p[1])
        counts = [int(v) for v in p[2:6]]
        yaw, rate = float(p[6]), float(p[7])
        if not self.odom.update(ms, counts, yaw, rate):
            return
        o = self.odom
        stamp = self.get_clock().now().to_msg()
        q = yaw_to_quat(o.th)

        m = OdometryMsg()
        m.header.stamp = stamp
        m.header.frame_id = self.odom_frame
        m.child_frame_id = self.base_frame
        m.pose.pose.position.x, m.pose.pose.position.y = o.x, o.y
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
         m.pose.pose.orientation.z, m.pose.pose.orientation.w) = q
        m.twist.twist.linear.x, m.twist.twist.linear.y = o.vx, o.vy
        m.twist.twist.angular.z = o.wz
        # rough uncertainties (x, y, z, roll, pitch, yaw); z/roll/pitch are fixed for a ground robot
        for i, v in enumerate((0.01, 0.01, 1e6, 1e6, 1e6, 0.02 if o.use_imu else 0.1)):
            m.pose.covariance[i * 7] = v
            m.twist.covariance[i * 7] = v
        self.pub_odom.publish(m)

        if self.tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = o.x, o.y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf.sendTransform(t)

        if self.imu_ok:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self.imu_frame
            (imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w) = \
                yaw_to_quat(math.radians(yaw))
            imu.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.001]
            imu.angular_velocity.z = math.radians(rate)
            imu.angular_velocity_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.0005]
            imu.linear_acceleration_covariance[0] = -1.0     # not provided
            self.pub_imu.publish(imu)

    # ------------------------------------------------------------ UNO lines
    def on_uno_line(self, line):
        if line.startswith("U,"):
            p = line.split(",")
            if len(p) != 6:
                return
            now, board_ms = time.time(), int(p[1])
            if self.u_last and now - self.u_last[0] > 0.4:      # diagnostics for 'no sensor data'
                self.get_logger().warn(
                    f"ultrasonic gap {1000 * (now - self.u_last[0]):.0f} ms on the Jetson, "
                    f"{board_ms - self.u_last[1]} ms on the UNO clock")
            self.u_last = (now, board_ms)
            self.gate.sonar.update([float(v) for v in p[2:]])
            stamp = self.get_clock().now().to_msg()
            for name in SONAR_ORDER:
                d = self.gate.sonar.fast(name)       # spike-filtered, None = nothing in range
                r = Range()
                r.header.stamp = stamp
                r.header.frame_id = f"us_{name}"
                r.radiation_type = Range.ULTRASOUND
                r.field_of_view = 0.26               # about 15 degrees
                r.min_range, r.max_range = 0.02, self.us_max
                r.range = self.us_max if d is None else min(self.us_max, d / 100.0)
                self.pub_us[name].publish(r)
        elif line.startswith("A,"):
            p = line.split(",")
            if len(p) != 8:
                return
            temp, hum, pres, idx = float(p[2]), float(p[3]), float(p[4]), float(p[6])
            stamp = self.get_clock().now().to_msg()
            if temp != -1:
                self.pub_temp.publish(Temperature(header=self._hdr(stamp), temperature=temp))
            if hum != -1:
                self.pub_hum.publish(RelativeHumidity(header=self._hdr(stamp), relative_humidity=hum / 100.0))
            if pres != -1:
                self.pub_pres.publish(FluidPressure(header=self._hdr(stamp), fluid_pressure=pres * 100.0))
            if idx != -1 and p[7].strip() == "R":
                self.pub_index.publish(Float32(data=idx))
        elif line.startswith(("ALERT", "CLEAR")):
            self.get_logger().warn(f"UNO: {line}")
            self.pub_alert.publish(String(data=line))
        elif line.startswith("OK: look"):
            try:
                pan, tilt = (float(v) for v in line.split()[2:4])
                self.pub_cam.publish(Vector3(x=pan, y=tilt, z=0.0))
            except ValueError:
                pass
        elif line.startswith("ERR"):
            self.get_logger().warn(f"UNO: {line}")

    def _hdr(self, stamp):
        from std_msgs.msg import Header
        return Header(stamp=stamp, frame_id=self.base_frame)

    def shutdown(self):
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # a second Ctrl+C must not interrupt the stop
        print("rover_bridge: stopping the motors", flush=True)   # ROS logging may be shut down already
        try:
            self.esp.send("x")
            self.esp.send("odom 0")
            time.sleep(0.1)
        finally:
            self.esp.close()
            if self.uno:
                self.uno.close()


def main():
    rclpy.init()
    node = None
    try:
        node = RoverBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
