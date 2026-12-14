#!/usr/bin/env python3
"""face_node: the robot face on the LCD, following what the rover is doing.

    ros2 run rover_bridge face                         (started by rover.launch.py)
    ros2 run rover_bridge face --ros-args -p sim:=true  (no LCD: the face is only on the web page)

What the face does (moods and scenes are in eyes.py):
  idle (no mode)          plays its own little scenes (looks around, dozes off, ...)
  mapping                 "scanning": a light sweeps over the eyes, looks left and right
  driving to a goal       "focused", looks where the robot is going
  driving by hand         looks where the robot is going
  standing still a while  back to its own scenes
  arrived / failed        happy bounce / "confused", then sad
  Find position           "dizzy": spiral eyes while the robot turns
  ultrasonic stop         "scared"
  a person in the camera  "love": heart eyes, then looks at them
  air-quality alarm       "sick"
It also publishes its picture (/face/image, 2 per second) for the web page.

Manual control (the panel's Face card, or a terminal), /face/command (std_msgs/String, JSON):
  {"mood": "happy"}     keep this mood (any name in eyes.MOODS) until "follow"
  {"scene": "love"}     play one scene now (any name in eyes.SCENES)
  {"auto": true}        its own random scenes, ignoring the robot
  {"follow": true}      back to following the robot (the default)
  ros2 topic pub --once /face/command std_msgs/msg/String "{data: '{\"mood\": \"love\"}'}"
"""
import io
import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from rover_bridge.eyes import MOODS, SCENES, RobotEyes
from rover_bridge.lcd import ILI9341, FakeLCD

FPS = 30
IDLE_AFTER_S = 15.0          # navigation without motion this long -> the face plays its own scenes
PERSON_GAP_S = 8.0           # a person counts as "new" after this long unseen


class Face(Node):
    def __init__(self):
        super().__init__("face")
        sim = self.declare_parameter("sim", False).value
        speed = self.declare_parameter("spi_mhz", 12.0).value
        self.lcd = FakeLCD()
        if not sim:
            try:
                self.lcd = ILI9341(speed_hz=int(speed * 1e6))
            except Exception as e:                  # noqa: BLE001 - no LCD: keep the web face
                self.get_logger().warn(f"LCD not available ({e}); the face is only on the web page")
        self.eyes = RobotEyes()
        self.activity = {"mode": "idle", "nav": ""}
        self.event_until = 0.0                      # an event scene is playing until then
        self.moving_t = 0.0                         # last time /cmd_vel asked for motion
        self.cmd = (0.0, 0.0, 0.0)
        self.person_t = 0.0
        self.stop_t = 0.0
        self.manual = None                          # None = follow the robot, "auto", or a mood name
        self.pub_img = self.create_publisher(CompressedImage, "face/image", 1)
        self.create_subscription(String, "rover/activity", self.on_activity, 5)
        self.create_subscription(String, "safety/status", self.on_safety, 5)
        self.create_subscription(String, "detections", self.on_detections, 5)
        self.create_subscription(String, "air/alert", lambda m: self.event("sick", 4), 5)
        self.create_subscription(String, "face/command", self.on_command, 5)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 5)
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    # ---------------------------------------------------------------- events
    def on_command(self, m):
        try:
            c = json.loads(m.data)
        except ValueError:
            return
        if c.get("follow"):
            self.manual = None
        elif c.get("auto"):
            self.manual = "auto"
        elif c.get("mood") in MOODS:
            self.manual = c["mood"]
        elif c.get("scene") in SCENES:
            self.event(c["scene"], 4, force=True)
        self.get_logger().info(f"face: {m.data}")

    def event(self, scene, seconds, force=False):
        """Play one scene now; the normal behaviour resumes after `seconds`.
        Robot events are ignored while the face is under manual control."""
        if self.manual and not force:
            return
        self.eyes.set_auto(False)
        self.eyes.play(scene)
        self.event_until = time.monotonic() + seconds

    def on_activity(self, m):
        new = json.loads(m.data)
        old, self.activity = self.activity, new
        if new.get("nav") != old.get("nav"):
            if new["nav"] == "arrived":
                self.event("happy", 4)
            elif new["nav"] in ("failed", "rejected", "spin failed"):
                self.event("confused", 4)
            elif new["nav"] == "localizing":
                self.event("dizzy", 3.5)
        if new.get("mode") != old.get("mode"):
            self.event("surprised", 2)               # "oh, something new"

    def on_safety(self, m):
        now = time.monotonic()
        if m.data.startswith("stop") and now - self.stop_t > 5:
            self.event("scared", 2.5)
        if m.data.startswith("stop"):
            self.stop_t = now

    def on_detections(self, m):
        people = [d for d in json.loads(m.data) if d.get("name") == "person"]
        if not people:
            return
        now = time.monotonic()
        if now - self.person_t > PERSON_GAP_S:
            self.event("love", 3)
        self.person_t = now
        p = max(people, key=lambda d: d.get("conf", 0))
        self.eyes.look(p.get("x", 0.0), p.get("y", 0.0) * 0.5)

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)
        if any(abs(v) > 0.01 for v in self.cmd):
            self.moving_t = time.monotonic()

    # ---------------------------------------------------------------- behaviour
    def base_behaviour(self, now):
        """What the face does when no event scene is playing."""
        e, mode = self.eyes, self.activity.get("mode", "idle")
        if self.manual:                              # under manual control from the panel
            e.set_auto(self.manual == "auto")
            if self.manual != "auto":
                e.set_mood(self.manual)
            return
        moving = now - self.moving_t < 1.0
        if now - self.person_t < 2.0:                # keep looking at the person
            e.set_auto(False)
            e.set_mood("happy")
            return
        if moving:                                   # look where we are going
            e.set_auto(False)
            e.set_mood("focused" if self.activity.get("nav") == "driving" else "normal")
            vx, vy, wz = self.cmd
            e.look(max(-1, min(1, -vy / 0.1 - wz / 0.6)), 0.4 if vx < -0.01 else 0.0)
        elif mode == "mapping":                      # scanning the room
            e.set_auto(False)
            e.set_mood("scanning")
            e.look(math.sin(now * 0.8), -0.2)
        elif mode in ("starting", "stopping"):
            e.set_auto(False)
            e.set_mood("sleepy")
        elif now - self.moving_t > IDLE_AFTER_S or mode == "idle":
            e.set_auto(True)                         # its own little scenes
        else:
            e.set_auto(False)
            e.set_mood("normal")

    def loop(self):
        last_pub = 0.0
        while self.running:
            t0 = time.monotonic()
            if t0 > self.event_until:
                self.base_behaviour(t0)
            img = self.eyes.frame()
            try:
                self.lcd.show(img)
            except Exception as e:                  # noqa: BLE001 - e.g. a loose wire: keep going
                self.get_logger().warn(f"LCD write failed: {e}", throttle_duration_sec=10)
            if t0 - last_pub > 0.5:
                last_pub = t0
                buf = io.BytesIO()
                img.save(buf, format="JPEG", quality=80)
                msg = CompressedImage(format="jpeg", data=buf.getvalue())
                self.pub_img.publish(msg)
            time.sleep(max(0.0, 1.0 / FPS - (time.monotonic() - t0)))

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        try:
            self.lcd.fill((0, 0, 0))
            self.lcd.close()
        except Exception:                           # noqa: BLE001
            pass


def main():
    rclpy.init()
    node = None
    try:
        node = Face()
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
