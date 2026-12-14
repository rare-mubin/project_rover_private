#!/usr/bin/env python3
"""camera_node: the CSI camera with YOLO object detection, for the web control panel.

Started and stopped by the control panel ("Camera" button), with the project's .venv Python
(it has PyTorch + Ultralytics; see docs/camera.md):
    .venv/bin/python -m rover_bridge.camera_node --ros-args -p sim:=true   (no camera: test picture)

  stream  http://<jetson>:8081/stream        live MJPEG video (boxes drawn when detection is on)
          http://<jetson>:8081/snapshot.jpg  full-size picture
  in      /camera/detect (std_msgs/Bool)     object detection on/off (the model loads on first use)
          /camera/night  (std_msgs/Bool)     IR-cut filter out (night) + grayscale, or day
  out     /camera/status (std_msgs/String)   JSON: fps, inference ms, detect, night, counts
          /detections    (std_msgs/String)   JSON list: name, conf, x and y of the box centre (-1..1)

From the person's aiCamera.py (ObjectDetection project): same camera pipeline, IR-cut control
on header pin 7 and the anti-flicker "Stabilizer".
"""
import json
import os
import socket
import threading
import time
from collections import Counter
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

IRCUT_PIN = 7                 # header pin wired to the camera's IO: HIGH = night (filter out)
STREAM_WIDTH, STREAM_QUALITY = 640, 70
PROJECT = os.path.realpath(__file__).rsplit("/ros2/", 1)[0]
GST = ("nvarguscamerasrc sensor-id=0 tnr-mode=2 tnr-strength=1 ! "
       "video/x-raw(memory:NVMM), width=1280, height=720, framerate=30/1 ! "
       "nvvidconv flip-method={flip} ! video/x-raw, width=1280, height=720, format=BGRx ! "
       "videoconvert ! video/x-raw, format=BGR ! appsink drop=true max-buffers=1 sync=false")


def iou(a, b):
    ix0, iy0, ix1, iy1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


class Stabilizer:
    """Anti-flicker: a new object needs `conf` and `min_hits` frames in a row to appear; once
    shown it stays while seen at `keep_conf`, and for `hold` frames after it is lost.
    Boxes are smoothed so they do not jitter."""

    def __init__(self, conf=0.45, keep_conf=0.25, hold=6, min_hits=2, smooth=0.5, match_iou=0.3):
        self.conf, self.keep_conf, self.hold, self.min_hits = conf, keep_conf, hold, min_hits
        self.smooth, self.match_iou = smooth, match_iou
        self.tracks = []

    def update(self, boxes, confs, classes):
        dets = list(zip(boxes, confs, classes))
        pairs = sorted(((iou(t["box"], d[0]), ti, di) for ti, t in enumerate(self.tracks)
                        for di, d in enumerate(dets) if t["cls"] == d[2]), reverse=True)
        used_t, used_d = set(), set()
        for score, ti, di in pairs:
            if score < self.match_iou:
                break
            if ti in used_t or di in used_d:
                continue
            used_t.add(ti)
            used_d.add(di)
            t, (box, c, _) = self.tracks[ti], dets[di]
            t["box"] = [self.smooth * n + (1 - self.smooth) * o for n, o in zip(box, t["box"])]
            t["conf"] = 0.5 * c + 0.5 * t["conf"]
            t["hits"] += 1
            t["misses"] = 0
            t["shown"] = t["shown"] or t["hits"] >= self.min_hits
        for ti, t in enumerate(self.tracks):
            if ti not in used_t:
                t["misses"] += 1
                if not t["shown"]:
                    t["hits"] = 0
        for di, (box, c, cls) in enumerate(dets):
            if di not in used_d and c >= self.conf:
                self.tracks.append(dict(box=list(box), cls=cls, conf=c, hits=1, misses=0,
                                        shown=self.min_hits <= 1))
        self.tracks = [t for t in self.tracks if t["misses"] <= (self.hold if t["shown"] else 0)]
        return [t for t in self.tracks if t["shown"]]


BOX_COLOURS = [(0, 255, 255), (255, 0, 255), (0, 255, 0), (255, 128, 0), (0, 128, 255), (255, 255, 0)]  # BGR


def box_colour(cls):
    return BOX_COLOURS[cls % len(BOX_COLOURS)]


class Camera(Node):
    def __init__(self):
        super().__init__("camera")
        self.sim = self.declare_parameter("sim", False).value
        self.port = self.declare_parameter("port", 8081).value
        flip = self.declare_parameter("flip_method", 0).value   # 2 = rotate 180 (see docs/camera.md)
        self.model_path = self.declare_parameter("model", os.path.join(PROJECT, "models", "yolo26s.engine")).value
        self.detect, self.night = False, False
        self.model, self.model_note = None, ""
        self.stab = Stabilizer()
        self.lock = threading.Condition()
        self.jpeg, self.full, self.frame_id = None, None, 0
        self.status = {"fps": 0.0, "infer_ms": 0.0, "counts": {}}
        self.gpio = None
        if not self.sim:
            try:
                import Jetson.GPIO as GPIO
                GPIO.setwarnings(False)
                GPIO.setmode(GPIO.BOARD)
                GPIO.setup(IRCUT_PIN, GPIO.OUT, initial=GPIO.LOW)
                self.gpio = GPIO
            except Exception as e:                  # noqa: BLE001
                self.get_logger().warn(f"IR-cut filter not controlled: {e}")
            self.cap = cv2.VideoCapture(GST.format(flip=flip), cv2.CAP_GSTREAMER)
            if not self.cap.isOpened():
                raise RuntimeError("camera did not open (try: sudo systemctl restart nvargus-daemon)")
        self.create_subscription(Bool, "camera/detect", lambda m: setattr(self, "detect", m.data), 2)
        self.create_subscription(Bool, "camera/night", self.on_night, 2)
        self.pub_status = self.create_publisher(String, "camera/status", 2)
        self.pub_det = self.create_publisher(String, "detections", 5)
        self.create_timer(0.5, self.publish_status)
        self.server = ThreadingHTTPServer(("0.0.0.0", self.port), self.handler())
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.running = True
        threading.Thread(target=self.loop, daemon=True).start()
        self.get_logger().info(f"camera stream on port {self.port}{' (SIMULATION)' if self.sim else ''}")

    def on_night(self, m):
        self.night = m.data
        if self.gpio:
            self.gpio.output(IRCUT_PIN, self.gpio.HIGH if m.data else self.gpio.LOW)

    def publish_status(self):
        s = dict(self.status, detect=self.detect, night=self.night, model=self.model_note)
        self.pub_status.publish(String(data=json.dumps(s)))

    # ---------------------------------------------------------------- frames
    def grab(self):
        if not self.sim:
            ok, frame = self.cap.read()
            return frame if ok else None
        time.sleep(1 / 15)                           # test picture: a "person" walking across
        t = time.monotonic()
        frame = np.full((720, 1280, 3), 60, np.uint8)
        x = int(640 + 450 * np.sin(t * 0.5))
        cv2.rectangle(frame, (x - 80, 200), (x + 80, 650), (200, 150, 90), -1)
        cv2.circle(frame, (x, 150), 60, (180, 200, 230), -1)
        cv2.putText(frame, "SIMULATION", (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255, 255, 255), 3)
        self.sim_box = (x - 80, 90, x + 80, 650)
        return frame

    def infer(self, frame):
        """-> boxes, confs, classes, names, inference ms"""
        if self.sim:
            return [list(self.sim_box)], [0.9], [0], {0: "person"}, 5.0
        if self.model is None:
            self.model_note = "loading model..."
            from ultralytics import YOLO             # only in the .venv: imported on first use
            self.model = YOLO(self.model_path)
            self.model_note = os.path.basename(self.model_path)
        r = self.model.predict(frame, imgsz=640, conf=self.stab.keep_conf, verbose=False)[0]
        return (r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), [int(c) for c in r.boxes.cls.tolist()],
                r.names, r.speed["inference"])

    def loop(self):
        fps, prev, fails = 0.0, time.perf_counter(), 0
        while self.running and rclpy.ok():
            frame = self.grab()
            if frame is None:
                fails += 1
                if fails > 10:
                    self.get_logger().error("camera stopped sending pictures")
                    time.sleep(1.0)
                continue
            fails = 0
            if self.night:          # IR light turns colours purple: grayscale (YOLO wants 3 channels)
                frame = cv2.cvtColor(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
            tracks, names, infer_ms = [], {}, 0.0
            if self.detect:
                try:
                    boxes, confs, classes, names, infer_ms = self.infer(frame)
                    tracks = self.stab.update(boxes, confs, classes)
                except Exception as e:              # noqa: BLE001 - e.g. model missing
                    self.model_note = f"detection failed: {e}"
                    self.get_logger().error(self.model_note)
                    self.detect = False
            h, w = frame.shape[:2]
            dets = []
            for t in tracks:
                x0, y0, x1, y1 = (int(v) for v in t["box"])
                name = names[t["cls"]]
                c = box_colour(t["cls"])
                cv2.rectangle(frame, (x0, y0), (x1, y1), c, 3)
                label = f"{name} {t['conf']:.2f}"
                cv2.putText(frame, label, (x0 + 4, max(30, y0 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 1.0, c, 2)
                dets.append({"name": name, "conf": round(t["conf"], 2),
                             "x": round((x0 + x1) / w - 1, 2), "y": round((y0 + y1) / h - 1, 2)})
            if self.detect and rclpy.ok():
                self.pub_det.publish(String(data=json.dumps(dets)))
            now = time.perf_counter()
            fps = 0.9 * fps + 0.1 / max(1e-3, now - prev) if fps else 1 / max(1e-3, now - prev)
            prev = now
            self.status = {"fps": round(fps, 1), "infer_ms": round(infer_ms, 1),
                           "counts": dict(Counter(d["name"] for d in dets))}
            small = cv2.resize(frame, (STREAM_WIDTH, round(h * STREAM_WIDTH / w)), interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, STREAM_QUALITY])
            if ok:
                with self.lock:
                    self.jpeg, self.full = jpeg.tobytes(), frame
                    self.frame_id += 1
                    self.lock.notify_all()

    # ---------------------------------------------------------------- web
    def handler(self):
        cam = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/stream":
                    return self.stream()
                if path == "/snapshot.jpg" and cam.full is not None:
                    body = cv2.imencode(".jpg", cam.full, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Disposition",
                                     f'attachment; filename="snapshot_{time.strftime("%Y%m%d_%H%M%S")}.jpg"')
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                self.send_error(404)

            def stream(self):
                # newest frame only, small socket buffer: a slow network drops frames instead of lagging
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 64 * 1024)
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = 0
                try:
                    while cam.running:
                        with cam.lock:
                            cam.lock.wait_for(lambda: cam.frame_id != last or not cam.running, timeout=2)
                            if cam.frame_id == last:
                                continue
                            jpeg, last = cam.jpeg, cam.frame_id
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
        return H

    def close(self):
        self.running = False
        with self.lock:
            self.lock.notify_all()
        self.server.shutdown()
        if not self.sim:
            self.cap.release()
        if self.gpio:
            self.gpio.cleanup(IRCUT_PIN)


def main():
    rclpy.init()
    node = None
    try:
        node = Camera()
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
