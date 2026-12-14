"""Starts and stops the rover's modes and the camera for the control panel (web_monitor.py).

  idle        only the bridge runs (drive by hand; the LiDAR stands still)
  mapping     + LiDAR + slam_toolbox                     (launch/mapping.launch.py)
  navigation  + LiDAR + AMCL on a saved map + Nav2       (launch/navigation.launch.py)
  camera      the camera node, with the project's .venv Python (it has YOLO)

Each one is a separate `ros2 launch` / Python process group, stopped with Ctrl+C (SIGINT) like
in a terminal. Its output goes to ~/rover_logs/<name>.log (look there when a mode fails).
"""
import glob
import os
import signal
import subprocess
import threading
import time

PROJECT = os.path.realpath(__file__).rsplit("/ros2/", 1)[0]
VENV_PYTHON = os.path.join(PROJECT, ".venv", "bin", "python")


class Process:
    """One child process group with a log file."""

    def __init__(self, name, log_dir):
        self.name, self.log_dir = name, log_dir
        self.p, self.started = None, 0.0

    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self, cmd):
        log = open(os.path.join(self.log_dir, f"{self.name}.log"), "w")
        log.write(" ".join(cmd) + "\n\n")
        log.flush()
        self.p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  start_new_session=True)       # own group: stop it and all children
        self.started = time.time()

    def stop(self, wait=15.0):
        if not self.running():
            return
        for sig, t in ((signal.SIGINT, wait), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.p.wait(timeout=t)
                return
            except subprocess.TimeoutExpired:
                continue

    def exit_code(self):
        return None if self.p is None else self.p.poll()


class Modes:
    def __init__(self, map_dir, log_dir, sim, on_change):
        self.map_dir, self.log_dir, self.sim = map_dir, log_dir, sim
        self.on_change = on_change              # called with (mode, map) when a mode has started
        os.makedirs(map_dir, exist_ok=True)
        os.makedirs(log_dir, exist_ok=True)
        self.proc = Process("mode", log_dir)
        self.camera = Process("camera", log_dir)
        self.mode, self.map, self.status = "idle", "", "ready"
        self.lock = threading.Lock()

    # ---------------------------------------------------------------- maps
    def maps(self):
        """Saved maps, newest first: names without .yaml."""
        files = [f for f in glob.glob(os.path.join(self.map_dir, "*.yaml")) if not f.endswith(".rooms.yaml")]
        return [os.path.basename(f)[:-5] for f in sorted(files, key=os.path.getmtime, reverse=True)]

    def map_yaml(self, name):
        return os.path.join(self.map_dir, name + ".yaml")

    def last_map(self):
        """The map used last (remembered in ~/maps/last_map), else the newest, else ''."""
        try:
            name = open(os.path.join(self.map_dir, "last_map")).read().strip()
            if os.path.exists(self.map_yaml(name)):
                return name
        except OSError:
            pass
        maps = self.maps()
        return maps[0] if maps else ""

    # ---------------------------------------------------------------- modes
    def start(self, mode, map_name=""):
        """Switch mode in the background. Returns (ok, message) at once."""
        if mode not in ("idle", "mapping", "navigation"):
            return False, f"unknown mode {mode}"
        if mode == "navigation":
            map_name = map_name or self.last_map()
            if not map_name or not os.path.exists(self.map_yaml(map_name)):
                return False, "no saved map: make one in mapping mode first"
        if not self.lock.acquire(blocking=False):
            return False, "busy: still switching mode"
        threading.Thread(target=self._switch, args=(mode, map_name), daemon=True).start()
        return True, f"switching to {mode}" + (f" on {map_name}" if map_name else "")

    def _switch(self, mode, map_name):
        try:
            self.status = "stopping"
            self.proc.stop()
            self.mode, self.map = mode, map_name if mode == "navigation" else ""
            sim = f"sim:={'true' if self.sim else 'false'}"
            if mode == "mapping":
                self.proc.start(["ros2", "launch", "rover_bridge", "mapping.launch.py", sim])
            elif mode == "navigation":
                with open(os.path.join(self.map_dir, "last_map"), "w") as f:
                    f.write(map_name + "\n")
                self.proc.start(["ros2", "launch", "rover_bridge", "navigation.launch.py", sim,
                                 f"map:={self.map_yaml(map_name)}"])
            self.status = "running" if mode == "idle" else "starting"
            self.on_change(self.mode, self.map)
        finally:
            self.lock.release()

    def check(self, ready):
        """Called every second: notice a mode that crashed, or one that finished starting."""
        if self.mode == "idle" or self.lock.locked():
            return
        if not self.proc.running():
            self.status = f"stopped by itself (exit {self.proc.exit_code()}): see ~/rover_logs/mode.log"
        elif self.status == "starting" and ready:
            self.status = "running"

    # ---------------------------------------------------------------- camera
    def camera_on(self, on):
        if on == self.camera.running():
            return True, "camera already " + ("on" if on else "off")
        if not on:
            threading.Thread(target=self.camera.stop, daemon=True).start()
            return True, "camera off"
        python = VENV_PYTHON if os.path.exists(VENV_PYTHON) else "python3"
        self.camera.start([python, "-m", "rover_bridge.camera_node", "--ros-args",
                           "-p", f"sim:={'true' if self.sim else 'false'}"])
        return True, "camera starting (the picture appears in a few seconds)"

    def stop_all(self):
        """Shutting down: stop the camera and the mode together (rover.launch.py allows 15 s)."""
        t = threading.Thread(target=self.camera.stop, args=(5.0,))
        t.start()
        self.proc.stop(8.0)
        t.join()
