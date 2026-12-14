# Camera and object detection

The Waveshare **IMX219-160 IR-Cut** camera (CSI) with **YOLO26s** object detection on TensorRT.
In the rover it is `ros2/rover_bridge/rover_bridge/camera_node.py`, switched on from the web
control panel: **Camera** starts the video, **Detection** starts YOLO, **Day/Night** moves the
IR-cut filter. Detections go to the face (it looks at people) and to `/detections`.

From the person's ObjectDetection project (`aiCamera.py`, `CAMERA_SETUP.md`, `YOLO_SETUP.md`);
everything it needs is now inside this project.

| Item | Where |
|---|---|
| Camera node | `ros2/rover_bridge/rover_bridge/camera_node.py` (video on port 8081) |
| Model | `models/yolo26s.engine` (TensorRT FP16), source `models/yolo26s.pt` |
| Python environment | `.venv/` in the project (PyTorch + Ultralytics) |
| IR-cut test | `tools/ircut_test.py [day\|night]` |
| Pin fix at boot | `tools/lcd-pinmux.service` (also pins 29/31 for the LCD) |

`models/` and `.venv/` are not in git (too big); `tools/setup_yolo_venv.sh` recreates them.

---

## 1. Hardware

| Item | Value |
|---|---|
| Camera | Waveshare IMX219-160 IR-Cut (Sony IMX219, 8 MP, 160° lens), IR LEDs on the sides |
| Interface | MIPI CSI ribbon to the **CAM0** port → `/dev/video0`, GStreamer `nvarguscamerasrc` |
| IR-cut filter | camera **IO** pin → Jetson header **pin 7** (GPIO09): HIGH = night (filter out), LOW = day |
| Mounting | on the pan-tilt head (servos on the UNO, D9/D10) |

Pin 7 starts with pinmux `0x5A` (output driver off). `lcd-pinmux.service` sets it to `0x08` at boot
(`devmem 0x2448030 w 0x08`), like pins 29/31 for the LCD.

## 2. Make the camera visible (device-tree overlay)

A CSI camera only exists for Linux when its overlay is loaded at boot. In `/boot/extlinux/extlinux.conf`:

```
DEFAULT JetsonIO
...
LABEL JetsonIO
	...
	OVERLAYS /boot/tegra234-p3767-camera-p3768-imx219-A.dtbo,/boot/jetson-io-hdr40-user-custom.dtbo
```

- `DEFAULT JetsonIO`: the `primary` entry has no overlays.
- `...imx219-A.dtbo` = camera on CAM0. `jetson-io-hdr40-user-custom.dtbo` = SPI1 for the LCD.
  Several overlays go on **one line, comma separated**.

Check:
```bash
ls /dev/video*                                     # /dev/video0
grep -E "^DEFAULT|OVERLAYS" /boot/extlinux/extlinux.conf
grep -rl imx219 /proc/device-tree/ | wc -l         # > 0: overlay loaded
```

> **After `apt upgrade` or any jetson-io save, check `DEFAULT` and `OVERLAYS` again.** A kernel
> update reset `DEFAULT` to `primary` (25 Nov), and saving SPI in jetson-io dropped the camera
> overlay (27 Nov). Fix: `sudo sed -i 's/^DEFAULT primary/DEFAULT JetsonIO/' /boot/extlinux/extlinux.conf`,
> and put `/boot/tegra234-p3767-camera-p3768-imx219-A.dtbo,` back at the front of `OVERLAYS`; reboot.

## 3. The Python environment (`.venv`)

The system Python 3.12 already has **OpenCV with GStreamer** (needed for the camera), **TensorRT**,
NumPy 1.26 and ROS 2. The `.venv` adds what YOLO needs: **PyTorch** (CUDA) and **Ultralytics**,
plus the export tools (ONNX, NVIDIA ModelOpt). It is made with `--system-site-packages`, so it
keeps using the system packages. The rest of the rover runs on the system Python.

```bash
bash tools/setup_yolo_venv.sh          # create .venv (internet, 15-30 min)
bash tools/setup_yolo_venv.sh export   # build models/yolo26s.engine from yolo26s.pt (5-15 min)
```

What the script does, and why:
1. `python3 -m venv --clear --system-site-packages .venv`
2. PyTorch from `https://download.pytorch.org/whl/cu130`, then `ultralytics`, `onnx`, `onnxslim`,
   `nvidia-modelopt[onnx]`, with `ml_dtypes<0.6` (0.6 needs NumPy 2).
3. **Removes pip's `opencv-python` and `numpy`**: pip's OpenCV has no GStreamer (the camera would
   not open), and NumPy 2 breaks the system OpenCV/TensorRT
   (`A module that was compiled using NumPy 1.x cannot be run in NumPy 2.x`).
4. Export: `YOLO_AUTOINSTALL=false yolo export model=yolo26s.pt format=engine quantize=16 imgsz=640`
   (TensorRT 11 has no FP16 flag, so ModelOpt converts the ONNX first; without `quantize=16` you get a
   slower FP32 engine that needs nothing extra).

> The engine belongs to this Jetson and this TensorRT version: export again after a JetPack upgrade.
> The PyTorch warning about compute capability 8.7 is harmless (TensorRT runs the model).

Check: `.venv/bin/python -c "import torch, ultralytics, cv2; print(torch.cuda.is_available(), cv2.__file__)"`
→ `True` and a `/usr/lib/python3/dist-packages` path.

## 4. Using it

- Web control panel → **Camera** (video in a few seconds, in a floating window over the map:
  drag its bar, resize at the corner; or the Camera / Split views) → **Detection** (the model loads
  in about 10 s the first time) → **Day/Night**. Snapshot saves a full-size picture. When it sees a
  person, the LCD face shows heart eyes.
- Anti-flicker (from aiCamera.py): an object appears after 2 frames at confidence ≥ 0.45, stays
  while seen at ≥ 0.25, and is held 6 frames after it drops out.
- Night mode also turns the picture gray (IR light makes colours purple).
- Alone, without the panel (e.g. for tests): `.venv/bin/python -m rover_bridge.camera_node`
  (with ROS sourced), then `http://<jetson>:8081/stream`; `--ros-args -p sim:=true` gives a test picture.
- Image upside down: parameter `flip_method` (2 = rotate 180, 4 = left-right, 6 = upside-down).

Useful GStreamer commands (on the Jetson's own screen; only one program can use the camera):
```bash
gst-launch-1.0 nvarguscamerasrc ! 'video/x-raw(memory:NVMM),width=1280,height=720,framerate=30/1' ! nvvidconv ! xvimagesink sync=false
gst-launch-1.0 -e nvarguscamerasrc num-buffers=30 ! 'video/x-raw(memory:NVMM),width=1920,height=1080' ! nvjpegenc ! multifilesink location=frame%d.jpg max-files=1
```

## 5. IR-cut filter and night vision

| IO pin | Filter | Mode | Result |
|---|---|---|---|
| 3.3 V (high) | out of the light path | Night | sees IR; daytime colours turn purple |
| GND (low) | in front of the sensor | Day | natural colours; IR LEDs mostly blocked |

- The camera does not switch the filter by itself; the IR LEDs switch on by themselves in the dark.
- Test: `python3 tools/ircut_test.py` (toggles every 3 s, listen for the click), or `day` / `night`.
- A dark room in **Day** mode gives a grainy, noisy picture: the filter blocks the IR LEDs. Use Night.
- The LiDAR's IR laser shows up in Night mode and can make detections flicker.

## 6. Troubleshooting

| Problem | Fix |
|---|---|
| `No cameras available` / camera does not open | `ls /dev/video0`; check `DEFAULT`/`OVERLAYS` (section 2); `sudo systemctl restart nvargus-daemon` |
| Camera worked, now fails after a pip install | `opencv-python` came back: `.venv/bin/pip uninstall -y opencv-python opencv-python-headless` |
| `compiled using NumPy 1.x cannot be run in NumPy 2.x` | `.venv/bin/pip uninstall -y numpy` |
| Detection stays off with "detection failed" | `models/yolo26s.engine` missing or from another TensorRT: `bash tools/setup_yolo_venv.sh export` |
| Purple / pink picture in daylight | Night mode is on (filter out); press Day |
| No video in the page | the camera log: `~/rover_logs/camera.log`; port 8081 in use by another program? |
| IR-cut does not click | the installed `lcd-pinmux` may be the old one without pin 7: `sudo cp tools/lcd-pinmux.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl restart lcd-pinmux`; then `sudo busybox devmem 0x2448030` must be `0x00000008` |
| Only one program can use the camera | stop any `gst-launch-1.0` or old `aiCamera.py` first |

Open items: compare night pictures with the filter in/out; automatic day/night from the picture
brightness; check the IR LED board screws and sensitivity; Waveshare's `camera_overrides.isp`
colour fix (not tested on the Orin).
