#!/usr/bin/env bash
# Create the project's Python environment for the camera's object detection (.venv in the project).
# It adds PyTorch + Ultralytics (YOLO) to the system Python 3.12, and keeps using the system's
# OpenCV (built with GStreamer, needed for the CSI camera), TensorRT, NumPy 1.26 and ROS 2.
# Needs internet; takes about 15-30 min. Details and fixes: docs/camera.md.
#   bash tools/setup_yolo_venv.sh            create .venv and install the packages
#   bash tools/setup_yolo_venv.sh export     (re)build models/yolo26s.engine from models/yolo26s.pt
set -euo pipefail
cd "$(dirname "$0")/.."
PY=.venv/bin/python

if [ "${1:-}" = "export" ]; then
  # FP16 TensorRT engine via NVIDIA ModelOpt (TensorRT 11 has no FP16 flag); 5-15 min.
  # Auto-install off, so Ultralytics cannot pull NumPy 2 back in.
  cd models && YOLO_AUTOINSTALL=false ../.venv/bin/yolo export model=yolo26s.pt format=engine quantize=16 imgsz=640
  exit 0
fi

python3 -m venv --clear --system-site-packages .venv
$PY -m pip install --upgrade pip
$PY -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu130
$PY -m pip install ultralytics onnx onnxslim "ml_dtypes>=0.5.4,<0.6"
$PY -m pip install "nvidia-modelopt[onnx]>=0.48" "ml_dtypes>=0.5.4,<0.6" \
    --extra-index-url https://download.pytorch.org/whl/cu130
# pip's OpenCV has no GStreamer (the camera would not open) and NumPy 2 breaks the system
# OpenCV/TensorRT: remove both so the system versions are used.
$PY -m pip uninstall -y opencv-python opencv-python-headless numpy || true

$PY - <<'PY'
import cv2, numpy, torch, ultralytics
gst = [l for l in cv2.getBuildInformation().splitlines() if "GStreamer" in l][0].strip()
print("numpy", numpy.__version__, "| torch", torch.__version__, "cuda", torch.cuda.is_available(),
      "| ultralytics", ultralytics.__version__, "|", gst)
PY
echo "Done. If models/yolo26s.engine is missing: bash tools/setup_yolo_venv.sh export"
