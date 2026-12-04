# Using YOLOv8 Object Detection with Picamera2 and USB Camera

The scripts in this folder support real-time object detection on Raspberry Pi (including **Raspberry Pi 4** and **Raspberry Pi 5** on 64-bit Raspberry Pi OS Bookworm) using either Picamera2 or a USB webcam.

---

## Optional: Clean Up a Previous Failed Installation
If you have an incomplete or broken virtual environment from an earlier install attempt, remove it and clear the `pip` cache first to reclaim disk space:

```bash
deactivate 2>/dev/null || true
rm -rf ~/yolov8env ~/yolo_project/yolov8env
rm -rf ~/.cache/pip
```

---

## Step 1: Install System Dependencies

Make sure `opencv`, `picamera2`, and `v4l-utils` are installed on the system:

```bash
sudo apt update
sudo apt install -y python3-opencv python3-picamera2 v4l-utils
```

## Step 2: Create Project Folder and Virtual Environment

Create `~/yolo_project` (where the scripts look for YOLO models) and create a clean virtual environment at `~/yolov8env` with `--system-site-packages` so it can access `picamera2`:

```bash
mkdir -p ~/yolo_project
python3 -m venv --system-site-packages ~/yolov8env
source ~/yolov8env/bin/activate
pip install --no-cache-dir --upgrade pip
```

## Step 3: Lock Dependency Versions (Raspberry Pi 4 & Picamera2 Compatibility)

Create a constraints file inside `~/yolov8env` before installing Python packages:

```bash
cat << 'EOF' > ~/yolov8env/constraints.txt
numpy<2.0
opencv-python<4.12
torch==2.3.1
torchvision==0.18.1
EOF
```

**Why these constraints matter:**
- `numpy<2.0` & `opencv-python<4.12`: Raspberry Pi's system `picamera2` / `simplejpeg` packages are compiled against the NumPy 1.x C ABI and fail with `ValueError: numpy.dtype size changed` if NumPy 2.x is installed.
- `torch==2.3.1` & `torchvision==0.18.1`:
  1. Prevents `pip` from pulling ~4+ GB of unused NVIDIA CUDA/Triton GPU packages on 64-bit ARM (`aarch64`).
  2. Avoids `Illegal instruction` crashes on **Raspberry Pi 4 (`Cortex-A72`, ARMv8.0-A)** caused by ARMv8.1+ LSE atomic instructions in pre-built PyTorch 2.4+ wheels (works on both Pi 4 and Pi 5).

## Step 4: Install PyTorch (CPU), Ultralytics, and NCNN

```bash
# 1. Install CPU-only PyTorch 2.3.1 and Torchvision 0.18.1
pip install --no-cache-dir -c ~/yolov8env/constraints.txt "torch==2.3.1" "torchvision==0.18.1" --extra-index-url https://download.pytorch.org/whl/cpu

# 2. Install Ultralytics and NCNN under the same constraints
pip install --no-cache-dir -c ~/yolov8env/constraints.txt ultralytics ncnn
```

## Step 5: Verify the Environment

Run this quick check to confirm all libraries load and execute without ABI or CPU instruction errors:

```bash
python3 -c "
import numpy as np
import cv2
import picamera2
import simplejpeg
import torch
import ultralytics
import ncnn

_ = torch.nn.Conv2d(3, 8, 3)(torch.zeros(1, 3, 32, 32))
print('NumPy:      ', np.__version__)
print('OpenCV:     ', cv2.__version__)
print('PyTorch:    ', torch.__version__)
print('Ultralytics:', ultralytics.__version__)
print('All libraries loaded and compatible.')
"
```

## Step 6: Download YOLOv8 and Export to NCNN Format

The camera scripts use **NCNN** (`NCNN = True`) by default and load models from `/home/pi/yolo_project/`. NCNN is optimized for ARM CPUs and boosts inference speed from ~2 FPS (`.pt`) to ~7 FPS (or 50+ display FPS with frame skipping).

1. Navigate to `~/yolo_project` and test/download `yolov8n.pt`:
   ```bash
   cd ~/yolo_project
   yolo predict model=yolov8n.pt source='https://ultralytics.com/images/bus.jpg'
   ```
   *(Saves a test prediction image under `~/yolo_project/runs/detect/predict/`.)*

2. Export `yolov8n.pt` to NCNN format (`imgsz=320` matches the `320x240` capture settings in the scripts):
   ```bash
   yolo export model=yolov8n.pt format=ncnn imgsz=320
   ```
   This creates `/home/pi/yolo_project/yolov8n_ncnn_model`.

*(Optional)* You can also download and export `yolo11n.pt` the same way:
```bash
yolo predict model=yolo11n.pt source='https://ultralytics.com/images/bus.jpg'
yolo export model=yolo11n.pt format=ncnn imgsz=320
```

## Step 7: Run Live Camera Detection

With `~/yolov8env` active, navigate to `~/Raspi_codes/yolo` and run the desired script:

```bash
cd ~/Raspi_codes/yolo

# Picamera2 (standard):
python3 ./picam_yolo.py

# Picamera2 with frame skipping (SKIP_FRAMES=3 for smooth ~50 FPS display):
python3 ./picam_yolo_fs.py

# USB Webcam (standard):
python3 ./usbcam_yolo.py

# USB Webcam with frame skipping:
python3 ./usbcam_yolo_fs.py
```

Press **`q`** on the video window to exit. When finished, exit the virtual environment:

```bash
deactivate
```

---

## Selecting the Right Camera Device Index (USB Camera)

If using a USB webcam, check which video index it is assigned to:

```bash
v4l2-ctl --list-devices
```

Example output:
```text
rpi-hevc-dec (platform:rpi-hevc-dec):
	/dev/video19
	/dev/media1

HD 720P webcam: HD 720P webcam (usb-0000:01:00.0-1.4):
	/dev/video0
	/dev/video1
	/dev/media4
```
Set `CAMERA_INDEX` / `camera_index` (e.g., `0`) in `usbcam_yolo.py` or `usbcam_yolo_fs.py` accordingly.

## Switching Between PyTorch (`.pt`) and NCNN Models

Each script has an `NCNN` toggle near the top:
- `NCNN = True` -> loads `/home/pi/yolo_project/yolov8n_ncnn_model` (recommended; ensure `imgsz=320` matches `INFERENCE_SIZE`).
- `NCNN = False` -> loads `/home/pi/yolo_project/yolov8n.pt` (or `yolov8n.pt`).

## Speeding Up Display with Frame Skipping

`picam_yolo_fs.py` and `usbcam_yolo_fs.py` run YOLO inference every `SKIP_FRAMES` frames (default `3`) and redraw the most recent bounding boxes on intermediate frames, achieving ~50 FPS on Picamera2 and ~100 FPS on USB cameras at `320x240`.
