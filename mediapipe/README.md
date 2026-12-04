# Mediapipe examples with Picamera2

Last Updated: October 27, 2026

## Credits
Credit:[Google]( https://developers.googleblog.com/en/mediapipe-for-raspberry-pi-and-ios/)

## Examples
- Object Detection
- Gesture Recognition
- Face Detection

## Dependencies
- Raspberry pi OS (bookworm)
- Mediapipe 0.10.x
- Opencv 4.x
- Pythoh 3.x

## Step 1: Install system dependencies

```
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv python3-numpy python3-pil libjpeg-dev
```
## Step 2: Create a clean Virtual Environment
```
python3 -m venv --system-site-packages ~/mp_env
source ~/mp_env/bin/activate
pip install --upgrade pip

```

## Step 3: Lock Numpy, Matplotlib, and Protobuf to prevent conflicts later on

```
cat << 'EOF' > ~/mp_env/constraints.txt
numpy>=1.24.2,<1.25.0
matplotlib<3.10.0
protobuf>=4.25.3,<5.0.0
EOF
```
Install constrained core dependencies:

```
pip install -c ~/mp_env/constraints.txt "numpy==1.24.4" "matplotlib==3.8.4"
```

## Step 4: Install Mediapipe without Overwriting OpenCV
```
# 1. Install MediaPipe without pulling its pinned/conflicting dependencies
pip install mediapipe==0.10.18 --no-deps

# 2. Install MediaPipe's runtime dependencies under strict version constraints
pip install -c ~/mp_env/constraints.txt "protobuf>=4.25.3,<5.0.0" absl-py flatbuffers sounddevice attrs
```
## Step 5: Verification
```
python3 -c "
import numpy as np
import cv2
import picamera2
import simplejpeg
import mediapipe as mp

print('NumPy:    ', np.__version__)
print('OpenCV:   ', cv2.__version__)
print('MediaPipe:', mp.__version__)
print('All libraries loaded and compatible.')
"
```
You should get output as shown below:
```
NumPy:     1.26.4
OpenCV:    4.11.0
MediaPipe: 0.10.18
All libraries loaded and compatible.
```
## Step 6: 
- Download the repository in your home directory

```
cd ~/
git clone https://github.com/swagatk/Raspi_codes.git
```

- Navigate the folder `~/Raspi_codes/mediapipe/examples` and execute the following commands:
```
cd ~/Raspi_codes/mediapipe/examples
```

First download the tensorflow lite models for each of the examples

``` 
sh setup.sh
```
Now execute one script at a time: 
```
python3 ./face_detect.py
python3 ./gesture_recog.py
python3 ./object_detect.py
```
press 'q' on the image screen to exit. 

- Exit the virtual environment when finished
```
deactivate
```
