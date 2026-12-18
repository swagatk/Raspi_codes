
# ROS2 package for PiRobot

## Dependencies
* Raspberry Pi OS Bookworm
* Mediapipe, OpenCV, Python
* ROS2 Jazzy


## Capabilities
* Teleoperation using arrow keys
* Viewing Picamera video from remote machine
* Service to start/stop autonomous obstacle avoidance motion 
* Teleoperation using hand pose


## Installing Opencv
```
sudo apt install python3-opencv opencv-data
```
Make sure that you are able to `import cv2` inside a python console successfully
```
python3
Python 3.11.2 (main, Aug 26 2024, 07:20:54) [GCC 12.2.0] on linux
Type "help", "copyright", "credits" or "license" for more information.
>>> import cv2
>>> cv2.__version__
'4.6.0'
>>> 

```

## Installing media pipe 

You need to create a python virtual environment to install `mediapipe` packages.  Please follow the instructions provided [here](../../../mediapipe/README.md) to create this environment on Raspberry pi. 



## Steps to build your package
Note that you will have to download and build the ROS2 packages both on the remote machine and on the Pirobot.

* Download the this repo in your home directory:
```
cd ~
git clone https://github.com/swagatk/Raspi_codes.git
```

* Create an overlay workspace for you to build:
```
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src/

```
* Copy the folder `Raspi_codes/ROS2/src/pirobot/` to `~/ros2_ws/src/`.
```
cp -r ~/Raspi_codes/ROS2/pirobot ~/ros2_ws/src/
```
* Build the package:
```
cd ~/ros2_ws/
colcon build --packages-select pirobot
```
* Once the build is completed without any errors. Source setup file to use the executables on each terminal: 
```
source install/local_setup.bash
```

* Run the following codes on different terminals:
```
ros2 run pirobot keypub
ros2 run pirobot motionsub
ros2 run pirobot imagepub
ros2 run pirobot imagesub 
```
The nodes `keypub` and `imagesub` can run on a remote computer and `motionsub` and `imagepub` should run on the pirobot. 

* To run the **__avoid obstacle__** service

run the folllowing command on the pirobot:
```
ros2 run pirobot aoservice
```
run the following command on the remote machine with last term being one among the list ['start', 'true', '1', 'yes'] etc.
```
ros2 run pirobot aoclient True
```
For instance, to stop the robot motion, type:
```
ros2 run pirobot aoclient stop
```
I use this code to control Pirobot created using [CamJamEdukit3](https://camjam.me/?page_id=1035). 

* To run nodes for **__teleoperation using hand gestures__**

Run the following command on the remote machine (Raspberry Pi) having a camera (USB or PiCamer) on a remote machine. 
(Note that I am using a USB-Camera on a remote Pi400 machine. If you want to use 'Picamera' instead, you may need to modify the corresponding gesture recognition code file.)

```
ros2 run pirobot handpub
```
Run the following code on the pirobot

```
ros2 run pirobot motionsub
```
Now point your index finger to up/down/left/right direction to generate "UP", "DOWN", "LEFT", "RIGHT" motion. Press `q` to exit the camera window. 

---
## Using WSL Ubuntu as your remote machine

![System architecture](./images/architecture.png)

First, make sure that your WSL ubuntu uses the same IP address as the host windows machine so that it can talk to your pirobot on the same network. Also, make sure that the pirobot and the remote machine use the same `ROS_DOMAIN_ID`.

### Turn on mirrored networking on WSL

#### Pre-requisite:
* Windows 11
* WSL >= 2.x

Open a `powershell` as a normal user and run the following command:
```
Set-Content -Path "$env:USERPROFILE\.wslconfig" -Value "[wsl2]`nnetworkingMode=mirrored"
```

Now open another powershell window as an **Administrator** and run the following command:
```
Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
```

Then run the following command to shutdown WSL:
```
wsl --shutdown
```
Restart WSL windows and check the ip address  on both.


### Get the webcam working inside WSL (one-time setup)

WSL2 can't see the laptop webcam by default, so you need to pass it in from Windows.

On Windows, in PowerShell as **Administrator**:
```
winget install usbipd
usbipd list                          # find the webcam's BUSID, e.g. 2-4
usbipd bind --busid 2-4
usbipd attach --wsl --busid 2-4      # repeat this after every reboot or WSL restart
```
Close and open the powershell for changes to take effect after installing `usbipd`. 

In WSL, open a terminal and run the following command:

```
sudo apt install -y v4l-utils usbutils
lsusb                  # the camera should be listed
ls /dev/video*         # you need /dev/video0 to appear
```

You should run the following command to return the control of the cameras back to the windows:
```
usbipd detach --busid 2-4
```

### Create the virtual environment and install MediaPipe
```
sudo apt install -y python3-venv python3-pip
source /opt/ros/jazzy/setup.bash
# --system-site-packages lets the venv see ROS's Python packages (rclpy, std_msgs)
python3 -m venv --system-site-packages ~/mp_env
source ~/mp_env/bin/activate
pip install --upgrade pip
pip install mediapipe "numpy<2"      # numpy<2 keeps ROS Python packages working
```

Check that everything imports:
```
python -c "import mediapipe, cv2, rclpy; print(mediapipe.__version__, cv2.__version__)"
```

Download the gesture model:
```
cd ~/Raspi_codes/mediapipe/examples
wget -O gesture_recognizer.task https://storage.googleapis.com/mediapipe-models/gesture_recognizer/gesture_recognizer/float16/latest/gesture_recognizer.task

``` 

### Build and run the publisher
```
bash
source /opt/ros/jazzy/setup.bash
source ~/mp_env/bin/activate
cd ~/GIT/Raspi_codes/ROS2
colcon build --packages-select pirobot
source install/setup.bash
export ROS_DOMAIN_ID=0     # must match the Pi
python3 -m pirobot.hand_recogn_publisher --ros-args \
  -p use_usbcam:=true -p camera_index:=0 \
  -p model_path:=$HOME/GIT/Raspi_codes/mediapipe/examples/gesture_recognizer.task
```
Run it with `python3 -m`, not ``ros2 run pirobot handpub``. The ros2 run launcher uses the system Python and won't find MediaPipe in the venv.

### Gesture recognition images

| UP | DOWN | LEFT | RIGHT |
|:--:|:----:|:----:|:-----:|
| <img src="./images/up_direction.png" width="150"> | <img src="./images/down_direction.png" width="150"> | <img src="./images/left_direction.png" width="150"> | <img src="./images/right_direction.png" width="150"> |
| |