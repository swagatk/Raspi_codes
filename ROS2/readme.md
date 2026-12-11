# ROS2 Control Interface for Pirobot

## Dependencies:
* Raspberry Pi 4 with Raspberry Pi OS (Bookworm)
* ROS2 Jazzy
* OpenCV 
* Mediapipe 
* Python 

## Install ROS2 Jazzy on Raspberry Pi OS (Bookworm)
Download `./bash_scripts/install_ros2_jazzy_bookworm.sh` into your home folder `~/` and run the following commands on a terminal:
```
cd ~
chmod a+x ./install_ros2_jazzy_bookworm.sh
./install_ros2_jazzy_bookworm.sh
```
It should install ROS2 Jazzy into your system. Once complete, check if it is properly installed by running the following command:
```
source ~/.bashrc
printenv| grep ROS
```
It should show you ROS2 Jazzy environment variables. 


## ROS2 Packages
* pirobot
* pirobot2  provides SLAM using LIDAR and Gyro sensor


