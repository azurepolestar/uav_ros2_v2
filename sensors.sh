#!/bin/bash
source install/setup.bash
sleep 2
screen -dmS px4 bash -c "ros2 launch lv1 px4_qgc.launch"
sleep 2
screen -dmS dc bash -c "ros2 launch realsense2_camera rs_uav_launch.py"

