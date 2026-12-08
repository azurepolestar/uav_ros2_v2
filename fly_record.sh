#!/bin/bash
source install/setup.bash

#gnome-terminal -t "bag" -x bash -c "ros2 bag play ./rosbags/E4;exec bash;"
gnome-terminal -t "bag" -x bash -c "ros2 bag play ../outdoor_test/rosbag2_2026_02_28-15_33_01_A;exec bash;"
sleep 1
#gnome-terminal -t "VINS" -x bash -c "ros2 run vins vins_node ./src/VINS-Fusion-ROS2/config/ACM0/realsense_stereo_imu_config.yaml;exec bash;"
sleep 2
gnome-terminal -t "lv2" -x bash -c "ros2 run lv2 lv2_node | tee ./show/lv2_debug_output.txt;exec bash;"


