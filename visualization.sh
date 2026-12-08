#!/bin/bash

source install/setup.bash
gnome-terminal -t "launch" -x bash -c "ros2 run rviz2 rviz2 -d ./src/VINS-Fusion-ROS2/config/visualization_rviz_config.rviz;exec bash;"
sleep 1
gnome-terminal -t "vis" -x bash -c "ros2 run lv2 vis_node $1;exec bash;"
